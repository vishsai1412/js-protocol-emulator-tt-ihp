// =============================================================================
// usb_ep_buf.v - USB Low-Speed Endpoint Buffers & APB Register Block (Slot 17)
//
// Sits between usb_ls_pkt (USB Low-Speed packet + protocol engine) and the
// 10-bit word-addressed, 16-bit APB bus (0x160-0x17F, page 1 ptr 0x60-0x7F).
//
// Storage:
//   - EP0 shared IN/OUT buffer : 8 bytes (ep0_buf[0:7]), APB 0x168-0x16B
//   - EP1 IN-only buffer       : 8 bytes (ep1_buf[0:7]), APB 0x16C-0x16F
//   - USB side (usb_ls_pkt) accesses 1 byte via {buf_ep, buf_addr[2:0]};
//     reads on buf_rdata are purely combinational for zero-latency TX shifts.
//   - APB side accesses 16-bit little-endian words: {buf[2k+1], buf[2k]}.
//
// Register map (word offset = paddr[4:0]):
//   0x00 (0x160) USB_CTRL     RW    [0] USB_EN  [1] MON_MODE
//                                   [2] EP0_STALL  [3] EP1_STALL
//                                   Ready bits (write-1 strobes, always read 0; writing 0 changes nothing):
//                                   [4] set EP0_OUT_RDY   [5] set EP0_IN_RDY   [6] set EP1_IN_RDY
//                                   [8] clear EP0_OUT_RDY [9] clear EP0_IN_RDY [10] clear EP1_IN_RDY (set wins)
//                                   Their state is in USB_LEN_LINE[15:13]. They read 0 here so that a
//                                   read-modify-write can never re-arm a buffer the PC has just taken.
//   0x01 (0x161) USB_DEV      RW    [6:0] DEV_ADDR (cleared on bus reset)
//                                   [11:8] EP0_IN_LEN (0..8)  [15:12] EP1_IN_LEN (0..8)
//   0x02 (0x162) USB_STAT     R/W1C Sticky W1C [10:0]:
//                                     [0] SETUP       [1] OUT         [2] EP0_IN_ACK
//                                     [3] EP1_IN_ACK  [4] BUS_RST     [5] SUSP_EV
//                                     [6] RESUME_EV   [7] KEEPALIVE   [8] NAK_SENT
//                                     [9] ERR_TO     [10] MON_PKT_END
//                                   Live RO [15:11]:
//                                     [11] SUSPENDED  [14:12] TOGGLES [15] TX_BUSY
//   0x03 (0x163) USB_IRQ_EN   RW    [10:0] IRQ enables matching USB_STAT[10:0]
//   0x04 (0x164) USB_LEN_LINE RO    [3:0] EP0_RX_LEN  [5:4] LN_STATE  [6] RX_ACTIVE
//                                   [11:8] MON_PKT_PID  [12] MON_PKT_OK
//                                   [13] EP0_OUT_RDY  [14] EP0_IN_RDY  [15] EP1_IN_RDY
//   0x08-0x0B    EP0_DATA0..3 RW    EP0 8-byte buffer (2 bytes/word, LSB = lower byte idx)
//   0x0C-0x0F    EP1_DATA0..3 RW    EP1 8-byte buffer (2 bytes/word, LSB = lower byte idx)
//   Other offsets (0x05-0x07, 0x10-0x1F) and writes to RO registers return PSLVERR.
// =============================================================================
`timescale 1ns/1ps
`default_nettype none

module usb_ep_buf (
    input  wire        clk,
    input  wire        rst_n,

    // ---- APB Slave Interface (10-bit word addr, 16-bit data) ----------------
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]  paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // ---- Control to usb_line_layer & usb_ls_pkt -----------------------------
    output wire        usb_en,
    output wire        mon_mode,
    output wire [6:0]  dev_addr,
    output wire        ep0_out_rdy,
    output wire        ep0_in_rdy,
    output wire [3:0]  ep0_in_len,
    output wire        ep1_in_rdy,
    output wire [3:0]  ep1_in_len,
    output wire [1:0]  ep_stall,          // {ep1_stall, ep0_stall}

    // ---- Endpoint Buffer Byte Interface <-> usb_ls_pkt ----------------------
    input  wire        buf_ep,            // 0 = EP0, 1 = EP1
    input  wire [2:0]  buf_addr,          // 0..7
    input  wire        buf_we,            // 1-clk write strobe (EP0 only)
    input  wire [7:0]  buf_wdata,
    output wire [7:0]  buf_rdata,         // combinational read for TX

    // ---- Status & Event Pulses <- usb_line_layer & usb_ls_pkt ---------------
    input  wire [1:0]  ln_state,          // 0 SE0, 1 J, 2 K, 3 SE1
    input  wire        rx_active,
    input  wire        tx_busy,
    input  wire        rx_err,            // from usb_line_layer (stuffing error)
    input  wire        ev_setup,
    input  wire        ev_out,
    input  wire [3:0]  rx_len,
    input  wire [1:0]  ev_in_ack,         // {ep1, ep0}
    input  wire        ev_nak,
    input  wire        ev_bus_reset,
    input  wire        ev_suspend,
    input  wire        ev_resume,
    input  wire        ev_keepalive,
    input  wire        err_crc,           // from usb_ls_pkt
    input  wire        err_pid,           // from usb_ls_pkt
    input  wire        err_to,            // from usb_ls_pkt
    input  wire        suspended,
    input  wire [2:0]  toggles,           // {ep1_in, ep0_in, ep0_out}
    input  wire        pkt_end,           // packet end (latched for monitor mode)
    input  wire        pkt_ok,
    input  wire [3:0]  pkt_pid,

    // ---- Chip Interrupts & Error Strobes -> CFG+IRQ & ERR_FLAGS -------------
    output wire        irq_pkt,           // -> cfg_irq ext_irq_i[2] (IRQ_OUT bit 11)
    output wire        irq_susp,          // -> cfg_irq ext_irq_i[3] (IRQ_OUT bit 12)
    output wire        ev_sel_o,          // added: 1-clk pulse on each event enabled in USB_IRQ_EN -> TRIGGER+INJECT src_usb
    output wire        err_stuff_o,       // -> ERR_FLAGS usb_stuff_err_i (bit 5)
    output wire        err_pid_o,         // -> ERR_FLAGS usb_pid_err_i   (bit 12)
    output wire        err_crc_o          // -> ERR_FLAGS usb_crc_err_i   (bit 13)
);

    // -------------------------------------------------------------------------
    // Register decode
    // -------------------------------------------------------------------------
    localparam [4:0] OFF_CTRL     = 5'h00,
                     OFF_DEV      = 5'h01,
                     OFF_STAT     = 5'h02,
                     OFF_IRQ_EN   = 5'h03,
                     OFF_LEN_LINE = 5'h04;

    wire [4:0] off         = paddr[4:0];
    wire       is_ctrl     = (off == OFF_CTRL);
    wire       is_dev      = (off == OFF_DEV);
    wire       is_stat     = (off == OFF_STAT);
    wire       is_irq_en   = (off == OFF_IRQ_EN);
    wire       is_len_line = (off == OFF_LEN_LINE);
    wire       is_ep0_data = (off[4:2] == 3'b010);  // 0x08..0x0B
    wire       is_ep1_data = (off[4:2] == 3'b011);  // 0x0C..0x0F

    wire known = is_ctrl | is_dev | is_stat | is_irq_en | is_len_line |
                 is_ep0_data | is_ep1_data;
    wire bad   = ~known | (is_len_line & pwrite);

    wire acc = psel & penable;
    wire wr  = acc & pwrite & ~bad;

    assign pready  = 1'b1;
    assign pslverr = acc & bad;

    // -------------------------------------------------------------------------
    // Storage: two 8-byte endpoint buffers (packed 64-bit) + control/status
    // -------------------------------------------------------------------------
    reg [63:0] ep0_buf;
    reg [63:0] ep1_buf;

    reg        usb_en_q;
    reg        mon_mode_q;
    reg        ep0_stall_q;
    reg        ep1_stall_q;
    reg        ep0_out_rdy_q;
    reg        ep0_in_rdy_q;
    reg        ep1_in_rdy_q;

    reg [6:0]  dev_addr_q;
    reg [3:0]  ep0_in_len_q;
    reg [3:0]  ep1_in_len_q;

    reg [10:0] stat_q;
    reg [10:0] irq_en_q;

    reg [3:0]  ep0_rx_len_q;
    reg [3:0]  mon_pkt_pid_q;
    reg        mon_pkt_ok_q;

    // -------------------------------------------------------------------------
    // USB-side combinational read and control outputs
    // -------------------------------------------------------------------------
    assign buf_rdata   = buf_ep ? ep1_buf[{buf_addr, 3'b000} +: 8]
                                : ep0_buf[{buf_addr, 3'b000} +: 8];

    assign usb_en      = usb_en_q;
    assign mon_mode    = mon_mode_q;
    assign dev_addr    = dev_addr_q;
    assign ep0_out_rdy = ep0_out_rdy_q;
    assign ep0_in_rdy  = ep0_in_rdy_q;
    assign ep0_in_len  = ep0_in_len_q;
    assign ep1_in_rdy  = ep1_in_rdy_q;
    assign ep1_in_len  = ep1_in_len_q;
    assign ep_stall    = {ep1_stall_q, ep0_stall_q};

    // -------------------------------------------------------------------------
    // Event & interrupt aggregation
    // -------------------------------------------------------------------------
    wire [10:0] stat_ev = {
        pkt_end & mon_mode_q,   // [10] MON_PKT_END
        err_to,                 // [9]  ERR_TO
        ev_nak,                 // [8]  NAK_SENT
        ev_keepalive,           // [7]  KEEPALIVE
        ev_resume,              // [6]  RESUME_EV
        ev_suspend,             // [5]  SUSP_EV
        ev_bus_reset,           // [4]  BUS_RST
        ev_in_ack[1],           // [3]  EP1_IN_ACK
        ev_in_ack[0],           // [2]  EP0_IN_ACK
        ev_out,                 // [1]  OUT
        ev_setup                // [0]  SETUP
    };
    wire [10:0] stat_w1c = (wr && is_stat) ? pwdata[10:0] : 11'd0;

    wire [10:0] irq_pend = stat_q & irq_en_q;
    assign irq_pkt     = (|irq_pend[4:0]) | (|irq_pend[10:8]);
    assign irq_susp    = |irq_pend[7:5];
    // Pulse, not the sticky level: every new event can trigger, even if USB_STAT was not cleared before.
    assign ev_sel_o    = |(stat_ev & irq_en_q);

    assign err_stuff_o = usb_en_q & rx_err;
    assign err_pid_o   = err_pid;
    assign err_crc_o   = err_crc;

    // -------------------------------------------------------------------------
    // Sequential updates (hardware clears / USB writes win over same-cycle APB)
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ep0_buf       <= 64'd0;
            ep1_buf       <= 64'd0;
            usb_en_q      <= 1'b0;
            mon_mode_q    <= 1'b0;
            ep0_stall_q   <= 1'b0;
            ep1_stall_q   <= 1'b0;
            ep0_out_rdy_q <= 1'b0;
            ep0_in_rdy_q  <= 1'b0;
            ep1_in_rdy_q  <= 1'b0;
            dev_addr_q    <= 7'd0;
            ep0_in_len_q  <= 4'd0;
            ep1_in_len_q  <= 4'd0;
            stat_q        <= 11'd0;
            irq_en_q      <= 11'd0;
            ep0_rx_len_q  <= 4'd0;
            mon_pkt_pid_q <= 4'd0;
            mon_pkt_ok_q  <= 1'b0;
        end else begin
            // ---- APB writes ----
            if (wr) begin
                if (is_ctrl) begin
                    usb_en_q      <= pwdata[0];
                    mon_mode_q    <= pwdata[1];
                    ep0_stall_q   <= pwdata[2];
                    ep1_stall_q   <= pwdata[3];
                    ep0_out_rdy_q <= (ep0_out_rdy_q & ~pwdata[8])  | pwdata[4];
                    ep0_in_rdy_q  <= (ep0_in_rdy_q  & ~pwdata[9])  | pwdata[5];
                    ep1_in_rdy_q  <= (ep1_in_rdy_q  & ~pwdata[10]) | pwdata[6];
                end
                if (is_dev) begin
                    dev_addr_q   <= pwdata[6:0];
                    ep0_in_len_q <= pwdata[11:8];
                    ep1_in_len_q <= pwdata[15:12];
                end
                if (is_irq_en) begin
                    irq_en_q <= pwdata[10:0];
                end
                if (is_ep0_data) begin
                    ep0_buf[{off[1:0], 4'b0000} +: 16] <= pwdata;
                end
                if (is_ep1_data) begin
                    ep1_buf[{off[1:0], 4'b0000} +: 16] <= pwdata;
                end
            end

            // ---- USB packet-layer writes to EP0 (wins on same-cycle collision) ----
            if (buf_we && !buf_ep) begin
                ep0_buf[{buf_addr, 3'b000} +: 8] <= buf_wdata;
            end

            // ---- Sticky W1C event flags (set-over-clear priority) ----
            stat_q <= (stat_q & ~stat_w1c) | stat_ev;

            // ---- Received length & monitor packet metadata ----
            if (ev_setup || ev_out) begin
                ep0_rx_len_q <= rx_len;
            end
            if (pkt_end && mon_mode_q) begin
                mon_pkt_pid_q <= pkt_pid;
                mon_pkt_ok_q  <= pkt_ok;
            end

            // ---- Hardware clears on USB protocol events (win over APB write) ----
            if (ev_bus_reset) begin
                dev_addr_q    <= 7'd0;
                ep0_stall_q   <= 1'b0;
                ep1_stall_q   <= 1'b0;
                ep0_out_rdy_q <= 1'b0;
                ep0_in_rdy_q  <= 1'b0;
                ep1_in_rdy_q  <= 1'b0;
                ep0_rx_len_q  <= 4'd0;
                mon_pkt_pid_q <= 4'd0;
                mon_pkt_ok_q  <= 1'b0;
            end else begin
                if (ev_setup) begin
                    ep0_stall_q   <= 1'b0;
                    ep0_out_rdy_q <= 1'b0;
                    ep0_in_rdy_q  <= 1'b0;
                end
                if (ev_out) begin
                    ep0_out_rdy_q <= 1'b0;
                end
                if (ev_in_ack[0]) begin
                    ep0_in_rdy_q <= 1'b0;
                end
                if (ev_in_ack[1]) begin
                    ep1_in_rdy_q <= 1'b0;
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // APB readback mux
    // -------------------------------------------------------------------------
    always @(*) begin
        prdata = 16'h0000;
        if (psel && !pwrite && known) begin
            case (off)
                OFF_CTRL:
                    prdata = {12'd0, ep1_stall_q, ep0_stall_q, mon_mode_q, usb_en_q};
                OFF_DEV:
                    prdata = {ep1_in_len_q, ep0_in_len_q, 1'b0, dev_addr_q};
                OFF_STAT:
                    prdata = {tx_busy, toggles, suspended, stat_q};
                OFF_IRQ_EN:
                    prdata = {5'd0, irq_en_q};
                OFF_LEN_LINE:
                    prdata = {ep1_in_rdy_q, ep0_in_rdy_q, ep0_out_rdy_q, mon_pkt_ok_q, mon_pkt_pid_q, 1'b0,
                              rx_active, ln_state, ep0_rx_len_q};
                default: begin
                    if (is_ep0_data)
                        prdata = ep0_buf[{off[1:0], 4'b0000} +: 16];
                    else if (is_ep1_data)
                        prdata = ep1_buf[{off[1:0], 4'b0000} +: 16];
                end
            endcase
        end
    end

endmodule

`default_nettype wire
