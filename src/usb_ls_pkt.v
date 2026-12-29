// usb_ls_pkt.v - USB Low Speed "packet + protocol" layer (USB LS device, APB slot 17 0x160-0x17F)
//
// Sits between the USB LINE LAYER (J/K/SE0 sampling, 33 1/3 clk/bit DPLL, NRZI, bit (un)stuffing, SYNC, EOP)
// and the ENDPOINT BUFFERS (EP0 shared IN/OUT 8 B + EP1 IN 8 B, register side owned by the USB register block).
// Everything here is bit-serial: one shift register, one CRC5 + one CRC16 register (the CRC16 is shared by RX
// and TX), so the logic is shallow (one bit per ~33 clocks at 50 MHz) and small.
//
// What it does
//   RX   PID decode + PID check (upper nibble = ~lower), token / data / handshake classing, CRC5 (tokens) and
//        CRC16 (data) residual checks, address + endpoint filter, data bytes written straight into the EP buffer.
//   PROT device answers in hardware, no software in the loop (the PC wants an answer within 7.5 bit times):
//          SETUP ep0 + DATA0 8 B   -> always ACK (spec), writes EP0 buffer, ev_setup, EP0 toggles -> 1
//          OUT   ep0 + DATAx       -> STALL if stalled, NAK if EP0 buffer not free (ep0_out_rdy = 0),
//                                     else ACK; ev_out only on the expected toggle (a repeat is ACKed + dropped)
//          OUT   ep1               -> STALL (EP1 is IN only)
//          IN    ep0/ep1           -> STALL if stalled, NAK if not ready, else DATAx (len 0-8) + CRC16, then
//                                     wait for the host ACK: ACK -> flip toggle + ev_in_ack, no ACK -> err_to,
//                                     data kept for the retry
//          SOF / PRE / other EPs / other address -> ignored (no answer)
//   BUS  bus reset   = SE0 for >= RST_BITS bit times        -> ev_bus_reset, toggles cleared, leaves suspend
//        keep-alive  = short SE0 (an LS EOP) with no packet  -> ev_keepalive
//        suspend     = J (idle) for >= SUSP_BITS bit times   -> suspended = 1, ev_suspend (3 ms = 4500 LS bits)
//        resume      = any non-J line state while suspended  -> suspended = 0, ev_resume
//   MON  mon_mode = 1: never transmits and never writes the EP buffers; every received byte is still given out on
//        pkt_byte_vld/pkt_byte and every packet end on pkt_end/pkt_ok/pkt_pid (sniffer feed to the FIFO bank).
//
// Line layer contract
//   bit_tick    1-clk pulse per LS bit time (1.5 MHz average), free running, also while idle / transmitting
//   ln_state    synchronised line state: 0 SE0, 1 J, 2 K, 3 SE1
//   rx_active   high from the end of SYNC to the EOP; rx_bit_vld/rx_bit = NRZI-decoded, unstuffed bits, LSB first
//   rx_eop      1-clk pulse at the end of a packet (SE0 SE0 J);  rx_err = stuff / line error in this packet (pulse)
//   tx_en       packet layer wants to send: line layer sends SYNC, then takes one bit per bit time with tx_take
//               (tx_bit is valid whenever tx_en = 1); when tx_en drops after a take, that was the last bit and the
//               line layer sends EOP.  tx_busy must stay high from the first take until the EOP has been driven.
//               The line layer must not deliver rx bits while it transmits.
// Endpoint buffer contract
//   buf_ep/buf_addr address one byte, read combinationally on buf_rdata (TX) and written with buf_we (RX).
//   Only EP0 is ever written. ev_setup / ev_out tell the register block to clear ep0_out_rdy (and on SETUP the EP0
//   IN ready + stall); ev_in_ack[n] tells it to clear epN_in_rdy. ev_bus_reset -> register block clears dev_addr.
`timescale 1ns/1ps
`default_nettype none
module usb_ls_pkt #(
    parameter [4:0]  TO_BITS   = 5'd20,      // turnaround timeout in bit times (LS device: 16-18 needed)
    parameter [3:0]  RST_BITS  = 4'd4,       // SE0 longer than this many bit times (2.7 us) = bus reset
    parameter [12:0] SUSP_BITS = 13'd4500    // idle J this many bit times (3 ms) = suspend
)(
    input  wire        clk, rst_n,
    // control (USB register block)
    input  wire        usb_en,                // 0: block idle, no answers, no bus-state tracking
    input  wire        mon_mode,              // 1: listen only (sniffer)
    input  wire [6:0]  dev_addr,
    input  wire        ep0_out_rdy,           // EP0 buffer free for OUT data
    input  wire        ep0_in_rdy,
    input  wire [3:0]  ep0_in_len,            // 0..8
    input  wire        ep1_in_rdy,
    input  wire [3:0]  ep1_in_len,            // 0..8
    input  wire [1:0]  ep_stall,              // {ep1, ep0}
    // line layer: receive
    input  wire        bit_tick,
    input  wire [1:0]  ln_state,
    input  wire        rx_active,
    input  wire        rx_bit_vld,
    input  wire        rx_bit,
    input  wire        rx_eop,
    input  wire        rx_err,
    // line layer: transmit
    output wire        tx_en,
    output wire        tx_bit,
    input  wire        tx_take,
    input  wire        tx_busy,
    // endpoint buffers
    output wire        buf_ep,
    output wire [2:0]  buf_addr,
    output reg         buf_we,
    output reg  [7:0]  buf_wdata,
    input  wire [7:0]  buf_rdata,
    // events (1-clk pulses) and status
    output reg         ev_setup,
    output reg         ev_out,
    output reg  [3:0]  rx_len,                // payload bytes of the last accepted OUT / SETUP
    output reg  [1:0]  ev_in_ack,             // {ep1, ep0} host ACKed our IN data
    output reg         ev_nak,                // we answered NAK (statistics / debug)
    output reg         ev_bus_reset,
    output reg         ev_suspend,
    output reg         ev_resume,
    output reg         ev_keepalive,
    output reg         err_crc,               // CRC5 / CRC16 residual wrong
    output reg         err_pid,               // PID check failed, bad length, or line-layer rx_err
    output reg         err_to,                // no DATA after our SETUP/OUT token, or no ACK after our IN data
    output reg         suspended,
    output wire [2:0]  toggles,               // {ep1 IN, ep0 IN, ep0 OUT} data toggles (debug)
    // monitor feed
    output reg         pkt_byte_vld,
    output reg  [7:0]  pkt_byte,
    output reg         pkt_end,
    output reg         pkt_ok,
    output reg  [3:0]  pkt_pid
);
    // ---------------- PIDs (4-bit code, sent LSB first, then its complement)
    localparam [3:0] PID_OUT = 4'b0001, PID_IN = 4'b1001, PID_SETUP = 4'b1101,
                     PID_DATA0 = 4'b0011, PID_DATA1 = 4'b1011,
                     PID_ACK = 4'b0010, PID_NAK = 4'b1010, PID_STALL = 4'b1110;
    localparam [2:0] S_IDLE = 3'd0, S_DATA = 3'd1, S_ACK = 3'd2, S_TX = 3'd3, S_TXEND = 3'd4;
    localparam [1:0] T_PID = 2'd0, T_DAT = 2'd1, T_CRC = 2'd2;

    reg  [2:0]  st;
    wire        txing = (st == S_TX) | (st == S_TXEND);
    wire        on    = usb_en;

    // ======================================================================== receive bit engine
    reg         act_q;
    reg  [15:0] sh;                 // bits shift in at the top (LSB-first wire order)
    reg  [2:0]  bcnt;               // bit within byte
    reg  [3:0]  nbytes;             // complete bytes so far (saturates at 15)
    reg  [3:0]  pid;
    reg         pid_ok, rx_bad;
    reg  [4:0]  crc5;
    reg  [15:0] crc;                // CRC16: RX check, TX generation
    wire        rx_start = on & rx_active & ~act_q & ~txing;
    wire        rx_take  = on & rx_active & rx_bit_vld & ~txing;
    wire        byte_end = rx_take & (bcnt == 3'd7);
    wire [7:0]  byte_now = {rx_bit, sh[15:9]};
    wire        past_pid = (nbytes != 4'd0);

    // ---------------- transmit bit engine state (declared here, CRC register shared)
    reg  [1:0]  tph;                // T_PID / T_DAT / T_CRC
    reg  [2:0]  tcnt;
    reg  [3:0]  tidx;
    reg  [3:0]  tx_pid;
    reg         tx_data;            // this packet carries data (+ CRC16)
    reg  [3:0]  tx_len;
    reg         tx_last;            // set on the take of the final bit
    wire [7:0]  tx_pid_byte = {~tx_pid, tx_pid};
    wire        tk = (st == S_TX) & tx_take;

    wire        crc_in   = tk ? tx_bit : rx_bit;
    wire        crc_fb   = crc_in ^ crc[15];
    wire [15:0] crc_next = {crc[14:0], 1'b0} ^ (crc_fb ? 16'h8005 : 16'h0000);
    wire        c5_fb    = rx_bit ^ crc5[4];
    wire [4:0]  crc5_nxt = {crc5[3:0], 1'b0} ^ (c5_fb ? 5'h05 : 5'h00);

    // ======================================================================== protocol state
    reg         tok_ep;             // endpoint of the current transaction (0/1)
    reg         d_setup;            // S_DATA follows a SETUP
    reg         d_accept;           // data may be written / accepted (buffer free, or SETUP)
    reg         d_stall;            // answer STALL after the data
    reg         tog_out0, tog_in0, tog_in1;
    reg  [4:0]  to_cnt;
    assign toggles = {tog_in1, tog_in0, tog_out0};

    // ---------------- packet classification at EOP
    wire        aligned  = (bcnt == 3'd0) & ~rx_bad & pid_ok;
    wire        is_tok   = (pid[1:0] == 2'b01);
    wire        is_dat   = (pid[1:0] == 2'b11) & ~pid[2];          // DATA0 / DATA1 (DATA2/MDATA are not LS)
    wire        is_hs    = (pid[1:0] == 2'b10);
    wire        tok_good = aligned & is_tok & (nbytes == 4'd3) & (crc5 == 5'b01100);
    wire        dat_len  = (nbytes >= 4'd3) & (nbytes <= 4'd11);   // PID + 0..8 B + CRC16
    wire        dat_good = aligned & is_dat & dat_len & (crc == 16'h800D);
    wire        hs_good  = aligned & is_hs & (nbytes == 4'd1);
    // F-SOC-7: a byte-aligned packet with a correct PID check but the wrong length for its type
    // (token != 3 bytes, DATA0/1 outside 3..11 bytes, handshake != 1 byte) is flagged on err_pid
    wire        bad_len  = aligned & ((is_tok & (nbytes != 4'd3)) | (is_dat & ~dat_len) | (is_hs & (nbytes != 4'd1)));
    wire        crc_bad  = aligned & ((is_tok & (nbytes == 4'd3) & (crc5 != 5'b01100)) |
                                      (is_dat & dat_len & (crc != 16'h800D)));
    wire        eop      = on & rx_eop & ~txing & (nbytes != 4'd0);
    wire [6:0]  tok_addr = sh[6:0];
    wire [3:0]  tok_endp = sh[10:7];
    wire        for_us   = ~mon_mode & (tok_addr == dev_addr) & (tok_endp[3:1] == 3'd0);
    wire [3:0]  plen     = nbytes - 4'd3;                         // payload length of a data packet
    wire        dat_tog  = pid[3];                                // DATA1 = 1

    // in-progress EP buffer write address (byte index after the PID)
    wire [3:0]  wr_idx   = nbytes - 4'd1;
    reg  [2:0]  wr_idx_q;
    assign buf_ep   = txing ? tok_ep    : 1'b0;
    assign buf_addr = txing ? tidx[2:0] : wr_idx_q;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            act_q <= 1'b0; sh <= 16'd0; bcnt <= 3'd0; nbytes <= 4'd0; pid <= 4'd0; pid_ok <= 1'b0; rx_bad <= 1'b0;
            crc5 <= 5'h1F; crc <= 16'hFFFF;
            buf_we <= 1'b0; buf_wdata <= 8'd0; wr_idx_q <= 3'd0;
            pkt_byte_vld <= 1'b0; pkt_byte <= 8'd0; pkt_end <= 1'b0; pkt_ok <= 1'b0; pkt_pid <= 4'd0;
        end else begin
            act_q <= rx_active & ~txing;
            buf_we <= 1'b0; pkt_byte_vld <= 1'b0; pkt_end <= 1'b0;
            if (rx_start) begin
                bcnt <= 3'd0; nbytes <= 4'd0; pid_ok <= 1'b0; rx_bad <= 1'b0; crc5 <= 5'h1F; crc <= 16'hFFFF;
            end else if (rx_take) begin
                sh   <= {rx_bit, sh[15:1]};
                bcnt <= bcnt + 3'd1;
                if (past_pid) begin crc5 <= crc5_nxt; crc <= crc_next; end
                if (byte_end) begin
                    if (nbytes != 4'hF) nbytes <= nbytes + 4'd1;
                    pkt_byte_vld <= 1'b1; pkt_byte <= byte_now;
                    if (!past_pid) begin
                        pid <= byte_now[3:0]; pid_ok <= (byte_now[7:4] == ~byte_now[3:0]);
                    end else if ((st == S_DATA) & d_accept & is_dat & (wr_idx[3] == 1'b0)) begin
                        buf_we <= 1'b1; buf_wdata <= byte_now; wr_idx_q <= wr_idx[2:0];
                    end
                end
            end else if (tk) begin
                // TX side uses the shared CRC16: preset on the PID bits, update on data bits, shift out on CRC bits
                if (tph == T_PID)      crc <= 16'hFFFF;
                else if (tph == T_DAT) crc <= crc_next;
                else                   crc <= {crc[14:0], 1'b0};
            end
            if (on & rx_err & rx_active) rx_bad <= 1'b1;
            if (eop) begin
                pkt_end <= 1'b1; pkt_pid <= pid;
                pkt_ok  <= tok_good | dat_good | hs_good;
            end
        end
    end

    // ======================================================================== transmit bit source
    wire [7:0] tx_byte = (tph == T_PID) ? tx_pid_byte : buf_rdata;
    assign tx_bit = (tph == T_CRC) ? ~crc[15] : tx_byte[tcnt];
    assign tx_en  = (st == S_TX) & ~tx_last;

    // ======================================================================== protocol FSM + bus state
    reg  [12:0] idle_cnt;
    reg  [3:0]  se0_cnt;
    reg         rst_seen, act_seen;
    wire        ln_se0 = (ln_state == 2'd0);
    wire        ln_j   = (ln_state == 2'd1);
    wire        bus_rst = on & ln_se0 & bit_tick & (se0_cnt == RST_BITS - 4'd1) & ~rst_seen;

    // answer to an IN token
    wire        in_rdy_s = (tok_endp[0] ? ep1_in_rdy : ep0_in_rdy);
    wire [3:0]  in_len_s = (tok_endp[0] ? ep1_in_len : ep0_in_len);
    wire        in_tog_s = (tok_endp[0] ? tog_in1    : tog_in0);
    wire        stall_s  = (tok_endp[0] ? ep_stall[1] : ep_stall[0]);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            st <= S_IDLE; tok_ep <= 1'b0; d_setup <= 1'b0; d_accept <= 1'b0; d_stall <= 1'b0;
            tog_out0 <= 1'b0; tog_in0 <= 1'b0; tog_in1 <= 1'b0; to_cnt <= 5'd0;
            tph <= T_PID; tcnt <= 3'd0; tidx <= 4'd0; tx_pid <= 4'd0; tx_data <= 1'b0; tx_len <= 4'd0; tx_last <= 1'b0;
            ev_setup <= 1'b0; ev_out <= 1'b0; rx_len <= 4'd0; ev_in_ack <= 2'b00; ev_nak <= 1'b0;
            ev_bus_reset <= 1'b0; ev_suspend <= 1'b0; ev_resume <= 1'b0; ev_keepalive <= 1'b0;
            err_crc <= 1'b0; err_pid <= 1'b0; err_to <= 1'b0;
            suspended <= 1'b0; idle_cnt <= 13'd0; se0_cnt <= 4'd0; rst_seen <= 1'b0; act_seen <= 1'b0;
        end else begin
            ev_setup <= 1'b0; ev_out <= 1'b0; ev_in_ack <= 2'b00; ev_nak <= 1'b0;
            ev_bus_reset <= 1'b0; ev_suspend <= 1'b0; ev_resume <= 1'b0; ev_keepalive <= 1'b0;
            err_crc <= eop & crc_bad;
            err_pid <= (eop & (~aligned | bad_len)) | (on & rx_err & rx_active);
            err_to  <= 1'b0;

            // ---------------- bus state: reset / keep-alive / suspend / resume (counted in bit times)
            if (!on) begin
                suspended <= 1'b0; idle_cnt <= 13'd0; se0_cnt <= 4'd0; rst_seen <= 1'b0; act_seen <= 1'b0;
            end else begin
                if (rx_active | tx_busy) act_seen <= 1'b1;
                if (ln_se0) begin
                    if (bit_tick && se0_cnt != 4'hF) se0_cnt <= se0_cnt + 4'd1;
                    if (bus_rst) rst_seen <= 1'b1;
                end else begin
                    if (se0_cnt != 4'd0 && !rst_seen && !act_seen) ev_keepalive <= 1'b1;
                    se0_cnt <= 4'd0; rst_seen <= 1'b0; act_seen <= rx_active | tx_busy;
                end
                if (ln_j & ~rx_active & ~tx_busy) begin
                    if (bit_tick && idle_cnt != SUSP_BITS) idle_cnt <= idle_cnt + 13'd1;
                    if (bit_tick && idle_cnt == SUSP_BITS - 13'd1 && !suspended) begin
                        suspended <= 1'b1; ev_suspend <= 1'b1;
                    end
                end else begin
                    idle_cnt <= 13'd0;
                    if (suspended) begin suspended <= 1'b0; ev_resume <= 1'b1; end
                end
            end

            // ---------------- transaction FSM
            if (st == S_DATA || st == S_ACK) begin
                if (rx_active) to_cnt <= 5'd0;
                else if (bit_tick) to_cnt <= to_cnt + 5'd1;
            end else to_cnt <= 5'd0;

            if (bus_rst) begin
                ev_bus_reset <= 1'b1; st <= S_IDLE; tx_last <= 1'b0;
                tog_out0 <= 1'b0; tog_in0 <= 1'b0; tog_in1 <= 1'b0;
            end else if (!on || mon_mode) begin
                st <= S_IDLE; tx_last <= 1'b0;
            end else case (st)
                S_IDLE, S_DATA, S_ACK: begin
                    if ((st != S_IDLE) && !rx_active && bit_tick && (to_cnt == TO_BITS - 5'd1)) begin
                        st <= S_IDLE; err_to <= 1'b1;
                    end
                    if (eop) begin
                        st <= S_IDLE;                                   // any packet ends a pending wait
                        if (tok_good && for_us) begin
                            tok_ep <= tok_endp[0];
                            case (pid)
                                PID_SETUP: if (!tok_endp[0]) begin
                                    st <= S_DATA; d_setup <= 1'b1; d_accept <= 1'b1; d_stall <= 1'b0;
                                end
                                PID_OUT: begin
                                    st <= S_DATA; d_setup <= 1'b0;
                                    d_stall  <= tok_endp[0] | ep_stall[0];
                                    d_accept <= ~tok_endp[0] & ep0_out_rdy & ~ep_stall[0];
                                end
                                PID_IN: begin
                                    st <= S_TX; tph <= T_PID; tcnt <= 3'd0; tidx <= 4'd0; tx_last <= 1'b0;
                                    tx_len <= (in_len_s > 4'd8) ? 4'd8 : in_len_s;
                                    if (stall_s)       begin tx_pid <= PID_STALL; tx_data <= 1'b0; end
                                    else if (in_rdy_s) begin tx_pid <= in_tog_s ? PID_DATA1 : PID_DATA0; tx_data <= 1'b1; end
                                    else               begin tx_pid <= PID_NAK; tx_data <= 1'b0; ev_nak <= 1'b1; end
                                end
                                default: ;                              // SOF etc.: nothing to answer
                            endcase
                        end else if (st == S_DATA && dat_good) begin
                            if (d_setup) begin
                                if (plen == 4'd8 && !dat_tog) begin     // SETUP data is always DATA0, 8 bytes
                                    st <= S_TX; tph <= T_PID; tcnt <= 3'd0; tx_last <= 1'b0;
                                    tx_pid <= PID_ACK; tx_data <= 1'b0;
                                    ev_setup <= 1'b1; rx_len <= 4'd8; tog_out0 <= 1'b1; tog_in0 <= 1'b1;
                                end
                            end else begin
                                st <= S_TX; tph <= T_PID; tcnt <= 3'd0; tx_last <= 1'b0; tx_data <= 1'b0;
                                if (d_stall)        tx_pid <= PID_STALL;
                                else if (!d_accept) begin tx_pid <= PID_NAK; ev_nak <= 1'b1; end
                                else begin
                                    tx_pid <= PID_ACK;
                                    if (dat_tog == tog_out0) begin      // new data (a repeat is ACKed and dropped)
                                        ev_out <= 1'b1; rx_len <= plen; tog_out0 <= ~tog_out0;
                                    end
                                end
                            end
                        end else if (st == S_ACK && hs_good && pid == PID_ACK) begin
                            if (tok_ep) begin tog_in1 <= ~tog_in1; ev_in_ack <= 2'b10; end
                            else        begin tog_in0 <= ~tog_in0; ev_in_ack <= 2'b01; end
                        end else if (st == S_ACK) begin
                            err_to <= 1'b1;                             // something other than our ACK
                        end
                    end
                end
                S_TX: if (tx_take) begin
                    tcnt <= tcnt + 3'd1;
                    case (tph)
                        T_PID: if (tcnt == 3'd7) begin
                            if (!tx_data)              tx_last <= 1'b1;
                            else if (tx_len == 4'd0) begin tph <= T_CRC; tidx <= 4'd0; end
                            else                     begin tph <= T_DAT; tidx <= 4'd0; end
                        end
                        T_DAT: if (tcnt == 3'd7) begin
                            if (tidx + 4'd1 == tx_len) begin tph <= T_CRC; tidx <= 4'd0; end
                            else tidx <= tidx + 4'd1;
                        end
                        default: if (tcnt == 3'd7) begin                // T_CRC: 16 bits
                            if (tidx[0]) tx_last <= 1'b1;
                            tidx <= tidx + 4'd1;
                        end
                    endcase
                end else if (tx_last) begin
                    st <= S_TXEND;
                end
                default: begin                                          // S_TXEND: wait for the EOP to finish
                    tx_last <= 1'b0;
                    if (!tx_busy) st <= tx_data ? S_ACK : S_IDLE;
                end
            endcase
        end
    end
endmodule
`default_nettype wire
