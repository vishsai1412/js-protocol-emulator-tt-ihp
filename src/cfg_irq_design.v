`timescale 1ns/1ps

// CFG + IRQ control and status register block for the PIO-style state machine (APB slave)
// Updated for JSVersion6: adds USB (packet, suspend/resume) and Ethernet RX IRQ bits
//   to ext_irq_i / IRQ_OUT / IRQ_STATUS, and restores the ena write/update gate port.
module cfg_irq_block #(
    parameter ADDR_W = 10,
    parameter DATA_W = 16
)(
    input  wire                   clk,
    input  wire                   rst_n,
    input  wire                   ena,

    // APB
    input  wire [ADDR_W-1:0]      paddr,
    input  wire                   psel, penable, pwrite,
    input  wire [DATA_W-1:0]      pwdata,
    output reg  [DATA_W-1:0]      prdata,
    output wire                   pready,
    output wire                   pslverr,

    // Global / external block status & control signals
    input  wire                   load_mode,
    input  wire                   rx_full,
    input  wire                   rx_empty,
    input  wire                   tx_full,
    input  wire                   tx_empty,
    input  wire [20:0]            gpio_in_i,   // logical pins 0..20
    input  wire [20:0]            gpio_out_i,
    input  wire [20:0]            gpio_oe_i,

    // IRQ flag set/clear masks from the SM and interrupt output to host
    input  wire [3:0]             sm_irq_set,
    input  wire [3:0]             sm_irq_clr,
    // External level interrupt sources (JS v5 + JS v6):
    //   [0] ERR_FLAGS err_irq_o       (bit  9 in IRQ_OUT / IRQ_STATUS)
    //   [1] ADDR_MATCH irq_out        (bit 10 in IRQ_OUT / IRQ_STATUS)
    //   [2] USB packet event IRQ      (bit 11 in IRQ_OUT / IRQ_STATUS) -- JS v6 (slot 17)
    //   [3] USB suspend/resume IRQ    (bit 12 in IRQ_OUT / IRQ_STATUS) -- JS v6 (slot 17)
    //   [4] Ethernet RX frame IRQ     (bit 13 in IRQ_OUT / IRQ_STATUS) -- JS v6 (slot 18)
    input  wire [4:0]             ext_irq_i,
    output wire [3:0]             irq_flags_o,
    output wire                   irq_out,

    // SM control pulses and enable
    output wire                   sm_en_o,
    output reg                    sm_restart_pulse_o,
    output reg                    clkdiv_restart_pulse_o,

    // SM configuration outputs
    output reg  [15:0]            sm_clkdiv_o,
    output reg  [15:0]            sm_execctrl_o,
    output reg  [15:0]            sm_shiftctrl_o,
    output reg  [15:0]            sm_pin0_o,   // [4:0] in_base [9:5] out_base [14:10] set_base
    output reg  [15:0]            sm_pin1_o,   // [4:0] side_base [9:5] out_count [12:10] set_count [15:13] side_count

    // Forced instruction strobe/data and readback
    output reg                    sm_instr_we_o,
    output reg  [15:0]            sm_instr_wdata_o,
    input  wire [15:0]            sm_instr_cur_i,

    // Read-only runtime status from the SM
    input  wire [4:0]             sm_addr_i,
    input  wire [6:0]             sm_flevel_i,
    input  wire [15:0]            sm_x_i,
    input  wire [15:0]            sm_y_i,
    input  wire [15:0]            sm_isr_i,
    input  wire [15:0]            sm_osr_i,
    input  wire [9:0]             sm_shiftcnt_i,
    input  wire [1:0]             sm_stalled_delaying_i,
    input  wire                   sm_tx_over_set_i,
    input  wire                   sm_rx_under_set_i
);

    // Global register addresses in the 0x0040 block
    localparam [ADDR_W-1:0] ADDR_SM_CTRL     = 10'h041;
    localparam [ADDR_W-1:0] ADDR_FSTAT       = 10'h042;
    localparam [ADDR_W-1:0] ADDR_IRQ         = 10'h043;
    localparam [ADDR_W-1:0] ADDR_IRQ_FORCE   = 10'h044;
    localparam [ADDR_W-1:0] ADDR_IRQ_OUT     = 10'h045;
    localparam [ADDR_W-1:0] ADDR_ID          = 10'h046;
    localparam [ADDR_W-1:0] ADDR_VERSION     = 10'h047;
    localparam [ADDR_W-1:0] ADDR_GPIO_IN_LO  = 10'h048;
    localparam [ADDR_W-1:0] ADDR_GPIO_IN_HI  = 10'h049;
    localparam [ADDR_W-1:0] ADDR_GPIO_OUT_LO = 10'h04A;
    localparam [ADDR_W-1:0] ADDR_GPIO_OUT_HI = 10'h04B;
    localparam [ADDR_W-1:0] ADDR_GPIO_OE_LO  = 10'h04C;
    localparam [ADDR_W-1:0] ADDR_GPIO_OE_HI  = 10'h04D;
    localparam [ADDR_W-1:0] ADDR_IRQ_STATUS  = 10'h04E;   // RO: raw sources, same layout as IRQ_OUT

    // SM register window: 0x060..0x07F (moved from 0x0100, which is now IMEM)
    localparam [ADDR_W-1:0] SM_BASE_ADDR   = 10'h060;

    // Per-SM register offsets (0x00..0x0E)
    localparam [4:0] OFF_CLKDIV       = 5'h00;
    localparam [4:0] OFF_EXECCTRL     = 5'h01;
    localparam [4:0] OFF_SHIFTCTRL    = 5'h02;
    localparam [4:0] OFF_PIN0         = 5'h03;
    localparam [4:0] OFF_PIN1         = 5'h04;   // 0x05 is reserved
    localparam [4:0] OFF_INSTR        = 5'h06;
    localparam [4:0] OFF_ADDR         = 5'h07;
    localparam [4:0] OFF_FLEVEL       = 5'h08;
    localparam [4:0] OFF_X            = 5'h09;
    localparam [4:0] OFF_Y            = 5'h0A;
    localparam [4:0] OFF_ISR          = 5'h0B;
    localparam [4:0] OFF_OSR          = 5'h0C;
    localparam [4:0] OFF_SHIFTCNT     = 5'h0D;
    localparam [4:0] OFF_SM_STATUS    = 5'h0E;

    // Global registers
    reg        sm_en_q;
    reg [3:0]  irq_flags_q;
    reg [15:0] irq_out_cfg_q;

    // Sticky RW1C error flags: [1] = RX_UNDER, [0] = TX_OVER
    reg [1:0]  sm_sticky_err_q;

    // Address decode for the SM window
    wire        in_sm_window = (paddr[ADDR_W-1:5] == SM_BASE_ADDR[ADDR_W-1:5]);
    wire [4:0]  sm_reg_off   = paddr[4:0];
    wire        bus_wr       = psel && penable && pwrite;

    // FSTAT pack: [3] TX_EMPTY, [2] TX_FULL, [1] RX_EMPTY, [0] RX_FULL
    wire [15:0] fstat_val    = {12'h000, tx_empty, tx_full, rx_empty, rx_full};

    // IRQ_OUT:    [3:0]  SM flag enables
    //             [4]    RX FIFO not-empty enable
    //             [7:5]  reserved
    //             [8]    TX FIFO not-full enable
    //             [9]    ERR_FLAGS err_irq_o enable       (ext_irq_i[0])
    //             [10]   ADDR_MATCH wake irq enable       (ext_irq_i[1])
    //             [11]   USB packet event irq enable      (ext_irq_i[2], JS v6)
    //             [12]   USB suspend/resume irq enable    (ext_irq_i[3], JS v6)
    //             [13]   Ethernet RX frame irq enable     (ext_irq_i[4], JS v6)
    //             [14]   reserved
    //             [15]   active-low polarity
    // IRQ_STATUS (RO): same bit positions, unmasked sources; [15] = irq_raw (before polarity)
    wire [14:0] irq_src      = {1'b0, ext_irq_i, ~tx_full, 3'b0, ~rx_empty, irq_flags_q};
    wire        irq_raw      = |(irq_src[13:0] & irq_out_cfg_q[13:0]);

    assign pready      = 1'b1; // Zero wait states
    assign pslverr     = 1'b0; // Reserved reads return 0; run-mode write gating (PSLVERR) is done in apb_subsys
    assign irq_flags_o = irq_flags_q;
    assign sm_en_o     = sm_en_q;
    assign irq_out     = irq_out_cfg_q[15] ? ~irq_raw : irq_raw; // Optional active-low polarity

    // Bus-side flag clear (IRQ) and set (IRQ_FORCE) as one-cycle masks
    wire [3:0] bus_irq_clr = (bus_wr && paddr == ADDR_IRQ)       ? pwdata[3:0] : 4'h0;
    wire [3:0] bus_irq_set = (bus_wr && paddr == ADDR_IRQ_FORCE) ? pwdata[3:0] : 4'h0;

    // Bus write to an SM_STATUS register (clears sticky errors, W1C)
    wire       status_wr   = bus_wr && in_sm_window && (sm_reg_off == OFF_SM_STATUS);

    // Sequential update for global registers, IRQ flags, pulses, and SM registers
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sm_en_q                <= 1'b0;
            sm_restart_pulse_o     <= 1'b0;
            clkdiv_restart_pulse_o <= 1'b0;
            irq_flags_q            <= 4'h0;
            irq_out_cfg_q          <= 16'h0000;
            sm_clkdiv_o            <= 16'd1;     // Reset clock divider to 1
            sm_execctrl_o          <= 16'h03E0;  // Spec reset value for EXECCTRL
            sm_shiftctrl_o         <= 16'h0000;
            sm_pin0_o              <= 16'h0000;
            sm_pin1_o              <= 16'h0000;
            sm_instr_we_o          <= 1'b0;
            sm_instr_wdata_o       <= 16'h0000;
            sm_sticky_err_q        <= 2'b00;
        end else if (ena) begin
            // Default single-cycle pulses back to 0 each clock unless written this cycle
            sm_restart_pulse_o     <= 1'b0;
            clkdiv_restart_pulse_o <= 1'b0;
            sm_instr_we_o          <= 1'b0;

            // IRQ flags: all sources combined in one update, set wins
            irq_flags_q <= (irq_flags_q & ~(bus_irq_clr | sm_irq_clr)) | sm_irq_set | bus_irq_set;

            // Sticky errors: new error from SM wins over a clear from the bus
            sm_sticky_err_q <= (sm_sticky_err_q & ~(status_wr ? pwdata[3:2] : 2'b00)) |
                               {sm_rx_under_set_i, sm_tx_over_set_i};

            if (bus_wr) begin
                case (paddr)
                    ADDR_SM_CTRL: begin
                        sm_en_q                <= pwdata[0];
                        sm_restart_pulse_o     <= pwdata[4]; // 1-cycle pulse
                        clkdiv_restart_pulse_o <= pwdata[8]; // 1-cycle pulse
                    end

                    ADDR_IRQ_OUT: irq_out_cfg_q <= pwdata;

                    default: begin
                        if (in_sm_window) begin
                            case (sm_reg_off)
                                OFF_CLKDIV:      if (load_mode) sm_clkdiv_o      <= pwdata;
                                OFF_EXECCTRL:    if (load_mode) sm_execctrl_o    <= pwdata;
                                OFF_SHIFTCTRL:   if (load_mode) sm_shiftctrl_o   <= pwdata;
                                OFF_PIN0:        if (load_mode) sm_pin0_o        <= pwdata;
                                OFF_PIN1:        if (load_mode) sm_pin1_o        <= pwdata;
                                OFF_INSTR: begin
                                    sm_instr_we_o    <= 1'b1; // forced instruction strobe
                                    sm_instr_wdata_o <= pwdata;
                                end
                                default: ; // SM_STATUS handled above; others read-only/reserved
                            endcase
                        end
                    end
                endcase
            end
        end else begin
            // Clear single-cycle pulses when disabled; hold all stateful registers
            sm_restart_pulse_o     <= 1'b0;
            clkdiv_restart_pulse_o <= 1'b0;
            sm_instr_we_o          <= 1'b0;
        end
    end

    // Combinational read mux for global and per-SM registers
    always @(*) begin
        prdata = {DATA_W{1'b0}}; // Reserved/unmapped addresses read as 0

        if (psel && !pwrite) begin
            case (paddr)
                ADDR_SM_CTRL:     prdata = {15'h0000, sm_en_q};
                ADDR_FSTAT:       prdata = fstat_val;
                ADDR_IRQ:         prdata = {12'h000, irq_flags_q};
                ADDR_IRQ_FORCE:   prdata = 16'h0000; // Write-only register returns 0 on read
                ADDR_IRQ_OUT:     prdata = irq_out_cfg_q;
                ADDR_ID:          prdata = 16'h4A53;
                ADDR_VERSION:     prdata = 16'h0001;
                ADDR_GPIO_IN_LO:  prdata = gpio_in_i[15:0];
                ADDR_GPIO_IN_HI:  prdata = {11'b0, gpio_in_i[20:16]};
                ADDR_GPIO_OUT_LO: prdata = gpio_out_i[15:0];
                ADDR_GPIO_OUT_HI: prdata = {11'b0, gpio_out_i[20:16]};
                ADDR_GPIO_OE_LO:  prdata = gpio_oe_i[15:0];
                ADDR_GPIO_OE_HI:  prdata = {11'b0, gpio_oe_i[20:16]};
                ADDR_IRQ_STATUS:  prdata = {irq_raw, irq_src};
                default: begin
                    if (in_sm_window) begin
                        case (sm_reg_off)
                            OFF_CLKDIV:      prdata = sm_clkdiv_o;
                            OFF_EXECCTRL:    prdata = sm_execctrl_o;
                            OFF_SHIFTCTRL:   prdata = sm_shiftctrl_o;
                            OFF_PIN0:        prdata = sm_pin0_o;
                            OFF_PIN1:        prdata = sm_pin1_o;
                            OFF_INSTR:       prdata = sm_instr_cur_i;
                            OFF_ADDR:        prdata = {11'b0, sm_addr_i};
                            OFF_FLEVEL:      prdata = {9'b0,  sm_flevel_i};
                            OFF_X:           prdata = sm_x_i;
                            OFF_Y:           prdata = sm_y_i;
                            OFF_ISR:         prdata = sm_isr_i;
                            OFF_OSR:         prdata = sm_osr_i;
                            OFF_SHIFTCNT:    prdata = {6'b0,  sm_shiftcnt_i};
                            OFF_SM_STATUS:   prdata = {12'h000,
                                                          sm_sticky_err_q[1], // [3] RX_UNDER
                                                          sm_sticky_err_q[0], // [2] TX_OVER
                                                          sm_stalled_delaying_i};
                            default:         prdata = 16'h0000;
                        endcase
                    end
                end
            endcase
        end
    end

`ifdef FORMAL
    // ---------------- Formal properties (L1: Prove) ----------------
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);
    always @(*) begin
        assert(pready && !pslverr);
        assert(irq_out == (irq_out_cfg_q[15] ^ (|(irq_src[13:0] & irq_out_cfg_q[13:0]))));
    end
    always @(posedge clk) if (f_past_valid && rst_n && $past(rst_n)) begin
        // lock rule: SM configuration can only change in load mode
        if (!$past(load_mode) || !$past(ena)) begin
            assert(sm_clkdiv_o    == $past(sm_clkdiv_o));
            assert(sm_execctrl_o  == $past(sm_execctrl_o));
            assert(sm_shiftctrl_o == $past(sm_shiftctrl_o));
            assert(sm_pin0_o      == $past(sm_pin0_o));
            assert(sm_pin1_o      == $past(sm_pin1_o));
        end
        // a flag set by the SM is never lost in the same cycle (set wins over clear)
        if ($past(ena)) assert((irq_flags_q & $past(sm_irq_set)) == $past(sm_irq_set));
        // a sticky error is never lost in the cycle it is raised
        if ($past(ena) && $past(sm_tx_over_set_i))  assert(sm_sticky_err_q[0]);
        if ($past(ena) && $past(sm_rx_under_set_i)) assert(sm_sticky_err_q[1]);
        // flags only change through set/clear sources
        if ($past(ena) && !$past(bus_wr) && $past(sm_irq_set) == 4'h0 && $past(sm_irq_clr) == 4'h0)
            assert(irq_flags_q == $past(irq_flags_q));
    end
`endif
endmodule
