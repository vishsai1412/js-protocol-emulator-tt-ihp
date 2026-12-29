// chip_top_ctrl.v - TOP_CTRL: chip-level glue registers (interconnect slot 16, 0x0B0-0x0BF, page 0)
// APB3 slave, 10-bit word address (decodes paddr[3:0]), 16-bit data, zero wait states.
// Holds the few routing choices that belong to no single block (who drives the protocol
// helper A/B pins, where ADDR_MATCH gets its bits, which IRQ flag the wake uses).
//
//   Off  Name     Acc  Bits                                                         Reset
//   0x0  PH_PINS  RW   [4:0]  logical pin used as helper line A (0..20)              14
//                      [9:5]  logical pin used as helper line B (0..20)              15
//                      [10]   OWN_A: helper drives pin A while its ab_oe[1] = 1       0
//                      [11]   OWN_B: helper drives pin B while its ab_oe[0] = 1       0
//                      [12]   SM_STALL: helper tx_stall holds SM0 (stuff / parity)    0
//                      [13]   CODEC_PATH: SM0's value on pin A goes through the       0
//                             helper line codec (pin A = helper tx_lvl_o)
//   0x1  RXPATH   RW   [0]    ADDR_MATCH bit source: 0 clock recovery, 1 helper RX    0
//                      [1]    helper rx_tick: 0 clock recovery rec_valid, 1 SM tick   0
//                      [3:2]  IRQ flag set by the ADDR_MATCH wake (SM: WAIT 1 IRQ n)  3
//                      [4]    WAKE_EN: wake sets that IRQ flag                        1
//                      [5]    CREC_SRC: clock recovery listens on 0 = SM in_base pin,  0
//                             1 = helper pin A (use with the RX virtual pins, in_base = 21)
//                      [6]    RX_GATE: packet gate for the helper RX path                0
//                             opens on the first line edge (start of packet), closes after
//                             QUIET_N bit samples without an edge or on helper det_hit[1] (EOP).
//                             While closed the NRZI decoder / unstuffer stay reset and no bits
//                             are delivered, so an idle line produces no bits and no stuff errors.
//                      [10:7] QUIET_N: samples without an edge that end a packet (0 = off)   7
//                             (USB / NRZI + stuff-after-6: 7)
//                      [11]   AM_CLK (F-SOC-6): ADDR_MATCH takes one bit per rising edge of helper   0
//                             pin B, the value of pin A (clocked buses: I2C SDA/SCL, SPI MOSI/SCK
//                             mode 0). Overrides [0].
//   0x2  STATUS   RO   [3:0] CHAOS data flip pending {crc, sm, rx, tx}, [4] wake_out,
//                      [5] helper tx_stall, [6] GREMLIN drive active, [7] CHAOS pin fault active,
//                      [8] BLACKBOX scope_lock, [9] SM0 enabled (after SM_DEBUG gating)
//                      [10] watchdog expired (held until the SM stops stalling)
//   0x3  ID       RO   16'h4A35 ("J5")
//   0x4  WDOG_LIMIT RW [15:0] timeout in prescaled ticks                                0xFFFF
//   0x5  WDOG_CTRL  RW [0] EN, [4:1] PRESCALE p: count once every 2^p clocks (p > 8 = 8)  0
//        SM stall watchdog: counts while SM0 is stalled (WAIT, blocking PUSH/PULL, IRQ wait).
//        When the count reaches WDOG_LIMIT it pulses ERR bit 3 (timeout) once; it re-arms
//        when the SM stops stalling. Longest timeout = 65536 x 256 clocks (0.34 s at 50 MHz).
//   0x6  ARB_CFG    RW [4:0] data pin, [9:5] clock pin, [10] EN,                           0
//                      [11] strobe: 0 = rising edge of the clock pin (I2C), 1 = clk_rec sample (CAN)
//        At each strobe: if SM0 drives the data pin as an output with value 1 (released, for an
//        open-drain pin) but the pin reads 0, another device won the bus -> ERR bit 10.
//        Only pins that can be read back (0-6, 14-20) are useful as the data pin.
//   0x7  BUS_ERR    R/W1C  host bus error status (sticky, first error wins)
//                      [0] ERR      a host access got an error response (W1C)
//                      [1] OVF      another error happened while ERR was set (W1C)
//                      [2] WR       first error was a write (RO)
//                      [4:3] CAUSE  first error: 1 decode/slave error (PSLVERR), 2 blocked by run mode (RO)
//                      [8] IRQ_EN   (RW) drive CFG ext_irq[0] (IRQ_OUT bit 9) while ERR = 1
//                      Writable in run mode too. Writing 1 to ERR also clears WR/CAUSE/ADDR.
//   0x8  BUS_ERR_ADDR RO   [9:0] word address of the first failing access
//   0x9-0xF reserved: PSLVERR. Writes to RO registers: PSLVERR.
//   Bus errors on accesses to BUS_ERR / BUS_ERR_ADDR themselves are recorded like any other.
// Writes are only possible in load mode (run-mode gate in apb_subsys).
`default_nettype none
module chip_top_ctrl (
    input  wire        clk,
    input  wire        rst_n,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]  paddr,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire        psel, penable, pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,
    // configuration out
    output wire [4:0]  ph_pin_a,
    output wire [4:0]  ph_pin_b,
    output wire        ph_own_a,
    output wire        ph_own_b,
    output wire        ph_sm_stall_en,
    output wire        ph_codec_path,
    output wire        am_src_helper,
    output wire        am_src_clk,
    output wire        ph_rxtick_sm,
    output wire [1:0]  wake_flag,
    output wire        wake_en,
    output wire        crec_src_pin_a,
    output wire        rx_gate_en,
    output wire [3:0]  rx_quiet_n,
    // arbitration compare config
    output wire [4:0]  arb_data_pin,
    output wire [4:0]  arb_clk_pin,
    output wire        arb_en,
    output wire        arb_src_crec,
    // stall watchdog
    input  wire        sm_stalled,     // level: SM0 is stalled
    output reg         wdog_timeout,   // 1-clock pulse -> ERR bit 3
    // host bus error capture
    input  wire        bus_err_evt,    // 1-clock: a host transfer completed with an error
    input  wire        bus_err_wr,
    input  wire        bus_err_blk,    // 1 = stopped by the run-mode write gate
    input  wire [9:0]  bus_err_addr,
    output wire        bus_err_irq,
    // status in
    input  wire [15:0] status_i
);
    reg [13:0] ph_pins;
    reg [11:0] rxpath;
    reg [15:0] wd_limit;
    reg [4:0]  wd_ctrl;
    reg [11:0] arb_cfg;
    reg [15:0] wd_cnt;
    reg [7:0]  wd_pre;
    reg        wd_fired;
    reg        be_err, be_ovf, be_wr, be_ie;
    reg [1:0]  be_cause;
    reg [9:0]  be_addr;
    wire [3:0] off = paddr[3:0];
    wire acc = psel & penable;
    wire wr  = acc & pwrite;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ph_pins  <= {4'b0000, 5'd15, 5'd14};
            rxpath   <= 12'b0_0111_0_0_1_11_0_0;
            wd_limit <= 16'hFFFF;
            wd_ctrl  <= 5'd0;
            arb_cfg  <= 12'd0;
        end else if (wr) begin
            if (off == 4'h0) ph_pins  <= pwdata[13:0];
            if (off == 4'h1) rxpath   <= pwdata[11:0];
            if (off == 4'h4) wd_limit <= pwdata;
            if (off == 4'h5) wd_ctrl  <= pwdata[4:0];
            if (off == 4'h6) arb_cfg  <= pwdata[11:0];
        end
    end

    // ---- host bus error capture (first error wins; set beats a W1C in the same cycle)
    wire be_w1c_err = wr && off == 4'h7 && pwdata[0];
    wire be_w1c_ovf = wr && off == 4'h7 && pwdata[1];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            be_err <= 1'b0; be_ovf <= 1'b0; be_wr <= 1'b0; be_ie <= 1'b0; be_cause <= 2'd0; be_addr <= 10'd0;
        end else begin
            if (wr && off == 4'h7) be_ie <= pwdata[8];
            if (be_w1c_ovf) be_ovf <= 1'b0;
            if (be_w1c_err) begin be_err <= 1'b0; be_wr <= 1'b0; be_cause <= 2'd0; be_addr <= 10'd0; end
            if (bus_err_evt) begin
                if (be_err && !be_w1c_err) be_ovf <= 1'b1;
                else begin
                    be_err   <= 1'b1;
                    be_wr    <= bus_err_wr;
                    be_cause <= bus_err_blk ? 2'd2 : 2'd1;
                    be_addr  <= bus_err_addr;
                end
            end
        end
    end
    assign bus_err_irq = be_err & be_ie;

    // ---- SM stall watchdog
    wire [3:0] wd_p    = (wd_ctrl[4:1] > 4'd8) ? 4'd8 : wd_ctrl[4:1];
    wire [8:0] wd_mask = (9'd1 << wd_p) - 9'd1;
    wire       wd_tick = ((wd_pre & wd_mask[7:0]) == wd_mask[7:0]);
    wire       wd_run  = wd_ctrl[0] & sm_stalled;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wd_cnt <= 16'd0; wd_pre <= 8'd0; wd_fired <= 1'b0; wdog_timeout <= 1'b0;
        end else begin
            wdog_timeout <= 1'b0;
            if (!wd_run) begin
                wd_cnt <= 16'd0; wd_pre <= 8'd0; wd_fired <= 1'b0;
            end else if (!wd_fired) begin
                wd_pre <= wd_pre + 8'd1;
                if (wd_tick) begin
                    if (wd_cnt == wd_limit) begin wd_fired <= 1'b1; wdog_timeout <= 1'b1; end
                    else wd_cnt <= wd_cnt + 16'd1;
                end
            end
        end
    end

    always @(*) begin
        case (off)
            4'h0:    prdata = {2'b00, ph_pins};
            4'h1:    prdata = {4'd0, rxpath};
            4'h2:    prdata = {status_i[15:11], wd_fired, status_i[9:0]};
            4'h3:    prdata = 16'h4A35;
            4'h4:    prdata = wd_limit;
            4'h5:    prdata = {11'd0, wd_ctrl};
            4'h6:    prdata = {4'd0, arb_cfg};
            4'h7:    prdata = {7'd0, be_ie, 3'd0, be_cause, be_wr, be_ovf, be_err};
            4'h8:    prdata = {6'd0, be_addr};
            default: prdata = 16'h0000;
        endcase
    end

    assign pready  = 1'b1;
    assign pslverr = acc & ((off > 4'h8) | (pwrite & (off == 4'h2 || off == 4'h3 || off == 4'h8)));

    assign ph_pin_a       = ph_pins[4:0];
    assign ph_pin_b       = ph_pins[9:5];
    assign ph_own_a       = ph_pins[10];
    assign ph_own_b       = ph_pins[11];
    assign ph_sm_stall_en = ph_pins[12];
    assign ph_codec_path  = ph_pins[13];
    assign am_src_helper  = rxpath[0];
    assign ph_rxtick_sm   = rxpath[1];
    assign wake_flag      = rxpath[3:2];
    assign wake_en        = rxpath[4];
    assign crec_src_pin_a = rxpath[5];
    assign rx_gate_en     = rxpath[6];
    assign rx_quiet_n     = rxpath[10:7];
    assign am_src_clk     = rxpath[11];
    assign arb_data_pin   = arb_cfg[4:0];
    assign arb_clk_pin    = arb_cfg[9:5];
    assign arb_en         = arb_cfg[10];
    assign arb_src_crec   = arb_cfg[11];
endmodule
`default_nettype wire
