// gremlin_prbs.v - PRBS / pattern / counter generator + self-syncing checker.   Register page 0x080-0x08F
//  0 CTRL    RW [0]en [1]chk_en [4:2]mode [5]inv | W-pulses: [6]resync [7]clr (read 0)
//            mode: 0 PRBS7 (x7+x6+1)  1 PRBS9 (x9+x5+1)  2 PRBS15 (x15+x14+1)  3 repeat PATTERN (MSB first)  4+ 16-bit counter
//  1 DIV     RW bit period in clk cycles (0/1 = every clk), reset 4
//  2 PINS    RW [4:0]tx_pin [9:5]rx_pin [10]drive_en [13:11]lat [14]local_loopback
//  3 SEED    RW LFSR seed (masked to order, 0 -> 1), reloaded on en rising edge and on write
//  4 PATTERN RW
//  5 BITS_LO RO checked bits [15:0]      6 BITS_HI RO [23:16]       7 ERRS RO bit errors (16b, saturating)
//  8 STAT    [0]locked [1]running [2]err_sticky(W1C) [3]lock_lost(W1C) [4]tx_bit [5]rx_bit
// Logical pins: tx pin must be output-capable (7-20); rx pin must be input-capable (0-6 or 14-20).
// Checker: LFSR modes self-sync on the first N received bits, then free-run on the *predicted* bit (one error = one count).
// It declares lock lost (and re-syncs) after 8 consecutive mismatches. An all-zero history never locks.
// Modes 3/4 compare against the transmitted bit 'lat' bit-periods ago (needs tx running).
// Counters clear on CTRL.clr and on the rising edge of en or chk_en.
`default_nettype none
module gremlin_prbs #(parameter NPINS = 21)(
    input  wire        clk, rst_n,
    input  wire        acc, pwrite,
    input  wire [3:0]  addr,
    input  wire [15:0] wdata,
    output reg  [15:0] rdata,
    output reg         bad,
    input  wire [NPINS-1:0] pins_in,
    // from SWEEP
    input  wire        div_ovr_en,
    input  wire [15:0] div_ovr,
    input  wire        resync_req,
    // to SWEEP
    output wire        chk_err_pulse,
    output wire        chk_locked,
    // to IO map (drive one pin: out=drv_val, oe=1)
    output wire        drv_en,
    output wire [4:0]  drv_sel,
    output wire        drv_val
);
    reg        en, chk_en, inv, oe_en, local_lb;
    reg [2:0]  mode, lat;
    reg [15:0] div, seed, pat;
    reg [4:0]  tx_sel, rx_sel;
    wire wr = acc & pwrite;
    wire wr_ctrl = wr & (addr == 4'd0);
    wire ctl_resync = wr_ctrl & wdata[6];
    wire ctl_clr    = wr_ctrl & wdata[7];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en <= 0; chk_en <= 0; inv <= 0; mode <= 0; div <= 16'd4; seed <= 16'h1ACE; pat <= 16'hA5C3;
            tx_sel <= 0; rx_sel <= 0; oe_en <= 0; lat <= 0; local_lb <= 0;
        end else if (wr) begin
            case (addr)
                4'd0: begin en <= wdata[0]; chk_en <= wdata[1]; mode <= wdata[4:2]; inv <= wdata[5]; end
                4'd1: div <= wdata;
                4'd2: begin tx_sel <= wdata[4:0]; rx_sel <= wdata[9:5]; oe_en <= wdata[10]; lat <= wdata[13:11]; local_lb <= wdata[14]; end
                4'd3: seed <= wdata;
                4'd4: pat  <= wdata;
                default: ;
            endcase
        end
    end

    always @* begin
        bad = 1'b0;
        if (acc) bad = pwrite ? ~((addr <= 4'd4) || (addr == 4'd8)) : (addr > 4'd8);
    end

    // ---------------- LFSR order / taps ----------------
    wire lfsr_mode = (mode < 3'd3);
    reg [14:0] mask; reg [3:0] nbits;
    always @* case (mode)
        3'd0: begin mask = 15'h007F; nbits = 4'd7;  end
        3'd1: begin mask = 15'h01FF; nbits = 4'd9;  end
        default: begin mask = 15'h7FFF; nbits = 4'd15; end
    endcase
    function fbit(input [2:0] m, input [14:0] s);
        case (m)
            3'd0:    fbit = s[6] ^ s[5];
            3'd1:    fbit = s[8] ^ s[4];
            default: fbit = s[14] ^ s[13];
        endcase
    endfunction

    // ---------------- bit tick ----------------
    wire        run     = en | chk_en;
    wire [15:0] div_eff = div_ovr_en ? div_ovr : div;
    wire [15:0] dlim    = (div_eff == 16'd0) ? 16'd1 : div_eff;
    reg  [15:0] tcnt;
    wire        tick    = run & (({1'b0, tcnt} + 17'd1) >= {1'b0, dlim});
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)              tcnt <= 16'd0;
        else if (!run || tick)   tcnt <= 16'd0;
        else                     tcnt <= tcnt + 16'd1;
    end

    // ---------------- generator ----------------
    reg [14:0] gs; reg tx_cur; reg [6:0] txh; reg [3:0] bidx; reg [15:0] cw; reg en_q, chk_en_q;
    wire [15:0] seed_src = (wr && addr == 4'd3) ? wdata : seed;
    wire [14:0] seed_m   = seed_src[14:0] & mask;
    wire [14:0] seed_nz  = (seed_m == 15'd0) ? 15'd1 : seed_m;
    wire        gen_load = (en & ~en_q) | (wr && addr == 4'd3);
    wire        gfb      = fbit(mode, gs);
    wire        txn      = (mode == 3'd3) ? pat[4'd15 - bidx] :
                           (mode >= 3'd4) ? cw[4'd15 - bidx]  : gfb;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gs <= 15'd1; tx_cur <= 0; txh <= 0; bidx <= 0; cw <= 0; en_q <= 0; chk_en_q <= 0;
        end else begin
            en_q <= en; chk_en_q <= chk_en;
            if (gen_load) begin
                gs <= seed_nz; bidx <= 0; cw <= 0; tx_cur <= lfsr_mode ? seed_nz[0] : 1'b0; txh <= 0;
            end else if (tick & en) begin
                tx_cur <= txn;
                txh    <= {txh[5:0], tx_cur};
                if (lfsr_mode) gs <= ({gs[13:0], gfb}) & mask;
                bidx   <= bidx + 4'd1;
                if (bidx == 4'd15 && mode >= 3'd4) cw <= cw + 16'd1;
            end
        end
    end
    assign drv_en  = en & oe_en;
    assign drv_sel = tx_sel;
    assign drv_val = tx_cur ^ inv;

    // ---------------- checker ----------------
    reg [31:0] pin_pad;
    always @* begin pin_pad = 32'd0; pin_pad[NPINS-1:0] = pins_in; end
    wire rx_raw = local_lb ? (tx_cur ^ inv) : pin_pad[rx_sel];
    wire rx_u   = rx_raw ^ inv;
    wire [7:0] hist = {txh, tx_cur};
    wire hexp   = hist[lat];

    reg [14:0] cs; reg [3:0] scnt, errrun; reg locked, lock_lost;
    wire chk_act  = tick & chk_en;
    wire cpred    = fbit(mode, cs);
    wire [14:0] cs_in = ({cs[13:0], rx_u}) & mask;
    wire bit_now  = chk_act & (lfsr_mode ? locked : 1'b1);
    wire mism_now = bit_now & (lfsr_mode ? (rx_u ^ cpred) : (rx_u ^ hexp));
    assign chk_err_pulse = mism_now;
    assign chk_locked    = lfsr_mode ? locked : 1'b1;

    wire do_resync = resync_req | ctl_resync | (chk_en & ~chk_en_q);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cs <= 0; scnt <= 0; errrun <= 0; locked <= 0; lock_lost <= 0;
        end else begin
            if (wr && addr == 4'd8 && wdata[3]) lock_lost <= 1'b0;
            if (do_resync) begin
                cs <= 0; scnt <= 0; errrun <= 0; locked <= 0;
            end else if (chk_act && lfsr_mode) begin
                if (!locked) begin
                    cs <= cs_in;
                    if (scnt >= nbits - 4'd1) begin
                        if (cs_in != 15'd0) begin locked <= 1'b1; errrun <= 0; end
                    end else scnt <= scnt + 4'd1;
                end else begin
                    cs <= ({cs[13:0], cpred}) & mask;
                    if (rx_u ^ cpred) begin
                        errrun <= errrun + 4'd1;
                        if (errrun == ((nbits >= 4'd8) ? 4'd7 : (nbits - 4'd1))) begin locked <= 1'b0; scnt <= 0; lock_lost <= 1'b1; end
                    end else errrun <= 0;
                end
            end
        end
    end

    reg [23:0] bits; reg [15:0] errs; reg err_sticky;
    wire clr_any = ctl_clr | (chk_en & ~chk_en_q) | (en & ~en_q);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin bits <= 0; errs <= 0; err_sticky <= 0; end
        else begin
            if (wr && addr == 4'd8 && wdata[2]) err_sticky <= 1'b0;
            if (clr_any) begin bits <= 0; errs <= 0; err_sticky <= 0; end
            else begin
                if (bit_now && bits != 24'hFFFFFF) bits <= bits + 24'd1;
                if (mism_now) begin
                    if (errs != 16'hFFFF) errs <= errs + 16'd1;
                    err_sticky <= 1'b1;
                end
            end
        end
    end

    always @* begin
        case (addr)
            4'd0: rdata = {10'd0, inv, mode, chk_en, en};
            4'd1: rdata = div;
            4'd2: rdata = {1'b0, local_lb, lat, oe_en, rx_sel, tx_sel};
            4'd3: rdata = seed;
            4'd4: rdata = pat;
            4'd5: rdata = bits[15:0];
            4'd6: rdata = {8'd0, bits[23:16]};
            4'd7: rdata = errs;
            4'd8: rdata = {10'd0, rx_u, tx_cur, lock_lost, err_sticky, en, chk_locked};
            default: rdata = 16'd0;
        endcase
    end
endmodule
