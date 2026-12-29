// gremlin_chaos.v - seeded + triggered fault injector.   Register page 0x0A0-0x0AF (GREMLIN base + 0x20)
//
// Two ways to make a fault event, both deterministic for a given SEED + config:
//   (1) SEEDED (unchanged): a 16-bit LFSR (free-running, reloaded from SEED on en rising edge) is compared with
//       RATE every PERIOD clks; lfsr < RATE -> fault event (probability RATE/65536).
//   (2) TRIGGERED (new): a 1-clk `fire` pulse from TRIGGER+INJECT (slot 19, 0x1C0) makes exactly one event, at that
//       clock, whatever RATE says. CTRL.TRIG_ONLY turns the random draws off so ONLY fire makes faults
//       ("one fault at event + N clocks"); with TRIG_ONLY = 0 the two sources are OR-ed.
// An event (a) holds the pin-fault for LEN clks, (b) pulses chaos_event, (c) latches a one-hot 16-bit flip mask:
//   bit = lfsr[3:0] (seeded), or TGT.FBIT when CTRL.FIX_BIT = 1 (lets a triggered fault hit a chosen bit).
// A fire that cannot be taken (en/TRIG_EN off, a fault still being held, MAX budget used up) is dropped and sets
// STAT.MISSED, so a test can tell "the trigger fired but nothing was injected" from "the trigger never fired".
//
//  0 CTRL   RW [0]en [2:1]kind 0=invert 1=stuck-0 2=stuck-1 3=release (oe off)
//              [3]TRIG_EN accept fire   [4]TRIG_ONLY no random draws   [5]FIX_BIT flip bit = TGT.FBIT
//  1 TGT    RW [4:0]pin [5]pin_en [6]txfifo [7]rxfifo [8]sm [9]crc [10]side (0=pad output path, 1=input path)
//              [14:11]FBIT fixed flip-mask bit (used when CTRL.FIX_BIT = 1)
//  2 SEED   RW (reset ACE1)   3 RATE RW (reset 0)   4 PERIOD RW (reset 16)   5 LEN RW (reset 1)
//  6 MAX    RW events budget, 0 = unlimited (chip stops injecting after MAX events; counts both sources)
//  7 COUNT  RO events injected; any write clears count, the exhausted flag and the FIRED/MISSED flags
//  8 STAT   RO [0]active [1]exhausted [2]FIRED (a fire was injected) [3]MISSED (a fire was dropped)
// Back compatible: with CTRL[5:3] = 0 and TGT[14:11] = 0 the block behaves exactly like the old seeded CHAOS.
// Note: successive LFSR states are correlated; use PERIOD >= 16 for statistically independent draws.
`default_nettype none
module gremlin_chaos(
    input  wire        clk, rst_n,
    input  wire        acc, pwrite,
    input  wire [3:0]  addr,
    input  wire [15:0] wdata,
    output reg  [15:0] rdata,
    output reg         bad,
    input  wire        fire,              // 1-clk one-shot from TRIGGER+INJECT (registered there); tie 0 if unused
    output wire        chaos_pin_active,
    output wire [4:0]  chaos_pin_sel,
    output wire [1:0]  chaos_pin_kind,
    output wire        chaos_pin_side,
    output reg         chaos_event,
    output reg  [15:0] chaos_flip_mask,
    output wire [3:0]  chaos_tgt_event,
    output wire        chaos_fire_taken   // 1-clk: this clock's fire was injected (status back to TRIGGER+INJECT)
);
    reg en, pin_en, t_tx, t_rx, t_sm, t_crc, side; reg [1:0] kind; reg [4:0] pin_sel;
    reg trig_en, trig_only, fix_bit; reg [3:0] fbit;
    reg [15:0] seed, rate, period, len, maxev;
    wire wr = acc & pwrite;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            en <= 0; kind <= 0; pin_sel <= 0; pin_en <= 0; t_tx <= 0; t_rx <= 0; t_sm <= 0; t_crc <= 0; side <= 0;
            trig_en <= 0; trig_only <= 0; fix_bit <= 0; fbit <= 0;
            seed <= 16'hACE1; rate <= 0; period <= 16'd16; len <= 16'd1; maxev <= 0;
        end else if (wr) begin
            case (addr)
                4'd0: begin en <= wdata[0]; kind <= wdata[2:1]; trig_en <= wdata[3]; trig_only <= wdata[4];
                            fix_bit <= wdata[5]; end
                4'd1: begin pin_sel <= wdata[4:0]; pin_en <= wdata[5]; t_tx <= wdata[6]; t_rx <= wdata[7];
                            t_sm <= wdata[8]; t_crc <= wdata[9]; side <= wdata[10]; fbit <= wdata[14:11]; end
                4'd2: seed <= wdata;
                4'd3: rate <= wdata;
                4'd4: period <= wdata;
                4'd5: len <= wdata;
                4'd6: maxev <= wdata;
                default: ;
            endcase
        end
    end
    always @* begin
        bad = 1'b0;
        if (acc) bad = pwrite ? (addr > 4'd7) : (addr > 4'd8);
    end

    reg [15:0] lfsr, pcnt, hold, count; reg en_q, exhausted, fired, missed;
    wire [15:0] seed_src = (wr && addr == 4'd2) ? wdata : seed;
    wire [15:0] seed_nz  = (seed_src == 16'd0) ? 16'hACE1 : seed_src;
    wire load    = (en & ~en_q) | (wr && addr == 4'd2);
    wire en_rise = en & ~en_q;
    wire cnt_clr = wr && addr == 4'd7;
    wire [15:0] plim = (period == 16'd0) ? 16'd1 : period;
    wire armed  = en & en_q & ~exhausted;                     // en_q: first draw is the cycle after the seed reload
    wire draw   = armed & (({1'b0, pcnt} + 17'd1) >= {1'b0, plim});
    wire idle   = (hold == 16'd0);
    wire hit_r  = draw & ~trig_only & (lfsr < rate) & idle;   // seeded random event
    wire hit_f  = fire & trig_en & armed & idle;              // triggered one-shot event
    wire hit    = hit_r | hit_f;
    wire miss_f = fire & ~hit_f;                              // fire dropped (not armed / busy / budget used)

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            lfsr <= 16'hACE1; pcnt <= 0; hold <= 0; count <= 0; en_q <= 0; exhausted <= 0; fired <= 0; missed <= 0;
            chaos_event <= 0; chaos_flip_mask <= 0;
        end else begin
            en_q <= en;
            chaos_event <= hit;
            if (load) lfsr <= seed_nz;
            else      lfsr <= {lfsr[14:0], lfsr[15] ^ lfsr[14] ^ lfsr[12] ^ lfsr[3]};
            if (!en || draw) pcnt <= 0; else pcnt <= pcnt + 16'd1;
            if (en_rise) begin
                count <= 0; exhausted <= 0; hold <= 0; fired <= 0; missed <= 0;
            end else begin
                if (cnt_clr) begin count <= 0; exhausted <= 0; fired <= 0; missed <= 0; end
                if (hold != 0) hold <= hold - 16'd1;
                if (miss_f && !cnt_clr) missed <= 1'b1;
                if (hit) begin
                    hold  <= (len == 16'd0) ? 16'd1 : len;
                    chaos_flip_mask <= 16'd1 << (fix_bit ? fbit : lfsr[3:0]);
                    if (!cnt_clr) begin
                        if (hit_f) fired <= 1'b1;
                        if (count != 16'hFFFF) count <= count + 16'd1;
                        if (maxev != 0 && (count + 16'd1) >= maxev) exhausted <= 1'b1;
                    end
                end
            end
        end
    end
    wire active = ~idle;
    assign chaos_pin_active = active & pin_en;
    assign chaos_pin_sel    = pin_sel;
    assign chaos_pin_kind   = kind;
    assign chaos_pin_side   = side;
    assign chaos_tgt_event  = {4{chaos_event}} & {t_crc, t_sm, t_rx, t_tx};
    assign chaos_fire_taken = hit_f;

    always @* begin
        case (addr)
            4'd0: rdata = {10'd0, fix_bit, trig_only, trig_en, kind, en};
            4'd1: rdata = {1'b0, fbit, side, t_crc, t_sm, t_rx, t_tx, pin_en, pin_sel};
            4'd2: rdata = seed;
            4'd3: rdata = rate;
            4'd4: rdata = period;
            4'd5: rdata = len;
            4'd6: rdata = maxev;
            4'd7: rdata = count;
            4'd8: rdata = {12'd0, missed, fired, exhausted, active};
            default: rdata = 16'd0;
        endcase
    end
endmodule
