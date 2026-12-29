// apb_crc.v - APB slave (word 0x080-0x09F): register file + bit feeder around crc_core
//
//  Off  Name     Access  Bits
//  0x00 CTRL     RW      [0] INIT  W1: crc <= INIT (reads 0)   [1] LSB_FIRST  DATA bits go in bit0 first
//                        [2] REFOUT  reverse result within WIDTH
//                        [3] TAP_EN  SM snoop feeds the core (DATA writes then give PSLVERR)
//                        [4] CHECK W1: compare result to RESIDUE, latch STATUS.err (reads 0)
//                        [5] TAP_IGN_IN   ignore receive (IN) chunks
//                        [6] TAP_IGN_OUT  ignore transmit (OUT) chunks   (both 0 = tap sees both)
//                        [9:8] PROFILE  active CRC type; also changed by the SM's IRQ CRC INIT n
//                            0 custom: POLY / WIDTH / INIT / XOROUT / RESIDUE / REFOUT registers below
//                            1 CRC-5/USB   2 CRC-16/USB   3 CRC-32 (Ethernet)   (fixed, LSB first)
//  0x01 POLY     RW      [15:0], right-aligned, no top term     reset 0x1021
//  0x02 WIDTH    RW      [5:0] 1..32 (0 or >32 = 16)           reset 16
//  0x03 INIT     RW      seed                                   reset 0xFFFF
//  0x04 XOROUT   RW      xored into the result after any reversal   reset 0
//  0x05 NBITS    RW      [4:0] bits per DATA write (0 = 16)     reset 8
//  0x06 DATA     W       feed low NBITS bits (PSLVERR if busy / TAP_EN / read)
//  0x07 CRC      RW      R: result (reverse if REFOUT, then ^ XOROUT).  W: load raw state
//  0x08 RESIDUE  RW      value CRC reads back after a good frame (data + received CRC)
//  0x0A POLY_HI     RW   [31:16] of POLY                        reset 0
//  0x0B INIT_HI     RW   [31:16] of INIT                        reset 0   (the _HI registers are only used
//  0x0C XOROUT_HI   RW   [31:16] of XOROUT                      reset 0    when WIDTH > 16)
//  0x0D CRC_HI      RW   R: result [31:16].  W: raw state [31:16]
//  0x0E RESIDUE_HI  RW   [31:16] of RESIDUE                     reset 0
//       Raw state load: write CRC first (it clears the upper half), then CRC_HI.
//  CRC-32 (Ethernet, zlib): WIDTH 32, POLY 04C11DB7, INIT FFFFFFFF, XOROUT FFFFFFFF, LSB first,
//       REFOUT 1, RESIDUE 2144DF1C.
//  0x09 STATUS   R/W1C   [0] busy  [1] match (live)  [2] err (sticky, W1C)  [3] drop (sticky, W1C)
// Writing DATA = 0 steps the LFSR (PRBS); a CRC read gives the state.
// SM transmit: "MOV OSR, CRC" / "MOV OSR, CRC_HI" starts the CRC output phase. From then until the next
// INIT, OUT chunks are ignored, so the CRC does not change while its own two halves are being sent.
// Reset leaves the register at 0: INIT before each frame, either from the host (CTRL.INIT, load mode)
// or from the SM program (IRQ CRC INIT). CHECK likewise: CTRL.CHECK or IRQ CRC CHECK.
`default_nettype none
module apb_crc #(
    parameter ADDR_W = 10,
    parameter DATA_W = 16
)(
    input  wire              clk, rst_n,
    input  wire [ADDR_W-1:0] paddr,
    input  wire              psel, penable, pwrite,
    input  wire [DATA_W-1:0] pwdata,
    output reg  [DATA_W-1:0] prdata,
    output wire              pready,
    output wire              pslverr,
    // SM snoop tap (used when CTRL.TAP_EN = 1)
    input  wire              tap_vld,
    input  wire [15:0]       tap_data,
    input  wire [4:0]        tap_n,        // 1..16 (0 = 16)
    input  wire              tap_lsb,      // 1: bit0 was first on the wire
    input  wire              tap_is_out,   // 1: OUT (transmit) chunk, 0: IN (receive) chunk
    // SM program control: SM "IRQ CRC INIT / CHECK" and "MOV OSR, CRC" (works in run mode)
    input  wire              sm_init,      // pulse: select profile sm_prof, crc <= its INIT
    input  wire [1:0]        sm_prof,      // profile for sm_init
    input  wire              sm_check,     // pulse: compare result to RESIDUE
    input  wire              sm_send,      // pulse: SM copied the CRC to its OSR (hold until INIT)
    output wire [31:0]       result_o,     // same value as the CRC_HI:CRC register read
    output wire              busy_o,       // the SM stalls its CRC instructions while 1
    // to ERR flags / BLACKBOX
    output wire              crc_err_set   // pulse: CHECK found result != RESIDUE
);
    wire [4:0] off = paddr[4:0];
    wire acc = psel & penable;
    wire wr  = acc &  pwrite;
    assign pready = 1'b1;

    // ---------------------------------------------------------------- registers
    reg [31:0] poly_q, init_q, xor_q, resid_q;
    reg [5:0]  width_q;
    reg [4:0]  nbits_q;
    reg [1:0]  prof_q;              // active profile
    reg        hold_q;              // CRC output phase: ignore OUT chunks until INIT
    reg        lsb_q, refout_q, tap_en_q, err_q, drop_q, ign_in_q, ign_out_q;

    // ---- active profile: 0 = registers, 1..3 = fixed presets (constants, no storage)
    reg  [31:0] poly_a, xor_a, resid_a;
    reg  [5:0]  width_n;
    always @(*) begin
        case (prof_q)
            2'd1:    begin width_n = 6'd5;  poly_a = 32'h0000_0005; xor_a = 32'h0000_001F; resid_a = 32'h0000_0019; end
            2'd2:    begin width_n = 6'd16; poly_a = 32'h0000_8005; xor_a = 32'h0000_FFFF; resid_a = 32'h0000_4FFE; end
            2'd3:    begin width_n = 6'd32; poly_a = 32'h04C1_1DB7; xor_a = 32'hFFFF_FFFF; resid_a = 32'h2144_DF1C; end
            default: begin width_n = (width_q == 6'd0 || width_q > 6'd32) ? 6'd16 : width_q;
                           poly_a = poly_q; xor_a = xor_q; resid_a = resid_q; end
        endcase
    end
    wire        preset   = (prof_q != 2'd0);
    wire        refout_a = preset | refout_q;
    wire        lsb_a    = preset | lsb_q;       // DATA writes: the presets are LSB first
    // seed of the profile being selected in this cycle (all presets start from all ones)
    wire [1:0]  prof_sel = sm_init ? sm_prof : pwdata[9:8];
    wire [31:0] seed     = (prof_sel != 2'd0) ? 32'hFFFF_FFFF : init_q;
    wire [4:0] nbits_n = (nbits_q == 5'd0 || nbits_q > 5'd16) ? 5'd16 : nbits_q;
    wire [4:0] tap_nn  = (tap_n   == 5'd0 || tap_n   > 5'd16) ? 5'd16 : tap_n;
    wire [31:0] mask   = 32'hFFFF_FFFF >> (6'd32 - width_n);

    wire is_ctrl = (off == 5'h00), is_poly = (off == 5'h01), is_width = (off == 5'h02),
         is_init = (off == 5'h03), is_xor  = (off == 5'h04), is_nbits = (off == 5'h05),
         is_data = (off == 5'h06), is_crc  = (off == 5'h07), is_resid = (off == 5'h08),
         is_stat = (off == 5'h09),
         is_poly_h = (off == 5'h0A), is_init_h = (off == 5'h0B), is_xor_h = (off == 5'h0C),
         is_crc_h  = (off == 5'h0D), is_resid_h = (off == 5'h0E);
    wire known = is_ctrl|is_poly|is_width|is_init|is_xor|is_nbits|is_data|is_crc|is_resid|is_stat
               |is_poly_h|is_init_h|is_xor_h|is_crc_h|is_resid_h;

    // ---------------------------------------------------------------- feeder
    // Turns "n bits of a word" into one bit per clock for crc_core. The first bit is
    // consumed in the feed cycle itself, so a 1-bit tap feed never leaves it busy.
    reg [15:0] sh_q;
    reg [4:0]  rem_q;               // bits still to process
    reg [3:0]  idx_q;               // index of the next bit in sh_q
    reg        flsb_q;
    wire       busy = (rem_q != 5'd0);

    wire do_init  = ((wr & is_ctrl & pwdata[0]) | sm_init) & ~busy;
    wire do_crcwr = wr & is_crc & ~busy;
    wire do_crchi = wr & is_crc_h & ~busy;
    wire do_check = (wr & is_ctrl & pwdata[4]) | sm_check;
    wire do_data  = wr & is_data & ~busy & ~tap_en_q;
    wire core_init = do_init | do_crcwr | do_crchi;

    wire        tap_ok    = tap_vld & ~(tap_is_out ? (ign_out_q | hold_q) : ign_in_q);
    wire        feed_vld  = tap_en_q ? tap_ok : do_data;
    wire [15:0] feed_data = tap_en_q ? tap_data : pwdata;
    wire [4:0]  feed_n    = tap_en_q ? tap_nn   : nbits_n;
    wire        feed_lsb  = tap_en_q ? tap_lsb  : lsb_a;
    wire        feed_drop = feed_vld & busy;

    wire        start  = feed_vld & ~busy;
    wire        active = start | busy;
    wire [15:0] word   = start ? feed_data : sh_q;
    wire        flsb   = start ? feed_lsb  : flsb_q;
    wire [4:0]  left   = start ? feed_n    : rem_q;
    wire [3:0]  idx    = start ? (feed_lsb ? 4'd0 : (feed_n[3:0] - 4'd1)) : idx_q;
    wire        din    = word[idx];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sh_q <= 16'h0000; rem_q <= 5'd0; idx_q <= 4'd0; flsb_q <= 1'b0;
        end else if (core_init) begin
            rem_q <= 5'd0;                          // a load aborts any feed in flight
        end else if (active) begin
            sh_q   <= word;
            flsb_q <= flsb;
            rem_q  <= left - 5'd1;
            idx_q  <= flsb ? (idx + 4'd1) : (idx - 4'd1);
        end
    end

    // ---------------------------------------------------------------- engine
    wire [31:0] result, raw;
    crc_core u_core (
        .clk(clk), .rst_n(rst_n),
        .init(core_init), .en(active), .bitstream(din),
        .width(width_n), .poly(poly_a),
        .init_val(do_crcwr ? {16'h0000, pwdata} : do_crchi ? {pwdata, raw[15:0]} : seed),
        .xor_out(xor_a), .refout(refout_a),
        .pout(result), .raw(raw));

    wire match = (result == (resid_a & mask));
    assign result_o = result;
    assign busy_o   = busy;
    assign crc_err_set = do_check & ~busy & ~match;

    // ---------------------------------------------------------------- register writes
    wire bad;   // added: declared before its first use below (newer Icarus rejects use before declaration)
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            poly_q <= 32'h1021; init_q <= 32'hFFFF; xor_q <= 32'h0; resid_q <= 32'h0; hold_q <= 1'b0; prof_q <= 2'd0;
            width_q <= 6'd16;   nbits_q <= 5'd8;
            lsb_q <= 1'b0; refout_q <= 1'b0; tap_en_q <= 1'b0; err_q <= 1'b0; drop_q <= 1'b0;
            ign_in_q <= 1'b0; ign_out_q <= 1'b0;
        end else begin
            if (wr & ~bad) begin   // changed: a write refused with PSLVERR no longer changes any register (was: if (wr))
                if (is_ctrl)  begin prof_q <= pwdata[9:8]; lsb_q <= pwdata[1]; refout_q <= pwdata[2]; tap_en_q <= pwdata[3];
                                    ign_in_q <= pwdata[5]; ign_out_q <= pwdata[6]; end
                if (is_poly)  poly_q[15:0]  <= pwdata;
                if (is_poly_h) poly_q[31:16] <= pwdata;
                if (is_width) width_q <= pwdata[5:0];
                if (is_init)  init_q[15:0]  <= pwdata;
                if (is_init_h) init_q[31:16] <= pwdata;
                if (is_xor)   xor_q[15:0]   <= pwdata;
                if (is_xor_h) xor_q[31:16] <= pwdata;
                if (is_nbits) nbits_q <= pwdata[4:0];
                if (is_resid) resid_q[15:0] <= pwdata;
                if (is_resid_h) resid_q[31:16] <= pwdata;
                if (is_stat)  begin
                    if (pwdata[2]) err_q  <= 1'b0;
                    if (pwdata[3]) drop_q <= 1'b0;
                end
            end
            if (sm_init)      prof_q <= sm_prof;
            if (core_init)    hold_q <= 1'b0;
            else if (sm_send) hold_q <= 1'b1;
            if (feed_drop & tap_en_q) drop_q <= 1'b1;   // moved below the W1C: a new drop wins over a same-clock W1C
            if (crc_err_set)          err_q  <= 1'b1;   // moved below the W1C: a new error wins over a same-clock W1C
        end
    end

    // ---------------------------------------------------------------- readback
    always @(*) begin
        prdata = 16'h0000;
        case (off)
            5'h00: prdata = {6'h00, prof_q, 1'b0, ign_out_q, ign_in_q, 1'b0, tap_en_q, refout_q, lsb_q, 1'b0};
            5'h01: prdata = poly_q[15:0];
            5'h02: prdata = {10'h000, width_q};
            5'h03: prdata = init_q[15:0];
            5'h04: prdata = xor_q[15:0];
            5'h05: prdata = {11'h000, nbits_q};
            5'h07: prdata = result[15:0];
            5'h08: prdata = resid_q[15:0];
            5'h0A: prdata = poly_q[31:16];
            5'h0B: prdata = init_q[31:16];
            5'h0C: prdata = xor_q[31:16];
            5'h0D: prdata = result[31:16];
            5'h0E: prdata = resid_q[31:16];
            5'h09: prdata = {12'h000, drop_q, err_q, match, busy};
            default: prdata = 16'h0000;
        endcase
    end

    // DATA: write only, not while busy, not in tap mode. INIT / CHECK / CRC write: not while busy.
    assign bad = ~known   // changed: was "wire bad = ...", now declared above
             | (is_data & ~pwrite)
             | (is_data &  pwrite & (busy | tap_en_q))
             | (is_ctrl &  pwrite & (pwdata[0] | pwdata[4]) & busy)
             | ((is_crc | is_crc_h) & pwrite & busy);
    assign pslverr = acc & bad;
endmodule

`default_nettype wire
