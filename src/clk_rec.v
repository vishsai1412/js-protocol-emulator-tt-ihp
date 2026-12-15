// Clock recovery (JS v5 sec. 4, "the actor's metronome ear").
// Oversampling DPLL: a counter runs 0..L-1 per bit (L = bit_len clocks per bit, minimum 2) and the
// bit is sampled when the counter reaches L/2. Every edge on rx nudges the phase by one clock so the
// sample point stays in the middle of the bit when the sender is slightly fast or slow:
//   edge while idle          -> hard sync (counter = 0)          e.g. UART start bit
//   edge at counter == 0     -> in phase, no correction
//   edge at 0 < counter < L/2-> we are early by c:   retard by min(c, SJW)
//   edge at counter >= L/2   -> we are late by L-c: advance by min(L-c, SJW) (wraps modulo L)
//   SJW ("sync jump width", as in CAN) = max(1, L/4): one glitchy edge moves the phase at most a
//   quarter bit, while a real frequency offset is removed within one or two edges.
// rx is expected to come from the IO-map 2-FF input synchroniser.
// Verification fixes (see docs/RTL_CHANGES.md):
//   F-CR-1  'en' was part of the asynchronous reset condition (if (!rst || !en) under negedge rst):
//           an asynchronous clear driven by a functional signal (glitch/sim-synth mismatch). Now synchronous.
//   F-CR-2  An edge exactly in phase (counter == 0) was treated as "early" and retarded every time.
//   F-CR-3  The "advance" correction did not wrap: at counter L-2 / L-1 it produced L / L+1, which
//           wrapped one clock LATE (a retard instead of an advance), so drift was never corrected.
//           A fixed +/-1 nudge also could not hold mid-bit sampling at 2 % clock offset (sampling
//           reached 77 % of the bit); the correction is now SJW-limited proportional (see above).
//   F-CR-5  No 'valid' sample on the clock of a hard-sync edge (it was a stale pre-sync sample that
//           produced a double sample inside the start bit).
//   F-CR-4  bit_len < 2 made the counter wrap at 0xFFFF; now clamped to 2.
// Lock detector (added at integration):
//   Each tracked edge (not a hard sync) has a phase error e = distance from the expected bit
//   boundary (cnt, or len-cnt). e <= SJW is a "good" edge: the DPLL can fully correct it.
//   LOCK_N good edges in a row -> locked. A "bad" edge (e > SJW) clears the run, and if we were
//   locked it drops lock and pulses 'unlock' (ERR bit 7). 15 sampled bits with no edge at all
//   drop lock quietly (a long idle line is not an error). en = 0 clears everything.
`timescale 1ns/1ps
module clk_rec (
    input  wire        clk,
    input  wire        rst,        // active-low asynchronous reset
    input  wire        en,
    input  wire [15:0] bit_len,    // clocks per bit (>= 2; smaller values are treated as 2)
    input  wire        rx,
    input  wire        idle,       // 1 = line idle / waiting for start: next edge hard-syncs

    output reg         data,       // recovered bit (valid when 'valid' pulses)
    output reg         valid,      // 1-clock pulse at each mid-bit sample
    output wire        edge_det,   // rx transition seen this clock (en only)
    output reg         locked,     // lock detector: tracking a real bit stream
    output reg         unlock      // 1-clock pulse: lost lock on a bad edge
);
    localparam [2:0] LOCK_N = 3'd4;

    reg rx_prev;
    always @(posedge clk or negedge rst) begin
        if (!rst) rx_prev <= 1'b1;
        else      rx_prev <= rx;
    end
    assign edge_det = en && (rx ^ rx_prev);

    reg  [15:0] cnt;
    wire [15:0] len  = (bit_len < 16'd2) ? 16'd2 : bit_len;
    wire [15:0] mid  = len >> 1;
    wire [15:0] sjw_raw = len >> 2;
    wire [15:0] sjw     = (sjw_raw == 16'd0) ? 16'd1 : sjw_raw;
    wire [15:0] late    = len - cnt;                                   // how late we are (cnt >= mid)
    wire [15:0] ret_amt = (cnt  < sjw) ? cnt  : sjw;                    // retard amount
    wire [15:0] adv_amt = (late < sjw) ? late : sjw;                    // advance amount
    wire [16:0] adv     = {1'b0, cnt} + 17'd1 + {1'b0, adv_amt};
    wire [15:0] cnt_inc = (cnt >= len - 16'd1) ? 16'd0 : cnt + 16'd1;
    wire [15:0] cnt_ret = cnt + 16'd1 - ret_amt;
    wire [15:0] cnt_adv = (adv >= {1'b0, len}) ? adv[15:0] - len : adv[15:0];

    // ---- lock detector
    wire [15:0] ph_err   = (cnt == 16'd0 || cnt >= len) ? 16'd0 : ((cnt < mid) ? cnt : late);
    wire        trk_edge = edge_det && !idle;          // edges the DPLL tracks (not a hard sync)
    wire        bad_edge = trk_edge && (ph_err > sjw);
    reg  [2:0]  good_run;
    reg  [3:0]  quiet;                                 // sampled bits since the last edge
    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            locked <= 1'b0; unlock <= 1'b0; good_run <= 3'd0; quiet <= 4'd0;
        end else if (!en) begin
            locked <= 1'b0; unlock <= 1'b0; good_run <= 3'd0; quiet <= 4'd0;
        end else begin
            unlock <= 1'b0;
            if (edge_det)                        quiet <= 4'd0;
            else if (valid && quiet != 4'd15)    quiet <= quiet + 4'd1;
            if (bad_edge) begin
                good_run <= 3'd0;
                if (locked) begin locked <= 1'b0; unlock <= 1'b1; end
            end else if (trk_edge) begin
                if (good_run != LOCK_N) good_run <= good_run + 3'd1;
                if (good_run >= LOCK_N - 3'd1) locked <= 1'b1;
            end else if (quiet == 4'd15) begin
                locked <= 1'b0; good_run <= 3'd0;
            end
        end
    end

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            cnt   <= 16'd0;
            data  <= 1'b1;
            valid <= 1'b0;
        end else if (!en) begin
            cnt   <= 16'd0;
            data  <= 1'b1;
            valid <= 1'b0;
        end else begin
            valid <= 1'b0;
            if (!edge_det)                    cnt <= cnt_inc;
            else if (idle)                    cnt <= 16'd0;      // hard sync
            else if (cnt == 16'd0 || cnt >= len) cnt <= cnt_inc; // in phase (or bit_len just shrank)
            else if (cnt < mid)               cnt <= cnt_ret;    // early -> retard
            else                              cnt <= cnt_adv;    // late  -> advance

            if (cnt == mid && !(edge_det && idle)) begin
                data  <= rx;
                valid <= 1'b1;
            end
        end
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst);
    // environment: bit_len is configuration (static while enabled) in the supported range
    always @(*) assume(bit_len >= 16'd2 && bit_len <= 16'd64);
    always @(posedge clk) if (f_past_valid) assume(bit_len == $past(bit_len));
    always @(posedge clk) begin
        if (f_past_valid && rst && $past(rst)) begin
            if ($past(en) && $past(bit_len) == bit_len) begin
                assert(cnt < len || $past(cnt) >= len);             // counter stays in range once in range
                if ($past(cnt) < len) assert(cnt < len);
            end
            if (valid) assert($past(en) && $past(cnt) == $past(mid)); // samples only mid-bit
            if (!$past(en)) assert(!valid && cnt == 16'd0);
        end
        if (rst && !en) assert(!edge_det);
    end
`endif
endmodule
