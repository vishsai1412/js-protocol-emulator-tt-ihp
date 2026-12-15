// gremlin_sweep.v - limit finder.   Register page 0x090-0x09F
// Steps a value (start -> stop by step, up or down). Per step: apply value, SETTLE (checker re-sync, errors ignored),
// DWELL (count errors from the selected source), then DECIDE: fail if errors > THRESH, or (src=PRBS and checker not locked).
// Time unit for SETTLE/DWELL = 16 clk cycles (minimum 1 unit).
//  0 CTRL   RW [0]stop_on_fail [1]dir_down [3:2]tgt (bit0: PRBS bit-period, bit1: export clkdiv override)
//              [5:4]src 0=PRBS checker 1=ext_err 2=WATCH violation 3=ext|watch  [7:6]reserved | W-pulses [8]start [9]abort
//  1 START  2 STOP  3 STEP(0->1)  4 DWELL  5 THRESH  6 SETTLE      RW (reset 16/1/1/8/0/16)
//  7 STATUS RO [0]busy [1]done [2]fail_seen [3]clean(ran to end, no fail) [4]has_pass
//  8 CUR  9 LAST_PASS  10 FIRST_FAIL  11 ERRS(last step)  12 STEPS    RO
// Single SM (SM0): the clkdiv override applies to it. Overrides are active only while busy; they release when the sweep finishes/aborts.
`default_nettype none
module gremlin_sweep(
    input  wire        clk, rst_n,
    input  wire        acc, pwrite,
    input  wire [3:0]  addr,
    input  wire [15:0] wdata,
    output reg  [15:0] rdata,
    output reg         bad,
    input  wire        chk_err_pulse, chk_locked, ext_err_pulse, watch_viol_pulse,
    output wire        prbs_div_ovr_en,
    output wire [15:0] prbs_div_ovr,
    output reg         prbs_resync,
    output wire        clkdiv_ovr_en,
    output wire [15:0] clkdiv_ovr_val,
    output reg         done_pulse
);
    reg stop_on_fail, dir_down; reg [1:0] tgt, src;
    reg [15:0] sw_start, sw_stop, sw_step, dwell, thresh, settle;
    wire wr = acc & pwrite;
    wire start_ev = wr && addr == 4'd0 && wdata[8];
    wire abort_ev = wr && addr == 4'd0 && wdata[9];

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            stop_on_fail <= 1; dir_down <= 0; tgt <= 2'b01; src <= 0;
            sw_start <= 16'd16; sw_stop <= 16'd1; sw_step <= 16'd1; dwell <= 16'd8; thresh <= 0; settle <= 16'd16;
        end else if (wr) begin
            case (addr)
                4'd0: begin stop_on_fail <= wdata[0]; dir_down <= wdata[1]; tgt <= wdata[3:2]; src <= wdata[5:4]; end
                4'd1: sw_start <= wdata;
                4'd2: sw_stop  <= wdata;
                4'd3: sw_step  <= wdata;
                4'd4: dwell    <= wdata;
                4'd5: thresh   <= wdata;
                4'd6: settle   <= wdata;
                default: ;
            endcase
        end
    end
    always @* begin
        bad = 1'b0;
        if (acc) bad = pwrite ? (addr > 4'd6) : (addr > 4'd12);
    end

    localparam [1:0] IDLE = 2'd0, SETTLE = 2'd1, DWELL = 2'd2, DECIDE = 2'd3;
    reg [1:0]  state;
    reg [3:0]  pre;
    reg [15:0] timer, cur, last_pass, first_fail, errs, steps;
    reg        fail_seen, has_pass, done, clean;
    wire busy = (state != IDLE);
    wire u    = (pre == 4'd15);

    wire errsrc = (src == 2'd0) ? chk_err_pulse :
                  (src == 2'd1) ? ext_err_pulse :
                  (src == 2'd2) ? watch_viol_pulse : (ext_err_pulse | watch_viol_pulse);
    wire fail_w = (errs > thresh) | ((src == 2'd0) & ~chk_locked);

    wire [15:0] stepv = (sw_step == 16'd0) ? 16'd1 : sw_step;
    wire [16:0] nxt   = dir_down ? ({1'b0, cur} - {1'b0, stepv}) : ({1'b0, cur} + {1'b0, stepv});
    wire        at_end = nxt[16] | (dir_down ? (nxt[15:0] < sw_stop) : (nxt[15:0] > sw_stop));

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE; pre <= 0; timer <= 0; cur <= 0; last_pass <= 0; first_fail <= 0; errs <= 0; steps <= 0;
            fail_seen <= 0; has_pass <= 0; done <= 0; clean <= 0; prbs_resync <= 0; done_pulse <= 0;
        end else begin
            prbs_resync <= 1'b0; done_pulse <= 1'b0;
            pre <= pre + 4'd1;
            if (abort_ev) begin
                state <= IDLE;
            end else case (state)
                IDLE: if (start_ev) begin
                    cur <= sw_start; last_pass <= 0; first_fail <= 0; fail_seen <= 0; has_pass <= 0;
                    done <= 0; clean <= 0; steps <= 0; errs <= 0; timer <= 0; pre <= 0;
                    prbs_resync <= 1'b1; state <= SETTLE;
                end
                SETTLE: if (u) begin
                    if (({1'b0, timer} + 17'd1) >= {1'b0, settle}) begin timer <= 0; errs <= 0; state <= DWELL; end
                    else timer <= timer + 16'd1;
                end
                DWELL: begin
                    if (errsrc && errs != 16'hFFFF) errs <= errs + 16'd1;
                    if (u) begin
                        if (({1'b0, timer} + 17'd1) >= {1'b0, dwell}) begin timer <= 0; state <= DECIDE; end
                        else timer <= timer + 16'd1;
                    end
                end
                DECIDE: begin
                    if (steps != 16'hFFFF) steps <= steps + 16'd1;
                    if (fail_w) begin
                        if (!fail_seen) begin first_fail <= cur; fail_seen <= 1'b1; end
                    end else begin last_pass <= cur; has_pass <= 1'b1; end
                    if ((fail_w && stop_on_fail) || at_end) begin
                        state <= IDLE; done <= 1'b1; done_pulse <= 1'b1;
                        clean <= ~(fail_seen | fail_w);
                    end else begin
                        cur <= nxt[15:0]; timer <= 0; pre <= 0; prbs_resync <= 1'b1; state <= SETTLE;
                    end
                end
            endcase
        end
    end

    assign prbs_div_ovr_en = busy & tgt[0];
    assign prbs_div_ovr    = cur;
    assign clkdiv_ovr_en   = busy & tgt[1];
    assign clkdiv_ovr_val  = cur;

    always @* begin
        case (addr)
            4'd0:  rdata = {8'd0, 2'b00, src, tgt, dir_down, stop_on_fail};
            4'd1:  rdata = sw_start;
            4'd2:  rdata = sw_stop;
            4'd3:  rdata = sw_step;
            4'd4:  rdata = dwell;
            4'd5:  rdata = thresh;
            4'd6:  rdata = settle;
            4'd7:  rdata = {11'd0, has_pass, clean, fail_seen, done, busy};
            4'd8:  rdata = cur;
            4'd9:  rdata = last_pass;
            4'd10: rdata = first_fail;
            4'd11: rdata = errs;
            4'd12: rdata = steps;
            default: rdata = 16'd0;
        endcase
    end
endmodule
