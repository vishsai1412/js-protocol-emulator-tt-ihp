// protocol_helper: START/STOP frame table + generator + detector
// A,B = two generic signals (I2C: A=SDA, B=SCL). Frame = {A,B}.
// Entry (9b): [8]=wait  [7:4]=dwell (ticks-1)  [3:2]=mask  [1:0]=value
//   mask: detect -> compare this bit, generate -> drive this bit
// Table index = {event[1:0], frame[1:0]}; len[e] = frames-1.
module protocol_helper (
    input  wire        clk,
    input  wire        rst,           // active low, same as detector.v
    input  wire        tick,          // 1-clk bit-timing strobe (clock divider / recovery)
    input  wire [1:0]  ab_s,          // SYNCHRONISED pin levels {A,B} (from IO map input sync)

    // ---- table write port (register-bus wrapper) ----
    input  wire        wr_en,
    input  wire [3:0]  wr_idx,        // {event, frame}
    input  wire [8:0]  wr_data,
    input  wire        len_wr_en,
    input  wire [1:0]  len_ev,
    input  wire [1:0]  len_data,      // frames - 1
    input  wire [3:0]  rd_idx,        // table readback (bus reads)
    output wire [8:0]  rd_data,
    output wire [7:0]  len_all,       // {len3,len2,len1,len0}

    // ---- detect path ----
    input  wire [3:0]  det_en,        // per-event enable (config reg, resets to 0)
    input  wire [3:0]  det_clr,       // write-1-to-clear for det_sticky
    output reg  [3:0]  det_hit,       // 1-clk pulse per event
    output reg  [3:0]  det_sticky,    // sticky flag per event

    // ---- generate path ----
    input  wire        gen_go,        // pulse: start event gen_ev
    input  wire [1:0]  gen_ev,
    input  wire        gen_abort,     // stop now and release the pins
    input  wire        gen_release,   // release pins after a finished event
    output reg         gen_busy,
    output reg         gen_done,      // 1-clk pulse when the last frame has finished
    output reg  [1:0]  gen_ab_o,      // {A,B} value to drive
    output reg  [1:0]  gen_oe_o       // per-signal drive enable
);

    // =====================================================================
    // Frame table
    // =====================================================================
    reg [8:0] tb1 [0:15];             // 4 events x 4 frames x 9 bits
    reg [1:0] len [0:3];              // frames-1 per event
    integer i;

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            for (i = 0; i < 16; i = i + 1) tb1[i] <= 9'd0;
            for (i = 0; i < 4;  i = i + 1) len[i] <= 2'd0;
        end else begin
            if (wr_en)     tb1[wr_idx] <= wr_data;
            if (len_wr_en) len[len_ev] <= len_data;
        end
    end

    assign rd_data = tb1[rd_idx];
    assign len_all = {len[3], len[2], len[1], len[0]};

    // =====================================================================
    // GENERATE path
    //   go -> wait for next tick -> drive frame 0 -> hold dwell+1 ticks
    //   (extended while a 'wait' frame has not been read back) -> next frame
    //   -> ... -> last frame done: gen_done, pins stay driven until
    //   gen_release / gen_abort / next event.
    // =====================================================================
    reg        pend;
    reg [1:0]  ev_q, fr;
    reg [3:0]  dcnt;

    wire [8:0] g_ent       = tb1[{ev_q, fr}];
    // wait-for-readback: pins must show the driven (masked) value
    wire       rb_ok       = ~g_ent[8] | (((ab_s ^ g_ent[1:0]) & g_ent[3:2]) == 2'b00);
    wire       at_last     = (fr == len[ev_q]);
    wire       enter_first = pend & ~gen_busy & tick;
    wire       frame_end   = gen_busy & tick & rb_ok & (dcnt == g_ent[7:4]);
    wire [1:0] fr_n        = fr + 2'd1;
    wire [3:0] enter_idx   = enter_first ? {ev_q, 2'd0} : {ev_q, fr_n};
    wire [8:0] n_ent       = tb1[enter_idx];

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            pend     <= 1'b0;
            ev_q     <= 2'd0;
            fr       <= 2'd0;
            dcnt     <= 4'd0;
            gen_busy <= 1'b0;
            gen_done <= 1'b0;
            gen_ab_o <= 2'b11;
            gen_oe_o <= 2'b00;
        end else begin
            gen_done <= 1'b0;

            if (gen_abort) begin
                pend     <= 1'b0;
                gen_busy <= 1'b0;
                gen_oe_o <= 2'b00;
            end else begin
                if (gen_release && !gen_busy && !pend)
                    gen_oe_o <= 2'b00;

                if (gen_go && !gen_busy && !pend) begin
                    pend <= 1'b1;
                    ev_q <= gen_ev;
                end

                if (enter_first) begin
                    pend     <= 1'b0;
                    gen_busy <= 1'b1;
                    fr       <= 2'd0;
                    dcnt     <= 4'd0;
                    gen_ab_o <= n_ent[1:0];
                    gen_oe_o <= n_ent[3:2];
                end else if (frame_end) begin
                    if (at_last) begin
                        gen_busy <= 1'b0;
                        gen_done <= 1'b1;           // pins stay driven
                    end else begin
                        fr       <= fr_n;
                        dcnt     <= 4'd0;
                        gen_ab_o <= n_ent[1:0];
                        gen_oe_o <= n_ent[3:2];
                    end
                end else if (gen_busy & tick & rb_ok) begin
                    dcnt <= dcnt + 4'd1;
                end
            end
        end
    end

    // =====================================================================
    // DETECT path (all 4 events in parallel)
    //   idx = frame we expect next.  Each clk:
    //     matches expected frame -> count dwell ticks, then advance
    //     still matches previous frame -> wait (line has not moved yet)
    //     anything else -> restart at frame 0
    //   Event fires when the last frame (len[e]) has been satisfied.
    // =====================================================================
    wire [3:0] hit_w;

    genvar e;
    generate
        for (e = 0; e < 4; e = e + 1) begin : g_det
            reg  [1:0] idx;
            reg  [3:0] cnt;
            wire [1:0] pidx  = idx - 2'd1;
            wire [8:0] cur   = tb1[e*4 + idx];
            wire [8:0] prv   = tb1[e*4 + pidx];
            wire       m_cur = (((ab_s ^ cur[1:0]) & cur[3:2]) == 2'b00);
            wire       m_prv = (idx != 2'd0) &&
                               (((ab_s ^ prv[1:0]) & prv[3:2]) == 2'b00);
            wire       sat   = (cnt == cur[7:4]);

            assign hit_w[e] = det_en[e] & m_cur & sat & (idx == len[e]);

            always @(posedge clk or negedge rst) begin
                if (!rst) begin
                    idx <= 2'd0;
                    cnt <= 4'd0;
                end else if (!det_en[e]) begin
                    idx <= 2'd0;
                    cnt <= 4'd0;
                end else if (m_cur) begin
                    if (sat) begin
                        cnt <= 4'd0;
                        idx <= (idx == len[e]) ? 2'd0 : idx + 2'd1;
                    end else if (tick) begin
                        cnt <= cnt + 4'd1;
                    end
                end else begin
                    cnt <= 4'd0;
                    if (!m_prv) idx <= 2'd0;
                end
            end
        end
    endgenerate

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            det_hit    <= 4'd0;
            det_sticky <= 4'd0;
        end else begin
            det_hit    <= hit_w;
            det_sticky <= (det_sticky & ~det_clr) | hit_w;
        end
    end
endmodule
