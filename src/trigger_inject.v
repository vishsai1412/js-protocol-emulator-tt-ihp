`timescale 1ns/1ps
`default_nettype none

// trigger_inject.v - TRIGGER + INJECT (GREMLIN, APB slot 19): waits for one chosen event, counts DELAY clocks,
// then sends ONE 1-clock fire pulse to CHAOS, which makes exactly one fault. SCOPE / BLACKBOX record the reaction.
// APB slave for one 16-word window (paddr[9:4] == BASE), 10-bit word address, 16-bit data, zero wait states.
//   Off  Name    Acc  Bits
//   0x0  CTRL    W    [0] ARM, [1] ABORT (write-1 pulses, ARM wins, reads 0)
//   0x1  SRC     RW   [0] SCOPE, [1] ADDR_MATCH, [2] ERR, [3] USB, [4] ETH   (any enabled source triggers)
//   0x2  DELAY   RW   [15:0] clocks between the event and the fire (0 = fire on the next clock)
//   0x3  STATUS  R    [1:0] MODE (0 idle, 1 armed, 2 wait, 3 done), [2] FIRED, [3] MISSED, [8:4] HIT_SRC
//   0x4  LEFT    R    [15:0] clocks still left in WAIT
// One-shot: after the fire the block stays in DONE until the host writes ARM again.
// Timing: the event is sampled at clock edge E; chaos_fire is high for the one clock that starts at edge E + DELAY
//         (DELAY = 0: fire is high in the very next clock after the event).
// FIRED = CHAOS took the fire (chaos_fire_taken), MISSED = CHAOS refused it (off, busy or budget used up).
// PSLVERR: outside the window, unused offset, write to a read-only register,
//          or SRC/DELAY write while armed or waiting (settings change only in IDLE/DONE).
module trigger_inject #(
    parameter [5:0] BASE = 6'h1C                        // paddr[9:4]: 0x1C -> 0x1C0-0x1CF
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [9:0]  paddr,
    input  wire        psel, penable, pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // trigger sources (pulse or level; each is edge detected, so a level counts once when it rises)
    input  wire        src_scope,         // SCOPE pattern / edge hit
    input  wire        src_addr,          // ADDR_MATCH wake (level)
    input  wire        src_err,           // ERR_FLAGS bb_trig_o (masked error pulse)
    input  wire        src_usb,           // USB packet / protocol event
    input  wire        src_eth,           // Ethernet RX frame event

    output reg         chaos_fire,        // 1-clock one-shot to gremlin_chaos fire (registered, glitch free)
    input  wire        chaos_fire_taken,  // gremlin_chaos: this clock's fire was injected
    output wire        trig_event,        // 1-clock: the armed event was seen (SCOPE / BLACKBOX can use it)
    output wire        trig_done          // level: MODE == DONE (to CFG+IRQ)
);
    localparam [1:0] IDLE = 2'd0, ARMED = 2'd1, WAIT = 2'd2, DONE = 2'd3;

    reg  [1:0]  mode;

    // ---------------- Piece 1: bus decode and writes ----------------
    wire       in_win   = (paddr[9:4] == BASE);
    wire [3:0] off      = paddr[3:0];
    wire       acc      = psel & penable;
    wire       is_ctrl  = (off == 4'h0);
    wire       is_set   = (off == 4'h1) | (off == 4'h2);
    wire       is_ro    = (off == 4'h3) | (off == 4'h4);
    wire       mapped   = is_ctrl | is_set | is_ro;
    wire       unlocked = (mode == IDLE) | (mode == DONE);
    wire       wr_fire  = acc & in_win & pwrite;
    wire       wr_set   = wr_fire & is_set & unlocked;
    wire       arm_pulse   = wr_fire & is_ctrl & pwdata[0];
    wire       abort_pulse = wr_fire & is_ctrl & pwdata[1] & ~pwdata[0];   // ARM wins

    assign pready  = 1'b1;
    assign pslverr = (acc & ~in_win)
                   | (acc & in_win & ~mapped)
                   | (wr_fire & is_ro)
                   | (wr_fire & is_set & ~unlocked);

    reg  [4:0]  src_en;
    reg  [15:0] delay;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            src_en <= 5'd0;
            delay  <= 16'd0;
        end else if (wr_set) begin
            if (off == 4'h1) src_en <= pwdata[4:0];
            else             delay  <= pwdata;
        end
    end

    // ---------------- Piece 2: source pick (edge detect + mask) ----------------
    wire [4:0] src_now = {src_eth, src_usb, src_err, src_addr, src_scope};
    reg  [4:0] src_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) src_q <= 5'd0;
        else        src_q <= src_now;
    end
    wire [4:0] src_rise = src_now & ~src_q & src_en;    // only enabled sources, only on 0 -> 1
    wire       event_hit = (mode == ARMED) & (|src_rise) & ~arm_pulse & ~abort_pulse;

    // ---------------- Piece 3 + 4: mode controller and delay counter ----------------
    reg  [15:0] left;
    reg  [4:0]  hit_src;
    reg         fired, missed;
    wire        fire_now = (event_hit & (delay == 16'd0))
                         | ((mode == WAIT) & (left == 16'd0) & ~arm_pulse & ~abort_pulse);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mode    <= IDLE;
            left    <= 16'd0;
            hit_src <= 5'd0;
        end else if (arm_pulse) begin
            mode    <= ARMED;
            left    <= 16'd0;
            hit_src <= 5'd0;
        end else if (abort_pulse) begin
            mode    <= IDLE;
            left    <= 16'd0;
        end else if (event_hit) begin
            hit_src <= src_rise;
            if (delay == 16'd0) mode <= DONE;
            else begin
                mode <= WAIT;
                left <= delay - 16'd1;
            end
        end else if (mode == WAIT) begin
            if (left == 16'd0) mode <= DONE;
            else               left <= left - 16'd1;
        end
    end

    // ---------------- Piece 5: fire pulse (registered) ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) chaos_fire <= 1'b0;
        else        chaos_fire <= fire_now;
    end

    // ---------------- Piece 6: result (did CHAOS take it?) ----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fired  <= 1'b0;
            missed <= 1'b0;
        end else if (arm_pulse) begin
            fired  <= 1'b0;
            missed <= 1'b0;
        end else if (chaos_fire) begin
            fired  <=  chaos_fire_taken;
            missed <= ~chaos_fire_taken;
        end
    end

    // ---------------- Piece 7: reads and outputs ----------------
    always @* begin
        prdata = 16'd0;
        if (psel & in_win) begin
            case (off)
                4'h1: prdata = {11'd0, src_en};
                4'h2: prdata = delay;
                4'h3: prdata = {7'd0, hit_src, missed, fired, mode};
                4'h4: prdata = left;
                default: ;
            endcase
        end
    end

    assign trig_event = event_hit;
    assign trig_done  = (mode == DONE);

endmodule

`default_nettype wire
