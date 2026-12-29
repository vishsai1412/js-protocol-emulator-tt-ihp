`timescale 1ns/1ps
`default_nettype none

// scope.v - SCOPE on-chip logic analyser: APB slave for one 64-word window (paddr[9:6] == SLOT),
// 10-bit word address, 16-bit data, zero wait states. Listen-only: never drives a pin.
//   Off   Name      Acc  Bits
//   0x00  CTRL      W    [0] ARM, [1] STOP (write-1 pulses, ARM wins; reads 0)
//   0x01  CHCFG     RW   [4:0] CH_BASE (ch0 = this pin), [11:8] TIMEBASE (gap unit = 2^k clocks)
//   0x02  TRIG      RW   [2:0] TRIG_CH, [4:3] EDGE (0 none, 1 rise, 2 fall, 3 any), [5] PAT_EN, [6] EXT_EN
//   0x03  TRIG_PAT  RW   [7:0] MASK, [15:8] VALUE
//   0x04  POST      RW   [3:0] notes kept after the trigger note
//   0x05  STATUS    R    [1:0] MODE (0 idle, 1 armed, 2 post, 3 done), [6:2] COUNT, [11:8] TRIG_IDX, [12] TRIGGERED
//   0x10-0x1F NOTES R    {ch[7:0], gap[7:0]}, oldest first; 0 beyond COUNT
// PSLVERR: outside the window, unused offset, write to a read-only register,
//          or settings write while recording (settings change only in IDLE/DONE).
module scope #(
    parameter [3:0] SLOT = 4'h8                         // 8 -> 0x200-0x23F
)(
    input  wire        clk,
    input  wire        rst_n,

    input  wire [9:0]  paddr,
    input  wire        psel, penable, pwrite,
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,

    input  wire [20:0] pins_in,     // io_map, synced (2 clocks late), pins 7-13 read 0
    input  wire [20:0] gpio_out,    // io_map, combinational
    input  wire        ext_trig,    // ERR_FLAGS bb_trig_o
    output wire        scope_done,  // to CFG+IRQ / BLACKBOX
    output wire        scope_trig,  // added: pin edge/pattern trigger out (1 clock) to TRIGGER+INJECT src_scope
    output wire [15:0] snap_o       // to BLACKBOX SNAP_WPTR: {wr_ptr, triggered, count, trig_slot, mode}
);
    localparam [1:0] IDLE = 2'd0, ARMED = 2'd1, POST = 2'd2, DONE = 2'd3;

    reg  [1:0] mode;

    // ---------------- Piece 9: bus decode and writes ----------------
    wire       in_win   = (paddr[9:6] == SLOT);
    wire [5:0] off      = paddr[5:0];
    wire       acc      = psel & penable;
    wire       is_ctrl  = (off == 6'h00);
    wire       is_set   = (off >= 6'h01) && (off <= 6'h04);
    wire       is_stat  = (off == 6'h05);
    wire       is_note  = (off[5:4] == 2'b01);
    wire       mapped   = is_ctrl | is_set | is_stat | is_note;
    wire       unlocked = (mode == IDLE) | (mode == DONE);
    wire       wr_fire  = acc & in_win & pwrite;
    wire       wr_set   = wr_fire & is_set & unlocked;
    wire       arm_pulse  = wr_fire & is_ctrl & pwdata[0];
    wire       stop_pulse = wr_fire & is_ctrl & pwdata[1];

    assign pready  = 1'b1;
    assign pslverr = (acc & ~in_win)
                   | (acc & in_win & ~mapped)
                   | (wr_fire & (is_stat | is_note))
                   | (wr_fire & is_set & ~unlocked);

    reg  [4:0] ch_base;
    reg  [3:0] tbase;
    reg  [2:0] trig_ch;
    reg  [1:0] edge_sel;
    reg        pat_en, ext_en;
    reg  [7:0] mask, value;
    reg  [3:0] post;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ch_base <= 5'd0;  tbase    <= 4'd0;
            trig_ch <= 3'd0;  edge_sel <= 2'd0;  pat_en <= 1'b0;  ext_en <= 1'b0;
            mask    <= 8'd0;  value    <= 8'd0;
            post    <= 4'd0;
        end else if (wr_set) begin
            case (off[2:0])
                3'd1: begin ch_base <= pwdata[4:0]; tbase <= pwdata[11:8]; end
                3'd2: begin trig_ch <= pwdata[2:0]; edge_sel <= pwdata[4:3];
                            pat_en  <= pwdata[5];   ext_en   <= pwdata[6]; end
                3'd3: begin mask <= pwdata[7:0]; value <= pwdata[15:8]; end
                3'd4: post <= pwdata[3:0];
                default: ;
            endcase
        end
    end

    // ---------------- Piece 1: pin picture ----------------
    // Output-only pins have no input path: use gpio_out, delayed 2 clocks to match the synchroniser.
    reg  [6:0] out_d1, out_d2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            out_d1 <= 7'd0;
            out_d2 <= 7'd0;
        end else begin
            out_d1 <= gpio_out[13:7];
            out_d2 <= out_d1;
        end
    end
    wire [20:0] pic = {pins_in[20:14], out_d2, pins_in[6:0]};

    // ---------------- Piece 2: pick 8 channels ----------------
    wire [38:0] pic_sh = {18'd0, pic} >> ch_base;      // pins above 20 read 0
    wire [7:0]  ch     = pic_sh[7:0];

    // ---------------- Piece 3: change detect ----------------
    reg  [7:0] ch_last;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) ch_last <= 8'd0;
        else        ch_last <= ch;
    end
    wire [7:0] diff      = ch ^ ch_last;
    wire       want_note = (|diff) | arm_pulse;

    // ---------------- Piece 4: timebase and gap ----------------
    reg  [14:0] tb_cnt;
    reg  [7:0]  gap;
    wire [14:0] tb_mask = ~(15'h7FFF << tbase);        // low TIMEBASE bits set
    wire        tick    = ((tb_cnt & tb_mask) == tb_mask);
    wire [7:0]  gap_now = (gap == 8'hFF) ? 8'hFF : gap + {7'd0, tick};

    // ---------------- Piece 5: trigger ----------------
    wire ch_t   = ch[trig_ch];
    wire diff_t = diff[trig_ch];
    reg  edge_ok;
    always @* begin
        case (edge_sel)
            2'd0:    edge_ok = 1'b1;
            2'd1:    edge_ok = diff_t &  ch_t;
            2'd2:    edge_ok = diff_t & ~ch_t;
            default: edge_ok = diff_t;
        endcase
    end
    wire pat_ok   = ~pat_en | (((ch ^ value) & mask) == 8'd0);
    wire pin_trig = edge_ok & pat_ok & ((edge_sel != 2'd0) | pat_en) & (|diff);
    wire trig_hit = pin_trig | (ext_en & ext_trig);

    // ---------------- Piece 6: mode controller ----------------
    reg  [3:0] post_left;
    reg        triggered;
    wire recording = (mode == ARMED) | (mode == POST);
    wire trig_live = trig_hit & ((mode == ARMED) | arm_pulse);
    wire note_wr   = arm_pulse | (recording & ~stop_pulse & (want_note | trig_live));
    wire trig_mark = trig_live & note_wr;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            mode      <= IDLE;
            post_left <= 4'd0;
            triggered <= 1'b0;
        end else if (arm_pulse) begin
            triggered <= trig_live;
            post_left <= post;
            mode      <= !trig_live ? ARMED : (post == 4'd0) ? DONE : POST;
        end else if (stop_pulse) begin
            if (recording) mode <= DONE;
        end else if (trig_live) begin
            triggered <= 1'b1;
            post_left <= post;
            mode      <= (post == 4'd0) ? DONE : POST;
        end else if ((mode == POST) && note_wr) begin
            if (post_left == 4'd1) mode <= DONE;
            post_left <= post_left - 4'd1;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)          tb_cnt <= 15'd0;
        else if (arm_pulse)  tb_cnt <= 15'd0;
        else                 tb_cnt <= tb_cnt + 15'd1;
    end
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)          gap <= 8'd0;
        else if (note_wr)    gap <= 8'd0;
        else                 gap <= gap_now;
    end

    // ---------------- Piece 7: note memory ----------------
    reg  [15:0] mem [0:15];                             // no reset: COUNT marks valid notes
    reg  [3:0]  wr_ptr, trig_slot;
    reg  [4:0]  count;
    wire [3:0]  slot      = arm_pulse ? 4'd0 : wr_ptr;
    wire [15:0] note_data = {ch, arm_pulse ? 8'd0 : gap_now};

    always @(posedge clk)
        if (note_wr) mem[slot] <= note_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr    <= 4'd0;
            count     <= 5'd0;
            trig_slot <= 4'd0;
        end else if (note_wr) begin
            wr_ptr <= slot + 4'd1;
            count  <= arm_pulse ? 5'd1 : count[4] ? count : count + 5'd1;
            if (trig_mark) trig_slot <= slot;
        end
    end

    // ---------------- Piece 8: reads ----------------
    wire [3:0]  idx      = off[3:0];
    wire [3:0]  oldest   = count[4] ? wr_ptr : 4'd0;
    wire [3:0]  rd_slot  = oldest + idx;
    wire [15:0] note_rd  = ({1'b0, idx} < count) ? mem[rd_slot] : 16'd0;
    wire [3:0]  trig_idx = triggered ? (trig_slot - oldest) : 4'd0;

    always @* begin
        prdata = 16'd0;
        if (psel & in_win) begin
            if (is_note) prdata = note_rd;
            else case (off)
                6'h01: prdata = {4'd0, tbase, 3'd0, ch_base};
                6'h02: prdata = {9'd0, ext_en, pat_en, edge_sel, trig_ch};
                6'h03: prdata = {value, mask};
                6'h04: prdata = {12'd0, post};
                6'h05: prdata = {3'd0, triggered, trig_idx, 1'b0, count, mode};
                default: ;
            endcase
        end
    end

    assign scope_done = (mode == DONE);
    assign scope_trig = pin_trig;   // added: same pin trigger SCOPE uses itself, ERR ext trigger not included
    assign snap_o     = {wr_ptr, triggered, count, trig_slot, mode};

endmodule

`default_nettype wire
