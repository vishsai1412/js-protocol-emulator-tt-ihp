// ============================================================================
// machine.v  -  one PIO-style state machine (RP2040 PIO semantics, 16-bit datapath)
//
//  fetch  : instr = imem[pc]   (combinational read, supplied by apb_imem port)
//  decode : decoder.v          (op/op1/op2/delay/side_set/sideset_enabled)
//  execute: this module        (control, delay, pin groups, IRQ) using
//           pc.v (PC), scratch.v (X, Y, MOV op), isr_design.v, osr_design.v
//
//  One instruction completes per "tick" (tick = clk-enable from the divider).
//  A stalled instruction (WAIT / blocking PUSH,PULL / autopush,autopull on a
//  full or empty FIFO / IRQ wait) is simply retried on the next tick.
// ============================================================================
`timescale 1ns/1ps
`default_nettype none
module machine #(
  parameter DW    = 16,     // datapath width (X, Y, ISR, OSR, FIFO word)
  parameter NPINS = 21,     // SM-driven GPIO pins (outputs)
  parameter NIN   = NPINS   // SM-readable pins (>= NPINS; extra ones are internal, read-only)

) (
  input  wire              clk,
  input  wire              rst_n,

  // ---- control (from regs block) ------------------------------------------
  input  wire              en,             // SM enabled (already gated by run mode)
  input  wire              restart,        // pulse: clear shifters/delay/exec state
  input  wire              clkdiv_restart, // pulse: restart divider phase
  input  wire [15:0]       clkdiv,         // integer divider, 0/1 = no division
  input  wire              exec_vld,       // pulse: host injects an instruction
  input  wire [15:0]       exec_data,      // the injected instruction

  // ---- per-SM config registers (packed, see pio.v header) -----------------
  input  wire [15:0]       cfg_exec,       // wrap_bot, wrap_top, jmp_pin, side_en
  /* verilator lint_off UNUSEDSIGNAL */
  input  wire [15:0]       cfg_shift,      // autopush/pull, dirs, thresholds, side_pindir
  input  wire [15:0]       cfg_pin0,       // in_base, out_base, set_base
  /* verilator lint_on UNUSEDSIGNAL */
  input  wire [15:0]       cfg_pin1,       // side_base, out_count, set_count, side_count

  // ---- instruction memory (one read port) ---------------------------------
  output wire [4:0]        pc,
  input  wire [15:0]       instr,

  // ---- pins ----------------------------------------------------------------
  input  wire [NIN-1:0]    pins_in,        // already 2-FF synchronised; [NIN-1:NPINS] internal (read-only)
  output reg  [NPINS-1:0]  pins_out,
  output reg  [NPINS-1:0]  pins_dir,

  // ---- FIFOs (first-word-fall-through) ------------------------------------
  input  wire [DW-1:0]     tx_data,
  input  wire              tx_empty,
  output wire              tx_pull,
  output wire [DW-1:0]     rx_data,
  input  wire              rx_full,
  output wire              rx_push,

  // ---- IRQ flags (stored in cfg_irq_block) ----------------------------------------------------
  input  wire [3:0]        irq_flags,
  output wire [3:0]        irq_set,
  output wire [3:0]        irq_clr,

  output wire              stalled,        // pulse on a tick that stalls

  // ---- register readback (to cfg_irq_block) --------------------------------
  output wire [DW-1:0]     dbg_x, dbg_y, dbg_isr, dbg_osr,
  output wire [4:0]        dbg_isr_cnt, dbg_osr_cnt,
  output wire [15:0]       dbg_instr,      // instruction currently decoded
  output wire              dbg_stalled,    // level: current instruction cannot complete
  output wire              dbg_delaying,   // level: counting delay cycles
  output wire              dbg_done,       // pulse: an instruction completed this cycle (SM_DEBUG step/trace)
  output wire              dbg_tick,       // clock-divider tick (SM bit clock, for the protocol helper)
  output wire              err_rx_ovf,     // pulse: non-blocking PUSH dropped the ISR (RX FIFO full)  -> ERR bit 8
  output wire              err_tx_unf,     // pulse: non-blocking PULL found TX FIFO empty (OSR <= X)   -> ERR bit 9
  output wire [3:0]        err_sw,         // pulse: "IRQ ERR n" (IRQ with op2[3] = 1) raised software error line n

  // ---- CRC snoop tap (one pulse per executed IN-from-PINS / OUT-to-PINS) ----
  output wire              crc_tap_vld,
  output wire [DW-1:0]     crc_tap_data,   // the n bits that crossed, right-aligned
  output wire [4:0]        crc_tap_n,      // 1..DW
  output wire              crc_tap_lsb,    // 1: bit0 was first on the wire
  output wire              crc_tap_is_out, // 1: OUT (transmit), 0: IN (receive)

  // ---- CRC control from the SM program (to / from apb_crc) -------------------
  //   IRQ CRC INIT n (0xC010 + 2n) : select CRC type n and load its seed (start of a frame, TX and RX)
  //        0xC010 custom (CRC registers)  0xC012 CRC-5/USB  0xC014 CRC-16/USB  0xC016 CRC-32
  //   IRQ CRC CHECK  (0xC011) : compare with RESIDUE, mismatch -> ERR bit 1 (end of an RX frame)
  //   MOV OSR, CRC   (0xA0E5) : CRC result [15:0]  -> OSR, then send it with OUT (end of a TX frame)
  //   MOV OSR, CRC_HI(0xA0E4) : CRC result [31:16] -> OSR, for CRCs wider than 16 bits
  //                             LSB-first protocols send CRC then CRC_HI, MSB-first the other way round.
  //                             After either MOV the engine ignores OUT chunks until the next INIT.
  //   All of them stall while the CRC engine is still consuming a multi-bit chunk.
  output wire              crc_init,       // pulse
  output wire [1:0]        crc_prof,       // CRC type for crc_init
  output wire              crc_check,      // pulse
  output wire              crc_send,       // pulse: CRC copied to the OSR
  input  wire [31:0]       crc_result,     // after REFOUT / XOROUT, right-aligned
  input  wire              crc_busy
);

  // --------------------------------------------------------------------------
  // config unpack
  // --------------------------------------------------------------------------
  wire [4:0] wrap_bot  = cfg_exec[4:0];
  wire [4:0] wrap_top  = cfg_exec[9:5];
  wire [4:0] jmp_pin   = cfg_exec[14:10];
  wire       side_en_c = cfg_exec[15];

  wire       autopush  = cfg_shift[0];
  wire       autopull  = cfg_shift[1];
  wire       in_dir    = cfg_shift[2];     // 1 = shift right
  wire       out_dir   = cfg_shift[3];     // 1 = shift right
  wire [4:0] push_thr_r = cfg_shift[8:4];
  wire [4:0] pull_thr_r = cfg_shift[13:9];
  wire       side_pindir = cfg_shift[14];

  wire [4:0] in_base   = cfg_pin0[4:0];
  wire [4:0] out_base  = cfg_pin0[9:5];
  wire [4:0] set_base  = cfg_pin0[14:10];

  wire [4:0] side_base = cfg_pin1[4:0];
  wire [4:0] out_count = cfg_pin1[9:5];
  wire [2:0] set_count = cfg_pin1[12:10];
  wire [2:0] side_count= cfg_pin1[15:13];  // includes the optional enable bit

  // threshold 0 (or > DW) means "full word"
  wire [4:0] dw_max   = DW[4:0];
  wire [4:0] push_thr = (push_thr_r == 5'd0 || push_thr_r > dw_max) ? dw_max : push_thr_r;
  wire [4:0] pull_thr = (pull_thr_r == 5'd0 || pull_thr_r > dw_max) ? dw_max : pull_thr_r;

  // side_count > 5 is clamped to 5 here, the same way decoder.v clamps it, so the pin mask
  // never covers more pins than the decoder supplies side-set bits for.
  wire [2:0] side_cnt_c  = (side_count > 3'd5) ? 3'd5 : side_count;
  wire       side_en_e   = side_en_c & (side_cnt_c != 0);
  wire [2:0] side_npins  = side_cnt_c - {2'b0, side_en_e};

  // --------------------------------------------------------------------------
  // state
  // --------------------------------------------------------------------------
  wire [DW-1:0] x_q, y_q, isr_q, osr_q;     // held in scratch / isr / osr
  wire [4:0]    isr_cnt, osr_cnt;           // 0..DW
  wire          x_zero, y_zero, x_ne_y;
  wire [DW-1:0] mov_out, osr_out, isr_shifted;
  wire [4:0]    isr_shifted_cnt;
  reg [4:0]     delay_cnt;
  reg           exec_pend, exec_host;
  reg [15:0]    exec_instr;
  reg           irq_wait;
  reg [15:0]    div_cnt;

  // --------------------------------------------------------------------------
  // clock divider  (integer; tick = one SM clock)
  // --------------------------------------------------------------------------
  wire tick_raw = (clkdiv <= 16'd1) | (div_cnt >= (clkdiv - 16'd1));
  always @(posedge clk) begin
    if (!rst_n || restart || clkdiv_restart) div_cnt <= 16'd0;
    else if (tick_raw)                       div_cnt <= 16'd0;
    else                                     div_cnt <= div_cnt + 16'd1;
  end
  wire tick = en & tick_raw;

  // --------------------------------------------------------------------------
  // decode
  // --------------------------------------------------------------------------
  wire [15:0] cur = exec_pend ? exec_instr : instr;
  wire [2:0]  op, op1;
  wire [4:0]  op2, delay, side_set;
  wire        sideset_enabled;

  decoder u_dec (
    .instr             (cur),
    .sideset_bits      (side_cnt_c),
    .sideset_enable_bit(side_en_e),
    .op                (op),
    .op1               (op1),
    .op2               (op2),
    .delay             (delay),
    .sideset           (side_set),
    .sideset_enabled   (sideset_enabled)
  );

  // --------------------------------------------------------------------------
  // helpers
  // --------------------------------------------------------------------------
  wire [31:0] in32   = {{(32-NIN){1'b0}}, pins_in};
  /* verilator lint_off UNUSEDSIGNAL */
  wire [31:0] in_sh  = in32 >> in_base;                 // bit0 = pin[in_base]; pins >= NIN read 0
  /* verilator lint_on UNUSEDSIGNAL */
  wire [DW-1:0] in_pins_val = in_sh[DW-1:0];

  wire [4:0]  cnt_n  = (op2 == 5'd0 || op2 > dw_max) ? dw_max : op2;   // IN/OUT bit count

  // IN / MOV source mux  (0 PINS, 1 X, 2 Y, 3 NULL, 4 CRC [31:16], 5 CRC [15:0], 6 ISR, 7 OSR)
  wire [2:0]   src_sel = (op == 3'd2) ? op1 : op2[2:0];   // IN: bits 7:5, MOV: bits 2:0
  reg [DW-1:0] srcv;
  always @* begin
    case (src_sel)
      3'd0:    srcv = in_pins_val;
      3'd1:    srcv = x_q;
      3'd2:    srcv = y_q;
      3'd4:    srcv = crc_result[31:16];
      3'd5:    srcv = crc_result[15:0];
      3'd6:    srcv = isr_q;
      3'd7:    srcv = osr_q;
      default: srcv = {DW{1'b0}};
    endcase
  end

  // 4 flags. IRQ with op2[4:3] = 10 is a CRC command (see below); WAIT IRQ ignores op2[4:2].
  wire       is_crc_cmd = (op == 3'd6) && (op2[4:3] == 2'b10);
  wire       is_crc_src = ((op == 3'd5) || (op == 3'd2)) && (src_sel[2:1] == 2'b10);   // MOV / IN from CRC
  wire [1:0] irq_idx = op2[1:0];

  // --------------------------------------------------------------------------
  // execute (combinational)
  // --------------------------------------------------------------------------
  localparam GRP_NONE = 2'd0, GRP_OUT = 2'd1, GRP_SET = 2'd2;

  reg          stall, jmp_take;
  reg [4:0]    jmp_tgt;
  reg          isr_set, isr_shift, isr_flush;
  /* verilator lint_off UNOPTFLAT */
  reg          osr_set, osr_shift, osr_refill;
  /* verilator lint_on UNOPTFLAT */
  reg [4:0]    isr_set_cnt;
  reg          push_r, pull_r;
  reg [DW-1:0] push_d;
  reg          exec_set;
  reg [15:0]   exec_val;
  reg [1:0]    wr_grp;
  reg          wr_dir;
  reg [DW-1:0] wr_data;
  reg          irq_wait_n;
  reg [3:0]    irq_set_r, irq_clr_r;

  reg          refill, cond, go;
  reg          rx_drop_r, tx_unf_r;
  reg [3:0]    sw_err_r;

  wire act;                                  // defined below (needs stall)

  always @* begin
    stall = 1'b0; jmp_take = 1'b0; jmp_tgt = 5'd0;
    isr_set = 1'b0; isr_shift = 1'b0; isr_flush = 1'b0; isr_set_cnt = 5'd0;
    osr_set = 1'b0; osr_shift = 1'b0; osr_refill = 1'b0;
    push_r = 1'b0; pull_r = 1'b0; push_d = {DW{1'b0}};
    exec_set = 1'b0; exec_val = 16'd0;
    wr_grp = GRP_NONE; wr_dir = 1'b0; wr_data = {DW{1'b0}};
    irq_set_r = 4'd0; irq_clr_r = 4'd0; irq_wait_n = irq_wait;
    refill = 1'b0; cond = 1'b0; go = 1'b0;
    rx_drop_r = 1'b0; tx_unf_r = 1'b0; sw_err_r = 4'd0;

    case (op)
      // ---------------------------------------------------------------- JMP
      3'd0: begin
        jmp_tgt = op2;
        case (op1)
          3'd0: cond = 1'b1;
          3'd1: cond = x_zero;
          3'd2: cond = !x_zero;                              // scratch.v decrements X
          3'd3: cond = y_zero;
          3'd4: cond = !y_zero;                              // scratch.v decrements Y
          3'd5: cond = x_ne_y;
          3'd6: cond = in32[jmp_pin];
          3'd7: cond = (osr_cnt < pull_thr);                  // !OSRE
        endcase
        jmp_take = cond;
      end
      // --------------------------------------------------------------- WAIT
      3'd1: begin
        case (op1[1:0])
          2'd0: cond = in32[op2];
          2'd1: cond = in32[in_base + op2];                    // 5-bit index, wraps mod 32
          2'd2: begin cond = irq_flags[irq_idx]; if (cond == op1[2] && op1[2]) irq_clr_r[irq_idx] = 1'b1; end
          default: cond = op1[2];                             // reserved: never stalls
        endcase
        stall = (cond != op1[2]);
        if (stall) irq_clr_r = 4'd0;
      end
      // ----------------------------------------------------------------- IN
      3'd2: begin
        isr_shift = 1'b1;
        if (autopush && isr_shifted_cnt >= push_thr) begin
          if (rx_full) stall = 1'b1;
          else begin push_r = 1'b1; push_d = isr_shifted; isr_flush = 1'b1; end
        end
        if (is_crc_src && crc_busy) stall = 1'b1;              // IN CRC: wait for the final value
      end
      // ---------------------------------------------------------------- OUT
      3'd3: begin
        refill = autopull && (osr_cnt >= pull_thr);
        if (refill && tx_empty) stall = 1'b1;
        else begin
          pull_r = refill; osr_refill = refill; osr_shift = 1'b1;
          case (op1)
            3'd0: begin wr_grp = GRP_OUT; wr_dir = 1'b0; wr_data = osr_out; end
            3'd4: begin wr_grp = GRP_OUT; wr_dir = 1'b1; wr_data = osr_out; end
            3'd5: begin jmp_take = 1'b1; jmp_tgt = osr_out[4:0]; end
            3'd6: begin isr_set = 1'b1; isr_set_cnt = cnt_n; end
            3'd7: begin exec_set = 1'b1; exec_val = osr_out[15:0]; end
            default: ;                                       // X / Y: scratch.v
          endcase
        end
      end
      // ------------------------------------------------------- PUSH / PULL
      3'd4: begin
        if (!op1[2]) begin                                     // PUSH
          go = !op1[1] || (isr_cnt >= push_thr);
          if (go) begin
            if (rx_full) begin
              if (op1[0]) stall = 1'b1;                        // blocking
              else begin isr_set = 1'b1; rx_drop_r = 1'b1; end // drop (RX overflow)
            end else begin
              push_r = 1'b1; push_d = isr_q; isr_set = 1'b1;
            end
          end
        end else begin                                         // PULL
          go = !op1[1] || (osr_cnt >= pull_thr);
          if (go) begin
            if (tx_empty) begin
              if (op1[0]) stall = 1'b1;
              else begin osr_set = 1'b1; tx_unf_r = 1'b1; end  // nonblocking: OSR <= X (TX underflow)
            end else begin
              pull_r = 1'b1; osr_set = 1'b1;
            end
          end
        end
      end
      // ---------------------------------------------------------------- MOV
      3'd5: begin
        case (op1)
          3'd0: begin wr_grp = GRP_OUT; wr_dir = 1'b0; wr_data = mov_out; end
          3'd4: begin exec_set = 1'b1; exec_val = mov_out[15:0]; end
          3'd5: begin jmp_take = 1'b1; jmp_tgt = mov_out[4:0]; end
          3'd6: isr_set = 1'b1;
          3'd7: osr_set = 1'b1;
          default: ;                                           // X / Y: scratch.v
        endcase
        if (is_crc_src) stall = crc_busy;                      // MOV x, CRC: wait for the final value
      end
      // ---------------------------------------------------------------- IRQ
      // op2[4:3] = 10 ("IRQ CRC"): op2[0] = 0 INIT (op2[2:1] = CRC type), 1 CHECK. Clr / Wait bits are ignored.
      // op2[3] = 1 ("IRQ ERR n"): no flag is touched; pulse software error line op2[1:0]
      // (0 NACK, 1 timeout, 2 framing, 3 addr/arb) to ERR_FLAGS. Clr / Wait bits are ignored.
      3'd6: begin
        if (is_crc_cmd) stall = crc_busy;                        // IRQ CRC INIT / CHECK: no flag touched
        else if (op2[3]) sw_err_r[irq_idx] = 1'b1;               // IRQ ERR n
        else if (op1[1]) irq_clr_r[irq_idx] = 1'b1;              // clear
        else if (!op1[0]) irq_set_r[irq_idx] = 1'b1;             // set, no wait
        else begin                                             // set + wait
          if (!irq_wait) begin irq_set_r[irq_idx] = 1'b1; irq_wait_n = 1'b1; stall = 1'b1; end
          else if (irq_flags[irq_idx]) stall = 1'b1;
          else irq_wait_n = 1'b0;
        end
      end
      // ---------------------------------------------------------------- SET
      3'd7: begin
        case (op1)
          3'd0: begin wr_grp = GRP_SET; wr_dir = 1'b0; wr_data = {{(DW-5){1'b0}}, op2}; end
          3'd4: begin wr_grp = GRP_SET; wr_dir = 1'b1; wr_data = {{(DW-5){1'b0}}, op2}; end
          default: ;
        endcase
      end
    endcase
  end

  // --------------------------------------------------------------------------
  // datapath blocks
  // --------------------------------------------------------------------------
  wire exe = act & ~restart;           // each block also gates with ~stall

  // value loaded into ISR: IN source, MOV result, OUT data, or 0 (after PUSH)
  wire [DW-1:0] isr_din = (op == 3'd2) ? srcv    :
                          (op == 3'd5) ? mov_out :
                          (op == 3'd3) ? osr_out : {DW{1'b0}};
  // value loaded into OSR: MOV result, X (empty nonblocking PULL), or TX FIFO
  wire [DW-1:0] osr_din = (op == 3'd5)             ? mov_out :
                          (op == 3'd4 && tx_empty) ? x_q     : tx_data;

  // the PC holds during an injected (EXEC) instruction unless it jumps
  pc u_pc (
    .clk(clk), .rst(!rst_n | restart),
    .penable(exe & (jmp_take | ~exec_pend)), .stall(stall),
    .jmp(jmp_take), .din(jmp_tgt),
    .pend(wrap_top), .wrap_target(wrap_bot),
    .dout(pc)
  );

  scratch #(.DATA_WIDTH(DW)) u_scratch (
    .clk(clk), .reset(!rst_n),
    .enable(exe), .stalled(stall), .forced_exec(1'b0),  // injected instrs arrive via 'cur'
    .op(op), .op1(op1), .op2(op2),
    .osr(osr_out), .mov_src(srcv),
    .reg_x(x_q), .reg_y(y_q),
    .x_is_zero(x_zero), .y_is_zero(y_zero), .x_neq_y(x_ne_y),
    .mov_result(mov_out)
  );

  isr #(.DATA_WIDTH(DW)) u_isr (
    .clk(clk), .penable(exe), .reset(!rst_n | restart), .stalled(stall),
    .din(isr_din), .shift(cnt_n), .dir(in_dir),
    .set(isr_set), .do_shift(isr_shift), .bit_count(isr_set_cnt), .flush(isr_flush),
    .dout(isr_q), .shift_count(isr_cnt),
    .shift_data(isr_shifted), .shift_data_count(isr_shifted_cnt)
  );

  osr #(.DATA_WIDTH(DW)) u_osr (
    .clk(clk), .penable(exe), .reset(!rst_n), .stalled(stall),
    .din(osr_din), .shift(cnt_n), .dir(out_dir),
    .set(osr_set), .do_shift(osr_shift), .refill(osr_refill), .cnt_restart(restart),
    .dout(osr_q), .out_data(osr_out), .shift_count(osr_cnt)
  );

  // --------------------------------------------------------------------------
  // sequencing
  // --------------------------------------------------------------------------
  wire delaying = (delay_cnt != 5'd0);
  wire run      = tick | (exec_pend & exec_host);   // host-injected instr runs immediately
  assign act    = run & ~delaying;                  // an instruction is live this cycle
  wire done     = act & ~stall;                     // ...and it completes this cycle
  assign stalled = act & stall;

  assign dbg_x = x_q, dbg_y = y_q, dbg_isr = isr_q, dbg_osr = osr_q;
  assign dbg_isr_cnt = isr_cnt, dbg_osr_cnt = osr_cnt;
  assign dbg_instr    = cur;
  assign dbg_delaying = delaying;
  assign dbg_stalled  = en & ~delaying & stall;   // not gated by tick, so the host can see it
  assign dbg_done     = done & ~restart;
  // F-SOC-5: the protocol helper (START/STOP generator, detector dwell, codec) needs its bit clock also while
  // SM0 is off (load mode) or halted, so it gets the free-running divider tick, not the enable-gated one.
  assign dbg_tick     = tick_raw;
  assign err_rx_ovf   = done & ~restart & rx_drop_r;
  assign err_tx_unf   = done & ~restart & tx_unf_r;
  assign err_sw       = (done & ~restart) ? sw_err_r : 4'd0;

  // IRQ strobes only fire while the instruction is live
  assign irq_set = act ? irq_set_r : 4'd0;
  assign irq_clr = act ? irq_clr_r : 4'd0;
  assign tx_pull = done & pull_r;
  assign rx_push = done & push_r;
  assign rx_data = push_d;

  // --------------------------------------------------------------------------
  // CRC tap: copy of the bits that actually go to / come from the pins.
  //   IN  PINS : the low n bits of the pin sample           (only n = 1 is a true serial stream)
  //   OUT PINS : the n bits leaving the OSR (osr_out)       (autopull refill already folded in)
  // Fires only on the cycle the instruction completes (done), so a stalled
  // instruction that is retried is never counted twice. Other sources/destinations
  // (IN X/Y/NULL/ISR/OSR, OUT X/Y/NULL/PINDIRS/ISR/EXEC...) are not wire data.
  // Bit order inside a chunk follows the shift direction: right = LSB first.
  // --------------------------------------------------------------------------
  wire          tap_in  = (op == 3'd2) && (op1 == 3'd0);
  wire          tap_out = (op == 3'd3) && (op1 == 3'd0) && osr_shift;
  wire [DW-1:0] tap_mask = {DW{1'b1}} >> (DW - cnt_n);

  assign crc_tap_vld    = done & ~restart & (tap_in | tap_out);
  assign crc_tap_data   = tap_out ? osr_out : (in_pins_val & tap_mask);
  assign crc_tap_n      = cnt_n;
  assign crc_tap_lsb    = tap_out ? out_dir : in_dir;
  assign crc_tap_is_out = tap_out;

  // CRC commands: one pulse, on the cycle the instruction completes
  assign crc_init  = done & ~restart & is_crc_cmd & ~op2[0];
  assign crc_prof  = op2[2:1];
  assign crc_send  = done & ~restart & (op == 3'd5) & (op1 == 3'd7) & is_crc_src;
  assign crc_check = done & ~restart & is_crc_cmd &  op2[0];

  // pin next-state  (mask + shift: one barrel shifter per group, no per-bit loops)
  localparam [NPINS-1:0] ONES = {NPINS{1'b1}};
  wire [4:0]       gbase = (wr_grp == GRP_OUT) ? out_base  : set_base;
  wire [4:0]       gcnt  = (wr_grp == GRP_OUT) ? out_count : {2'b0, set_count};
  wire [NPINS-1:0] g_msk = (~(ONES << gcnt)) << gbase;
  /* verilator lint_off UNUSEDSIGNAL */
  wire [31:0]      wr_data32 = {{(32-DW){1'b0}}, wr_data};
  /* verilator lint_on UNUSEDSIGNAL */
  wire [NPINS-1:0] g_dat = wr_data32[NPINS-1:0] << gbase;
  wire [NPINS-1:0] s_msk = (~(ONES << side_npins)) << side_base;
  wire [NPINS-1:0] s_dat = {{(NPINS-5){1'b0}}, side_set} << side_base;
  wire             g_we  = done && (wr_grp != GRP_NONE);
  wire             s_we  = act && sideset_enabled && (side_npins != 0);

  reg [NPINS-1:0] pins_n, dirs_n;
  always @* begin
    pins_n = pins_out; dirs_n = pins_dir;
    if (g_we) begin
      if (wr_dir) dirs_n = (dirs_n & ~g_msk) | (g_dat & g_msk);
      else        pins_n = (pins_n & ~g_msk) | (g_dat & g_msk);
    end
    // side-set: first cycle of the instruction; wins over OUT/SET on the same pin
    if (s_we) begin
      if (side_pindir) dirs_n = (dirs_n & ~s_msk) | (s_dat & s_msk);
      else             pins_n = (pins_n & ~s_msk) | (s_dat & s_msk);
    end
  end

  always @(posedge clk) begin
    if (!rst_n) begin
      delay_cnt <= 5'd0;
      exec_pend <= 1'b0; exec_host <= 1'b0; exec_instr <= 16'd0; irq_wait <= 1'b0;
      pins_out <= {NPINS{1'b0}}; pins_dir <= {NPINS{1'b0}};
    end else begin
      pins_out <= pins_n;
      pins_dir <= dirs_n;

      if (restart) begin
        delay_cnt <= 5'd0;
        exec_pend <= 1'b0; exec_host <= 1'b0; irq_wait <= 1'b0;
      end else begin
        // ---- delay
        if (exec_vld)                  delay_cnt <= 5'd0;
        else if (done)                 delay_cnt <= exec_set ? 5'd0 : delay;
        else if (tick && delaying)     delay_cnt <= delay_cnt - 5'd1;

        // ---- exec latch (host injection or OUT/MOV EXEC)
        if (exec_vld) begin
          exec_pend <= 1'b1; exec_host <= 1'b1; exec_instr <= exec_data; irq_wait <= 1'b0;
        end else if (done) begin
          if (exec_set) begin exec_pend <= 1'b1; exec_host <= 1'b0; exec_instr <= exec_val; end
          else if (exec_pend) begin exec_pend <= 1'b0; exec_host <= 1'b0; end
        end

        if (act) irq_wait <= irq_wait_n;
      end
    end
  end

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(posedge clk) begin
    if (f_past_valid && rst_n) begin
      assert (!(tx_pull && tx_empty));
      assert (!(rx_push && rx_full));
    end
  end
`endif

endmodule
`default_nettype wire
