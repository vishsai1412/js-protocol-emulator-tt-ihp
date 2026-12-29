// ============================================================================
// pio.v  -  PIO core: wrapper around the single state machine
//
//  What lives HERE  : the SM (machine.v).
//  What does NOT    : instruction memory (apb_imem), config/CLKDIV/CTRL regs and
//                     the 4 IRQ flags (cfg_irq_block), FIFO storage
//                     (apb_fifo_bank), pin enable / input sync (io_map).
//
//  Packed config registers (16 bit each):
//   cfg_exec  [4:0] wrap_bot  [9:5] wrap_top  [14:10] jmp_pin  [15] side_en(opt)
//   cfg_shift [0] autopush [1] autopull [2] in_dir(1=right) [3] out_dir(1=right)
//             [8:4] push_thr [13:9] pull_thr [14] side_pindir
//   cfg_pin0  [4:0] in_base [9:5] out_base [14:10] set_base
//   cfg_pin1  [4:0] side_base [9:5] out_count [12:10] set_count [15:13] side_count
//  (side_count INCLUDES the opt bit; threshold 0 = full word; wrap_top reset = 31)
// ============================================================================
`timescale 1ns/1ps
`default_nettype none
module pio #(
  parameter DW    = 16,
  parameter NPINS = 21,
  parameter NIN   = NPINS    // readable pins; JS V5 top uses 23 (21 pads + 2 helper RX virtual pins)
) (
  input  wire             clk,
  input  wire             rst_n,

  // ---- control / config ----------------------------------------------------
  input  wire             sm_en,            // CTRL.sm_en & ~load_mode
  input  wire             sm_restart,       // pulse
  input  wire             sm_clkdiv_restart,// pulse
  input  wire [15:0]      sm_clkdiv,
  input  wire [15:0]      cfg_exec,
  input  wire [15:0]      cfg_shift,
  input  wire [15:0]      cfg_pin0,
  input  wire [15:0]      cfg_pin1,
  input  wire             exec_vld,         // host writes SM_INSTR (pulse)
  input  wire [15:0]      exec_data,

  // ---- instruction memory: combinational read port -------------------------
  output wire [4:0]       imem_addr,
  input  wire [15:0]      imem_data,

  // ---- pins (to/from io_map) ----------------------------------------------
  input  wire [NIN-1:0]   pins_in,          // synchronised; [NIN-1:NPINS] internal, read-only
  output wire [NPINS-1:0] sm_pins_out,
  output wire [NPINS-1:0] sm_pins_dir,

  // ---- FIFOs (first-word-fall-through) ------------------------------------
  input  wire [DW-1:0]    tx_data,
  input  wire             tx_empty,
  output wire             tx_pull,
  output wire [DW-1:0]    rx_data,
  input  wire             rx_full,
  output wire             rx_push,

  // ---- IRQ (flags are stored in cfg_irq_block) ----------------------------
  input  wire [3:0]       irq_flags,
  output wire [3:0]       irq_set,
  output wire [3:0]       irq_clr,

  // ---- status ---------------------------------------------------------------
  output wire             sm_stalled,
  output wire [DW-1:0]    sm_x, sm_y, sm_isr, sm_osr,
  output wire [9:0]       sm_shiftcnt,          // [9:5] OSR count, [4:0] ISR count
  output wire [15:0]      sm_instr_cur,
  output wire [1:0]       sm_stalled_delaying,  // [1] stalled, [0] delaying
  output wire             sm_instr_done,        // pulse: instruction completed (to SM_DEBUG)
  output wire             sm_tick,              // divider tick (to protocol helper)
  output wire             sm_rx_ovf,            // pulse: RX data dropped (non-blocking PUSH, FIFO full)
  output wire             sm_tx_unf,            // pulse: non-blocking PULL on empty TX FIFO
  output wire [3:0]       sm_err_sw,            // pulse: IRQ ERR n from the SM program

  // ---- CRC snoop tap (to apb_crc) -------------------------------------------
  output wire             crc_tap_vld,
  output wire [DW-1:0]    crc_tap_data,
  output wire [4:0]       crc_tap_n,
  output wire             crc_tap_lsb,
  output wire             crc_tap_is_out,

  // ---- CRC control from the SM program (to / from apb_crc) --------------------
  output wire             crc_init,
  output wire [1:0]       crc_prof,
  output wire             crc_check,
  output wire             crc_send,
  input  wire [31:0]      crc_result,
  input  wire             crc_busy
);

  machine #(.DW(DW), .NPINS(NPINS), .NIN(NIN)) u_machine (
    .clk(clk), .rst_n(rst_n),
    .en(sm_en), .restart(sm_restart), .clkdiv_restart(sm_clkdiv_restart),
    .clkdiv(sm_clkdiv),
    .exec_vld(exec_vld), .exec_data(exec_data),
    .cfg_exec(cfg_exec), .cfg_shift(cfg_shift),
    .cfg_pin0(cfg_pin0), .cfg_pin1(cfg_pin1),
    .pc(imem_addr), .instr(imem_data),
    .pins_in(pins_in), .pins_out(sm_pins_out), .pins_dir(sm_pins_dir),
    .tx_data(tx_data), .tx_empty(tx_empty), .tx_pull(tx_pull),
    .rx_data(rx_data), .rx_full(rx_full), .rx_push(rx_push),
    .irq_flags(irq_flags), .irq_set(irq_set), .irq_clr(irq_clr),
    .stalled(sm_stalled),
    .dbg_x(sm_x), .dbg_y(sm_y), .dbg_isr(sm_isr), .dbg_osr(sm_osr),
    .dbg_isr_cnt(sm_shiftcnt[4:0]), .dbg_osr_cnt(sm_shiftcnt[9:5]),
    .dbg_instr(sm_instr_cur),
    .dbg_stalled(sm_stalled_delaying[1]), .dbg_delaying(sm_stalled_delaying[0]),
    .dbg_done(sm_instr_done), .dbg_tick(sm_tick),
    .err_rx_ovf(sm_rx_ovf), .err_tx_unf(sm_tx_unf),
    .err_sw(sm_err_sw),
    .crc_tap_vld(crc_tap_vld), .crc_tap_data(crc_tap_data), .crc_tap_n(crc_tap_n),
    .crc_tap_lsb(crc_tap_lsb), .crc_tap_is_out(crc_tap_is_out),
    .crc_init(crc_init), .crc_prof(crc_prof), .crc_check(crc_check), .crc_send(crc_send), .crc_result(crc_result), .crc_busy(crc_busy)
  );
endmodule
`default_nettype wire
