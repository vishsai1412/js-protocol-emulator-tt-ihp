// emulator_core.v - JS Version 6 chip core: every block of the block diagram, connected.
//
//   I2C slave (PAGE reg) -> apb_subsys [APB master + 20-slot interconnect +
//        IMEM, LOAD, CFG+IRQ, FIFO, IO map, PERSONA, CRC, PARITY, ERR_FLAGS, CLK_REC]
//   ext slots attached here:
//        5 PROTO_HELPER 0x0C0   6 SM_DEBUG 0x0E0   10 ADDR_MATCH 0x140   12 SCOPE 0x200
//       13 BLACKBOX 0x240      14 PROBE 0x260     15 GREMLIN 0x300      16 TOP_CTRL 0x0B0
//       17 USB LS 0x160        18 ETH RX 0x180    19 TRIG+INJECT 0x1C0
//   SM0 (pio/machine), pad_overlay (GREMLIN drive + CHAOS pin faults).
//
// Not the Tiny Tapeout top: tt_um_js_protocol_emulator.v maps these ports onto ui/uo/uio.
//
// Sideband wiring (see docs/INTEGRATION_V6.md):
//   SM_DEBUG gates SM0 enable, injects EXEC (ORed with CFG INSTR 0x066), sees PC/regs/done.
//   ERR_FLAGS bb_trig -> BLACKBOX freeze, SCOPE ext trigger, SM_DEBUG halt-on-err, GREMLIN SWEEP.
//   ADDR_MATCH wake -> sets SM IRQ flag (TOP_CTRL.RXPATH, default 3); SM "WAIT 1 IRQ 3" sleeps on it,
//                     and the flag clear by that WAIT is the wake acknowledge.
//   Protocol helper: tick = SM divider tick, rx_tick = clock recovery, A/B pins chosen in TOP_CTRL,
//                    det_hit[0]/[1] = frame start/stop for ADDR_MATCH, stuff err -> ERR bit 5,
//                    parity err -> ERR bit 0, own parity_unit instance.
//   GREMLIN: SWEEP overrides SM clkdiv, CHAOS flips the next TX/RX/SM-input/CRC-tap word, WATCH -> ERR bit 6.
//   USB: pins 19/20 <-> usb_line_layer <-> usb_ls_pkt <-> usb_ep_buf (slot 17); monitor bytes -> FIFO bank.
//   Ethernet RX: pins 4-6 -> eth_rx (slot 18) -> ADDR_MATCH MAC filter, CRC engine (CRC-32), FIFO bank.
//   TRIGGER+INJECT: SCOPE pin trigger | ADDR_MATCH match | ERR trigger | USB event | Ethernet SOF -> CHAOS fire.
//   SM0 CRC commands (IRQ CRC INIT / CHECK, MOV OSR, CRC) <-> CRC engine, unless Ethernet owns it.
//   ERR sources: 2 NACK / 4 framing = SM "IRQ ERR n"; 3 timeout = IRQ ERR 1 | TOP_CTRL stall watchdog;
//                7 = clk_rec lock detector; 8/9 = SM RX overflow / TX underflow; 10 = arbitration compare | IRQ ERR 3;
//                5 also USB stuffing; 8 also USB monitor overflow; 12 USB PID; 13 USB CRC; 14 Ethernet bad frame; 15 Ethernet frame dropped.
`default_nettype none
module emulator_core #(
    parameter [6:0] I2C_ADDR = 7'h42
)(
    input  wire        clk, rst_n,
    // host
    input  wire        scl_i,
    input  wire        sda_i,
    output wire        sda_oe,       // 1 = pull SDA low
    output wire        irq_out,
    // 21 IO map pins
    input  wire [6:0]  pad_in,
    output wire [6:0]  pad_out,
    input  wire [6:0]  pad_io_in,
    output wire [6:0]  pad_io_out,
    output wire [6:0]  pad_io_oe
);
    // ==================================================================
    // Host link
    // ==================================================================
    wire        req_valid, req_ready, req_wr, rsp_valid, rsp_err;
    wire [9:0]  req_addr;
    wire [15:0] req_wdata, rsp_rdata;

    i2c_slave_top #(.I2C_ADDR(I2C_ADDR)) u_i2c (.clk(clk), .rst_n(rst_n),
        .scl_i(scl_i), .sda_i(sda_i), .sda_oe(sda_oe),
        .req_valid(req_valid), .req_ready(req_ready), .req_wr(req_wr),
        .req_addr(req_addr), .req_wdata(req_wdata),
        .rsp_valid(rsp_valid), .rsp_rdata(rsp_rdata), .rsp_err(rsp_err));

    // ==================================================================
    // Nets
    // ==================================================================
    wire        load_mode, sm_run, sm_restart, sm_clkdiv_restart, cfg_instr_we;
    wire [15:0] sm_clkdiv, sm_execctrl, sm_shiftctrl, sm_pin0, sm_pin1, cfg_instr_wdata;
    wire [15:0] sm_instr_cur, sm_x, sm_y, sm_isr, sm_osr;
    wire [9:0]  sm_shiftcnt;
    wire [1:0]  sm_sd;                 // [1] stalled, [0] delaying (pio order)
    wire [3:0]  irq_flags, sm_irq_set, sm_irq_clr;
    wire [4:0]  fetch_addr;
    wire [15:0] fetch_data;
    wire [15:0] fifo_tx_data, sm_rx_data, fifo_stat;
    wire        sm_tx_pop, sm_tx_empty, sm_rx_push, sm_rx_full;
    wire [20:0] sm_pins_out, sm_pins_dir, pins_in;
    wire        sm_instr_done, sm_tick, sm_rx_ovf, sm_tx_unf;
    wire [3:0]  sm_err_sw;             // IRQ ERR n: [0] NACK [1] timeout [2] framing [3] addr/arb
    wire        crec_unlock, wdog_timeout, arb_lost;
    wire [4:0]  arb_data_pin, arb_clk_pin;
    wire        arb_en, arb_src_crec;
    wire        bb_clear_err, bus_blocked, bus_err_irq;
    wire        rx_gate_en;
    wire [3:0]  rx_quiet_n;

    wire        crc_tap_vld, crc_tap_lsb, crc_tap_is_out;
    wire [15:0] crc_tap_data;
    wire [4:0]  crc_tap_n;
    wire        crc_err_set, parity_err_set, parity_bit;
    wire        err_irq, err_bb_trig;
    wire [15:0] err_bb_vec;

    wire        crec_data, crec_valid, crec_edge;
    wire [4:0]  probe_sel;
    wire        probe_in;

    // shared ext bus
    wire [9:0]  x_paddr;
    wire        x_penable, x_pwrite;
    wire [15:0] x_pwdata;
    wire [19:0] x_psel;

    // ext slave returns
    wire [15:0] prd_ph, prd_dbg, prd_am, prd_scope, prd_bb, prd_probe, prd_grem, prd_top, prd_usb, prd_eth, prd_trig;
    wire        perr_ph, perr_dbg, perr_am, perr_scope, perr_bb, perr_probe, perr_grem, perr_top, perr_usb, perr_eth, perr_trig;
    wire        prdy_ph, prdy_dbg, prdy_am, prdy_scope, prdy_bb, prdy_probe, prdy_grem, prdy_top, prdy_usb, prdy_eth, prdy_trig;

    // TOP_CTRL config
    wire [4:0]  ph_pin_a, ph_pin_b;
    wire        ph_own_a, ph_own_b, ph_sm_stall_en, ph_codec_path, am_src_helper, ph_rxtick_sm, wake_en;
    wire        am_src_clk;                     // F-SOC-6: ADDR_MATCH samples pin A on rising edges of pin B
    wire [1:0]  wake_flag;

    // protocol helper
    wire [1:0]  ph_ab_o, ph_ab_oe;
    wire        ph_tx_stall, ph_tx_lvl, ph_rx_bit, ph_rx_vld;
    wire [15:0] pu_data, pu_mask;
    wire        pu_odd, pu_check_en, pu_rx_parity, pu_parity_bit, pu_parity_err;
    wire [3:0]  ph_det_hit;
    wire        ph_err_stuff, ph_err_parity, ph_t_end;

    // debug / observe
    wire        dbg_sm_en, dbg_irq, dbg_exec_vld;
    wire [15:0] dbg_exec_data;
    wire        am_wake, am_irq, am_match;
    wire        scope_done, scope_trig;
    wire [15:0] scope_snap;
    wire        bb_scope_lock;
    wire        probe_irq;

    // GREMLIN
    wire        g_drv_en, g_drv_val, g_chaos_pin_active, g_chaos_pin_side, g_chaos_event;
    wire [4:0]  g_drv_sel, g_chaos_pin_sel;
    wire [1:0]  g_chaos_pin_kind;
    wire [15:0] g_flip_mask, g_sweep_clkdiv;
    wire [3:0]  g_tgt_event;
    wire        g_sweep_en, g_watch_viol;
    // TRIGGER+INJECT (slot 19) -> CHAOS one-shot
    wire        trig_chaos_fire, g_fire_taken, trig_event, trig_done;

    // SM0 <-> CRC engine
    wire        sm_crc_init, sm_crc_check, sm_crc_send, crc_busy;
    wire [1:0]  sm_crc_prof;
    wire [31:0] crc_result;

    // USB LS device (slot 17)
    wire        usb_dp, usb_dm, usb_oe;
    wire        usb_en, usb_mon_mode, usb_ep0_out_rdy, usb_ep0_in_rdy, usb_ep1_in_rdy;
    wire [6:0]  usb_dev_addr;
    wire [3:0]  usb_ep0_in_len, usb_ep1_in_len;
    wire [1:0]  usb_ep_stall;
    wire        usb_bit_tick, usb_rx_active, usb_rx_bit_vld, usb_rx_bit, usb_rx_eop, usb_rx_err;
    wire [1:0]  usb_ln_state;
    wire        usb_tx_en, usb_tx_bit, usb_tx_take, usb_tx_busy;
    wire        usb_buf_ep, usb_buf_we;
    wire [2:0]  usb_buf_addr;
    wire [7:0]  usb_buf_wdata, usb_buf_rdata;
    wire        usb_ev_setup, usb_ev_out, usb_ev_nak, usb_ev_bus_reset, usb_ev_suspend, usb_ev_resume, usb_ev_keepalive;
    wire [3:0]  usb_rx_len;
    wire [1:0]  usb_ev_in_ack;
    wire        usb_err_crc, usb_err_pid, usb_err_to, usb_suspended;
    wire [2:0]  usb_toggles;
    wire        usb_pkt_byte_vld, usb_pkt_end, usb_pkt_ok;
    wire [7:0]  usb_pkt_byte;
    wire [3:0]  usb_pkt_pid;
    wire        usb_irq_pkt, usb_irq_susp, usb_ev_sel;
    wire        usb_err_stuff_f, usb_err_pid_f, usb_err_crc_f;   // -> ERR bits 5, 12, 13

    // Ethernet RX (slot 18)
    wire [2:0]  rmii_rx;
    wire        eth_sof, eth_eof, eth_bit_vld, eth_bit, eth_accept;
    wire        eth_crc_own, eth_crc_init, eth_crc_check, eth_byte_vld;
    wire [7:0]  eth_byte;
    wire        eth_fifo_vld, eth_fifo_sof, eth_fifo_eof;
    wire        eth_irq, eth_err, eth_drop_err;
    wire        usb_fifo_ovf;

    // ==================================================================
    // SM0 side glue (debug gating, EXEC mux, SWEEP, CHAOS data flips, wake)
    // ==================================================================
    // CHAOS: a target event arms a one-shot flip that is applied to the next word of that target.
    reg  [3:0]  flip_pend;             // {crc, sm, rx, tx}
    wire        tap_in_done = crc_tap_vld & ~crc_tap_is_out;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) flip_pend <= 4'd0;
        else begin
            if (sm_tx_pop)   flip_pend[0] <= 1'b0;
            if (sm_rx_push)  flip_pend[1] <= 1'b0;
            if (tap_in_done) flip_pend[2] <= 1'b0;
            if (eth_crc_own ? eth_byte_vld : crc_tap_vld) flip_pend[3] <= 1'b0;
            if (g_chaos_event) flip_pend <= flip_pend | g_tgt_event;
        end
    end
    wire [15:0] sm_tx_data       = fifo_tx_data ^ (flip_pend[0] ? g_flip_mask : 16'd0);
    wire [15:0] sm_rx_data_fifo  = sm_rx_data   ^ (flip_pend[1] ? g_flip_mask : 16'd0);
    wire [15:0] crc_tap_data_eff = crc_tap_data ^ ((flip_pend[3] & ~eth_crc_own) ? g_flip_mask : 16'd0);
    // the CRC target also works on Ethernet bytes; the 16-bit one-hot mask is folded so it always hits the byte
    wire [7:0]  eth_tap_byte     = eth_byte ^ (flip_pend[3] ? (g_flip_mask[15:8] | g_flip_mask[7:0]) : 8'd0);
    wire [31:0] sm_flip_sh       = {16'd0, g_flip_mask} << sm_pin0[4:0];    // aligned to in_base
    wire [20:0] sm_pins_in       = pins_in ^ (flip_pend[2] ? sm_flip_sh[20:0] : 21'd0);

    // ---- Protocol helper RX packet gate (TOP_CTRL RXPATH.RX_GATE)
    //   Opens on the first line edge seen by clock recovery, closes after QUIET_N samples without an
    //   edge, or on helper det_hit[1] (EOP). The sample that closes it is not delivered.
    reg        rxg_q, rxg_edge;           // rxg_edge: an edge happened since the last sample
    reg  [3:0] rxg_quiet;                 // samples in a row whose bit had no edge
    wire       rxg_qsamp = crec_valid & ~rxg_edge & ~crec_edge;   // this sample's bit had no edge
    wire       rxg_close = rxg_q & ((rxg_qsamp & (rx_quiet_n != 4'd0) & (rxg_quiet + 4'd1 >= rx_quiet_n))
                                    | ph_det_hit[1]);
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin rxg_q <= 1'b0; rxg_edge <= 1'b0; rxg_quiet <= 4'd0; end
        else if (!rx_gate_en) begin rxg_q <= 1'b0; rxg_edge <= 1'b0; rxg_quiet <= 4'd0; end
        else if (!rxg_q) begin
            rxg_quiet <= 4'd0;
            rxg_edge  <= crec_edge;
            if (crec_edge) rxg_q <= 1'b1;
        end else begin
            if (crec_valid) begin
                rxg_edge  <= 1'b0;
                rxg_quiet <= rxg_qsamp ? ((rxg_quiet != 4'hF) ? rxg_quiet + 4'd1 : rxg_quiet) : 4'd0;
            end else if (crec_edge) rxg_edge <= 1'b1;
            if (rxg_close) rxg_q <= 1'b0;
        end
    end
    wire ph_rx_gate   = rx_gate_en ? rxg_q : 1'b1;
    wire ph_rx_tick_g = (ph_rxtick_sm ? sm_tick : crec_valid) & ~(rx_gate_en & rxg_close);

    // ---- Protocol helper RX virtual pins (internal only: no pad, no PINMAP, read-only for SM0)
    //   logical pin 21 = last decoded RX bit (NRZI decoded, stuff bits removed)
    //   logical pin 22 = RX bit ready: set by helper rx_vld, cleared when SM0 completes an
    //                    IN PINS whose range covers pin 21. A new bit while still ready = overrun (ERR 8).
    //                    With RX_GATE on it also reads 1 while no packet is active ("ready or packet over").
    //   logical pin 23 = packet active (RX gate open; reads 1 when RX_GATE is off)
    //   SM program:  WAIT 1 PIN n (pin 22)  ;  IN PINS 1 with in_base = 21
    reg        vrx_bit, vrx_rdy;
    wire [4:0] in_n      = (sm_instr_cur[4:0] == 5'd0 || sm_instr_cur[4:0] > 5'd16) ? 5'd16 : sm_instr_cur[4:0];
    wire [5:0] in_end    = {1'b0, sm_pin0[4:0]} + {1'b0, in_n};             // first pin past the IN range
    wire       in_pins_21 = sm_instr_done && sm_instr_cur[15:13] == 3'b010 && sm_instr_cur[7:5] == 3'b000
                            && sm_pin0[4:0] <= 5'd21 && in_end > 6'd21;
    wire       vrx_ovr   = ph_rx_vld & vrx_rdy & ~in_pins_21;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin vrx_bit <= 1'b0; vrx_rdy <= 1'b0; end
        else begin
            if (ph_rx_vld)       begin vrx_bit <= ph_rx_bit; vrx_rdy <= 1'b1; end   // new bit wins
            else if (in_pins_21) vrx_rdy <= 1'b0;
        end
    end
    wire [23:0] sm_pins_in_v = {ph_rx_gate, vrx_rdy | (rx_gate_en & ~rxg_q), vrx_bit, sm_pins_in};

    // SM enable: CFG/LOAD -> SM_DEBUG halt/step/BP -> protocol helper stall (optional)
    wire        sm_en_eff  = dbg_sm_en & ~(ph_sm_stall_en & ph_tx_stall);
    wire [15:0] clkdiv_eff = g_sweep_en ? g_sweep_clkdiv : sm_clkdiv;
    wire        exec_vld   = cfg_instr_we | dbg_exec_vld;
    wire [15:0] exec_data  = dbg_exec_vld ? dbg_exec_data : cfg_instr_wdata;

    // ADDR_MATCH wake -> IRQ flag (rising edge); SM clearing that flag = wake acknowledge
    reg  wake_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) wake_q <= 1'b0; else wake_q <= am_wake;
    wire [3:0] wake_set   = (wake_en & am_wake & ~wake_q) ? (4'b0001 << wake_flag) : 4'd0;
    wire       wake_ack   = sm_irq_clr[wake_flag];
    wire [3:0] irq_set_all = sm_irq_set | wake_set;

    // protocol helper pin overlay on the SM side (io_map PINMAP EN/OD still apply)
    reg [20:0] sm_out_eff, sm_dir_eff;
    integer p;
    always @(*) begin
        sm_out_eff = sm_pins_out;
        sm_dir_eff = sm_pins_dir;
        for (p = 0; p < 21; p = p + 1) begin
            if (ph_codec_path && ph_pin_a == p[4:0]) sm_out_eff[p] = ph_tx_lvl;
            if (ph_own_a && ph_ab_oe[1] && ph_pin_a == p[4:0]) begin sm_out_eff[p] = ph_ab_o[1]; sm_dir_eff[p] = 1'b1; end
            if (ph_own_b && ph_ab_oe[0] && ph_pin_b == p[4:0]) begin sm_out_eff[p] = ph_ab_o[0]; sm_dir_eff[p] = 1'b1; end
        end
    end
    wire ph_a_in = (ph_pin_a <= 5'd20) ? pins_in[ph_pin_a] : 1'b1;
    wire ph_b_in = (ph_pin_b <= 5'd20) ? pins_in[ph_pin_b] : 1'b1;

    // Clock recovery listens on the SM's IN pin (PIN0[4:0] in_base), or on helper pin A when
    // TOP_CTRL RXPATH.CREC_SRC = 1 (needed when in_base points at the RX virtual pins). Pins > 20 read idle-high.
    wire       crec_src_pin_a;
    wire [4:0] crec_sel = crec_src_pin_a ? ph_pin_a : sm_pin0[4:0];
    wire       crec_rx  = (crec_sel <= 5'd20) ? pins_in[crec_sel] : 1'b1;

    // error strobes
    // ---- arbitration compare: SM drives the data pin high (released) but it reads low at the strobe
    reg  arb_clk_q;
    wire arb_clk_in = (arb_clk_pin  <= 5'd20) ? pins_in[arb_clk_pin]   : 1'b0;
    wire arb_d_in   = (arb_data_pin <= 5'd20) ? pins_in[arb_data_pin]  : 1'b1;
    wire arb_d_dir  = (arb_data_pin <= 5'd20) ? sm_dir_eff[arb_data_pin] : 1'b0;
    wire arb_d_out  = (arb_data_pin <= 5'd20) ? sm_out_eff[arb_data_pin] : 1'b0;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) arb_clk_q <= 1'b0; else arb_clk_q <= arb_clk_in;
    wire arb_strobe = arb_src_crec ? crec_valid : (arb_clk_in & ~arb_clk_q);
    assign arb_lost = arb_en & arb_strobe & arb_d_dir & arb_d_out & ~arb_d_in;

    wire [10:2] err_ext = {arb_lost | sm_err_sw[3],   // [10] addr/arb: compare, or IRQ ERR 3
                           sm_tx_unf,        // [9] TX underflow: non-blocking PULL on empty TX FIFO
                           sm_rx_ovf | vrx_ovr | usb_fifo_ovf,  // [8] RX overflow: non-blocking PUSH dropped data, helper RX bit overrun, USB monitor bytes lost
                           crec_unlock,      // [7] DPLL unlock: clock recovery lock detector
                           g_watch_viol,     // [6] WATCH timing violation
                           ph_err_stuff,     // [5] bit-stuffing error
                           sm_err_sw[2],                  // [4] framing: IRQ ERR 2
                           sm_err_sw[1] | wdog_timeout,   // [3] timeout: IRQ ERR 1 or stall watchdog
                           sm_err_sw[0]};                 // [2] NACK: IRQ ERR 0
    wire err_pulse_any = parity_err_set | crc_err_set | ph_err_parity | ph_err_stuff | g_watch_viol |
                         sm_rx_ovf | vrx_ovr | sm_tx_unf | (|sm_err_sw) | crec_unlock | wdog_timeout | arb_lost |
                         usb_err_stuff_f | usb_err_pid_f | usb_err_crc_f | eth_err | eth_drop_err | usb_fifo_ovf;

    // ==================================================================
    // APB subsystem (in-house slots 0-4, 7, 8, 9, 11)
    // ==================================================================
    wire [6:0] map_out, map_io_out, map_io_oe, map_in, map_io_in;

    apb_subsys u_sys (.clk(clk), .rst_n(rst_n),
        .req_valid(req_valid), .req_ready(req_ready), .req_wr(req_wr),
        .req_addr(req_addr), .req_wdata(req_wdata),
        .rsp_valid(rsp_valid), .rsp_rdata(rsp_rdata), .rsp_err(rsp_err),
        .load(load_mode), .sm_run(sm_run), .sm_restart(sm_restart),
        .sm_clkdiv_restart(sm_clkdiv_restart), .sm_clkdiv(sm_clkdiv),
        .sm_execctrl(sm_execctrl), .sm_shiftctrl(sm_shiftctrl),
        .sm_pin0(sm_pin0), .sm_pin1(sm_pin1),
        .sm_instr_we(cfg_instr_we), .sm_instr_wdata(cfg_instr_wdata),
        .sm_instr_cur(sm_instr_cur), .sm_x(sm_x), .sm_y(sm_y),
        .sm_isr(sm_isr), .sm_osr(sm_osr), .sm_shiftcnt(sm_shiftcnt),
        .sm_stalled_delaying(sm_sd),
        .irq_set(irq_set_all), .irq_clr(sm_irq_clr), .irq_flags(irq_flags), .irq_out(irq_out),
        .ext_irq({eth_irq,                                        // [4] Ethernet RX frame    (IRQ_OUT bit 13)
                  usb_irq_susp,                                   // [3] USB suspend / resume (bit 12)
                  usb_irq_pkt,                                    // [2] USB packet event     (bit 11)
                  am_irq | probe_irq | scope_done | trig_done,    // [1] ADDR_MATCH | PROBE | SCOPE | TRIGGER (bit 10)
                  dbg_irq | bus_err_irq}),                        // [0] ERR (ORed inside) | SM_DEBUG | BUS_ERR (bit 9)
        .fetch_addr(fetch_addr), .fetch_data(fetch_data),
        .sm_tx_pop(sm_tx_pop), .sm_tx_data(fifo_tx_data), .sm_tx_empty(sm_tx_empty),
        .sm_rx_push(sm_rx_push), .sm_rx_data(sm_rx_data_fifo), .sm_rx_full(sm_rx_full),
        .sm_pins_out(sm_out_eff), .sm_pins_dir(sm_dir_eff), .pins_in(pins_in),
        .crc_tap_vld(crc_tap_vld), .crc_tap_data(crc_tap_data_eff), .crc_tap_n(crc_tap_n),
        .crc_tap_lsb(crc_tap_lsb), .crc_tap_is_out(crc_tap_is_out),
        .sm_crc_init(sm_crc_init), .sm_crc_prof(sm_crc_prof), .sm_crc_check(sm_crc_check), .sm_crc_send(sm_crc_send),
        .crc_result(crc_result), .crc_busy(crc_busy),
        .crc_err_set(crc_err_set),
        .eth_crc_own(eth_crc_own), .eth_crc_init(eth_crc_init), .eth_crc_check(eth_crc_check),
        .eth_tap_vld(eth_byte_vld), .eth_tap_byte(eth_tap_byte),
        .parity_err_set(parity_err_set), .parity_bit_o(parity_bit),
        .ph_parity_err(ph_err_parity),
        .err_clear(bb_clear_err), .bus_blocked(bus_blocked),
        .usb_stuff_err(usb_err_stuff_f), .usb_pid_err(usb_err_pid_f), .usb_crc_err(usb_err_crc_f),
        .eth_crc_err(eth_err), .eth_drop_err(eth_drop_err), .usb_fifo_ovf(usb_fifo_ovf),
        .err_ext(err_ext), .err_irq(err_irq), .err_bb_trig(err_bb_trig), .err_bb_vec(err_bb_vec),
        .probe_sel(probe_sel), .probe_in(probe_in),
        .pad_in(map_in), .pad_out(map_out), .pad_io_in(map_io_in),
        .pad_io_out(map_io_out), .pad_io_oe(map_io_oe),
        .usb_dp(usb_dp), .usb_dm(usb_dm), .usb_oe(usb_oe), .rmii_rx(rmii_rx),
        .usb_mon_vld(usb_pkt_byte_vld), .usb_mon_byte(usb_pkt_byte), .usb_mon_end(usb_pkt_end),
        .eth_rx_vld(eth_fifo_vld), .eth_rx_byte(eth_byte), .eth_rx_sof(eth_fifo_sof), .eth_rx_eof(eth_fifo_eof),
        .crec_rx(crec_rx), .crec_idle(1'b0),
        .crec_data(crec_data), .crec_valid(crec_valid), .crec_edge(crec_edge), .crec_unlock(crec_unlock),
        .persona_done(),
        .ext_paddr(x_paddr), .ext_penable(x_penable), .ext_pwrite(x_pwrite), .ext_pwdata(x_pwdata),
        .ext_psel(x_psel),
        // slot order 19..0; slots 0-4, 7, 8, 9, 11 are served inside apb_subsys (values here unused)
        //            19         18        17        16        15        14         13      12         11     10      9      8      7      6        5       4      3      2      1      0
        .ext_prdata ({prd_trig,  prd_eth,  prd_usb,  prd_top,  prd_grem, prd_probe, prd_bb, prd_scope, 16'h0, prd_am, 16'h0, 16'h0, 16'h0, prd_dbg, prd_ph, 16'h0, 16'h0, 16'h0, 16'h0, 16'h0}),
        .ext_pready ({prdy_trig, prdy_eth, prdy_usb, prdy_top, prdy_grem,prdy_probe,prdy_bb,prdy_scope,1'b1,  prdy_am,1'b1,  1'b1,  1'b1,  prdy_dbg,prdy_ph,1'b1,  1'b1,  1'b1,  1'b1,  1'b1 }),
        .ext_pslverr({perr_trig, perr_eth, perr_usb, perr_top, perr_grem,perr_probe,perr_bb,perr_scope,1'b1,  perr_am,1'b1,  1'b1,  1'b1,  perr_dbg,perr_ph,1'b1,  1'b1,  1'b1,  1'b1,  1'b1 }),
        .fifo_stat(fifo_stat));

    // ==================================================================
    // SM0
    // ==================================================================
    pio #(.NIN(24)) u_pio (.clk(clk), .rst_n(rst_n),
        .sm_en(sm_en_eff), .sm_restart(sm_restart), .sm_clkdiv_restart(sm_clkdiv_restart),
        .sm_clkdiv(clkdiv_eff), .cfg_exec(sm_execctrl), .cfg_shift(sm_shiftctrl),
        .cfg_pin0(sm_pin0), .cfg_pin1(sm_pin1),
        .exec_vld(exec_vld), .exec_data(exec_data),
        .imem_addr(fetch_addr), .imem_data(fetch_data),
        .pins_in(sm_pins_in_v), .sm_pins_out(sm_pins_out), .sm_pins_dir(sm_pins_dir),
        .tx_data(sm_tx_data), .tx_empty(sm_tx_empty), .tx_pull(sm_tx_pop),
        .rx_data(sm_rx_data), .rx_full(sm_rx_full), .rx_push(sm_rx_push),
        .irq_flags(irq_flags), .irq_set(sm_irq_set), .irq_clr(sm_irq_clr),
        .sm_stalled(), .sm_x(sm_x), .sm_y(sm_y), .sm_isr(sm_isr), .sm_osr(sm_osr),
        .sm_shiftcnt(sm_shiftcnt), .sm_instr_cur(sm_instr_cur),
        .sm_stalled_delaying(sm_sd),
        .sm_instr_done(sm_instr_done), .sm_tick(sm_tick),
        .sm_rx_ovf(sm_rx_ovf), .sm_tx_unf(sm_tx_unf), .sm_err_sw(sm_err_sw),
        .crc_tap_vld(crc_tap_vld), .crc_tap_data(crc_tap_data), .crc_tap_n(crc_tap_n),
        .crc_tap_lsb(crc_tap_lsb), .crc_tap_is_out(crc_tap_is_out),
        .crc_init(sm_crc_init), .crc_prof(sm_crc_prof), .crc_check(sm_crc_check), .crc_send(sm_crc_send),
        .crc_result(crc_result), .crc_busy(crc_busy));

    // ==================================================================
    // Slot 5: PROTOCOL HELPER (0x0C0-0x0DF)
    // ==================================================================
    protocol_helper_top #(.BLOCK_SEL(5'd6)) u_ph (
        .clk(clk), .rst(rst_n),
        .psel(x_psel[5]), .penable(x_penable), .pwrite(x_pwrite), .paddr(x_paddr), .pwdata(x_pwdata),
        .prdata(prd_ph), .pready(prdy_ph), .pslverr(perr_ph),
        .tick(sm_tick), .rx_tick(ph_rx_tick_g), .rx_gate(ph_rx_gate),
        .ab_s({ph_a_in, ph_b_in}), .ab_o(ph_ab_o), .ab_oe(ph_ab_oe),
        .tx_osr_bit(sm_shiftctrl[3] ? sm_osr[0] : sm_osr[15]),   // SHIFTCTRL.out_dir: 1 = right (LSB first)
        .tx_word(sm_osr), .rx_word(sm_isr),
        .tx_stall_o(ph_tx_stall), .tx_lvl_o(ph_tx_lvl), .rx_bit_o(ph_rx_bit), .rx_vld_o(ph_rx_vld),
        .pu_data(pu_data), .pu_mask(pu_mask), .pu_odd(pu_odd), .pu_check_en(pu_check_en),
        .pu_rx_parity(pu_rx_parity), .pu_parity_bit(pu_parity_bit), .pu_parity_err(pu_parity_err),
        .det_hit_o(ph_det_hit), .err_stuff_o(ph_err_stuff), .err_parity_o(ph_err_parity),
        .t_end_o(ph_t_end));

    parity_unit #(.WIDTH(16)) u_ph_parity (
        .data(pu_data), .mask(pu_mask), .scheme(pu_odd), .check(pu_check_en),
        .rx_parity(pu_rx_parity), .parity_bit(pu_parity_bit), .parity_err(pu_parity_err));

    // ==================================================================
    // Slot 6: SM_DEBUG (0x0E0-0x0ED), native 16-bit
    // ==================================================================
    sm_debug #(.BLOCK_SEL(5'd7)) u_dbg (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[6]), .penable(x_penable), .pwrite(x_pwrite),
        .pwdata(x_pwdata), .prdata(prd_dbg), .pready(prdy_dbg), .pslverr(perr_dbg),
        .load_mode(load_mode), .sm_run_in(sm_run), .sm_en_out(dbg_sm_en),
        .err_trigger(err_bb_trig), .blackbox_freeze(bb_scope_lock), .dbg_irq(dbg_irq),
        .sm_instr_done(sm_instr_done), .dbg_exec_vld(dbg_exec_vld), .dbg_exec_data(dbg_exec_data),
        .sm_pc(fetch_addr), .sm_instr_cur(sm_instr_cur),
        .sm_x(sm_x), .sm_y(sm_y), .sm_isr(sm_isr), .sm_osr(sm_osr), .sm_shiftcnt(sm_shiftcnt),
        .sm_stalled_delaying({sm_sd[0], sm_sd[1]}));                 // sm_debug wants {delaying, stalled}

    // F-SOC-6: clocked-bus bit source for ADDR_MATCH (I2C / SPI address sniffing). ph_a_in / ph_b_in are
    // already through the IO map 2-FF synchroniser with equal depth; data is stable around the clock edge.
    reg  am_b_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) am_b_q <= 1'b1;
        else        am_b_q <= ph_b_in;
    wire am_clk_rise = ph_b_in & ~am_b_q;

    // ==================================================================
    // Slot 10: ADDR_MATCH (0x140-0x14F)
    // ==================================================================
    apb_addr_match u_am (
        .clk(clk), .rst_n(rst_n),
        .psel(x_psel[10]), .penable(x_penable), .pwrite(x_pwrite), .paddr(x_paddr), .pwdata(x_pwdata),
        .prdata(prd_am), .pready(prdy_am), .pslverr(perr_am),
        .frame_start(ph_det_hit[0]), .frame_stop(ph_det_hit[1]),
        .rx_valid(am_src_clk ? am_clk_rise : am_src_helper ? ph_rx_vld : crec_valid),
        .rx_bit  (am_src_clk ? ph_a_in     : am_src_helper ? ph_rx_bit : crec_data),
        .eth_frame_start(eth_sof), .eth_frame_stop(eth_eof),
        .eth_rx_valid(eth_bit_vld), .eth_rx_bit(eth_bit), .eth_accept(eth_accept),
        .sm_wake_ack(wake_ack), .wake_out(am_wake), .irq_out(am_irq), .match_pulse(am_match));

    // ==================================================================
    // Slot 12: SCOPE (0x200-0x23F) - sees the final pad values (after GREMLIN overlay)
    // ==================================================================
    wire [20:0] gpio_out_final = {pad_io_out, pad_out, 7'd0};
    scope #(.SLOT(4'h8)) u_scope (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[12]), .penable(x_penable), .pwrite(x_pwrite), .pwdata(x_pwdata),
        .prdata(prd_scope), .pready(prdy_scope), .pslverr(perr_scope),
        .pins_in(pins_in), .gpio_out(gpio_out_final),
        .ext_trig(err_bb_trig | trig_event),                     // TRIG.EXT_EN: an error, or the armed trigger event
        .scope_done(scope_done), .scope_trig(scope_trig), .snap_o(scope_snap));

    // ==================================================================
    // Slot 13: BLACKBOX (0x240-0x25F)
    // ==================================================================
    wire [15:0] bb_sm  = {fetch_addr, sm_sd, sm_en_eff, irq_flags, sm_tx_empty, sm_rx_full, am_wake, load_mode};
    wire [15:0] bb_ph  = {ph_det_hit, ph_a_in, ph_b_in, ph_ab_o, ph_ab_oe, ph_tx_stall, ph_rx_vld,
                          ph_err_stuff, ph_err_parity, ph_t_end, ph_tx_lvl};
    wire [15:0] bb_cr  = {11'd0, crec_sel == 5'd31, crec_rx, crec_edge, crec_valid, crec_data};
    blackbox u_bb (
        .clk(clk), .rst_n(rst_n), .arm_done(~err_bb_trig),
        .ERR_FLAG(err_bb_trig), .err_vec(err_bb_vec), .sm_dbg(bb_sm), .scope_wptr(scope_snap),
        .fifo_status(fifo_stat), .ph_state(bb_ph), .cr_status(bb_cr),
        .state_o(), .scope_lock(bb_scope_lock), .clear_err(bb_clear_err), .snapshot_valid(), .missed_err(),
        .PSEL(x_psel[13]), .PENABLE(x_penable), .PWRITE(x_pwrite), .PADDR(x_paddr[4:0]),
        .PWDATA(x_pwdata), .PRDATA(prd_bb), .PREADY(prdy_bb), .PSLVERR(perr_bb));

    // ==================================================================
    // Slot 14: PROBE (0x260-0x26F)
    // ==================================================================
    probe #(.N_PINS(21), .SEL_W(5), .ADDR_W(10), .DATA_W(16)) u_probe (
        .clk(clk), .rst_n(rst_n),
        .psel(x_psel[14]), .penable(x_penable), .pwrite(x_pwrite), .paddr(x_paddr), .pwdata(x_pwdata),
        .prdata(prd_probe), .pready(prdy_probe), .pslverr(perr_probe),
        .probe_sel(probe_sel), .probe_in(probe_in), .irq_done(probe_irq));

    // ==================================================================
    // Slot 15: GREMLIN (0x300-0x33F)
    // ==================================================================
    gremlin #(.NPINS(21), .SLOT(4'hC)) u_grem (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[15]), .penable(x_penable), .pwrite(x_pwrite), .pwdata(x_pwdata),
        .prdata(prd_grem), .pready(prdy_grem), .pslverr(perr_grem),
        .pins_in(pins_in), .ext_err_pulse(err_pulse_any),
        .chaos_fire(trig_chaos_fire), .chaos_fire_taken(g_fire_taken),
        .drv_en(g_drv_en), .drv_sel(g_drv_sel), .drv_val(g_drv_val),
        .chaos_pin_active(g_chaos_pin_active), .chaos_pin_sel(g_chaos_pin_sel),
        .chaos_pin_kind(g_chaos_pin_kind), .chaos_pin_side(g_chaos_pin_side),
        .chaos_event(g_chaos_event), .chaos_flip_mask(g_flip_mask), .chaos_tgt_event(g_tgt_event),
        .sweep_clkdiv_en(g_sweep_en), .sweep_clkdiv_val(g_sweep_clkdiv),
        .irq_sweep_done(), .irq_watch_viol(g_watch_viol));

    // ==================================================================
    // Slot 17: USB LS DEVICE (0x160-0x17F): line layer <-> packet + protocol <-> endpoint buffers / registers
    //   D+ = pin 19, D- = pin 20, through the IO map synchroniser. The line layer always listens; it can
    //   only drive the pads when IO map OWNER.USB_EN and PINMAP EN of pins 19 and 20 are set.
    // ==================================================================
    usb_line_layer u_usb_line (
        .clk(clk), .rst_n(rst_n), .usb_en(usb_en),
        .dp_in(pins_in[19]), .dm_in(pins_in[20]),
        .tx_en(usb_tx_en), .tx_bit(usb_tx_bit),
        .dp_out(usb_dp), .dm_out(usb_dm), .tx_oe(usb_oe),
        .tx_take(usb_tx_take), .tx_busy(usb_tx_busy),
        .bit_tick(usb_bit_tick), .ln_state(usb_ln_state),
        .rx_active(usb_rx_active), .rx_bit_vld(usb_rx_bit_vld), .rx_bit(usb_rx_bit),
        .rx_eop(usb_rx_eop), .rx_err(usb_rx_err));

    usb_ls_pkt u_usb_pkt (
        .clk(clk), .rst_n(rst_n),
        .usb_en(usb_en), .mon_mode(usb_mon_mode), .dev_addr(usb_dev_addr),
        .ep0_out_rdy(usb_ep0_out_rdy), .ep0_in_rdy(usb_ep0_in_rdy), .ep0_in_len(usb_ep0_in_len),
        .ep1_in_rdy(usb_ep1_in_rdy), .ep1_in_len(usb_ep1_in_len), .ep_stall(usb_ep_stall),
        .bit_tick(usb_bit_tick), .ln_state(usb_ln_state),
        .rx_active(usb_rx_active), .rx_bit_vld(usb_rx_bit_vld), .rx_bit(usb_rx_bit),
        .rx_eop(usb_rx_eop), .rx_err(usb_rx_err),
        .tx_en(usb_tx_en), .tx_bit(usb_tx_bit), .tx_take(usb_tx_take), .tx_busy(usb_tx_busy),
        .buf_ep(usb_buf_ep), .buf_addr(usb_buf_addr), .buf_we(usb_buf_we),
        .buf_wdata(usb_buf_wdata), .buf_rdata(usb_buf_rdata),
        .ev_setup(usb_ev_setup), .ev_out(usb_ev_out), .rx_len(usb_rx_len), .ev_in_ack(usb_ev_in_ack),
        .ev_nak(usb_ev_nak), .ev_bus_reset(usb_ev_bus_reset), .ev_suspend(usb_ev_suspend),
        .ev_resume(usb_ev_resume), .ev_keepalive(usb_ev_keepalive),
        .err_crc(usb_err_crc), .err_pid(usb_err_pid), .err_to(usb_err_to),
        .suspended(usb_suspended), .toggles(usb_toggles),
        .pkt_byte_vld(usb_pkt_byte_vld), .pkt_byte(usb_pkt_byte),
        .pkt_end(usb_pkt_end), .pkt_ok(usb_pkt_ok), .pkt_pid(usb_pkt_pid));

    usb_ep_buf u_usb_ep (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[17]), .penable(x_penable), .pwrite(x_pwrite), .pwdata(x_pwdata),
        .prdata(prd_usb), .pready(prdy_usb), .pslverr(perr_usb),
        .usb_en(usb_en), .mon_mode(usb_mon_mode), .dev_addr(usb_dev_addr),
        .ep0_out_rdy(usb_ep0_out_rdy), .ep0_in_rdy(usb_ep0_in_rdy), .ep0_in_len(usb_ep0_in_len),
        .ep1_in_rdy(usb_ep1_in_rdy), .ep1_in_len(usb_ep1_in_len), .ep_stall(usb_ep_stall),
        .buf_ep(usb_buf_ep), .buf_addr(usb_buf_addr), .buf_we(usb_buf_we),
        .buf_wdata(usb_buf_wdata), .buf_rdata(usb_buf_rdata),
        .ln_state(usb_ln_state), .rx_active(usb_rx_active), .tx_busy(usb_tx_busy), .rx_err(usb_rx_err),
        .ev_setup(usb_ev_setup), .ev_out(usb_ev_out), .rx_len(usb_rx_len), .ev_in_ack(usb_ev_in_ack),
        .ev_nak(usb_ev_nak), .ev_bus_reset(usb_ev_bus_reset), .ev_suspend(usb_ev_suspend),
        .ev_resume(usb_ev_resume), .ev_keepalive(usb_ev_keepalive),
        .err_crc(usb_err_crc), .err_pid(usb_err_pid), .err_to(usb_err_to),
        .suspended(usb_suspended), .toggles(usb_toggles),
        .pkt_end(usb_pkt_end), .pkt_ok(usb_pkt_ok), .pkt_pid(usb_pkt_pid),
        .irq_pkt(usb_irq_pkt), .irq_susp(usb_irq_susp), .ev_sel_o(usb_ev_sel),
        .err_stuff_o(usb_err_stuff_f), .err_pid_o(usb_err_pid_f), .err_crc_o(usb_err_crc_f));

    // ==================================================================
    // Slot 18: ETHERNET RX (0x180-0x18F): RMII 10 Mbit, CRS_DV = pin 4, RXD0 = pin 5, RXD1 = pin 6
    // ==================================================================
    eth_rx u_eth (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[18]), .penable(x_penable), .pwrite(x_pwrite), .pwdata(x_pwdata),
        .prdata(prd_eth), .pready(prdy_eth), .pslverr(perr_eth),
        .rmii_rx(rmii_rx),
        .am_sof(eth_sof), .am_eof(eth_eof), .am_bit_vld(eth_bit_vld), .am_bit(eth_bit), .am_accept(eth_accept),
        .crc_own(eth_crc_own), .crc_init(eth_crc_init), .crc_check(eth_crc_check),
        .byte_vld(eth_byte_vld), .byte_o(eth_byte), .crc_bad(crc_err_set),
        .fifo_vld(eth_fifo_vld), .fifo_sof(eth_fifo_sof), .fifo_eof(eth_fifo_eof),
        .irq_o(eth_irq), .err_o(eth_err));

    // ==================================================================
    // Slot 19: TRIGGER + INJECT (0x1C0-0x1CF) -> CHAOS one-shot
    // ==================================================================
    trigger_inject #(.BASE(6'h1C)) u_trig (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[19]), .penable(x_penable), .pwrite(x_pwrite), .pwdata(x_pwdata),
        .prdata(prd_trig), .pready(prdy_trig), .pslverr(perr_trig),
        .src_scope(scope_trig),          // SCOPE pin edge / pattern (SCOPE itself need not be armed)
        .src_addr(am_match),             // one pulse per ADDR_MATCH match (wake stays high until acknowledged)
        .src_err(err_bb_trig),           // ERR flags enabled in ERR_BB_MASK
        .src_usb(usb_ev_sel),            // USB events enabled in USB_IRQ_EN
        .src_eth(eth_sof),               // SFD of any Ethernet frame, before the MAC filter
        .chaos_fire(trig_chaos_fire), .chaos_fire_taken(g_fire_taken),
        .trig_event(trig_event), .trig_done(trig_done));

    // host bus error cause: remember whether the run-mode gate stopped the current transfer
    reg  blk_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) blk_q <= 1'b0; else if (x_penable) blk_q <= bus_blocked;
    wire blk_now = x_penable ? bus_blocked : blk_q;

    // ==================================================================
    // Slot 16: TOP_CTRL (0x0B0-0x0BF)
    // ==================================================================
    chip_top_ctrl u_top (
        .clk(clk), .rst_n(rst_n),
        .paddr(x_paddr), .psel(x_psel[16]), .penable(x_penable), .pwrite(x_pwrite), .pwdata(x_pwdata),
        .prdata(prd_top), .pready(prdy_top), .pslverr(perr_top),
        .ph_pin_a(ph_pin_a), .ph_pin_b(ph_pin_b), .ph_own_a(ph_own_a), .ph_own_b(ph_own_b),
        .ph_sm_stall_en(ph_sm_stall_en), .ph_codec_path(ph_codec_path),
        .am_src_helper(am_src_helper), .am_src_clk(am_src_clk), .ph_rxtick_sm(ph_rxtick_sm),
        .wake_flag(wake_flag), .wake_en(wake_en), .crec_src_pin_a(crec_src_pin_a),
        .rx_gate_en(rx_gate_en), .rx_quiet_n(rx_quiet_n),
        .arb_data_pin(arb_data_pin), .arb_clk_pin(arb_clk_pin), .arb_en(arb_en), .arb_src_crec(arb_src_crec),
        .sm_stalled(sm_sd[1]), .wdog_timeout(wdog_timeout),
        .bus_err_evt(rsp_valid & rsp_err), .bus_err_wr(req_wr), .bus_err_blk(blk_now), .bus_err_addr(req_addr),
        .bus_err_irq(bus_err_irq),
        .status_i({6'd0, sm_en_eff, bb_scope_lock, g_chaos_pin_active, g_drv_en, ph_tx_stall, am_wake, flip_pend}));

    // ==================================================================
    // Pads: GREMLIN drive + CHAOS pin faults
    // ==================================================================
    pad_overlay u_pads (
        .map_out(map_out), .map_io_out(map_io_out), .map_io_oe(map_io_oe),
        .pad_in(pad_in), .pad_io_in(pad_io_in),
        .drv_en(g_drv_en), .drv_sel(g_drv_sel), .drv_val(g_drv_val),
        .chaos_active(g_chaos_pin_active), .chaos_sel(g_chaos_pin_sel),
        .chaos_kind(g_chaos_pin_kind), .chaos_side(g_chaos_pin_side),
        .pad_out(pad_out), .pad_io_out(pad_io_out), .pad_io_oe(pad_io_oe),
        .map_in(map_in), .map_io_in(map_io_in));
endmodule
`default_nettype wire
