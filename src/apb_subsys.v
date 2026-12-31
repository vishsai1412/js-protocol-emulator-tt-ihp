// apb_subsys.v - Host-side APB subsystem (JS Version 6, single SM):
//   [I2C slave req/rsp] -> APB master -> interconnect ->
//   IMEM (0x000) | LOAD (0x040) | CFG+IRQ (0x041-0x07F) | FIFO (0x080-0x08C) | IO map (0x090-0x09E) |
//   PERSONA ROM (0x0A0) | CRC (0x100) | PARITY (0x120) | ERR_FLAGS (0x130) | CLK_REC (0x150).
//   Other slots are exported on the ext_* ports (see apb_interconnect.v).
//   Run mode (LOAD=0): only LOAD, IRQ clear / force (0x043/0x044), the FIFO window, SM_DEBUG, BUS_ERR (0x0B7),
//   ERR STATUS W1C (0x130), BLACKBOX CTRL (0x240), the USB window (0x160-0x17F), ETH_STAT W1C (0x181) and
//   TRIG CTRL (0x1C0) are writable; other writes get PSLVERR (see `blocked`).
//   Address = {PAGE, pointer}; the PAGE register lives in the I2C slave.
module apb_subsys (
    input  wire        clk, rst_n,
    // from I2C slave (reg-pointer logic)
    input  wire        req_valid,
    output wire        req_ready,
    input  wire        req_wr,
    input  wire [9:0]  req_addr,
    input  wire [15:0] req_wdata,
    output wire        rsp_valid,
    output wire [15:0] rsp_rdata,
    output wire        rsp_err,
    // LOAD + CFG+IRQ <-> SM0
    output wire        load,
    output wire        sm_run,
    output wire        sm_restart,
    output wire        sm_clkdiv_restart,
    output wire [15:0] sm_clkdiv,
    output wire [15:0] sm_execctrl,
    output wire [15:0] sm_shiftctrl,
    output wire [15:0] sm_pin0,
    output wire [15:0] sm_pin1,
    output wire        sm_instr_we,
    output wire [15:0] sm_instr_wdata,
    input  wire [15:0] sm_instr_cur,
    input  wire [15:0] sm_x,
    input  wire [15:0] sm_y,
    input  wire [15:0] sm_isr,
    input  wire [15:0] sm_osr,
    input  wire [9:0]  sm_shiftcnt,
    input  wire [1:0]  sm_stalled_delaying,
    input  wire [3:0]  irq_set,
    input  wire [3:0]  irq_clr,
    input  wire [4:0]  ext_irq,          // -> CFG+IRQ IRQ_OUT bits 9-13: [0] ERR group, [1] ADDR_MATCH group,
                                         //    [2] USB packet, [3] USB suspend/resume, [4] Ethernet RX frame
    output wire [3:0]  irq_flags,
    output wire        irq_out,
    // IMEM <-> SM0
    input  wire [4:0]  fetch_addr,
    output wire [15:0] fetch_data,
    // FIFO <-> SM0
    input  wire        sm_tx_pop,
    output wire [15:0] sm_tx_data,
    output wire        sm_tx_empty,
    input  wire        sm_rx_push,
    input  wire [15:0] sm_rx_data,
    output wire        sm_rx_full,
    // IO map <-> SM0 / pads
    input  wire [20:0] sm_pins_out,
    input  wire [20:0] sm_pins_dir,
    output wire [20:0] pins_in,
    // CRC & parity tap <-> SM0
    input  wire        crc_tap_vld,
    input  wire [15:0] crc_tap_data,
    input  wire [4:0]  crc_tap_n,
    input  wire        crc_tap_lsb,
    input  wire        crc_tap_is_out,
    input  wire        sm_crc_init,      // SM program: IRQ CRC INIT n
    input  wire [1:0]  sm_crc_prof,      // n: CRC type
    input  wire        sm_crc_check,     // SM program: IRQ CRC CHECK
    input  wire        sm_crc_send,      // SM program: MOV OSR, CRC / CRC_HI
    output wire [31:0] crc_result,       // to SM MOV sources 5 (low) and 4 (high)
    output wire        crc_busy,
    output wire        crc_err_set,      // pulse: a check failed (SM / host / Ethernet)
    // Ethernet RX use of the CRC engine: while eth_crc_own = 1 the engine follows the frame gate, not SM0
    input  wire        eth_crc_own,
    input  wire        eth_crc_init,     // pulse at SOF: CRC-32 profile + seed
    input  wire        eth_crc_check,    // pulse at EOF: compare with the residue
    input  wire        eth_tap_vld,
    input  wire [7:0]  eth_tap_byte,
    output wire        parity_err_set,
    output wire        parity_bit_o,
    input  wire        ph_parity_err,    // protocol helper RX parity error, ORed into ERR flags bit 0
    input  wire        err_clear,        // BLACKBOX clear_err: clear ERR_FLAGS sticky flags (one-step re-arm)
    output wire        bus_blocked,      // current transfer was stopped by the run-mode write gate
    input  wire [10:2] err_ext,          // added: ERR flags inputs 2-10 (nack, timeout, framing, stuffing, watch, dpll, rx ovf, tx unf, addr/arb)
    input  wire        usb_stuff_err,    // ERR bit 5 (ORed with the protocol helper)
    input  wire        usb_pid_err,      // ERR bit 12
    input  wire        usb_crc_err,      // ERR bit 13
    input  wire        eth_crc_err,      // ERR bit 14
    output wire        usb_fifo_ovf,     // USB monitor bytes lost, FIFO full (out: joins err_ext[8] in emulator_core)
    output wire        eth_drop_err,     // ERR bit 15, from the FIFO bank (out: also counted by SWEEP)
    output wire        err_irq,          // added: ERR flags interrupt (also ORed into CFG+IRQ ext_irq[0])
    output wire        err_bb_trig,      // added: ERR flags -> BLACKBOX freeze
    output wire [15:0] err_bb_vec,       // added: ERR flags -> BLACKBOX snapshot
    input  wire [4:0]  probe_sel,        // added: PROBE mux select, passed to the IO map
    output wire        probe_in,         // added: PROBE mux output from the IO map
    // Pads
    input  wire [6:0]  pad_in,
    output wire [6:0]  pad_out,
    input  wire [6:0]  pad_io_in,
    output wire [6:0]  pad_io_out,
    output wire [6:0]  pad_io_oe,
    // IO map <-> USB line layer (pins 19/20) and RX frame gate (pins 4-6)
    input  wire        usb_dp, usb_dm, usb_oe,
    output wire [2:0]  rmii_rx,          // [2] CRS_DV [1] RXD1 [0] RXD0, synchronised, 0 unless OWNER[1]
    // FIFO bank byte streams (packed into the RX queue, selected by FIFO_CTRL.RX_SRC)
    input  wire        usb_mon_vld,
    input  wire [7:0]  usb_mon_byte,
    input  wire        usb_mon_end,
    input  wire        eth_rx_vld,
    input  wire [7:0]  eth_rx_byte,
    input  wire        eth_rx_sof,
    input  wire        eth_rx_eof,
    // Clock recovery (slot 11) receive path (F-INT-1)
    input  wire        crec_rx,          // synchronised rx pin (from pins_in, chosen in emulator_core)
    input  wire        crec_idle,        // line idle from protocol helper / SM (0 if unused: use CTRL.HUNT)
    output wire        crec_data,
    output wire        crec_valid,
    output wire        crec_edge,
    output wire        crec_unlock,      // DPLL lost lock (pulse) -> ERR bit 7 via err_ext in emulator_core
    // Persona ROM (slot 4)
    output wire        persona_done,     // 1-clock pulse when a persona load completes
    // Shared APB bus + per-slot select/return for blocks not instantiated here (slot numbers: apb_interconnect.v)
    output wire [9:0]  ext_paddr,
    output wire        ext_penable, ext_pwrite,
    output wire [15:0] ext_pwdata,
    output wire [19:0] ext_psel,          // 20 slots (16 TOP_CTRL, 17 USB, 18 ETH RX, 19 TRIG+INJECT)
    input  wire [20*16-1:0] ext_prdata,
    input  wire [19:0] ext_pready,
    input  wire [19:0] ext_pslverr,
    // FIFO status (to BLACKBOX snapshot)
    output wire [15:0] fifo_stat           // [10:8] tx_level [7:4] rx_level [3] rx_full [2] rx_empty [1] tx_full [0] tx_empty
);
    wire [9:0]  paddr;
    wire [15:0] pwdata, prdata;
    wire psel, penable, pwrite, pready, pslverr;
    wire [19:0] psel_v;
    wire psel_cfg    = psel_v[1];
    wire psel_fifo   = psel_v[2];
    wire psel_iomap  = psel_v[3];
    wire psel_crc    = psel_v[7];
    wire psel_parity = psel_v[8];
    wire psel_imem   = psel_v[0];
    wire psel_pers   = psel_v[4];
    wire psel_crec   = psel_v[11];
    wire psel_err    = psel_v[9];   // added: ERR flags select (slot 9)
    wire [15:0] prd_cfg, prd_parity, prd_imem, prd_fifo, prd_iomap, prd_crc, prd_pers, prd_crec, prd_err;   // changed: added prd_err
    wire prdy_cfg, prdy_parity, prdy_imem, prdy_fifo, prdy_iomap, prdy_crc, prdy_pers, prdy_crec, prdy_err;  // changed: added prdy_err
    wire perr_cfg, perr_parity, perr_imem, perr_fifo, perr_iomap, perr_crc, perr_pers, perr_crec, perr_err;  // changed: added perr_err
    assign ext_paddr = paddr; assign ext_penable = penable; assign ext_pwrite = pwrite;
    assign ext_pwdata = pwdata; assign ext_psel = psel_v;

    // ------------------------------------------------------------------
    // Slot 0x040-0x07F: LOAD (0x040) + CFG+IRQ / SM regs (0x041-0x07F)
    // ------------------------------------------------------------------
    wire        sel_load     = (paddr == 10'h040);
    wire        psel_load    = psel_cfg & sel_load;
    wire        psel_cfg_blk = psel_cfg & ~sel_load;
    wire [15:0] prd_load, prd_cfg_blk;
    wire        prdy_load, prdy_cfg_blk, perr_load, perr_cfg_blk;
    wire        sm_run_en, sm_en_cfg;

    load_reg #(.REG_ADDR(10'h040)) u_load (
        .clk(clk), .rst_n(rst_n),
        .paddr(paddr), .psel(psel_load), .penable(penable), .pwrite(pwrite),
        .pwdata(pwdata), .prdata(prd_load), .pready(prdy_load), .pslverr(perr_load),
        .load_mode(load), .imem_we_en(), .sm_run_en(sm_run_en), .run_start_pulse(), .load_enter_pulse()
    );

    wire        tx_full, rx_empty, tx_over_set, rx_under_set;
    wire [2:0]  tx_level;
    wire [3:0]  rx_level;               // 0..8 (8 only in joined mode)
    wire [20:0] gpio_out, gpio_oe;

    cfg_irq_block #(.ADDR_W(10), .DATA_W(16)) u_cfg_irq (
        .clk(clk), .rst_n(rst_n), .ena(1'b1),
        .paddr(paddr), .psel(psel_cfg_blk), .penable(penable), .pwrite(pwrite),
        .pwdata(pwdata), .prdata(prd_cfg_blk), .pready(prdy_cfg_blk), .pslverr(perr_cfg_blk),
        .load_mode(load),
        .rx_full(sm_rx_full), .rx_empty(rx_empty),
        .tx_full(tx_full), .tx_empty(sm_tx_empty),
        .gpio_in_i(pins_in), .gpio_out_i(gpio_out), .gpio_oe_i(gpio_oe),
        .sm_irq_set(irq_set), .sm_irq_clr(irq_clr), .ext_irq_i({ext_irq[4:1], ext_irq[0] | err_irq}),   // ERR flags interrupt ORed into ext_irq[0]
        .irq_flags_o(irq_flags), .irq_out(irq_out),
        .sm_en_o(sm_en_cfg),
        .sm_restart_pulse_o(sm_restart),
        .clkdiv_restart_pulse_o(sm_clkdiv_restart),
        .sm_clkdiv_o(sm_clkdiv), .sm_execctrl_o(sm_execctrl),
        .sm_shiftctrl_o(sm_shiftctrl), .sm_pin0_o(sm_pin0), .sm_pin1_o(sm_pin1),
        .sm_instr_we_o(sm_instr_we), .sm_instr_wdata_o(sm_instr_wdata),
        .sm_instr_cur_i(sm_instr_cur),
        .sm_addr_i(fetch_addr),
        .sm_flevel_i({rx_level, tx_level}),             // [6:3] RX, [2:0] TX
        .sm_x_i(sm_x), .sm_y_i(sm_y), .sm_isr_i(sm_isr), .sm_osr_i(sm_osr),
        .sm_shiftcnt_i(sm_shiftcnt),
        .sm_stalled_delaying_i(sm_stalled_delaying),
        .sm_tx_over_set_i(tx_over_set), .sm_rx_under_set_i(rx_under_set)
    );

    assign sm_run   = sm_run_en & sm_en_cfg;
    assign prd_cfg  = sel_load ? prd_load  : prd_cfg_blk;
    assign prdy_cfg = sel_load ? prdy_load : prdy_cfg_blk;
    assign perr_cfg = sel_load ? perr_load : perr_cfg_blk;

    // ------------------------------------------------------------------
    // CRC (0x100-0x11F), slot 7
    // ------------------------------------------------------------------
    // One engine, two users. While the Ethernet path owns it, SM0's tap and IRQ CRC commands are ignored.
    // The host must still set CRC CTRL.TAP_EN = 1 and TAP_IGN_IN = 0 for either user.
    wire        c_vld   = eth_crc_own ? eth_tap_vld          : crc_tap_vld;
    wire [15:0] c_data  = eth_crc_own ? {8'h00, eth_tap_byte} : crc_tap_data;
    wire [4:0]  c_n     = eth_crc_own ? 5'd8                 : crc_tap_n;
    wire        c_lsb   = eth_crc_own | crc_tap_lsb;
    wire        c_out   = ~eth_crc_own & crc_tap_is_out;
    wire        c_init  = eth_crc_own ? eth_crc_init         : sm_crc_init;
    wire [1:0]  c_prof  = eth_crc_own ? 2'd3                 : sm_crc_prof;   // 3 = CRC-32
    wire        c_check = eth_crc_own ? eth_crc_check        : sm_crc_check;
    wire        c_send  = ~eth_crc_own & sm_crc_send;

    apb_crc #(.ADDR_W(10), .DATA_W(16)) u_crc (
        .clk(clk), .rst_n(rst_n),
        .paddr(paddr), .psel(psel_crc), .penable(penable), .pwrite(pwrite),
        .pwdata(pwdata), .prdata(prd_crc), .pready(prdy_crc), .pslverr(perr_crc),
        .tap_vld(c_vld), .tap_data(c_data), .tap_n(c_n),
        .tap_lsb(c_lsb), .tap_is_out(c_out),
        .sm_init(c_init), .sm_prof(c_prof), .sm_check(c_check), .sm_send(c_send),
        .result_o(crc_result), .busy_o(crc_busy),
        .crc_err_set(crc_err_set)
    );

    // ------------------------------------------------------------------
    // PARITY (0x120-0x12F), slot 8
    // ------------------------------------------------------------------
    apb_parity #(.ADDR_W(10), .DATA_W(16)) u_parity (
        .clk(clk), .rst_n(rst_n),
        .paddr(paddr), .psel(psel_parity), .penable(penable), .pwrite(pwrite),
        .pwdata(pwdata), .prdata(prd_parity), .pready(prdy_parity), .pslverr(perr_parity),
        .tap_vld(crc_tap_vld), .tap_data(crc_tap_data), .tap_n(crc_tap_n),
        .tap_lsb(crc_tap_lsb), .tap_is_out(crc_tap_is_out),
        .parity_err_set(parity_err_set), .parity_bit_o(parity_bit_o)
    );

    // ------------------------------------------------------------------
    // added: ERR flags instance at 0x130-0x13F (slot 9); parity -> bit 0, crc -> bit 1
    err_flags_apb_slave #(.BASE_ADDR_PREFIX(6'h13)) u_err (
        .PCLK(clk), .PRESETn(rst_n), .ena_i(1'b1), .clear_i(err_clear),
        .PSEL(psel_err), .PENABLE(penable), .PWRITE(pwrite), .PADDR(paddr), .PWDATA(pwdata),
        .PRDATA(prd_err), .PREADY(prdy_err), .PSLVERR(perr_err),
        .parity_err_i(parity_err_set | ph_parity_err),
        .crc_err_i(crc_err_set & ~eth_crc_check),               // a bad Ethernet frame is bit 14, not bit 1
        .nack_err_i(err_ext[2]), .timeout_err_i(err_ext[3]), .framing_err_i(err_ext[4]),
        .stuffing_err_i(err_ext[5]), .watch_timing_err_i(err_ext[6]), .dpll_unlock_err_i(err_ext[7]),
        .rx_fifo_ovf_i(err_ext[8]), .tx_fifo_unf_i(err_ext[9]), .addr_arb_err_i(err_ext[10]),
        .usb_stuff_err_i(usb_stuff_err), .usb_pid_err_i(usb_pid_err), .usb_crc_err_i(usb_crc_err),
        .eth_crc_err_i(eth_crc_err), .eth_drop_err_i(eth_drop_err),
        .err_irq_o(err_irq), .bb_trig_o(err_bb_trig), .bb_err_vec_o(err_bb_vec)
    );

    // ------------------------------------------------------------------
    // APB Master + Interconnect
    // ------------------------------------------------------------------
    apb_master #(.ADDR_WIDTH(10), .DATA_WIDTH(16)) u_m (
        .clk(clk), .rst_n(rst_n),
        .i2c_valid(req_valid), .apb_ready(req_ready), .i2c_write(req_wr),
        .i2c_addr(req_addr), .i2c_data_in(req_wdata),
        .apb_transc_valid(rsp_valid), .apb_transc_rdata_valid(rsp_rdata),
        .apb_transc_err(rsp_err),
        .paddr(paddr), .psel(psel), .penable(penable), .pwrite(pwrite), .pwdata(pwdata),
        .prdata(prdata), .pready(pready), .pslverr(pslverr)
    );

    // Per-slot return buses: in-subsystem blocks drive slots 0-4, 7, 8, 9, 11; everything else comes from ext_*.
    wire [20*16-1:0] x_prdata;
    wire [19:0]      x_pready, x_pslverr;
    genvar gi;
    generate for (gi = 0; gi < 20; gi = gi + 1) begin : g_x
        if (gi==0) begin : s0 assign x_prdata[gi*16 +: 16]=prd_imem;   assign x_pready[gi]=prdy_imem;   assign x_pslverr[gi]=perr_imem;   end
        else if (gi==1) begin : s1 assign x_prdata[gi*16 +: 16]=prd_cfg;    assign x_pready[gi]=prdy_cfg;    assign x_pslverr[gi]=perr_cfg;    end
        else if (gi==2) begin : s2 assign x_prdata[gi*16 +: 16]=prd_fifo;   assign x_pready[gi]=prdy_fifo;   assign x_pslverr[gi]=perr_fifo;   end
        else if (gi==3) begin : s3 assign x_prdata[gi*16 +: 16]=prd_iomap;  assign x_pready[gi]=prdy_iomap;  assign x_pslverr[gi]=perr_iomap;  end
        else if (gi==7) begin : s7 assign x_prdata[gi*16 +: 16]=prd_crc;    assign x_pready[gi]=prdy_crc;    assign x_pslverr[gi]=perr_crc;    end
        else if (gi==8) begin : s8 assign x_prdata[gi*16 +: 16]=prd_parity; assign x_pready[gi]=prdy_parity; assign x_pslverr[gi]=perr_parity; end
        else if (gi==9) begin : s9 assign x_prdata[gi*16 +: 16]=prd_err;    assign x_pready[gi]=prdy_err;    assign x_pslverr[gi]=perr_err;    end   // added: ERR flags return path
        else if (gi==4) begin : s4 assign x_prdata[gi*16 +: 16]=prd_pers;   assign x_pready[gi]=prdy_pers;   assign x_pslverr[gi]=perr_pers;   end
        else if (gi==11) begin : s11 assign x_prdata[gi*16 +: 16]=prd_crec; assign x_pready[gi]=prdy_crec;   assign x_pslverr[gi]=perr_crec;   end
        else begin : sx assign x_prdata[gi*16 +: 16]=ext_prdata[gi*16 +: 16]; assign x_pready[gi]=ext_pready[gi]; assign x_pslverr[gi]=ext_pslverr[gi]; end
    end endgenerate

    // Run-mode write gate (LOAD = 0): the host may write only LOAD (0x040), the IRQ flag clear
    // register (0x043), the TX FIFO window (0x080-0x08F) and SM_DEBUG (0x0E0-0x0FF). Any other write is stopped before it
    // reaches a slave (no register changes) and answered with PSLVERR. Reads are never blocked.
    // Load mode (LOAD = 1, also the reset state) leaves the whole bus writable.
    // Also allowed in run mode: ERR_FLAGS STATUS W1C (0x130), BLACKBOX CTRL re-arm (0x240) and TOP_CTRL
    // BUS_ERR (0x0B7), so errors can be acknowledged and the capture re-armed without stopping the SM,
    // and IRQ_FORCE (0x044), so the host can wake a program sleeping in WAIT IRQ (I2C_TARGET persona).
    // The three blocks added for JS Version 6 that must be served while SM0 runs: the whole USB window (0x160-0x17F:
    // endpoint data and ready flags), ETH_STAT W1C (0x181) and TRIG CTRL (0x1C0: arm / abort).
    // F-SOC-5: also the protocol helper CMD (0x0C1) and CLEAR (0x0C3), so the host can fire the START / STOP
    // generator and clear its sticky status while SM0 runs.
    wire blocked = psel & pwrite & ~load & (paddr != 10'h040) & (paddr != 10'h043) & (paddr[9:4] != 6'h08) & (paddr[9:5] != 5'h07)
                 & (paddr != 10'h130) & (paddr != 10'h240) & (paddr != 10'h0B7) & (paddr != 10'h044)
                 & (paddr[9:5] != 5'h0B) & (paddr != 10'h181) & (paddr != 10'h1C0)
                 & (paddr != 10'h0C1) & (paddr != 10'h0C3);   // F-SOC-5: helper CMD (gen_go / abort / release) and CLEAR
    assign bus_blocked = blocked;
    wire [15:0] prdata_ic;
    wire        pready_ic, pslverr_ic;

    apb_interconnect #(.NS(20)) u_x (
        .paddr(paddr), .psel(psel & ~blocked), .psel_o(psel_v),
        .prdata_i(x_prdata), .pready_i(x_pready), .pslverr_i(x_pslverr),
        .prdata(prdata_ic), .pready(pready_ic), .pslverr(pslverr_ic)
    );
    assign prdata  = blocked ? 16'h0000 : prdata_ic;
    assign pready  = blocked ? 1'b1     : pready_ic;
    assign pslverr = blocked ? 1'b1     : pslverr_ic;

    // ------------------------------------------------------------------
    // IMEM (0x000-0x03F), slot 0
    // ------------------------------------------------------------------
    // The Persona ROM loader shares the IMEM write port (F-INT-1): while the loader owns IMEM
    // (loader_active, load mode only) its 1-clock write strobes are presented to apb_imem as APB
    // ACCESS-phase writes, and host accesses to slot 0 are refused with PSLVERR (no side effect).
    wire        ldr_active, ldr_we;
    wire [4:0]  ldr_addr;
    wire [15:0] ldr_data;
    wire        imem_psel    = ldr_active ? ldr_we : psel_imem;
    wire        imem_penable = ldr_active ? ldr_we : penable;
    wire        imem_pwrite  = ldr_active ? 1'b1   : pwrite;
    wire [9:0]  imem_paddr   = ldr_active ? {5'd0, ldr_addr} : paddr;
    wire [15:0] imem_pwdata  = ldr_active ? ldr_data : pwdata;
    wire [15:0] prd_imem_raw;
    wire        prdy_imem_raw, perr_imem_raw;
    assign prd_imem  = ldr_active ? 16'h0000 : prd_imem_raw;
    assign prdy_imem = ldr_active ? 1'b1     : prdy_imem_raw;
    assign perr_imem = ldr_active ? (psel_imem & penable) : perr_imem_raw;

    apb_imem #(.ADDR_WIDTH(5), .DATA_WIDTH(16), .MEM_DEPTH(32), .WIN_BITS(6)) u_imem (
        .PCLK(clk), .PRESETn(rst_n), .PSEL(imem_psel),
        .PENABLE(imem_penable), .PWRITE(imem_pwrite), .PADDR(imem_paddr), .PWDATA(imem_pwdata),
        .PRDATA(prd_imem_raw), .PREADY(prdy_imem_raw), .PSLVERR(perr_imem_raw),
        .load_mode(load), .fetch_addr(fetch_addr), .instruction_out(fetch_data)
    );

    // ------------------------------------------------------------------
    // PERSONA ROM + IMEM loader (0x0A0-0x0AF), slot 4   (F-INT-1)
    // ------------------------------------------------------------------
    persona_rom #(.ADDR_W(10), .DATA_W(16)) u_persona (
        .clk(clk), .rst_n(rst_n), .load_mode(load),
        .paddr(paddr), .psel(psel_pers), .penable(penable), .pwrite(pwrite), .pwdata(pwdata),
        .prdata(prd_pers), .pready(prdy_pers), .pslverr(perr_pers),
        .loader_active(ldr_active), .imem_wr_en(ldr_we), .imem_wr_addr(ldr_addr),
        .imem_wr_data(ldr_data), .load_done_pulse(persona_done)
    );

    // ------------------------------------------------------------------
    // CLOCK RECOVERY registers + DPLL (0x150-0x15F), slot 11   (F-CR-6, F-INT-1)
    // ------------------------------------------------------------------
    apb_clk_rec u_clk_rec (
        .clk(clk), .rst_n(rst_n),
        .paddr(paddr), .psel(psel_crec), .penable(penable), .pwrite(pwrite), .pwdata(pwdata),
        .prdata(prd_crec), .pready(prdy_crec), .pslverr(perr_crec),
        .rx(crec_rx), .idle_i(crec_idle),
        .rec_data(crec_data), .rec_valid(crec_valid), .rec_edge(crec_edge),
        .rec_locked(), .rec_unlock(crec_unlock)
    );

    // ------------------------------------------------------------------
    // FIFO bank (0x080 TX push / 0x084 CTRL / 0x088 RX pop / 0x08C STAT), slot 2
    // ------------------------------------------------------------------
    // [15:11] 0, [10:8] tx_level, [7:4] rx_level, [3] rx_full, [2] rx_empty, [1] tx_full, [0] tx_empty
    assign fifo_stat = {5'd0, tx_level, rx_level, sm_rx_full, rx_empty, tx_full, sm_tx_empty};
    apb_fifo_bank_v6 #(.LOCK_CTRL(1)) u_fifo (
        .clk(clk), .rst_n(rst_n), .load_mode(load), .paddr(paddr), .psel(psel_fifo),
        .penable(penable), .pwrite(pwrite), .pwdata(pwdata),
        .prdata(prd_fifo), .pready(prdy_fifo), .pslverr(perr_fifo),
        .sm_tx_pop(sm_tx_pop), .sm_tx_data(sm_tx_data), .sm_tx_empty(sm_tx_empty),
        .sm_rx_push(sm_rx_push), .sm_rx_data(sm_rx_data), .sm_rx_full(sm_rx_full),
        .usb_mon_vld(usb_mon_vld), .usb_mon_byte(usb_mon_byte), .usb_mon_end(usb_mon_end),
        .eth_rx_vld(eth_rx_vld), .eth_rx_byte(eth_rx_byte), .eth_rx_sof(eth_rx_sof), .eth_rx_eof(eth_rx_eof),
        .tx_full(tx_full), .rx_empty(rx_empty),
        .tx_level(tx_level), .rx_level(rx_level),
        .tx_over_set(tx_over_set), .rx_under_set(rx_under_set),
        .eth_drop_err_o(eth_drop_err), .usb_ovf_err_o(usb_fifo_ovf)
    );

    // ------------------------------------------------------------------
    // IO map (0x090-0x09D PINMAP, 0x09E OWNER), slot 3
    // ------------------------------------------------------------------
    io_map #(
        .N_IN(7), .N_OUT(7), .N_BIDIR(7), .NUM_PINS(21),
        .ADDR_W(10), .DATA_W(16), .PINMAP_BASE(10'h090), .LOCK_IO(1)
    ) u_iomap (
        .clk(clk), .rst_n(rst_n), .paddr(paddr), .psel(psel_iomap),
        .penable(penable), .pwrite(pwrite), .pwdata(pwdata),
        .prdata(prd_iomap), .pready(prdy_iomap), .pslverr(perr_iomap),
        .load_mode(load),
        .sm_pins_out(sm_pins_out), .sm_pins_dir(sm_pins_dir),
        .usb_dp(usb_dp), .usb_dm(usb_dm), .usb_oe(usb_oe), .rmii_rx(rmii_rx),
        .pad_in_i(pad_in), .pad_out_o(pad_out),
        .pad_io_in(pad_io_in), .pad_io_out(pad_io_out), .pad_io_oe(pad_io_oe),
        .pins_in(pins_in), .gpio_out(gpio_out), .gpio_oe(gpio_oe),
        .probe_sel(probe_sel), .probe_in(probe_in)   // added: PROBE mux
    );
endmodule
