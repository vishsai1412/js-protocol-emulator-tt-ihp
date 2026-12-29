// gremlin.v - GREMLIN stress & margin-test block: APB slave for window 0x080-0x0BF (10-bit word address, 16-bit data).
//   0x080 PRBS    0x090 SWEEP    0x0A0 CHAOS    0x0B0 WATCH   (16 regs each; anything outside the window -> PSLVERR)
// Zero wait states. See GREMLIN_README.md for the register map and the integration contract.
`default_nettype none
module gremlin #(parameter NPINS = 21, parameter [3:0] SLOT = 4'hC)(   // NPINS = logical pins 0-20; SLOT = paddr[9:6] of the window (12 -> 0x300-0x33F)
    input  wire        clk, rst_n,
    // APB slave (from apb_interconnect psel_gremlin)
    input  wire [9:0]  paddr,
    input  wire        psel, penable, pwrite,
    input  wire [15:0] pwdata,
    output wire [15:0] prdata,
    output wire        pready,
    output wire        pslverr,
    // from IO map (logical pins, already synchronised) and from the ERR flags unit
    input  wire [NPINS-1:0] pins_in,
    input  wire        ext_err_pulse,
    // TRIGGER+INJECT (slot 19) one-shot -> CHAOS; tie 1'b0 if the trigger block is not built
    input  wire        chaos_fire,
    output wire        chaos_fire_taken,
    // to IO map: PRBS transmit pin (out = drv_val, oe = 1 while drv_en)
    output wire        drv_en,
    output wire [4:0]  drv_sel,
    output wire        drv_val,
    // CHAOS pin fault (kind 0 invert, 1 stuck-0, 2 stuck-1, 3 release; side 0 = pad output path, 1 = input path)
    output wire        chaos_pin_active,
    output wire [4:0]  chaos_pin_sel,
    output wire [1:0]  chaos_pin_kind,
    output wire        chaos_pin_side,
    // CHAOS data faults for FIFO / SM / CRC owners
    output wire        chaos_event,
    output wire [15:0] chaos_flip_mask,
    output wire [3:0]  chaos_tgt_event,   // {crc, sm, rx fifo, tx fifo}
    // SWEEP clkdiv override for the single SM (SM0)
    output wire        sweep_clkdiv_en,
    output wire [15:0] sweep_clkdiv_val,
    // interrupts (1-cycle pulses -> irq_set)
    output wire        irq_sweep_done,   // not connected at chip level (only 4 IRQ flags, shared with the SM): poll SWEEP/WATCH status
    output wire        irq_watch_viol
);
    wire acc    = psel & penable;
    wire in_win = (paddr[9:6] == SLOT);
    wire [1:0] blk = paddr[5:4];
    wire [3:0] a   = paddr[3:0];
    wire acc_p = acc & in_win & (blk == 2'd0);
    wire acc_s = acc & in_win & (blk == 2'd1);
    wire acc_c = acc & in_win & (blk == 2'd2);
    wire acc_w = acc & in_win & (blk == 2'd3);

    wire [15:0] rd_p, rd_s, rd_c, rd_w; wire bad_p, bad_s, bad_c, bad_w;
    wire chk_err, chk_locked, div_ovr_en, resync, viol;
    wire [15:0] div_ovr;

    gremlin_prbs #(.NPINS(NPINS)) u_prbs (.clk(clk), .rst_n(rst_n), .acc(acc_p), .pwrite(pwrite), .addr(a),
        .wdata(pwdata), .rdata(rd_p), .bad(bad_p), .pins_in(pins_in),
        .div_ovr_en(div_ovr_en), .div_ovr(div_ovr), .resync_req(resync),
        .chk_err_pulse(chk_err), .chk_locked(chk_locked),
        .drv_en(drv_en), .drv_sel(drv_sel), .drv_val(drv_val));

    gremlin_sweep u_sweep (.clk(clk), .rst_n(rst_n), .acc(acc_s), .pwrite(pwrite), .addr(a),
        .wdata(pwdata), .rdata(rd_s), .bad(bad_s),
        .chk_err_pulse(chk_err), .chk_locked(chk_locked), .ext_err_pulse(ext_err_pulse), .watch_viol_pulse(viol),
        .prbs_div_ovr_en(div_ovr_en), .prbs_div_ovr(div_ovr), .prbs_resync(resync),
        .clkdiv_ovr_en(sweep_clkdiv_en), .clkdiv_ovr_val(sweep_clkdiv_val),
        .done_pulse(irq_sweep_done));

    gremlin_chaos u_chaos (.clk(clk), .rst_n(rst_n), .acc(acc_c), .pwrite(pwrite), .addr(a),
        .wdata(pwdata), .rdata(rd_c), .bad(bad_c), .fire(chaos_fire), .chaos_fire_taken(chaos_fire_taken),
        .chaos_pin_active(chaos_pin_active), .chaos_pin_sel(chaos_pin_sel), .chaos_pin_kind(chaos_pin_kind),
        .chaos_pin_side(chaos_pin_side), .chaos_event(chaos_event), .chaos_flip_mask(chaos_flip_mask),
        .chaos_tgt_event(chaos_tgt_event));

    gremlin_watch #(.NPINS(NPINS)) u_watch (.clk(clk), .rst_n(rst_n), .acc(acc_w), .pwrite(pwrite), .addr(a),
        .wdata(pwdata), .rdata(rd_w), .bad(bad_w), .pins_in(pins_in), .viol_pulse(viol));

    assign irq_watch_viol = viol;
    assign prdata  = (psel & in_win) ? ((blk == 2'd0) ? rd_p : (blk == 2'd1) ? rd_s : (blk == 2'd2) ? rd_c : rd_w) : 16'd0;
    assign pready  = 1'b1;
    assign pslverr = (acc & ~in_win) | bad_p | bad_s | bad_c | bad_w;
endmodule
