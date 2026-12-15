// protocol_helper_top: APB3 slave + START/STOP frame table (gen/detect)
//                      + parity slot + bit stuffing / NRZI line codec
//
// APB: 16-bit data, 10-bit WORD address = {block[4:0], offset[4:0]}.
//      The block answers when PADDR[9:5] == BLOCK_SEL (parameter) and uses
//      PADDR[4:0] as the register offset inside its 32-word aperture.
//
// Register map (word offsets)
//   0x00 CTRL     [0] tx_en [1] rx_en [2] tx_dir [3] stuff_bypass
//                 [5:4] data_mode (0 off, 1 drive A, 2 drive A and ~A on B)
//                 [6] t_flag (TX T-bit flag, 1 = continue)
//   0x01 CMD (W)  [0] parity frame_start  [1] gen_go  [3:2] gen_ev
//                 [4] gen_abort  [5] gen_release           (self-clearing pulses)
//   0x02 STATUS   [0] gen_busy [1] gen_done* [5:2] det_hit[3:0]* [6] stuff_err*
//                 [7] parity_err* [8] t_end* [9] tx_stuff (live)     (* sticky)
//   0x03 CLEAR(W) write 1 to clear sticky bits, same positions as STATUS
//   0x04 DET_EN   [3:0]
//   0x05..0x08 LEN0..LEN3   [1:0] frames-1 of event 0..3
//   0x09 PAR_CFG  [1:0] mode (0 off,1 parity,2 T-bit flag) [5:2] nbits-1 [6] odd
//   0x0A CODEC    [0] stuff_en [1] stuff_any [5:2] stuff_run [6] nrzi_en
//                 [7] nrzi_tog1 [8] idle_lvl
//   0x10..0x1F    frame table, index = {event[1:0], frame[1:0]}
//                 [8] wait [7:4] dwell-1 [3:2] mask [1:0] value ({A,B})
module protocol_helper_top #(
    parameter [4:0] BLOCK_SEL = 5'd6     // PADDR[9:5] value that selects this block
) (
    input  wire        clk,
    input  wire        rst,            // active low

    // APB3 slave
    input  wire        psel,
    input  wire        penable,
    input  wire        pwrite,
    input  wire [9:0]  paddr,        // word address: {block[4:0], offset[4:0]}
    input  wire [15:0] pwdata,
    output reg  [15:0] prdata,
    output wire        pready,
    output wire        pslverr,

    // timing
    input  wire        tick,           // end of a TX bit time / generator tick
    input  wire        rx_tick,        // RX sample strobe (clock recovery)
    input  wire        rx_gate,        // 1 = packet active (chip-level SOP/EOP gate); tie 1 if unused.
                                       // While 0 the NRZI decoder and unstuffer are held in their idle state.

    // A/B pins (ab_s must already be synchronised by the IO map)
    input  wire [1:0]  ab_s,
    output wire [1:0]  ab_o,
    output wire [1:0]  ab_oe,

    // SM0 data path
    input  wire        tx_osr_bit,     // next bit from OSR
    input  wire [15:0] tx_word,        // OSR word (TX parity, sampled at frame_start)
    input  wire [15:0] rx_word,        // ISR word (RX parity, sampled at the slot)
    output wire        tx_stall_o,     // hold OSR (parity slot or stuff bit)
    output wire        tx_lvl_o,       // coded TX level (for data_mode 0 / SM0 pin path)
    output wire        rx_bit_o,       // data bit for ISR
    output wire        rx_vld_o,       // 1-clk pulse: shift rx_bit_o into ISR

    // parity_unit hookup (parity_unit lives in the error unit)
    output wire [15:0] pu_data,
    output wire [15:0] pu_mask,
    output wire        pu_odd,
    output wire        pu_check_en,
    output wire        pu_rx_parity,
    input  wire        pu_parity_bit,
    input  wire        pu_parity_err,

    // events and errors (to ERR flags / IRQ / SM0 wake)
    output wire [3:0]  det_hit_o,
    output wire        err_stuff_o,
    output wire        err_parity_o,
    output wire        t_end_o
);
    // ------------------------------------------------------------------
    // APB decode
    // ------------------------------------------------------------------
    wire       sel      = psel & (paddr[9:5] == BLOCK_SEL);
    wire [4:0] off      = paddr[4:0];
    wire acc    = sel & penable;
    wire wr     = acc & pwrite;
    wire is_tbl = off[4];
    wire reg_ok = (off[3:0] <= 4'd10);

    assign pready  = 1'b1;
    assign pslverr = acc & ~is_tbl & ~reg_ok;

    wire cmd_wr   = wr & (off == 5'd1);
    wire clr_wr   = wr & (off == 5'd3);
    wire len_wr   = wr & (off >= 5'd5) & (off <= 5'd8);
    wire tbl_wr   = wr & is_tbl;

    wire       cmd_frame_start = cmd_wr & pwdata[0];
    wire       gen_go          = cmd_wr & pwdata[1];
    wire [1:0] gen_ev          = pwdata[3:2];
    wire       gen_abort       = cmd_wr & pwdata[4];
    wire       gen_release     = cmd_wr & pwdata[5];
    wire [3:0] det_clr         = clr_wr ? pwdata[5:2] : 4'd0;

    // ------------------------------------------------------------------
    // Config registers
    // ------------------------------------------------------------------
    reg [6:0] ctrl;
    reg [3:0] det_en;
    reg [1:0] par_mode;
    reg [3:0] par_nbits_m1;
    reg       par_odd;
    reg       stuff_en, stuff_any, nrzi_en, nrzi_tog1, idle_lvl;
    reg [3:0] stuff_run;

    wire       tx_en     = ctrl[0];
    wire       rx_en     = ctrl[1];
    wire       tx_dir    = ctrl[2];
    wire       bypass    = ctrl[3];
    wire [1:0] data_mode = ctrl[5:4];
    wire       t_flag    = ctrl[6];

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            ctrl <= 7'd0; det_en <= 4'd0;
            par_mode <= 2'd0; par_nbits_m1 <= 4'd7; par_odd <= 1'b0;
            stuff_en <= 1'b0; stuff_any <= 1'b0; stuff_run <= 4'd6;
            nrzi_en <= 1'b0; nrzi_tog1 <= 1'b0; idle_lvl <= 1'b1;
        end else if (wr && !is_tbl) begin
            case (off[3:0])
                4'd0:  ctrl   <= pwdata[6:0];
                4'd4:  det_en <= pwdata[3:0];
                4'd9:  begin
                    par_mode     <= pwdata[1:0];
                    par_nbits_m1 <= pwdata[5:2];
                    par_odd      <= pwdata[6];
                end
                4'd10: begin
                    stuff_en  <= pwdata[0];
                    stuff_any <= pwdata[1];
                    stuff_run <= pwdata[5:2];
                    nrzi_en   <= pwdata[6];
                    nrzi_tog1 <= pwdata[7];
                    idle_lvl  <= pwdata[8];
                end
                default: ;
            endcase
        end
    end

    // ------------------------------------------------------------------
    // START/STOP table, generator, detector
    // ------------------------------------------------------------------
    wire [3:0] det_sticky;
    wire       gen_busy, gen_done;
    wire [1:0] gen_ab, gen_oe;
    wire [8:0] rd_data;
    wire [7:0] len_all;

    protocol_helper u_tbl (
        .clk(clk), .rst(rst), .tick(tick), .ab_s(ab_s),
        .wr_en(tbl_wr), .wr_idx(off[3:0]), .wr_data(pwdata[8:0]),
        .len_wr_en(len_wr), .len_ev(off[1:0] - 2'd1), .len_data(pwdata[1:0]),
        .rd_idx(off[3:0]), .rd_data(rd_data), .len_all(len_all),
        .det_en(det_en), .det_clr(det_clr),
        .det_hit(det_hit_o), .det_sticky(det_sticky),
        .gen_go(gen_go), .gen_ev(gen_ev), .gen_abort(gen_abort),
        .gen_release(gen_release),
        .gen_busy(gen_busy), .gen_done(gen_done),
        .gen_ab_o(gen_ab), .gen_oe_o(gen_oe));

    // ------------------------------------------------------------------
    // Parity slot + line codec
    // ------------------------------------------------------------------
    wire ps_slot, ps_stall, ps_slot_bit, ps_sel_rx;
    wire cod_stall, cod_stuff, cod_data_tick;
    wire rx_bit_raw, rx_vld_raw;

    wire ps_tick = tx_dir ? cod_data_tick : rx_vld_raw;

    parity_slot u_ps (
        .clk(clk), .rst(rst),
        .cfg_mode(par_mode), .cfg_nbits_m1(par_nbits_m1), .cfg_odd(par_odd),
        .tx_dir(tx_dir), .frame_start(cmd_frame_start), .bit_tick(ps_tick),
        .rx_bit(rx_bit_raw), .t_flag_in(t_flag),
        .parity_bit(pu_parity_bit), .parity_err(pu_parity_err),
        .pu_check_en(pu_check_en), .pu_odd(pu_odd), .pu_mask(pu_mask),
        .pu_rx_parity(pu_rx_parity), .pu_sel_rx(ps_sel_rx),
        .slot_o(ps_slot), .stall_o(ps_stall), .slot_bit_o(ps_slot_bit),
        .rx_err_o(err_parity_o), .t_end_o(t_end_o));

    assign pu_data = ps_sel_rx ? rx_word : tx_word;

    wire tx_bit_in = (ps_slot & tx_dir) ? ps_slot_bit : tx_osr_bit;

    line_codec u_cod (
        .clk(clk), .rst(rst),
        .stuff_en(stuff_en), .stuff_any(stuff_any), .stuff_run(stuff_run),
        .nrzi_en(nrzi_en), .nrzi_tog1(nrzi_tog1), .idle_lvl(idle_lvl),
        .bypass(bypass),
        .tx_en(tx_en), .tick(tick), .tx_bit_in(tx_bit_in),
        .tx_stall_o(cod_stall), .tx_stuff_o(cod_stuff),
        .tx_data_tick(cod_data_tick), .tx_lvl_o(tx_lvl_o),
        .rx_en(rx_en & rx_gate), .rx_tick(rx_tick), .rx_lvl(ab_s[1]),
        .rx_bit_o(rx_bit_raw), .rx_vld_o(rx_vld_raw),
        .rx_drop_o(), .rx_stuff_err_o(err_stuff_o));

    assign tx_stall_o = ps_stall | cod_stall;
    assign rx_bit_o   = rx_bit_raw;
    assign rx_vld_o   = rx_vld_raw & ~(ps_slot & ~tx_dir);   // slot bit is not data

    // ------------------------------------------------------------------
    // Pin mux: generator (events) has priority per pin over the data path
    // ------------------------------------------------------------------
    wire [1:0] dat_o  = (data_mode == 2'd2) ? {tx_lvl_o, ~tx_lvl_o} : {tx_lvl_o, 1'b0};
    wire [1:0] dat_oe = (!tx_en || data_mode == 2'd0) ? 2'b00 :
                        (data_mode == 2'd2)           ? 2'b11 : 2'b10;

    assign ab_oe   = gen_oe | dat_oe;
    assign ab_o[1] = gen_oe[1] ? gen_ab[1] : dat_o[1];
    assign ab_o[0] = gen_oe[0] ? gen_ab[0] : dat_o[0];

    // ------------------------------------------------------------------
    // Sticky status
    // ------------------------------------------------------------------
    reg st_done, st_sterr, st_perr, st_tend;

    always @(posedge clk or negedge rst) begin
        if (!rst) begin
            st_done <= 1'b0; st_sterr <= 1'b0; st_perr <= 1'b0; st_tend <= 1'b0;
        end else begin
            if (clr_wr) begin
                if (pwdata[1]) st_done  <= 1'b0;
                if (pwdata[6]) st_sterr <= 1'b0;
                if (pwdata[7]) st_perr  <= 1'b0;
                if (pwdata[8]) st_tend  <= 1'b0;
            end
            if (gen_done)     st_done  <= 1'b1;
            if (err_stuff_o)  st_sterr <= 1'b1;
            if (err_parity_o) st_perr  <= 1'b1;
            if (t_end_o)      st_tend  <= 1'b1;
        end
    end

    wire [15:0] status = {6'd0, cod_stuff, st_tend, st_perr, st_sterr,
                          det_sticky, st_done, gen_busy};

    // ------------------------------------------------------------------
    // APB read mux (combinational)
    // ------------------------------------------------------------------
    always @* begin
        prdata = 16'd0;
        if (is_tbl) begin
            prdata = {7'd0, rd_data};
        end else begin
            case (off[3:0])
                4'd0:  prdata = {9'd0, ctrl};
                4'd2:  prdata = status;
                4'd4:  prdata = {12'd0, det_en};
                4'd5:  prdata = {14'd0, len_all[1:0]};
                4'd6:  prdata = {14'd0, len_all[3:2]};
                4'd7:  prdata = {14'd0, len_all[5:4]};
                4'd8:  prdata = {14'd0, len_all[7:6]};
                4'd9:  prdata = {9'd0, par_odd, par_nbits_m1, par_mode};
                4'd10: prdata = {7'd0, idle_lvl, nrzi_tog1, nrzi_en,
                                 stuff_run, stuff_any, stuff_en};
                default: prdata = 16'd0;
            endcase
        end
    end
endmodule
