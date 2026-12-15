`timescale 1ns/1ps
`default_nettype none

// ============================================================================
// sm_debug.v - APB-controlled Debug Unit for SM0 (JS Version 5, 16-bit APB)
//              Halt, Step, 2x BP, EXEC, Register Peek, 16-entry TRACE-PC ring buffer
//
// Bus: 10-bit word address, 16-bit data, zero wait states. Window 0x0E0-0x0FF
//      (interconnect slot 6, paddr[9:5] == BLOCK_SEL); offset = paddr[4:0].
//      0x0FF (offset 0x1F) is the I2C PAGE register and never reaches this block.
//
//   Off  Name        Acc   Bits
//   0x00 CTRL        RW    [0] HALT (W1P)  [1] RESUME (W1P)  [2] STEP (W1P)  [4] TRACE_CLR (W1P)
//                          [3] TRACE_EN (RW, reset 1)  [5] HALT_ON_ERR (RW)  [6] IRQ_EN (RW)
//   0x01 STATUS      R/W1C [0] halted  [1] step_active  [2] stalled  [3] delaying          (RO)
//                          [4] cause_host [5] cause_bp0 [6] cause_bp1 [7] cause_step [8] cause_err (W1C)
//                          [9] load_mode  [10] exec_busy                                    (RO)
//   0x02 BP0         RW    [4:0] addr  [15] en
//   0x03 BP1         RW    [4:0] addr  [15] en
//   0x04 EXEC        RW    write: inject this 16-bit instruction (only while halted, run mode,
//                          no step in progress; else PSLVERR). read: last injected instruction
//   0x05 PC          RO    [4:0]
//   0x06 INSTR       RO    [15:0] instruction being decoded
//   0x07 X           RO    0x08 Y  RO    0x09 ISR  RO    0x0A OSR  RO
//   0x0B SHIFTCNT    RO    [4:0] ISR count  [9:5] OSR count
//   0x0C TRACE_STAT  RW    read : [4:0] count  [11:8] wr_ptr  [12] wrapped  [13] blackbox_freeze
//                          write: [15] REWIND (rd_ptr = oldest entry), else rd_ptr = [3:0]
//   0x0D TRACE_DATA  RO    [4:0] pc  [11:8] rd_ptr of this entry  [15] valid (count != 0)
//                          a read advances rd_ptr by one
//   0x0E-0x1E reserved: PSLVERR
// PSLVERR: reserved offset, write to RO register, illegal EXEC, RESUME/STEP in load mode.
// ============================================================================
module sm_debug #(
    parameter [4:0] BLOCK_SEL   = 5'd7,   // paddr[9:5] slot for SM_DEBUG (0x0E0)
    parameter       TRACE_DEPTH = 16,
    parameter       TRACE_AW    = 4       // log2(TRACE_DEPTH)
) (
    input  wire              clk,
    input  wire              rst_n,

    // ---- APB Slave Interface (10-bit word addr, 16-bit data) ---------------
    input  wire [9:0]        paddr,
    input  wire              psel,
    input  wire              penable,
    input  wire              pwrite,
    input  wire [15:0]       pwdata,
    output reg  [15:0]       prdata,
    output wire              pready,
    output wire              pslverr,

    // ---- System / Inter-block Control --------------------------------------
    input  wire              load_mode,        // from load_reg (1=load, 0=run)
    input  wire              sm_run_in,        // sm_en & sm_run_en from apb_subsys
    output wire              sm_en_out,        // gated enable to machine.v (.en)
    input  wire              err_trigger,      // from ERR_FLAGS (optional halt-on-err)
    input  wire              blackbox_freeze,  // from BLACKBOX (freezes TRACE-PC)
    output wire              dbg_irq,          // to CFG+IRQ when a halt cause is latched & IRQ_EN

    // ---- SM0 Execution & EXEC Injection ------------------------------------
    input  wire              sm_instr_done,    // pulse from machine.v
    output reg               dbg_exec_vld,     // 1-cycle pulse to machine.v (.exec_vld)
    output reg  [15:0]       dbg_exec_data,    // injected instr to machine.v (.exec_data)

    // ---- SM0 Register Peek Taps --------------------------------------------
    input  wire [4:0]        sm_pc,
    input  wire [15:0]       sm_instr_cur,
    input  wire [15:0]       sm_x,
    input  wire [15:0]       sm_y,
    input  wire [15:0]       sm_isr,
    input  wire [15:0]       sm_osr,
    input  wire [9:0]        sm_shiftcnt,
    input  wire [1:0]        sm_stalled_delaying // {dbg_delaying, dbg_stalled}
);

    // ------------------------------------------------------------------------
    // Register offsets
    // ------------------------------------------------------------------------
    localparam [4:0] REG_CTRL       = 5'h00;
    localparam [4:0] REG_STATUS     = 5'h01;
    localparam [4:0] REG_BP0        = 5'h02;
    localparam [4:0] REG_BP1        = 5'h03;
    localparam [4:0] REG_EXEC       = 5'h04;
    localparam [4:0] REG_PC         = 5'h05;
    localparam [4:0] REG_INSTR      = 5'h06;
    localparam [4:0] REG_X          = 5'h07;
    localparam [4:0] REG_Y          = 5'h08;
    localparam [4:0] REG_ISR        = 5'h09;
    localparam [4:0] REG_OSR        = 5'h0A;
    localparam [4:0] REG_SHIFTCNT   = 5'h0B;
    localparam [4:0] REG_TRACE_STAT = 5'h0C;
    localparam [4:0] REG_TRACE_DATA = 5'h0D;

    wire       sel    = psel & (paddr[9:5] == BLOCK_SEL);
    wire [4:0] addr   = paddr[4:0];
    wire       apb_wr = sel & penable & pwrite;
    wire       apb_rd = sel & penable & ~pwrite;

    assign pready = 1'b1;

    // ------------------------------------------------------------------------
    // State
    // ------------------------------------------------------------------------
    reg        halted, step_active, bp_ignore, exec_busy;
    reg        trace_en, halt_on_err, irq_en;
    reg        cause_host, cause_bp0, cause_bp1, cause_step, cause_err;
    reg        bp0_en, bp1_en;
    reg [4:0]  bp0_addr, bp1_addr;

    reg [4:0]           trace_mem [0:TRACE_DEPTH-1];
    reg [TRACE_AW-1:0]  trace_wr_ptr, trace_rd_ptr;
    reg [TRACE_AW:0]    trace_count;
    reg                 trace_wrapped;

    // ------------------------------------------------------------------------
    // Breakpoint & execution gating
    // ------------------------------------------------------------------------
    wire bp0_match = bp0_en & (sm_pc == bp0_addr);
    wire bp1_match = bp1_en & (sm_pc == bp1_addr);
    wire bp_any    = bp0_match | bp1_match;

    // Precise breakpoint: fires before executing the instruction at bp_addr
    wire bp_hit    = bp_any & ~bp_ignore & ~halted & ~step_active & sm_run_in & ~load_mode;
    // err_trigger is registered: it is produced combinationally from SM0's own instruction-done pulse
    // (ERR_FLAGS bb_trig), so using it directly closes a combinational loop through sm_en_out.
    reg  err_trig_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) err_trig_q <= 1'b0; else err_trig_q <= err_trigger;
    wire err_hit   = halt_on_err & err_trig_q & ~halted & sm_run_in & ~load_mode;

    assign sm_en_out = sm_run_in & ~load_mode & ((~halted & ~bp_hit & ~err_hit) | step_active);
    assign dbg_irq   = irq_en & (cause_host | cause_bp0 | cause_bp1 | cause_step | cause_err);

    // ------------------------------------------------------------------------
    // APB errors
    // ------------------------------------------------------------------------
    wire addr_invalid = (addr > REG_TRACE_DATA);
    wire wr_to_ro     = pwrite & (((addr >= REG_PC) && (addr <= REG_SHIFTCNT)) || (addr == REG_TRACE_DATA));
    wire illegal_exec = pwrite & (addr == REG_EXEC) & (~halted | load_mode | step_active);
    wire illegal_run  = pwrite & (addr == REG_CTRL) & load_mode & (pwdata[1] | pwdata[2]);

    assign pslverr = sel & penable & (addr_invalid | wr_to_ro | illegal_exec | illegal_run);

    // ------------------------------------------------------------------------
    // Commands
    // ------------------------------------------------------------------------
    wire cmd_halt      = apb_wr & (addr == REG_CTRL) & pwdata[0];
    wire cmd_resume    = apb_wr & (addr == REG_CTRL) & pwdata[1] & ~load_mode & ~pwdata[0];
    wire cmd_step      = apb_wr & (addr == REG_CTRL) & pwdata[2] & ~load_mode & ~pwdata[0] & halted & ~step_active;
    wire cmd_trace_clr = apb_wr & (addr == REG_CTRL) & pwdata[4];
    wire cmd_exec      = apb_wr & (addr == REG_EXEC) & halted & ~load_mode & ~step_active;

    // ------------------------------------------------------------------------
    // Sequential
    // ------------------------------------------------------------------------
    integer i;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            halted        <= 1'b0;
            step_active   <= 1'b0;
            bp_ignore     <= 1'b0;
            exec_busy     <= 1'b0;
            trace_en      <= 1'b1;
            halt_on_err   <= 1'b0;
            irq_en        <= 1'b0;
            cause_host    <= 1'b0;
            cause_bp0     <= 1'b0;
            cause_bp1     <= 1'b0;
            cause_step    <= 1'b0;
            cause_err     <= 1'b0;
            bp0_en        <= 1'b0;
            bp0_addr      <= 5'd0;
            bp1_en        <= 1'b0;
            bp1_addr      <= 5'd0;
            dbg_exec_vld  <= 1'b0;
            dbg_exec_data <= 16'd0;
            trace_wr_ptr  <= {TRACE_AW{1'b0}};
            trace_rd_ptr  <= {TRACE_AW{1'b0}};
            trace_count   <= {(TRACE_AW+1){1'b0}};
            trace_wrapped <= 1'b0;
            for (i = 0; i < TRACE_DEPTH; i = i + 1)
                trace_mem[i] <= 5'd0;
        end else begin
            dbg_exec_vld <= 1'b0;

            // ---- configuration
            if (apb_wr && addr == REG_CTRL) begin
                trace_en    <= pwdata[3];
                halt_on_err <= pwdata[5];
                irq_en      <= pwdata[6];
            end
            if (apb_wr && addr == REG_BP0) begin bp0_addr <= pwdata[4:0]; bp0_en <= pwdata[15]; end
            if (apb_wr && addr == REG_BP1) begin bp1_addr <= pwdata[4:0]; bp1_en <= pwdata[15]; end

            // ---- W1C halt causes
            if (apb_wr && addr == REG_STATUS) begin
                if (pwdata[4]) cause_host <= 1'b0;
                if (pwdata[5]) cause_bp0  <= 1'b0;
                if (pwdata[6]) cause_bp1  <= 1'b0;
                if (pwdata[7]) cause_step <= 1'b0;
                if (pwdata[8]) cause_err  <= 1'b0;
            end

            // ---- EXEC injection (one 16-bit write)
            if (cmd_exec) begin
                dbg_exec_vld  <= 1'b1;
                dbg_exec_data <= pwdata;
                exec_busy     <= 1'b1;
            end else if (sm_instr_done || cmd_halt) begin
                exec_busy     <= 1'b0;
            end

            // ---- halt / resume / step / breakpoint
            if (cmd_halt) begin
                halted      <= 1'b1;
                step_active <= 1'b0;
                bp_ignore   <= 1'b0;
                cause_host  <= 1'b1;
            end else if (bp_hit) begin
                halted      <= 1'b1;
                step_active <= 1'b0;
                if (bp0_match) cause_bp0 <= 1'b1;
                if (bp1_match) cause_bp1 <= 1'b1;
            end else if (err_hit) begin
                halted      <= 1'b1;
                step_active <= 1'b0;
                cause_err   <= 1'b1;
            end else if (cmd_step) begin
                step_active <= 1'b1;
                bp_ignore   <= 1'b1;
            end else if (cmd_resume) begin
                halted      <= 1'b0;
                step_active <= 1'b0;
                bp_ignore   <= bp_any;
            end else if (sm_instr_done) begin
                bp_ignore <= 1'b0;
                if (step_active) begin
                    step_active <= 1'b0;
                    halted      <= 1'b1;
                    cause_step  <= 1'b1;
                end
            end

            // ---- TRACE-PC ring buffer
            if (cmd_trace_clr) begin
                trace_wr_ptr  <= {TRACE_AW{1'b0}};
                trace_rd_ptr  <= {TRACE_AW{1'b0}};
                trace_count   <= {(TRACE_AW+1){1'b0}};
                trace_wrapped <= 1'b0;
            end else begin
                if (trace_en && !blackbox_freeze && sm_instr_done && !exec_busy) begin
                    trace_mem[trace_wr_ptr] <= sm_pc;
                    trace_wr_ptr            <= trace_wr_ptr + {{(TRACE_AW-1){1'b0}}, 1'b1};
                    if (trace_count == TRACE_DEPTH[TRACE_AW:0]) trace_wrapped <= 1'b1;
                    else trace_count <= trace_count + {{(TRACE_AW){1'b0}}, 1'b1};
                end

                if (apb_wr && addr == REG_TRACE_STAT) begin
                    if (pwdata[15]) trace_rd_ptr <= trace_wrapped ? trace_wr_ptr : {TRACE_AW{1'b0}};
                    else            trace_rd_ptr <= pwdata[TRACE_AW-1:0];
                end else if (apb_rd && addr == REG_TRACE_DATA) begin
                    trace_rd_ptr <= trace_rd_ptr + {{(TRACE_AW-1){1'b0}}, 1'b1};
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // Read mux (combinational, 16-bit)
    // ------------------------------------------------------------------------
    wire [15:0] status_w = {5'd0, exec_busy, load_mode, cause_err,
                            cause_step, cause_bp1, cause_bp0, cause_host,
                            sm_stalled_delaying[1], sm_stalled_delaying[0], step_active, halted};
    reg [15:0] trace_stat_w, trace_data_w;
    always @(*) begin
        trace_stat_w = 16'd0;
        trace_stat_w[TRACE_AW:0]      = trace_count;
        trace_stat_w[8 +: TRACE_AW]   = trace_wr_ptr;
        trace_stat_w[12]              = trace_wrapped;
        trace_stat_w[13]              = blackbox_freeze;
        trace_data_w = 16'd0;
        trace_data_w[4:0]             = trace_mem[trace_rd_ptr];
        trace_data_w[8 +: TRACE_AW]   = trace_rd_ptr;
        trace_data_w[15]              = (trace_count != {(TRACE_AW+1){1'b0}});
    end

    always @(*) begin
        case (addr)
            REG_CTRL:       prdata = {9'd0, irq_en, halt_on_err, 1'b0, trace_en, 3'd0};
            REG_STATUS:     prdata = status_w;
            REG_BP0:        prdata = {bp0_en, 10'd0, bp0_addr};
            REG_BP1:        prdata = {bp1_en, 10'd0, bp1_addr};
            REG_EXEC:       prdata = dbg_exec_data;
            REG_PC:         prdata = {11'd0, sm_pc};
            REG_INSTR:      prdata = sm_instr_cur;
            REG_X:          prdata = sm_x;
            REG_Y:          prdata = sm_y;
            REG_ISR:        prdata = sm_isr;
            REG_OSR:        prdata = sm_osr;
            REG_SHIFTCNT:   prdata = {6'd0, sm_shiftcnt};
            REG_TRACE_STAT: prdata = trace_stat_w;
            REG_TRACE_DATA: prdata = trace_data_w;
            default:        prdata = 16'h0000;
        endcase
    end

`ifdef FORMAL
    reg f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(posedge clk) begin
        if (f_past_valid && rst_n) begin
            assert (!(halted && !step_active && sm_en_out));
            assert (trace_count <= TRACE_DEPTH[TRACE_AW:0]);
        end
    end
`endif

endmodule
`default_nettype wire
