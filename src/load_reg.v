// Load Register (LOAD) for JS Version 5 Protocol Emulator
// APB slave, word address 0x040 (RW)
// bit [0]: 1 = load mode (INSTR_MEM writable, SM holds state), 0 = run mode
// bits [15:1]: reserved, read as 0, writes ignored
// Always writable (also in run mode) so the host can return to load mode. Never returns PSLVERR.
// The run-mode write gate for all other blocks lives in apb_subsys.v.
module load_reg #(
    parameter [9:0] REG_ADDR = 10'h040
) (
    input  wire        clk,
    // Active-low async assert (deassert must be synchronised at top)
    input  wire        rst_n,
    input  wire [9:0]  paddr,
    input  wire        psel, penable, pwrite,
    input  wire [15:0] pwdata,
    output wire [15:0] prdata,
    output wire        pready,
    output wire        pslverr,
    output wire        load_mode,
    output wire        imem_we_en,
    output wire        sm_run_en,
    output wire        run_start_pulse, // 1 cycle when LOAD goes 1 -> 0 (use to reset PC)
    output wire        load_enter_pulse // 1 cycle when LOAD goes 0 -> 1 (use to halt/flush SM)
);

    reg load_q;

    wire sel_this  = psel && penable && (paddr == REG_ADDR);
    wire wr_access = sel_this && pwrite;
    wire rd_access = sel_this && !pwrite;
    // Reserved bits are write-ignored by design
    wire unused_ok = &{1'b0, pwdata[15:1]};

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)      load_q <= 1'b1;        // load mode at reset
        else if (wr_access) load_q <= pwdata[0];
    end

    // Mode-change pulses (derived from the write, aligned with the load_q update)
    reg load_q_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) load_q_d <= 1'b1;
        else        load_q_d <= load_q;
    end
    assign run_start_pulse  =  load_q_d & ~load_q;
    assign load_enter_pulse = ~load_q_d &  load_q;

    assign load_mode  = load_q;
    assign imem_we_en = load_q;
    assign sm_run_en  = ~load_q;

    // Read data only for a read of this address; 0 otherwise
    assign prdata  = (rd_access) ? {15'd0, load_q} : 16'd0;
    assign pready  = 1'b1;
    assign pslverr = 1'b0;   // LOAD never returns PSLVERR

endmodule

