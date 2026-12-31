`timescale 1ns/1ps
// apb_imem.v - APB3 slave wrapper for the single-SM imem (32 x 16, JS Version 5).
//
// Address:  10-bit word address. PADDR[4:0] = instruction index.
//           The block sits in a 64-word window at 0x000-0x03F (interconnect slot 0,
//           decodes PADDR[9:6]), so PADDR[5] must be 0 (index < 32), else PSLVERR.
//           PADDR[9:6] are the window select and are ignored here.
// Data:     16-bit PWDATA / PRDATA (one APB transfer = one instruction).
// Timing:   zero wait states (PREADY = 1).
//   Write:  performed in the ACCESS phase only (PSEL & PENABLE).
//   Read:   imem registers bus_data_out one clock after bus_sel, so the read
//           is launched in the SETUP phase (bus_sel = PSEL); data is valid in
//           the ACCESS phase. Re-capturing in ACCESS is harmless (same data).
// Rules:    write while load_mode = 0  -> dropped, PSLVERR
//           write/read out of range    -> dropped / 0, PSLVERR
//           read while load_mode = 0   -> allowed
`default_nettype none
module apb_imem #(
    parameter ADDR_WIDTH = 5,
    parameter DATA_WIDTH = 16,
    parameter MEM_DEPTH  = 32,
    parameter WIN_BITS   = 6      // window = 2^WIN_BITS words (PADDR[9:WIN_BITS] = window select)
)(
    input  wire                  PCLK,
    input  wire                  PRESETn,   // active-low reset, inverted to imem.rst
    input  wire                  PSEL,      // from address decoder
    input  wire                  PENABLE,
    input  wire                  PWRITE,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [9:0]            PADDR,
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire [DATA_WIDTH-1:0] PWDATA,
    output wire [DATA_WIDTH-1:0] PRDATA,
    output wire                  PREADY,
    output wire                  PSLVERR,

    input  wire                  load_mode, // from Load reg: 1 = load, 0 = run

    input  wire [ADDR_WIDTH-1:0] fetch_addr,
    output wire [DATA_WIDTH-1:0] instruction_out
);
    wire                  access  = PSEL & PENABLE;
    wire                  oob     = |PADDR[WIN_BITS-1:ADDR_WIDTH];
    wire [DATA_WIDTH-1:0] rd_data;
    wire                  write_blocked;

    // Reads start in setup (PSEL); writes only in access (PSEL & PENABLE).
    wire bus_sel = PSEL & ~oob & (PWRITE ? PENABLE : 1'b1);

    imem #(
        .ADDR_WIDTH (ADDR_WIDTH),
        .DATA_WIDTH (DATA_WIDTH),
        .MEM_DEPTH  (MEM_DEPTH)
    ) u_imem (
        .clk             (PCLK),
        .rst             (~PRESETn),
        .load_mode       (load_mode),
        .bus_sel         (bus_sel),
        .bus_write       (PWRITE),
        .bus_addr        (PADDR[ADDR_WIDTH-1:0]),
        .bus_data_in     (PWDATA),
        .bus_data_out    (rd_data),
        .write_blocked   (write_blocked),
        .fetch_addr      (fetch_addr),
        .instruction_out (instruction_out)
    );

    assign PREADY  = 1'b1;
    assign PSLVERR = access & (oob | write_blocked);
    assign PRDATA  = (PSEL & ~PWRITE & ~oob) ? rd_data : {DATA_WIDTH{1'b0}};

`ifdef FORMAL
    reg f_past_valid;
    initial f_past_valid = 1'b0;
    always @(posedge PCLK) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!PRESETn);

    // Formal environment assumption: legal APB3 SETUP -> ACCESS phase sequence
    always @(posedge PCLK) begin
        if (f_past_valid && PRESETn && $past(PRESETn) && $past(PSEL && !PENABLE)) begin
            assume(PSEL && PENABLE);
            assume(PWRITE == $past(PWRITE));
            assume(PADDR  == $past(PADDR));
            assume(PWDATA == $past(PWDATA));
        end
    end

    // APB wrapper formal checks (memory reset & write-protection checks live in imem.v)
    always @(*) begin
        assert(PREADY == 1'b1);
        if (!PRESETn) begin
            assert(PRDATA == {DATA_WIDTH{1'b0}});
            assert(instruction_out == {DATA_WIDTH{1'b0}});
        end
        if (!PSEL || !PENABLE) assert(!PSLVERR);
        if (PSEL && PENABLE && PWRITE && !load_mode && !oob) assert(PSLVERR);
        if (PSEL && PENABLE && oob) assert(PSLVERR);
        if (PSEL && PENABLE && !PWRITE && !oob) assert(!PSLVERR);
        if (!PSEL || PWRITE || oob) assert(PRDATA == {DATA_WIDTH{1'b0}});
    end
`endif
endmodule
`default_nettype wire
