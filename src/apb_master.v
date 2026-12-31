`timescale 1ns/1ps
// apb_master.v - I2C-slave request -> APB3 master (IDLE -> SETUP -> ACCESS)
// Request: pulse i2c_valid while apb_ready=1 (inputs are captured on that cycle).
// Response: apb_transc_valid is a 1-cycle pulse; rdata/err are valid with it.
module apb_master #(
    parameter ADDR_WIDTH = 10,
    parameter DATA_WIDTH = 16
)(
    input  wire                  clk,
    input  wire                  rst_n,

    // I2C slave side
    input  wire                  i2c_valid,
    output wire                  apb_ready,
    input  wire                  i2c_write,
    input  wire [ADDR_WIDTH-1:0] i2c_addr,
    input  wire [DATA_WIDTH-1:0] i2c_data_in,

    // Response side
    output reg                   apb_transc_valid,
    output reg  [DATA_WIDTH-1:0] apb_transc_rdata_valid,
    output reg                   apb_transc_err,

    // APB side
    output reg                   psel,
    output reg                   penable,
    output reg                   pwrite,
    output reg  [ADDR_WIDTH-1:0] paddr,
    output reg  [DATA_WIDTH-1:0] pwdata,
    input  wire [DATA_WIDTH-1:0] prdata,
    input  wire                  pready,
    input  wire                  pslverr
);
    localparam IDLE = 2'b00, SETUP = 2'b01, ACCESS = 2'b10;
    reg [1:0] state;

    assign apb_ready = (state == IDLE);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state                  <= IDLE;
            psel                   <= 1'b0;
            penable                <= 1'b0;
            pwrite                 <= 1'b0;
            paddr                  <= {ADDR_WIDTH{1'b0}};
            pwdata                 <= {DATA_WIDTH{1'b0}};
            apb_transc_valid       <= 1'b0;
            apb_transc_rdata_valid <= {DATA_WIDTH{1'b0}};
            apb_transc_err         <= 1'b0;
        end else begin
            apb_transc_valid <= 1'b0;
            case (state)
                IDLE: begin
                    if (i2c_valid) begin
                        paddr   <= i2c_addr;
                        pwdata  <= i2c_data_in;
                        pwrite  <= i2c_write;
                        psel    <= 1'b1;
                        penable <= 1'b0;
                        state   <= SETUP;
                    end
                end
                SETUP: begin
                    penable <= 1'b1;
                    state   <= ACCESS;
                end
                ACCESS: begin
                    if (pready) begin
                        apb_transc_valid       <= 1'b1;
                        apb_transc_rdata_valid <= prdata;
                        apb_transc_err         <= pslverr;
                        psel                   <= 1'b0;
                        penable                <= 1'b0;
                        state                  <= IDLE;
                    end
                end
                default: begin
                    psel    <= 1'b0;
                    penable <= 1'b0;
                    state   <= IDLE;
                end
            endcase
        end
    end

`ifdef FORMAL
    reg f_past_valid;
    initial f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(!rst_n);

    // APB3 protocol compliance invariants
    always @(*) begin
        assert(state != 2'b11);
        assert(apb_ready == (state == IDLE));
        assert(psel == (state == SETUP || state == ACCESS));
        assert(penable == (state == ACCESS));
        if (penable) assert(psel);
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            assert(state == IDLE && !psel && !penable && !apb_transc_valid);
        end else if (f_past_valid && $past(rst_n)) begin
            if ($past(state) == SETUP) begin
                assert(state == ACCESS);
                assert(paddr  == $past(paddr));
                assert(pwdata == $past(pwdata));
                assert(pwrite == $past(pwrite));
            end
            if ($past(state) == ACCESS && !$past(pready)) begin
                assert(state == ACCESS);
                assert(paddr  == $past(paddr));
                assert(pwdata == $past(pwdata));
                assert(pwrite == $past(pwrite));
                assert(!apb_transc_valid);
            end
            if ($past(state) == ACCESS && $past(pready)) begin
                assert(state == IDLE);
                assert(apb_transc_valid);
                assert(apb_transc_rdata_valid == $past(prdata));
                assert(apb_transc_err == $past(pslverr));
            end else begin
                assert(!apb_transc_valid);
            end
        end
    end
`endif
endmodule
