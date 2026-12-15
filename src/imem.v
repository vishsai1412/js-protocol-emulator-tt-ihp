module imem #(
    parameter ADDR_WIDTH = 5,
    parameter DATA_WIDTH = 16,
    parameter MEM_DEPTH = 32

)(
    input wire clk,
    input wire rst,
    input wire load_mode,

    //APbs side interfacing
    input wire bus_sel,
    input wire bus_write,
    input wire [ADDR_WIDTH-1:0] bus_addr,
    input wire [DATA_WIDTH-1:0] bus_data_in,
    output reg [DATA_WIDTH-1:0] bus_data_out,
    output wire write_blocked, // write attempted while running state machines

    //State machine side interfacing
    input wire [ADDR_WIDTH-1:0] fetch_addr,
    output wire [DATA_WIDTH-1:0] instruction_out
);
    reg [DATA_WIDTH-1:0] memory [0:MEM_DEPTH-1];

    wire wr_protect = bus_sel && bus_write && !load_mode; //Host trying to write to memory while state machines are running
    assign write_blocked = wr_protect;

    integer i;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            bus_data_out <= {DATA_WIDTH{1'b0}};
            for (i = 0; i < MEM_DEPTH; i = i + 1) begin
                memory[i] <= {DATA_WIDTH{1'b0}};
            end
        end else begin
            if (bus_sel && bus_write && !wr_protect) begin
                memory[bus_addr] <= bus_data_in;
            end
            if (bus_sel && !bus_write) begin
                bus_data_out <= memory[bus_addr];
            end
        end
    end

    assign instruction_out = memory[fetch_addr];

`ifdef FORMAL
    reg f_past_valid;
    initial f_past_valid = 1'b0;
    always @(posedge clk) f_past_valid <= 1'b1;
    always @(*) if (!f_past_valid) assume(rst);

    (* anyconst *) reg [ADDR_WIDTH-1:0] f_watch_addr;
    reg [DATA_WIDTH-1:0] f_watch_data;
    reg                  f_watch_init;
    initial begin
        f_watch_data = {DATA_WIDTH{1'b0}};
        f_watch_init = 1'b0;
    end

    always @(*) begin
        assert(write_blocked == (bus_sel && bus_write && !load_mode));
        if (rst) begin
            assert(bus_data_out == {DATA_WIDTH{1'b0}});
            assert(memory[f_watch_addr] == {DATA_WIDTH{1'b0}});
            if (fetch_addr == f_watch_addr)
                assert(instruction_out == {DATA_WIDTH{1'b0}});
        end else if (f_watch_init) begin
            assert(memory[f_watch_addr] == f_watch_data);
            if (fetch_addr == f_watch_addr)
                assert(instruction_out == f_watch_data);
        end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            f_watch_data <= {DATA_WIDTH{1'b0}};
            f_watch_init <= 1'b1;
        end else if (bus_sel && bus_write && load_mode && (bus_addr == f_watch_addr)) begin
            f_watch_data <= bus_data_in;
            f_watch_init <= 1'b1;
        end
    end
`endif
endmodule
