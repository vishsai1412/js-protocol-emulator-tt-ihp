`timescale 1ns/1ps
`default_nettype none

module osr #(
  parameter DATA_WIDTH  = 16,
  parameter COUNT_WIDTH = 5
) (
  input  wire                    clk,
  input  wire                    penable,
  input  wire                    reset,
  input  wire                    stalled,
  input  wire [DATA_WIDTH-1:0]    din,
  input  wire [4:0]               shift,
  input  wire                    dir,       // 0 = shift left, 1 = shift right
  input  wire                    set,
  input  wire                    do_shift,
  /* verilator lint_off UNOPTFLAT */
  input  wire                    refill,      // with do_shift: shift out of din (autopull)
  /* verilator lint_on UNOPTFLAT */
  input  wire                    cnt_restart, // SM restart: mark empty, keep the data
  output wire [DATA_WIDTH-1:0]    dout,        // register contents
  output wire [DATA_WIDTH-1:0]    out_data,    // bits leaving on this shift, right-aligned
  output wire [COUNT_WIDTH-1:0]   shift_count
);

  reg [DATA_WIDTH-1:0]  shift_reg; // Stores the 16-bit OSR value.
  reg [COUNT_WIDTH-1:0] count;     // Stores shifted-out bits; DATA_WIDTH means empty.

  wire [COUNT_WIDTH-1:0] shift_val     = (shift == 5'd0) ? DATA_WIDTH[COUNT_WIDTH-1:0] : shift[COUNT_WIDTH-1:0];
  wire [DATA_WIDTH-1:0]  source        = refill ? din : shift_reg;
  wire [COUNT_WIDTH-1:0] base_count    = refill ? {COUNT_WIDTH{1'b0}} : count;
  wire [DATA_WIDTH-1:0]  source_mask   = {DATA_WIDTH{1'b1}} >> (DATA_WIDTH - shift_val);
  wire [DATA_WIDTH-1:0]  shifted_out   = dir ? (source & source_mask)
                                             : (source >> (DATA_WIDTH - shift_val));
  wire [DATA_WIDTH-1:0]  shifted_value = dir ? (source >> shift_val)
                                             : (source << shift_val);
  wire [COUNT_WIDTH-1:0] next_count    = ((base_count + shift_val) >= DATA_WIDTH) ? DATA_WIDTH[COUNT_WIDTH-1:0]
                                                                                 : (base_count + shift_val);

  always @(posedge clk) begin
    if (reset) begin
      shift_reg <= {DATA_WIDTH{1'b0}};
      count     <= DATA_WIDTH[COUNT_WIDTH-1:0];
    end else if (cnt_restart) begin
      count     <= DATA_WIDTH[COUNT_WIDTH-1:0];
    end else if (penable && !stalled) begin
      if (set) begin
        shift_reg <= din;
        count     <= {COUNT_WIDTH{1'b0}};
      end else if (do_shift) begin
        shift_reg <= shifted_value;
        count     <= next_count;
      end
    end
  end

  assign dout        = shift_reg;
  assign out_data    = shifted_out;
  assign shift_count = count;

`ifdef FORMAL
  reg f_past_valid = 1'b0;
  always @(posedge clk) f_past_valid <= 1'b1;
  always @(posedge clk) begin
    if (f_past_valid && !reset)
      assert (shift_count <= DATA_WIDTH[COUNT_WIDTH-1:0]);
  end
`endif

endmodule
`default_nettype wire
