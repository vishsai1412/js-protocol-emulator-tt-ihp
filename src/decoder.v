`timescale 1ns/1ps
`default_nettype none

module decoder (
    input  wire [15:0] instr,
    input  wire [2:0]  sideset_bits,
    input  wire        sideset_enable_bit,

    output wire [2:0]  op,
    output wire [2:0]  op1,
    output wire [4:0]  op2,
    output wire [4:0]  delay,
    output wire [4:0]  sideset,
    output wire        sideset_enabled
);

assign op  = instr[15:13];
assign op1 = instr[7:5];
assign op2 = instr[4:0];

// in this design, for sideset+delay logic, bit masking was used rather than bit shifting to make the logic independant of width
wire [2:0] cnt        = (sideset_bits > 3'd5) ? 3'd5 : sideset_bits;
wire [2:0] delay_bits = 3'd5 - cnt;
wire [4:0] field      = instr[12:8];
assign delay          = field & ((5'd1 << delay_bits) - 1'b1);

wire       count_ok   = (cnt != 3'd0);
wire [2:0] val_bits   = (cnt > {2'b00, sideset_enable_bit}) ? (cnt - {2'b00, sideset_enable_bit}) : 3'd0;
assign sideset        = count_ok ? ((field >> delay_bits) & ((5'd1 << val_bits) - 1'b1)) : 5'd0;
assign sideset_enabled = count_ok && (sideset_enable_bit ? instr[12] : 1'b1);

`ifdef FORMAL
always @(*) begin
  assert (sideset_bits == 3'd0 || sideset_enabled || sideset_enable_bit);
end
`endif

endmodule
`default_nettype wire
