`timescale 1ns/1ps
`default_nettype none

module scratch #(
  parameter DATA_WIDTH = 16
) (
  input  wire                  clk,
  input  wire                  reset,
  input  wire                  enable,
  input  wire                  stalled,
  input  wire                  forced_exec,
  input  wire [2:0]            op,
  input  wire [2:0]            op1,
  input  wire [4:0]            op2,
  input  wire [DATA_WIDTH-1:0] osr,
  input  wire [DATA_WIDTH-1:0] mov_src,
  output reg  [DATA_WIDTH-1:0] reg_x,
  output reg  [DATA_WIDTH-1:0] reg_y,
  output wire                  x_is_zero,
  output wire                  y_is_zero,
  output wire                  x_neq_y,
  output wire [DATA_WIDTH-1:0] mov_result  // mov_src after the MOV operation
);

  integer i;
  reg [DATA_WIDTH-1:0] mov_src_rev;
  always @(*) begin
    for (i = 0; i < DATA_WIDTH; i = i + 1) begin
      mov_src_rev[i] = mov_src[(DATA_WIDTH - 1) - i];
    end
  end

  // MOV op2 00 = none 01 = invert(not) 10 = reverse
  reg [DATA_WIDTH-1:0] mov_r;
  always @(*) begin
    case (op2[4:3])
      2'b00:   mov_r = mov_src;
      2'b01:   mov_r = ~mov_src;
      2'b10:   mov_r = mov_src_rev;
      default: mov_r = mov_src;
    endcase
  end

  //result
  wire exe = (enable && !stalled) || forced_exec; //will execute only if exe=1

  always @(posedge clk) begin
    if (reset) begin
      reg_x <= {DATA_WIDTH{1'b0}};
      reg_y <= {DATA_WIDTH{1'b0}};
    end else if (exe) begin
      if (op == 3'b111 && op1 == 3'b001)       // SET X
        reg_x <= {{(DATA_WIDTH-5){1'b0}}, op2};
      else if (op == 3'b101 && op1 == 3'b001)  // MOV X
        reg_x <= mov_r;
      else if (op == 3'b011 && op1 == 3'b001)  // OUT X, n
        reg_x <= osr;
      else if (op == 3'b000 && op1 == 3'b010)  // JMP X--
        reg_x <= reg_x - {{(DATA_WIDTH-1){1'b0}}, 1'b1};

      if (op == 3'b111 && op1 == 3'b010)       // SET Y
        reg_y <= {{(DATA_WIDTH-5){1'b0}}, op2};
      else if (op == 3'b101 && op1 == 3'b010)  // MOV Y
        reg_y <= mov_r;
      else if (op == 3'b011 && op1 == 3'b010)  // OUT Y, n
        reg_y <= osr;
      else if (op == 3'b000 && op1 == 3'b100)  // JMP Y--
        reg_y <= reg_y - {{(DATA_WIDTH-1){1'b0}}, 1'b1};
    end
  end

  assign x_is_zero  = ~(|reg_x);
  assign y_is_zero  = ~(|reg_y);
  assign x_neq_y    = (reg_x != reg_y);
  assign mov_result = mov_r;

`ifdef FORMAL
  always @(*) begin
    assert (x_is_zero == (reg_x == {DATA_WIDTH{1'b0}}));
    assert (y_is_zero == (reg_y == {DATA_WIDTH{1'b0}}));
    assert (x_neq_y   == (reg_x != reg_y));
  end
`endif

endmodule
`default_nettype wire
