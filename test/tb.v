`default_nettype none
`timescale 1ns / 1ps

/* Testbench for tt_um_js_protocol_emulator.
   Adds the board around the chip: the I2C bus (SCL on ui_in[7], SDA on uio[7]) with a pull-up,
   so the chip's open-drain SDA (uio_oe[7] = 1 pulls low) and the host's SDA are wired-AND.
   cocotb drives ui_lo / uio_lo for the logical pins and host_scl / host_sda for the I2C host.
*/
module tb ();

`ifndef SDF_FILE
  initial begin
    $dumpfile("tb.fst");
    $dumpvars(0, tb);
    #1;
  end
`endif

  reg clk;
  reg rst_n;
  reg ena;
  reg [6:0] ui_lo;      // logical pins 0-6
  reg [6:0] uio_lo;     // logical pins 14-20 (input side)
  reg host_scl;
  reg host_sda;         // 1 = released (pull-up)

  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // open-drain SDA with pull-up: low if the host or the chip pulls it
  wire sda_line = host_sda & ~(uio_oe[7] & ~uio_out[7]);
  wire [7:0] ui_in  = {host_scl, ui_lo};
  wire [7:0] uio_in = {sda_line, uio_lo};

`ifdef SDF_FILE
  initial $sdf_annotate(`SDF_FILE, user_project);
`endif

  tt_um_js_protocol_emulator user_project (
      .ui_in  (ui_in),    // Dedicated inputs
      .uo_out (uo_out),   // Dedicated outputs
      .uio_in (uio_in),   // IOs: Input path
      .uio_out(uio_out),  // IOs: Output path
      .uio_oe (uio_oe),   // IOs: Enable path (active high: 0=input, 1=output)
      .ena    (ena),      // enable - goes high when design is selected
      .clk    (clk),      // clock
      .rst_n  (rst_n)     // not reset
  );

endmodule
