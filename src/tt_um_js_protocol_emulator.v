// tt_um_js_protocol_emulator.v - chip top (Tiny Tapeout user-module signature).
// Rename the module to your project's tt_um_<github>_<name> before submitting.
//
//   Pin            Use
//   ui_in[6:0]     logical pins 0-6   (input only, IO map)
//   ui_in[7]       SCL  (host I2C, input only)
//   uo_out[6:0]    logical pins 7-13  (output only, IO map)
//   uo_out[7]      IRQ  (CFG+IRQ irq_out)
//   uio[6:0]       logical pins 14-20 (bidirectional, IO map)
//   uio[7]         SDA  (host I2C, open drain: out = 0, oe = sda_oe)
//
//   Fixed pins of the JS Version 6 blocks (given to them by IO map OWNER, 0x09E):
//   uio[5] D+      logical pin 19   USB low speed, OWNER[0]. The board needs the 1.5 k pull-up on D-.
//   uio[6] D-      logical pin 20
//   ui_in[4]       CRS_DV  logical pin 4    RMII receive (10 Mbit), OWNER[1]
//   ui_in[5]       RXD0    logical pin 5
//   ui_in[6]       RXD1    logical pin 6
//   RMII REF_CLK has no chip pin: the board oscillator (50 MHz) drives both clk and the PHY.
//   MDC / MDIO are ordinary SM0 pins.
//
// Reset: rst_n is asserted asynchronously and released through a 2-FF synchroniser
// (load_reg, i2c_fsm and the other blocks assume a synchronous deassert).
// After reset: LOAD = 1 (load mode), SM0 off, PAGE = 0. A deselected design loses its state,
// so the host must reload the program after every select.
`default_nettype none
module tt_um_js_protocol_emulator #(
    parameter [6:0] I2C_ADDR = 7'h42
)(
    input  wire [7:0] ui_in,
    output wire [7:0] uo_out,
    input  wire [7:0] uio_in,
    output wire [7:0] uio_out,
    output wire [7:0] uio_oe,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire       ena,      // always 1 while the design is selected
    /* verilator lint_on UNUSEDSIGNAL */
    input  wire       clk,
    input  wire       rst_n
);
    // ---- reset synchroniser: async assert, sync deassert
    reg [1:0] rst_sync;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) rst_sync <= 2'b00;
        else        rst_sync <= {rst_sync[0], 1'b1};
    wire rst_n_s = rst_sync[1];

    wire       sda_oe, irq;
    wire [6:0] pad_out, pad_io_out, pad_io_oe;

    emulator_core #(.I2C_ADDR(I2C_ADDR)) u_core (
        .clk(clk), .rst_n(rst_n_s),
        .scl_i(ui_in[7]), .sda_i(uio_in[7]), .sda_oe(sda_oe), .irq_out(irq),
        .pad_in(ui_in[6:0]), .pad_out(pad_out),
        .pad_io_in(uio_in[6:0]), .pad_io_out(pad_io_out), .pad_io_oe(pad_io_oe));

    // ---- glitch-free off-chip outputs: IRQ and SDA's open-drain enable are sampled
    // asynchronously by the host (edge-triggered IRQ input, I2C bus), but inside the core
    // they are combinational logic of many flops. Register them (1 clk of latency,
    // negligible next to the I2C bit time and IRQ service time).
    reg irq_q, sda_oe_q;
    always @(posedge clk or negedge rst_n_s)
        if (!rst_n_s) begin irq_q <= 1'b0; sda_oe_q <= 1'b0; end
        else          begin irq_q <= irq;  sda_oe_q <= sda_oe; end

    assign uo_out  = {irq_q, pad_out};
    assign uio_out = {1'b0, pad_io_out};
    assign uio_oe  = {sda_oe_q, pad_io_oe};
endmodule
`default_nettype wire
