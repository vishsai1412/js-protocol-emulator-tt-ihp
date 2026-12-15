# tt_um_js_protocol_emulator - timing constraints (reference)
#
# The Tiny Tapeout GDS flow does NOT read this file by default: LibreLane builds its own SDC from
# src/config.json (CLOCK_PORT = clk, CLOCK_PERIOD = 20 ns -> 50 MHz) with default I/O delays.
# This file states the same target plus the design intent below, for local STA (OpenSTA) and for
# review. To make LibreLane use it, add to src/config.json:
#   "PNR_SDC_FILE":     "dir::../constraints/tt_um_js_protocol_emulator.sdc",
#   "SIGNOFF_SDC_FILE": "dir::../constraints/tt_um_js_protocol_emulator.sdc"
# (only after the default flow passes; Tiny Tapeout support may ask why the SDC was changed).

set clk_period 20.0                      ;# 50 MHz, matches info.yaml clock_hz and config.json
create_clock -name clk -period $clk_period [get_ports clk]
set_clock_uncertainty 0.25 [get_clocks clk]
set_clock_transition  0.15 [get_clocks clk]

# I/O budget: 20 % of the period on each side (LibreLane's default IO_DELAY_CONSTRAINT).
set io_delay [expr {$clk_period * 0.2}]
set non_clk_inputs [lsearch -inline -all -not -exact [all_inputs] [get_ports clk]]
set_input_delay  $io_delay -clock clk $non_clk_inputs
set_output_delay $io_delay -clock clk [all_outputs]
set_driving_cell -lib_cell sg13cmos5l_buf_4 -pin X $non_clk_inputs
set_load 0.05 [all_outputs]

# Design intent
# rst_n: asserted asynchronously, released through the 2-FF synchroniser in the top (rst_sync).
set_false_path -from [get_ports rst_n]
# ena is unused (always 1 while selected).
set_false_path -from [get_ports ena]
# ui_in[*], uio_in[*] (pins, SCL, SDA) are asynchronous to clk and are synchronised inside the
# blocks (io_map / i2c detector). They keep the input delay above so the first sync flop is still
# timed, which is harmless; do not add multicycle paths on them.
