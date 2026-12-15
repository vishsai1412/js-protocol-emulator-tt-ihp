# Hardening notes (pre-layout, 15 Dec 2026)

Target: IHP sg13cmos5l, Tiny Tapeout tile 8x4 (1724.16 x 710.64 um = 1.225 mm^2), 50 MHz (CLOCK_PERIOD 20 ns).
RTL = team repo + all 4 fixes of SOC_RTL_FIXES_v3.patch (49 files, flattened into src/).

## Synthesis (Yosys 0.33, sg13cmos5l_stdcell typ 1.20 V 25 C, flat, ABC area mapping)

| Item | Value |
|---|---|
| Std cells | 24,968 (3,866 flip-flops, all sg13cmos5l_dfrbpq_1) |
| Cell area | 397,550 um^2 |
| Share of the 8x4 die | 32.4 % (template target density 60 %) |
| Latches | 0 |
| Inferred memories left for SRAM | 0 (IMEM 32x16, SCOPE 16x16, trace, FIFOs all become flops) |

Expect the final placed area to grow by about 15-25 % (clock tree, fanout buffers, hold fixing,
resizing), which still leaves room under 60 %. No SRAM macro is needed.

Largest blocks (cell area, um^2): imem 48.4k, probe 38.3k, scope 31.5k, apb_addr_match 29.1k,
machine 21.5k, gremlin_sweep 21.2k, protocol_helper 19.9k, gremlin_prbs 18.5k, gremlin_chaos 16.2k,
gremlin_watch 16.1k, sm_debug 12.5k, cfg_irq 11.5k, apb_crc 10.7k, clk_rec 9.9k.
GREMLIN (all four parts) is about 73k, the biggest optional feature if area ever gets tight.

## Timing (OpenSTA, slow corner 1.08 V 125 C, ideal clock, no wire load)

Netlist with a simple buffer tree on every net with fanout > 10 (as the resizer would do):
worst setup slack +9.30 ns at 20 ns (longest path 10.2 ns, 50+ cells, CFG/SM decode into a FIFO/SM
register), recovery slack +18.6 ns. Routing adds wire delay; the GDS action's STA is the signoff number.

## Lint

Verilator 5.020 `--lint-only -Wall`: 0 errors; warnings only (UNUSEDSIGNAL, TIMESCALEMOD,
PINCONNECTEMPTY, DECLFILENAME after the flatten renames, WIDTHEXPAND, SYNCASYNCNET on the reset sync).

## Renamed files when flattening rtl/ into src/

i2c_slave/top.v -> i2c_slave_top.v, i2c_slave/fsm.v -> i2c_fsm.v, other i2c_slave/*.v -> i2c_*.v;
bus/, protocol_helper/, gremlin/ files keep their names. Module names are unchanged.
