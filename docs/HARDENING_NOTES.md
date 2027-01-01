# Hardening notes: v6 RTL (pre-layout, 28 Dec 2026)

Target: IHP sg13cmos5l, Tiny Tapeout tile 8x4 (1724.16 x 710.64 um = 1.225 mm^2), 50 MHz (CLOCK_PERIOD 20 ns).
RTL = team v6 repo (USB LS device, 10M RMII RX, TRIGGER+INJECT, FIFO bank v6, CRC-32) + F-SOC-5/6 fixes
(rtl-fixes-v6.zip), 54 files flattened into src/. src/config.json = the settings of v5 run 7 (the last passing
Actions run): AREA 0 synthesis, fanout 16, setup margins 5.0/4.6, slew/cap 35/35, slow default corner,
setup gate on the typical corner.

## Synthesis (Yosys 0.33, sg13cmos5l typ 1.20 V 25 C, flat)

| | v5 (run 7 RTL) | v6 |
|---|---|---|
| Std cells | 24,968 | 29,015 |
| Flip-flops | 3,866 | 4,473 |
| Cell area | 397,550 um^2 | 462,692 um^2 (+16 %) |
| Share of 8x4 die | 32.4 % | 37.8 % |
| Latches / memories for SRAM | 0 / 0 | 0 / 0 |

v5 run 7 placed at 43.8 % utilization, so v6 should land near 51 %, under the 60 % target density.

New v6 blocks (um^2): usb_ep_buf 18.5k, usb_ls_pkt 13.4k, usb_line_layer 3.9k, apb_fifo_bank_v6 16.2k,
apb_crc (32-bit) 18.5k, trigger_inject 5.1k, rx_frame_gate 2.8k, eth_rx 0.7k.

## Timing estimate (OpenSTA, slow 1.08 V 125 C, ideal clock, crude buffer trees, no wires)

| | v5 | v6 |
|---|---|---|
| Worst setup slack, estimate | +9.30 ns | +8.23 ns |
| Worst setup slack after routing | -0.34 ns slow (run 7, Actions) | -0.36 ns slow (local LibreLane 3.1.0, 28 Dec) |

The estimate is about 9.6 ns optimistic against the routed v5 result, so v6 with the same settings is
expected near -1.4 ns at the slow corner (typical corner passes, which is what the run-7 gate checks).
v6 worst path: SM program counter u_pc.addr -> IMEM read (combinational fetch) -> decode ->
trigger_inject counter u_trig.left (new in v6).

## Lint

Verilator 5.020 -Wall: 0 errors (warnings only).

## Routed result (local LibreLane 3.1.0 run, same flow as the GDS action, 28 Dec 2026)

RTL includes F-SOC-7 (USB wrong-length packets raise err_pid), i.e. team main after the 28 Dec merge.

| Check | Result |
|---|---|
| Utilization | 50.96 % (40,361 cells incl. fill/tap) |
| Global route overflow / detailed route errors | 0 / 0 |
| Magic DRC / LVS / antenna | 0 / clean / 0 |
| Setup WS typ / fast / slow | +7.13 / +10.77 / -0.36 ns (39 paths, slow corner only) |
| Hold WS (worst, fast corner) | +0.019 ns, 0 violations |
| Max slew / max cap | 12 slew warnings (slow corner) / 0 |

The 39 slow-corner paths all start at the SM program counter (fetch_addr, combinational IMEM fetch)
and end at FIFO bank memory bit 15, rsp_rdata or CRC raw registers. The flow passes because the setup
gate is the typical corner (SETUP_VIOLATION_CORNERS, same as run 7).

## Timing gate-level simulation (SDF)

Post-route netlist + OpenSTA SDF (cell and wire delays, timing checks), Icarus 14 with
`-gspecify -ginterconnect`, $sdf_annotate in test/tb.v when SDF_FILE is defined:
`make -B GATES=yes MY_ARGS="-gspecify -ginterconnect -DSDF_FILE=\\\"slow.sdf\\\""`.
Icarus 12 cannot run the IHP cell models with timing (their delayed_* signals stay undriven).

Results (28 Dec 2026), 5 tests x 3 corners at 50 MHz:

| Test | typ | slow | fast |
|---|---|---|---|
| test_reset_and_id | PASS | PASS | PASS |
| test_imem_write_read | PASS | PASS | PASS |
| test_wrong_address_nack | PASS | PASS | PASS |
| test_irq_force | PASS | PASS | PASS |
| test_uart_tx_persona | PASS | PASS | PASS |

Timing-check reports: 0 on slow and fast. Typical shows 3 $setuphold hold reports at t = 0.83 ns on
sm_pins_dir flops, before the first real clock edge, while reset and inputs are still settling from X
(start-up artefact, not a design path). The slow-corner STA paths (-0.36 ns) are not exercised by these
tests. Icarus limits: negative REMOVAL limits are clamped to 0, 4 SETUPHOLD limits could not be updated.
KLayout DRC with the Tiny Tapeout precheck deck (ihp-sg13cmos5l.drc): 0 violations.

## 29 Dec: friend's v6 settings merged into src/config.json

Taken from the friend's passing v6 run (commit 356e234, setup +3.34 ns slow, hold +0.111 ns, slew 0):
- MAX_FANOUT_CONSTRAINT 10, PL/GRT setup margins 7.0/6.5
- GRT repair slew/cap 80/70, GRT repair max wire 350
- Their SDC: src/tt_um_js_protocol_emulator.sdc (clock 20 ns, uncertainty 0.25, IO delay 4 ns, 0.05 pF loads, buf_4 drivers, ena/rst_n false path), used as PNR_SDC_FILE and SIGNOFF_SDC_FILE.
- Removed SETUP_VIOLATION_CORNERS (typ only) and DEFAULT_CORNER: setup is now checked on all corners.

Not taken, on purpose: their switch-off of Magic streamout/DRC and Netgen LVS (TT Action runs these and precheck expects them), their own folder paths (VERILOG_FILES come from info.yaml, the 8x4 DEF comes from the TT tools), DIE_AREA/FP_DEF_TEMPLATE (TT tools add them).

Local LibreLane 3.1.0 run with this merged config (29 Dec, tt_tool --harden, same as the Action):
setup slow +3.01 / typ +8.89 / fast +11.23 ns (0 violations), hold +0.096 ns (fast), slew/cap 0/0,
util 51.6%, 41,154 cells, detailed-route DRC 0, antenna 0.
Signoff of that run: Magic DRC 0, Netgen LVS 0, antenna 0 (manufacturability report all passed), power 18.7 mW.

## 31 Dec: PC-reset fix and lint clean-up (team RTL "(7)")

- 8 files updated from the team repo: machine.v, apb_subsys.v, apb_master.v, apb_interconnect.v, apb_imem.v, io_map.v, ERR_FLAGS.v, probe.v.
- Behaviour change: machine.v resets the PC with `!rst_n | restart`, so SM_CTRL RESTART starts the next program at address 0. The rest is timescale lines, explicit widths, one unused wire removed and empty pin connections.
- Lint (LibreLane Verilator step) went from 47 to 40 warnings. All 40 are reviewed and waived in src/lint_waivers.vlt, used through "LINTER_VLTS" in src/config.json. With the waivers the lint step reports 0 warnings, so any new warning stands out.
- Same backend settings as the passing run 640249d. Checked here: cocotb tests 5/5 on RTL, SoC env on the new RTL (see thread).

## 1 Jan 2027: slew clean-up

GitHub run bdc6f5b (PC fix) passed with 5 max-slew warnings on the slow corner (2 nets driven by 1x gates).
Change: GRT_DESIGN_REPAIR_MAX_SLEW_PCT 80 -> 65 in src/config.json (post-route repair now fixes them).
Local LibreLane 3.1.0 run with this config: slew 0 / cap 0 / fanout 0 on all corners, setup slow +2.04 / typ +8.66 / fast +11.45 ns,
hold +0.095 ns, 0 violations, util 51.4%, routing DRC and antenna 0, lint 0 warnings.
