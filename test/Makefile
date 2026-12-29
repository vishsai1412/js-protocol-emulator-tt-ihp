# Makefile
# See https://docs.cocotb.org/en/stable/quickstart.html for more info

# defaults
SIM ?= icarus
FST ?= -fst # Use more efficient FST format
TOPLEVEL_LANG ?= verilog
SRC_DIR = $(PWD)/../src
PROJECT_SOURCES = apb_master.v \
                  apb_interconnect.v \
                  apb_imem.v \
                  apb_fifo_bank_new.v \
                  apb_subsys.v \
                  i2c_detector.v \
                  i2c_collector.v \
                  i2c_transmitter.v \
                  i2c_ack_sender.v \
                  i2c_fsm.v \
                  i2c_slave_top.v \
                  imem.v \
                  load_reg.v \
                  cfg_irq_design.v \
                  io_map.v \
                  persona_rom.v \
                  crc_core.v \
                  apb_crc.v \
                  parity_unit.v \
                  apb_parity.v \
                  ERR_FLAGS.v \
                  clk_rec.v \
                  apb_clk_rec.v \
                  apb_addr_match.v \
                  decoder.v \
                  pc.v \
                  scratch.v \
                  isr_design.v \
                  osr_design.v \
                  machine.v \
                  pio.v \
                  sm_debug.v \
                  scope.v \
                  blackbox.v \
                  probe.v \
                  parity_slot.v \
                  line_codec.v \
                  protocol_helper.v \
                  protocol_helper_top.v \
                  gremlin_prbs.v \
                  gremlin_sweep.v \
                  gremlin_chaos.v \
                  gremlin_watch.v \
                  gremlin.v \
                  rx_frame_gate.v \
                  eth_rx.v \
                  usb_line_layer.v \
                  usb_ls_pkt.v \
                  usb_ep_buf.v \
                  trigger_inject.v \
                  chip_top_ctrl.v \
                  pad_overlay.v \
                  emulator_core.v \
                  tt_um_js_protocol_emulator.v

ifneq ($(GATES),yes)

# RTL simulation:
SIM_BUILD				= sim_build/rtl
VERILOG_SOURCES += $(addprefix $(SRC_DIR)/,$(PROJECT_SOURCES))

else

# Gate level simulation:
SIM_BUILD				= sim_build/gl
COMPILE_ARGS    += -DGL_TEST
COMPILE_ARGS    += -DFUNCTIONAL
COMPILE_ARGS    += -DSIM
# Cell models for the PDK in $(PDK) (ihp-sg13cmos5l or ihp-sg13g2), e.g. sg13cmos5l_stdcell.v
PDK ?= ihp-sg13cmos5l
PDK_CELL_PREFIX = $(patsubst ihp-%,%,$(PDK))
PDK_LIBS_REF = $(PDK_ROOT)/$(PDK)/libs.ref
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_io/verilog/$(PDK_CELL_PREFIX)_io.v
# Newer PDK versions ship the UDP (user-defined primitive) models in a separate file
VERILOG_SOURCES += $(wildcard $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_udp.v)
VERILOG_SOURCES += $(PDK_LIBS_REF)/$(PDK_CELL_PREFIX)_stdcell/verilog/$(PDK_CELL_PREFIX)_stdcell.v

# this gets copied in by the GDS action workflow
VERILOG_SOURCES += $(PWD)/gate_level_netlist.v

endif

# Allow sharing configuration between design and testbench via `include`:
COMPILE_ARGS 		+= -I$(SRC_DIR)
# optional timing GLS: make GATES=yes MY_ARGS="-gspecify -ginterconnect -DSDF_FILE=\\\"x.sdf\\\"" (Icarus >= 13)
COMPILE_ARGS += $(MY_ARGS)

# Include the testbench sources:
VERILOG_SOURCES += $(PWD)/tb.v
TOPLEVEL = tb

# List test modules to run, separated by commas and without the .py suffix:
COCOTB_TEST_MODULES = test

# include cocotb's make rules to take care of the simulator setup
include $(shell cocotb-config --makefiles)/Makefile.sim
