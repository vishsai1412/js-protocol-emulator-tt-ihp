<!---
This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

The Jane Street Protocol Emulator is a small programmable I/O processor. A host talks to it over I2C
(device address 0x42) and loads a short program into a 32 x 16 instruction memory. One state machine
(PIO-style instructions: SET, OUT, IN, JMP, WAIT, PUSH, PULL, IRQ, MOV) then drives and samples the
21 logical pins, so the chip can act as a UART, SPI, I2C, JTAG, Manchester or PWM device, among others.

Around the state machine sit:

- an APB bus (10-bit word address, 16-bit data) reached from the I2C slave,
- CFG+IRQ (load/run control, FIFO status, 4 IRQ flags, IRQ pin), TX/RX FIFOs,
- an IO map with per-pin enable and open drain (PINMAP),
- a persona ROM with 8 ready-made programs (UART TX/RX, SPI, ...) that loads IMEM in one command,
- protocol helpers (CRC, parity, line codec, address match, clock recovery, error flags),
- debug blocks (SM_DEBUG trace, SCOPE, BLACKBOX, PROBE) and GREMLIN fault injection (PRBS, SWEEP, CHAOS, WATCH).

The full register map is in the project README (docs/INTEGRATION.md in the team repo).

Pins:

| Pins | Use |
|---|---|
| ui[6:0] | logical pins 0-6, input only |
| ui[7] | I2C SCL from the host |
| uo[6:0] | logical pins 7-13, output only (enable per pin in PINMAP) |
| uo[7] | IRQ to the host |
| uio[6:0] | logical pins 14-20, bidirectional (direction from the program, open drain option) |
| uio[7] | I2C SDA, open drain (needs an external pull-up) |

Reset is asserted asynchronously and released through a 2-flop synchroniser. After reset the chip is in
load mode (LOAD = 1) with the state machine off. Clock: 50 MHz.

## How to test

I2C framing (7-bit address 0x42): write = START, 0x84, pointer, then DATA_HI, DATA_LO per 16-bit word
(the low byte commits, the pointer auto-increments). Read = START, 0x84, pointer, repeated START, 0x85,
then HI, LO per word. The 10-bit address is {PAGE, pointer}; PAGE is written at pointer 0xFF.

1. Read ID (0x046): expect 0x4A53. Read VERSION (0x047): expect 0x0001.
2. UART TX on logical pin 7 (uo[0]): write persona SEL 0x0A0 = 0, CTRL 0x0A1 = 0x0005, wait for
   STAT 0x0A2 = 0x2, write STAT = 0x2. Copy REC_EXECCTRL (0x0A4) to EXECCTRL (0x061) and REC_SHIFTCTRL
   (0x0A5) to SHIFTCTRL (0x062). Write CLKDIV 0x060 = N, PIN0 0x063 = 0x1CE0, PIN1 0x064 = 0x0420,
   PINMAP 0x090 = 1, INSTR 0x066 = 0xE001 (line idle high), SM_CTRL 0x041 = 1, LOAD 0x040 = 0.
   Every byte written to 0x080 is sent 8N1 at 50 MHz / (8 x N) baud.
3. IRQ: write IRQ_OUT 0x045 = 1 and IRQ_FORCE 0x044 = 1; uo[7] goes high. Write IRQ 0x043 = 1 to clear.

The cocotb tests in `test/` do exactly these steps (`cd test && make`, and `make GATES=yes` on the
gate-level netlist).

## External hardware

An I2C host (the RP2040 on the Tiny Tapeout demo board, or any microcontroller) with pull-ups on SDA
and SCL. A logic analyser or USB-UART adapter on the protocol pins is useful for checking the outputs.
