# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0
"""Chip-level tests for tt_um_js_protocol_emulator.

Only top-level pins are used, so the same tests run on RTL and on the gate-level netlist (GATES=yes).
Adapted from the team's SoC verification environment (verif/soc): I2C host framing, register map,
persona ROM loader and the UART_TX persona.
"""
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge

I2C_ADDR = 0x42
HALF = 10                      # SCL half period in clk cycles (fastest supported: 8)

# register map (10-bit word addresses, README)
IMEM = 0x000
LOAD, SM_CTRL, FSTAT, IRQ, IRQ_FORCE, IRQ_OUT, ID, VERSION = range(0x040, 0x048)
CLKDIV, EXECCTRL, SHIFTCTRL, PIN0, PIN1, INSTR = 0x060, 0x061, 0x062, 0x063, 0x064, 0x066
FIFO_TX = 0x080
PINMAP = 0x090                 # PINMAP[k] controls logical pin 7 + k
PERS = 0x0A0                   # SEL, CTRL, STAT, INFO, EXEC, SHIFT, PEEK_A, PEEK_D
ID_VAL, VERSION_VAL = 0x4A53, 0x0001
SET_PINS_1 = 0xE001            # "set pins, 1"


class I2CHost:
    """Bit-banged open-drain I2C master; 16-bit words, PAGE register at pointer 0xFF."""

    def __init__(self, dut):
        self.dut, self.page = dut, None

    async def _w(self, n):
        await ClockCycles(self.dut.clk, n)

    def _sda(self, v):
        self.dut.host_sda.value = v

    def _scl(self, v):
        self.dut.host_scl.value = v

    async def start(self):
        self._sda(1); self._scl(1); await self._w(HALF)
        self._sda(0); await self._w(HALF)
        self._scl(0); await self._w(HALF // 2)

    async def rstart(self):
        self._sda(1); await self._w(HALF // 2); self._scl(1); await self._w(HALF)
        self._sda(0); await self._w(HALF)
        self._scl(0); await self._w(HALF // 2)

    async def stop(self):
        self._sda(0); await self._w(HALF // 2); self._scl(1); await self._w(HALF)
        self._sda(1); await self._w(HALF)

    async def bit(self, b):
        self._sda(b); await self._w(HALF // 2)
        self._scl(1); await self._w(HALF // 2)
        v = int(self.dut.sda_line.value)
        await self._w(HALF - HALF // 2)
        self._scl(0); await self._w(HALF - HALF // 2)
        return v

    async def wbyte(self, b):
        for i in range(7, -1, -1):
            await self.bit((b >> i) & 1)
        return await self.bit(1) == 0

    async def rbyte(self, ack):
        v = 0
        for _ in range(8):
            v = (v << 1) | await self.bit(1)
        await self.bit(0 if ack else 1)
        return v

    async def addr_w(self):
        await self.start()
        assert await self.wbyte(I2C_ADDR << 1), "no ACK on device address (write)"

    async def set_page(self, page):
        if self.page != page:
            await self.addr_w()
            for b in (0xFF, 0x00, page):
                await self.wbyte(b)
            await self.stop()
            self.page = page

    async def write(self, addr, *vals):
        await self.set_page(addr >> 8)
        await self.addr_w()
        await self.wbyte(addr & 0xFF)
        for v in vals:
            await self.wbyte(v >> 8); await self.wbyte(v & 0xFF)
        await self.stop()

    async def read(self, addr, n=1):
        await self.set_page(addr >> 8)
        await self.addr_w()
        await self.wbyte(addr & 0xFF)
        await self.rstart()
        assert await self.wbyte((I2C_ADDR << 1) | 1), "no ACK on device address (read)"
        out = []
        for k in range(n):
            hi = await self.rbyte(True)
            lo = await self.rbyte(k != n - 1)
            out.append(hi << 8 | lo)
        await self.stop()
        return out if n > 1 else out[0]


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())   # 50 MHz
    dut.ena.value = 1
    dut.ui_lo.value = 0
    dut.uio_lo.value = 0
    dut.host_scl.value = 1
    dut.host_sda.value = 1
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 10)
    return I2CHost(dut)


def uart_decode(samples, bit):
    out, i, n = [], 1, len(samples)
    while i < n:
        if samples[i - 1] == 1 and samples[i] == 0:
            pts = [int(i + bit * (k + 0.5)) for k in range(10)]
            if pts[-1] >= n:
                break
            v = [samples[p] for p in pts]
            assert v[0] == 0 and v[-1] == 1, "UART framing error"
            out.append(sum(b << k for k, b in enumerate(v[1:9])))
            i = int(i + bit * 9.5)
            continue
        i += 1
    return out


@cocotb.test()
async def test_reset_and_id(dut):
    """After reset: outputs quiet, ID/VERSION/LOAD read back over I2C."""
    host = await reset(dut)
    assert int(dut.uo_out.value) & 0x80 == 0, "IRQ asserted after reset"
    assert int(dut.uio_oe.value) & 0x80 == 0, "chip pulls SDA after reset"
    assert await host.read(ID) == ID_VAL
    assert await host.read(VERSION) == VERSION_VAL
    assert await host.read(LOAD) & 1 == 1, "chip should come up in load mode"


@cocotb.test()
async def test_imem_write_read(dut):
    """32 x 16 instruction memory: burst write then burst read over I2C."""
    host = await reset(dut)
    data = [random.getrandbits(16) for _ in range(32)]
    await host.write(IMEM, *data)
    assert await host.read(IMEM, 32) == data


@cocotb.test()
async def test_wrong_address_nack(dut):
    """Another I2C device address is NACKed and SDA is left alone."""
    host = await reset(dut)
    await host.start()
    assert not await host.wbyte(0x17 << 1), "chip ACKed a foreign address"
    await host.stop()
    assert await host.read(ID) == ID_VAL


@cocotb.test()
async def test_irq_force(dut):
    """IRQ_FORCE sets flag 0, IRQ_OUT routes it to uo_out[7], write-1-to-clear drops it."""
    host = await reset(dut)
    await host.write(IRQ_OUT, 0x0001)
    await host.write(IRQ_FORCE, 0x0001)
    await ClockCycles(dut.clk, 4)
    assert int(dut.uo_out.value) >> 7 == 1, "IRQ pin did not rise"
    await host.write(IRQ, 0x0001)
    await ClockCycles(dut.clk, 4)
    assert int(dut.uo_out.value) >> 7 == 0, "IRQ pin did not clear"


@cocotb.test()
async def test_uart_tx_persona(dut):
    """Load the UART_TX persona from ROM, transmit bytes on logical pin 7 (uo_out[0])."""
    host = await reset(dut)
    tx, clkdiv = 7, 1
    await host.write(PERS + 0, 0)                 # SEL = UART_TX
    await host.write(PERS + 1, (1 << 2) | 1)      # CTRL: pad = 1, start
    assert await host.read(PERS + 2) & 0x3 == 0x2, "persona load did not finish"
    await host.write(PERS + 2, 0x2)
    ex, sh = await host.read(PERS + 4, 2)
    await host.write(CLKDIV, clkdiv)
    await host.write(EXECCTRL, ex)
    await host.write(SHIFTCTRL, sh)
    await host.write(PIN0, tx << 5 | tx << 10)    # out_base = set_base = tx
    await host.write(PIN1, 1 << 5 | 1 << 10)      # out_count = set_count = 1
    await host.write(PINMAP + tx - 7, 1)
    await host.write(INSTR, SET_PINS_1)           # idle high
    await ClockCycles(dut.clk, 4)

    samples, done = [], False

    async def record():
        while not done:
            await FallingEdge(dut.clk)
            samples.append(int(dut.uo_out.value) & 1)

    cocotb.start_soon(record())
    await host.write(SM_CTRL, 1)
    await host.write(LOAD, 0)
    data = [0x55, 0xA3, 0x0F]
    for b in data:
        await host.write(FIFO_TX, b)
    await ClockCycles(dut.clk, 8 * clkdiv * 11 * 3)
    done = True
    await host.write(LOAD, 1)
    await host.write(SM_CTRL, 0)
    assert uart_decode(samples, 8 * clkdiv) == data
