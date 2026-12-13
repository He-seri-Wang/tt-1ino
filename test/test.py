# TinyCord cocotb testbench: black-box UART verification (RTL and GL sim)
# against Python math golden model (sin/cos, hypot/atan2, exact Q15 division).
# SPDX-License-Identifier: Apache-2.0

import math
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

ACK = 0x06
OP_ROT, OP_VEC, OP_DIV = 0x01, 0x02, 0x03
SCALE = 32768.0  # 1.0 in Q15 / pi angle scale

# Baud presets @ 50 MHz: bit period in clock cycles = 16 * div16
BAUD_115200 = (0b00, 432)   # div16 = 27
BAUD_FAST   = (0b11, 32)    # div16 = 2 (1.5625 Mbaud, fast RTL & GL sim)


class UartIO:
    def __init__(self, dut, baud_sel, bit_cyc):
        self.dut = dut
        self.baud_sel = baud_sel & 0x03
        self.bit_cyc = bit_cyc
        self.poll_cyc = max(1, bit_cyc // 16)
        self.rx_queue = []

    async def send_byte(self, byte):
        dut = self.dut
        base = self.baud_sel
        for b in [0] + [(byte >> i) & 1 for i in range(8)] + [1]:
            dut.ui_in.value = base | (b << 3)
            await ClockCycles(dut.clk, self.bit_cyc)

    async def send_bytes(self, data):
        for b in data:
            await self.send_byte(b)

    async def _monitor(self):
        dut = self.dut
        while True:
            while int(dut.uart_txb.value):
                await ClockCycles(dut.clk, self.poll_cyc)
            await ClockCycles(dut.clk, self.bit_cyc // 2)
            val = 0
            for i in range(8):
                await ClockCycles(dut.clk, self.bit_cyc)
                val |= int(dut.uart_txb.value) << i
            await ClockCycles(dut.clk, self.bit_cyc)
            self.rx_queue.append(val)

    def start_monitor(self):
        cocotb.start_soon(self._monitor())

    async def expect(self, n):
        while len(self.rx_queue) < n:
            await ClockCycles(self.dut.clk, self.bit_cyc)
        return self.rx_queue

    def clear(self):
        self.rx_queue = []


def s16(v):
    v &= 0xFFFF
    return v - 65536 if v & 0x8000 else v


def sat16(v):
    return max(-32768, min(32767, v))


async def reset_dut(dut, baud_sel, cycles=10):
    dut.ena.value = 1
    dut.ui_in.value = 0x08 | (baud_sel & 0x03)  # UART RX idle high
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, cycles)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 100)  # settle 2-FF sync & RX idle filter


async def send_frame(uart, op, x, y, z):
    def w(v):
        v &= 0xFFFF
        return [(v >> 8) & 0xFF, v & 0xFF]

    frame = [op] + w(x) + w(y) + w(z)
    n0 = len(uart.rx_queue)
    await uart.send_bytes(frame)
    q = await uart.expect(n0 + 5)
    assert q[n0] == ACK, f"ACK mismatch: got 0x{q[n0]:02x}"
    rx = s16((q[n0 + 1] << 8) | q[n0 + 2])
    ry = s16((q[n0 + 3] << 8) | q[n0 + 4])
    return rx, ry


@cocotb.test(timeout_time=30, timeout_unit="ms")
async def test_uart_115200(dut):
    """Default 115200 baud @ 50 MHz: end-to-end ROT, VEC, DIV + status pins."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    baud_sel, bit_cyc = BAUD_115200
    await reset_dut(dut, baud_sel)

    assert int(dut.uio_oe.value) == 0, "uio_oe must be 0 (inputs)"
    assert int(dut.uio_out.value) == 0, "uio_out must be 0"

    uart = UartIO(dut, baud_sel, bit_cyc)
    uart.start_monitor()

    tog0 = (int(dut.uo_out.value) >> 2) & 1

    # ROT: (32767, 0) by +45 deg (z = 8192) -> (~23170, ~23170)
    rx, ry = await send_frame(uart, OP_ROT, 32767, 0, 8192)
    exp = round(32767 * math.sqrt(0.5))
    assert abs(rx - exp) <= 12 and abs(ry - exp) <= 12, f"ROT45: ({rx},{ry}) vs {exp}"
    await ClockCycles(dut.clk, bit_cyc)
    assert (int(dut.uo_out.value) & 0x03) == OP_ROT, "op_echo must be ROT"
    tog1 = (int(dut.uo_out.value) >> 2) & 1
    assert tog1 != tog0, "done_tog LED must flip after operation"

    # VEC: (12000, 16000) -> mag=20000, atan2(4,3)
    rx, ry = await send_frame(uart, OP_VEC, 12000, 16000, 0)
    ex_a = round(math.atan2(16000, 12000) / math.pi * SCALE)
    assert abs(rx - 20000) <= 10 and abs(ry - ex_a) <= 12, f"VEC: ({rx},{ry}) vs (20000,{ex_a})"
    await ClockCycles(dut.clk, bit_cyc)
    assert (int(dut.uo_out.value) & 0x03) == OP_VEC, "op_echo must be VEC"

    # DIV: 16384 / 32767 -> ~16385
    rx, ry = await send_frame(uart, OP_DIV, 32767, 16384, 0)
    exp_d = round(16384 / 32767 * SCALE)
    assert abs(rx - exp_d) <= 1 and ry == 0, f"DIV: ({rx},{ry}) vs ({exp_d},0)"
    await ClockCycles(dut.clk, bit_cyc)
    assert (int(dut.uo_out.value) & 0x03) == OP_DIV, "op_echo must be DIV"

    dut._log.info("test_uart_115200 PASSED")


@cocotb.test(timeout_time=30, timeout_unit="ms")
async def test_rotation(dut):
    """ROT: full-circle sin/cos over [-pi, pi) vs math.sin/cos."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    baud_sel, bit_cyc = BAUD_FAST
    await reset_dut(dut, baud_sel)

    uart = UartIO(dut, baud_sel, bit_cyc)
    uart.start_monitor()

    rng = random.Random(123)
    cases = [0, 1, -1, 8192, -8192, 16384, -16384, 16383, -16385, 32767, -32768]
    cases += [rng.randrange(-32768, 32768) for _ in range(16)]

    max_err = 0
    for z in cases:
        ang = z * math.pi / SCALE
        ex = sat16(round(32767 * math.cos(ang)))
        ey = sat16(round(32767 * math.sin(ang)))
        rx, ry = await send_frame(uart, OP_ROT, 32767, 0, z)
        err = max(abs(rx - ex), abs(ry - ey))
        max_err = max(max_err, err)
        assert err <= 12, f"ROT z={z}: got ({rx},{ry}) expected ({ex},{ey}) err={err}"

    dut._log.info(f"test_rotation PASSED (max err {max_err} LSB)")


@cocotb.test(timeout_time=30, timeout_unit="ms")
async def test_vectoring(dut):
    """VEC: magnitude + atan2 across all 4 quadrants and saturation corners."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    baud_sel, bit_cyc = BAUD_FAST
    await reset_dut(dut, baud_sel)

    uart = UartIO(dut, baud_sel, bit_cyc)
    uart.start_monitor()

    rng = random.Random(321)
    cases = [
        (32767, 0), (0, 32767), (-32767, 0), (-32768, 0),
        (0, -32767), (32767, 32767), (-32768, -32768),
        (100, 100), (-100, -100), (1, 32766), (-32766, -1),
        (16384, -16384), (12345, 6789),
    ]
    cases += [
        (rng.randrange(-32768, 32768), rng.randrange(-32768, 32768))
        for _ in range(16)
    ]

    max_err_m = 0
    max_err_a = 0
    for (x, y) in cases:
        if x == 0 and y == 0:
            continue
        r = math.hypot(x, y)
        ex_m = min(32767, round(r))
        ex_a = sat16(round(math.atan2(y, x) / math.pi * SCALE))
        rx, ry = await send_frame(uart, OP_VEC, x, y, 0)
        em = abs(rx - ex_m)
        ea = min(abs(ry - ex_a), 65536 - abs(ry - ex_a))
        ang_tol = max(16, int(12000.0 / r) + 16)
        max_err_m = max(max_err_m, em)
        max_err_a = max(max_err_a, ea)
        assert em <= 10, f"VEC ({x},{y}): mag {rx} != {ex_m} err={em}"
        assert ea <= ang_tol, f"VEC ({x},{y}): ang {ry} != {ex_a} err={ea} (tol {ang_tol})"

    dut._log.info(
        f"test_vectoring PASSED (max mag err {max_err_m}, max ang err {max_err_a} LSB)"
    )


@cocotb.test(timeout_time=30, timeout_unit="ms")
async def test_division(dut):
    """DIV: signed Q15 y/x for |y| < |x| vs exact rounded quotient."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    baud_sel, bit_cyc = BAUD_FAST
    await reset_dut(dut, baud_sel)

    uart = UartIO(dut, baud_sel, bit_cyc)
    uart.start_monitor()

    rng = random.Random(999)
    cases = [
        (32767, 0), (32767, 16384), (16384, -16383), (-32767, 100),
        (32766, -32765), (32767, 1), (-32768, 32767), (-32768, -32767),
        (2, 1), (-3, 2),
    ]
    for _ in range(16):
        x = rng.choice([rng.randrange(2, 32768), rng.randrange(-32768, -1)])
        y = rng.randrange(-abs(x) + 1, abs(x))
        cases.append((x, y))

    max_err = 0
    for (x, y) in cases:
        exp = sat16(round(y / x * SCALE))
        rx, ry = await send_frame(uart, OP_DIV, x, y, 0)
        err = abs(rx - exp)
        max_err = max(max_err, err)
        assert err <= 1 and ry == 0, f"DIV {y}/{x}: got ({rx},{ry}) expected ({exp},0)"

    dut._log.info(f"test_division PASSED (max err {max_err} LSB)")


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def test_frame_sync(dut):
    """Invalid opcodes are ignored (parser resyncs); subsequent frame succeeds."""
    cocotb.start_soon(Clock(dut.clk, 20, unit="ns").start())
    baud_sel, bit_cyc = BAUD_FAST
    await reset_dut(dut, baud_sel)

    uart = UartIO(dut, baud_sel, bit_cyc)
    uart.start_monitor()

    uart.clear()
    await uart.send_bytes([0x00, 0x7F, 0xFF])
    await ClockCycles(dut.clk, 20 * bit_cyc)
    assert len(uart.rx_queue) == 0, f"invalid op produced output: {uart.rx_queue}"

    rx, ry = await send_frame(uart, OP_VEC, 32767, 0, 0)
    assert abs(rx - 32767) <= 10 and abs(ry) <= 12, f"VEC after resync: ({rx},{ry})"

    dut._log.info("test_frame_sync PASSED")
