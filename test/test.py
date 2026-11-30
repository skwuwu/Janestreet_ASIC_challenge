# SPDX-FileCopyrightText: © 2024 Tiny Tapeout
# SPDX-License-Identifier: Apache-2.0

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

DONE, PASS, FAIL = 0x01, 0x02, 0x04


def status(dut):
    # uo_out[7:3] folds SRAM data and is X until the first read; use [2:0]
    v = dut.uo_out.value
    return sum(1 << i for i in range(3) if str(v[i]) == "1")


async def run_bist(dut, seed):
    dut.ena.value = 1
    dut.ui_in.value = seed
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    for _ in range(600):
        await ClockCycles(dut.clk, 1)
        if status(dut) & DONE:
            break
    return status(dut)


@cocotb.test()
async def test_sram_bist(dut):
    cocotb.start_soon(Clock(dut.clk, 16, unit="ns").start())
    for seed in (0x0, 0x5, 0xA, 0xF):
        out = await run_bist(dut, seed)
        dut._log.info(f"seed={seed:#x} uo_out={out:#04x}")
        assert out & DONE, "BIST did not finish"
        assert out & PASS and not out & FAIL, f"SRAM readback mismatch (seed {seed:#x})"
