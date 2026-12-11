"""Phase 5: Tier 2 Bonus Firmware Verification Suite (RTL + Frozen-GDS Black-Box GLS).

Verifies MIPI I3C Basic (SDR) and 10BASE-T Ethernet strictly as reprogrammable
firmware on top of the frozen Phase 4 ASIC design/netlist (zero RTL changes).
"""

from __future__ import annotations

import os
import sys
from typing import List, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TOOLS_DIR = os.path.join(ROOT_DIR, "tools")
ARTIFACTS_DIR = os.path.join(os.path.dirname(__file__), "artifacts")
for d in (ROOT_DIR, TOOLS_DIR, os.path.dirname(__file__)):
    if d not in sys.path:
        sys.path.insert(0, d)

import firmware as fw  # noqa: E402
from protocol_checkers import (  # noqa: E402
    decode_eth_10base_t_frame,
    decode_i3c_sdr_frames,
    write_ascii_and_vcd,
)
from test import (  # noqa: E402
    CMD_CTRL_WR,
    CMD_DBG_RD,
    CMD_READ_16,
    CMD_WRITE_16,
    load_program_spi,
    reset_dut,
    spi_xfer_48,
)


async def spi_xfer_48_sampled(
    dut,
    samples: List[Tuple[int, int]],
    cmd: int,
    ctrl: int,
    addr: int,
    data16: int,
    half_period_clks: int = 4,
) -> int:
    """Execute one 48-bit Host SPI Mode-0 frame while capturing (uio_pad, uio_oe) every cycle."""
    tx_val = (
        ((cmd & 0xFF) << 40)
        | ((ctrl & 0xFF) << 32)
        | ((addr & 0xFF) << 24)
        | (data16 & 0xFFFF)
    )

    def set_spi(sck: int, csn: int, mosi: int) -> None:
        cur = int(dut.ui_in.value) & 0xF8
        dut.ui_in.value = cur | ((mosi & 1) << 2) | ((csn & 1) << 1) | (sck & 1)

    async def step_clks(n: int) -> None:
        for _ in range(n):
            samples.append((int(dut.uio_pad.value), int(dut.uio_oe.value)))
            await RisingEdge(dut.clk)

    set_spi(0, 0, (tx_val >> 47) & 1)
    await step_clks(half_period_clks)

    rx_val = 0
    for bit_idx in range(47, -1, -1):
        mosi = (tx_val >> bit_idx) & 1
        set_spi(0, 0, mosi)
        await step_clks(half_period_clks)
        set_spi(1, 0, mosi)
        miso = int(dut.uo_out.value) & 1
        rx_val = (rx_val << 1) | miso
        await step_clks(half_period_clks)
        set_spi(0, 0, mosi)
        await step_clks(half_period_clks)

    set_spi(0, 1, 0)
    await step_clks(half_period_clks * 2)
    return rx_val & 0xFFFF


async def run_until_halt(
    dut, run_mask: int = 0x3, max_cycles: int = 4500, poll_step: int = 80
) -> List[Tuple[int, int]]:
    """Start selected PEs via pure black-box Host SPI and capture every cycle until halt."""
    samples: List[Tuple[int, int]] = []
    await spi_xfer_48_sampled(dut, samples, CMD_CTRL_WR, 0x00, 0x00, run_mask)

    halted_target = run_mask & 0x3
    cycles = 0
    while cycles < max_cycles:
        for _ in range(poll_step):
            samples.append((int(dut.uio_pad.value), int(dut.uio_oe.value)))
            await RisingEdge(dut.clk)
            cycles += 1
        st = await spi_xfer_48_sampled(dut, samples, CMD_DBG_RD, 0x00, 0x00, 0x0000)
        if (st & halted_target) == halted_target:
            return samples
    raise AssertionError(f"Timed out waiting for halt mask=0x{halted_target:X} after {max_cycles} cycles")


async def write_pmem_word(dut, pmem_addr: int, data16: int) -> None:
    bank = 2 if pmem_addr < 256 else 3
    await spi_xfer_48(dut, CMD_WRITE_16, bank << 6, pmem_addr & 0xFF, data16 & 0xFFFF)


async def read_pmem_word(dut, pmem_addr: int) -> int:
    bank = 2 if pmem_addr < 256 else 3
    return await spi_xfer_48(dut, CMD_READ_16, bank << 6, pmem_addr & 0xFF, 0x0000)


async def dbg_rd(dut, sel: int) -> int:
    return await spi_xfer_48(dut, CMD_DBG_RD, 0x00, sel, 0x0000)


@cocotb.test()
async def test_01_mipi_i3c_basic_sdr_and_parity_error(dut):
    """MIPI I3C Basic SDR (OD 0x7E+W -> PP Sr + dyn_addr + SDR bytes + Odd-Parity T-bit + error test)."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    # Subcase A: Clean MIPI I3C SDR transaction
    await reset_dut(dut)
    dyn_addr7 = 0x2A
    data_bytes = (0xA5, 0x5B)
    await load_program_spi(dut, 0, fw.build_i3c_controller(dyn_addr7=dyn_addr7, data_bytes=data_bytes).assemble())
    await load_program_spi(dut, 1, fw.build_i3c_target(dyn_addr7=dyn_addr7, num_bytes=len(data_bytes)).assemble())
    samples = await run_until_halt(dut, max_cycles=5000)
    write_ascii_and_vcd(
        "i3c_basic_sdr",
        samples,
        ["I3C_SCL", "I3C_SDA"] + [f"P{k}" for k in range(2, 8)],
        ARTIFACTS_DIR,
    )

    assert await dbg_rd(dut, 0x02) == 0x0000  # Both 0x7E+W and dyn_addr+W ACKed (0,0)
    assert await dbg_rd(dut, 0x03) == 0xA55B  # Target captured data bytes
    assert await read_pmem_word(dut, 0x34) == 0x01A5
    assert await read_pmem_word(dut, 0x35) == 0x015B

    segs = decode_i3c_sdr_frames(samples)
    assert len(segs) == 2, f"Expected START + Sr (2 segments), got {segs}"
    assert segs[0]["bytes"] == [0xFC] and segs[0]["ninth_bits"] == [0]
    assert segs[1]["bytes"] == [dyn_addr7 << 1, 0xA5, 0x5B]
    assert segs[1]["ninth_bits"][0] == 0
    assert segs[1]["parity_ok"][1:] == [True, True], f"I3C T-bit parity mismatch: {segs[1]}"
    assert segs[1]["stop"] is True

    # Subcase B: Negative parity-error test (corrupt T-bit on byte index 1)
    await reset_dut(dut)
    await load_program_spi(
        dut,
        0,
        fw.build_i3c_controller(dyn_addr7=dyn_addr7, data_bytes=data_bytes, corrupt_tbit_idx=1).assemble(),
    )
    await load_program_spi(dut, 1, fw.build_i3c_target(dyn_addr7=dyn_addr7, num_bytes=len(data_bytes)).assemble())
    samples_err = await run_until_halt(dut, max_cycles=5000)

    assert await dbg_rd(dut, 0x02) == 0x0000
    assert await dbg_rd(dut, 0x03) == 0xE05B  # Target flagged T-bit parity error (0xE0 | byte)
    assert await read_pmem_word(dut, 0x34) == 0x01A5
    assert await read_pmem_word(dut, 0x35) == 0x005B  # parity_ok=0 stored in bit 8

    segs_err = decode_i3c_sdr_frames(samples_err)
    assert len(segs_err) == 2
    assert segs_err[1]["bytes"] == [dyn_addr7 << 1, 0xA5, 0x5B]
    assert segs_err[1]["parity_ok"][1:] == [True, False], f"Expected byte-1 parity error: {segs_err[1]}"


@cocotb.test()
async def test_02_ethernet_10base_t_nlp_manchester_crc32(dut):
    """IEEE 802.3i 10BASE-T Ethernet (NLP + Manchester Preamble/SFD + Frame + HW CRC-32 FCS + TP_IDL)."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    frame, words = fw.build_eth_frame_words()
    exp_fcs = fw.eth_fcs32(frame)

    for i, w in enumerate(words):
        await write_pmem_word(dut, 0x50 + i, w)

    await load_program_spi(dut, 0, fw.build_eth_10base_t_tx(num_words=len(words)).assemble())
    await load_program_spi(dut, 1, fw.build_eth_10base_t_rx(num_words=len(words)).assemble())
    samples = await run_until_halt(dut, max_cycles=6000)
    write_ascii_and_vcd(
        "eth_10base_t",
        samples,
        ["P0", "P1", "ETH_TDP", "ETH_TDM", "P4", "P5", "P6", "P7"],
        ARTIFACTS_DIR,
    )

    assert await dbg_rd(dut, 0x02) == (exp_fcs & 0xFFFF)
    assert await dbg_rd(dut, 0x03) == 0xE101  # RX verified wire FCS == HW CRC-32

    rx_words = [await read_pmem_word(dut, 0x70 + i) for i in range(len(words))]
    assert rx_words == words, f"RX frame words mismatch: {[hex(x) for x in rx_words]}"

    wire_fcs = (await read_pmem_word(dut, 0x80)) | ((await read_pmem_word(dut, 0x81)) << 16)
    calc_crc = (await read_pmem_word(dut, 0x82)) | ((await read_pmem_word(dut, 0x83)) << 16)
    nlp_cnt = await read_pmem_word(dut, 0x8E)
    assert wire_fcs == exp_fcs, f"Wire FCS 0x{wire_fcs:08X} != 0x{exp_fcs:08X}"
    assert calc_crc == exp_fcs, f"Calc CRC 0x{calc_crc:08X} != 0x{exp_fcs:08X}"
    assert nlp_cnt > 0, "Expected NLP pulse count > 0"

    eth = decode_eth_10base_t_frame(samples, bit_cycles=12)
    assert eth["found"] is True, f"Ethernet decode failed: {eth}"
    assert eth["nlp_cycles"] >= 8
    assert eth["preamble_len"] == 7
    assert eth["sfd"] == 0xD5
    assert eth["frame_bytes"] == frame
    assert eth["fcs_ok"] is True
    assert eth["diff_ok"] is True
    assert eth["tp_idl_cycles"] >= 12
