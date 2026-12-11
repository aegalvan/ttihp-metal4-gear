"""Gate 3A: Tier 1 Protocol & Reverse-Engineering Verilator+cocotb Verification Suite."""

from __future__ import annotations

import os
import sys
from typing import List, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TOOLS_DIR = os.path.join(ROOT_DIR, "tools")
ARTIFACTS_DIR = os.path.join(os.path.dirname(__file__), "artifacts")
for d in (ROOT_DIR, TOOLS_DIR, os.path.dirname(__file__)):
    if d not in sys.path:
        sys.path.insert(0, d)

import firmware as fw  # noqa: E402
from protocol_checkers import (  # noqa: E402
    canfd_crc17,
    canfd_crc21,
    decode_canfd_frame,
    decode_i2c_bus,
    decode_qspi_nibbles,
    decode_rle_trace,
    decode_spi_transfer,
    decode_uart_frames,
    decode_usb_fs_packets,
    usb_crc5,
    usb_crc16,
    write_ascii_and_vcd,
)
from test import (  # noqa: E402
    CMD_CTRL_WR,
    CMD_DBG_RD,
    CMD_READ_16,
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
    dut, run_mask: int = 0x3, max_cycles: int = 3500, poll_step: int = 80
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


async def read_pmem_word(dut, pmem_addr: int) -> int:
    bank = 2 if pmem_addr < 256 else 3
    return await spi_xfer_48(dut, CMD_READ_16, bank << 6, pmem_addr & 0xFF, 0x0000)


async def dbg_rd(dut, sel: int) -> int:
    return await spi_xfer_48(dut, CMD_DBG_RD, 0x00, sel, 0x0000)


@cocotb.test()
async def test_01_uart_loopback_and_framing_error(dut):
    """UART 8N1 TX->RX loopback + framing error detection (3 Mbps @ 60 MHz)."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    # Subcase A: Clean UART 8N1 "WF!"
    await reset_dut(dut)
    msg = b"WF!"
    await load_program_spi(dut, 0, fw.build_uart_tx(msg=msg, inject_framing_err=False).assemble())
    await load_program_spi(dut, 1, fw.build_uart_rx(nbytes=len(msg)).assemble())
    samples = await run_until_halt(dut)
    write_ascii_and_vcd("01_uart_ok", samples, ["UART_IO"] + [f"P{k}" for k in range(1, 8)], ARTIFACTS_DIR)

    decoded = decode_uart_frames(samples, bit_cycles=20, pin_idx=0)
    assert decoded == [(b, True) for b in msg], f"UART wire decode mismatch: {decoded}"
    for i, b in enumerate(msg):
        assert await read_pmem_word(dut, i) == b
    assert await dbg_rd(dut, 0x02) == len(msg)
    assert await dbg_rd(dut, 0x03) == len(msg)  # no framing error
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1

    # Subcase B: Framing error injection (stop=0 on byte 'E')
    await reset_dut(dut)
    await load_program_spi(dut, 0, fw.build_uart_tx(msg=b"E", inject_framing_err=True).assemble())
    await load_program_spi(dut, 1, fw.build_uart_rx(nbytes=1).assemble())
    samples_err = await run_until_halt(dut)
    write_ascii_and_vcd("01b_uart_ferr", samples_err, ["UART_IO"] + [f"P{k}" for k in range(1, 8)], ARTIFACTS_DIR)

    decoded_err = decode_uart_frames(samples_err, bit_cycles=20, pin_idx=0)
    assert decoded_err == [(ord("E"), False)], f"Expected framing error frame, got {decoded_err}"
    assert await dbg_rd(dut, 0x03) == 0x8001, "Expected framing error flag bit 15 in PE1 mailbox"


@cocotb.test()
async def test_02_spi_modes_0_to_3(dut):
    """Dual-PE full-duplex SPI Controller <-> Target across all 4 modes (CPOL/CPHA 0..3)."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    ctrl_bytes = [0xA5, 0x3C]
    targ_bytes = [0x5A, 0xC3]

    for mode in range(4):
        await reset_dut(dut)
        await load_program_spi(dut, 0, fw.build_spi_controller(mode, ctrl_bytes, half_cyc=8).assemble())
        await load_program_spi(dut, 1, fw.build_spi_target(mode, targ_bytes).assemble())
        samples = await run_until_halt(dut, max_cycles=3500)
        write_ascii_and_vcd(
            f"02_spi_mode{mode}",
            samples,
            ["SCK", "MOSI", "MISO", "CS_N", "P4", "P5", "P6", "P7"],
            ARTIFACTS_DIR,
        )

        mosi_wire, miso_wire = decode_spi_transfer(samples, cpol=(mode >> 1) & 1, cpha=mode & 1)
        assert mosi_wire == ctrl_bytes, f"Mode {mode} MOSI mismatch: {mosi_wire}"
        assert miso_wire == targ_bytes, f"Mode {mode} MISO mismatch: {miso_wire}"
        for i, exp in enumerate(targ_bytes):
            assert await read_pmem_word(dut, i) == exp
        for i, exp in enumerate(ctrl_bytes):
            assert await read_pmem_word(dut, 0x10 + i) == exp


@cocotb.test()
async def test_03_qspi_4bit_nibble_transfer(dut):
    """QSPI 4-bit parallel nibble atomic PIN_SET/PIN_RD loopback on P[5:0]."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)
    nibs = [0xA, 0x5, 0xC, 0x3, 0xF, 0x0, 0x9, 0x6]

    await load_program_spi(dut, 0, fw.build_qspi_controller(nibs, half_cyc=8).assemble())
    await load_program_spi(dut, 1, fw.build_qspi_target(len(nibs), pmem_base=0x20).assemble())
    samples = await run_until_halt(dut)
    write_ascii_and_vcd(
        "03_qspi_nibbles",
        samples,
        ["IO0", "IO1", "IO2", "IO3", "SCK", "CS_N", "P6", "P7"],
        ARTIFACTS_DIR,
    )

    wire_nibs = decode_qspi_nibbles(samples)
    assert wire_nibs == nibs, f"QSPI wire mismatch: {wire_nibs}"
    for i, exp in enumerate(nibs):
        assert await read_pmem_word(dut, 0x20 + i) == exp


@cocotb.test()
async def test_04_i2c_controller_target_stretch_and_arb(dut):
    """Open-drain I2C Controller + Target with SCL clock stretching & bus arbitration loss."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    # Subcase A: Full I2C write + 32-cycle Target clock stretch
    await reset_dut(dut)
    await load_program_spi(dut, 0, fw.build_i2c_controller(0x52, 0xA5, half_cyc=12).assemble())
    await load_program_spi(dut, 1, fw.build_i2c_target(0x52, stretch_cyc=32, pmem_base=0x22).assemble())
    samples = await run_until_halt(dut, max_cycles=4000)
    write_ascii_and_vcd("04_i2c_stretch", samples, ["SCL", "SDA"] + [f"P{k}" for k in range(2, 8)], ARTIFACTS_DIR)

    bus = decode_i2c_bus(samples)
    assert bus["events"] == ["START", "STOP"], f"I2C framing error: {bus}"
    assert bus["bytes"] == [(0xA4, 0), (0xA5, 0)], f"I2C bytes/ACK mismatch: {bus}"
    assert bus["max_scl_low_cycles"] >= 32, f"Expected >=32 cyc SCL stretch, got {bus['max_scl_low_cycles']}"
    assert await dbg_rd(dut, 0x02) == 0x0000  # Both ACKs == 0, no arb loss
    assert await dbg_rd(dut, 0x03) == 0x01A5  # Target matched 0x52 & received 0xA5

    # Subcase B: External contender pulls SDA dominant low -> Controller loses arbitration gracefully
    await reset_dut(dut)
    await load_program_spi(dut, 0, fw.build_i2c_controller(0x7F, 0x55, half_cyc=12).assemble())
    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0001)  # Start PE0 only
    dut.uio_in.value = 0xFD  # External master pulls P[1] (SDA) low
    for _ in range(10):
        await ClockCycles(dut.clk, 100)
        if (await dbg_rd(dut, 0x00) & 0x1) == 1:
            break
    dut.uio_in.value = 0xFF
    mbox = await dbg_rd(dut, 0x02)
    assert (mbox & 0x8000) == 0x8000, f"Expected I2C arbitration loss flag, got 0x{mbox:04X}"
    assert (int(dut.uio_oe.value) & 0x03) == 0x00, "Controller must release SCL/SDA after arb loss"


@cocotb.test()
async def test_05_usb_fs_12mbps_token_data_handshake(dut):
    """USB 1.1 Full-Speed (12 Mbps @ 60 MHz): Token OUT + Data0 (bit-stuffed) + SE0 EOP + Device ACK."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    payload = b"\xFF\x7E"
    addr7, endp4 = 0x15, 0x2
    await load_program_spi(dut, 0, fw.build_usb_fs_host_tx(addr7, endp4, payload).assemble())
    await load_program_spi(dut, 1, fw.build_usb_fs_device_rx().assemble())
    samples = await run_until_halt(dut, max_cycles=3000)
    write_ascii_and_vcd("05_usb_fs_12mbps", samples, ["DP", "DM"] + [f"P{k}" for k in range(2, 8)], ARTIFACTS_DIR)

    pkts = decode_usb_fs_packets(samples, dp=0, dm=1, bit_cycles=5)
    assert len(pkts) == 3, f"Expected 3 USB packets (OUT, DATA0, ACK), got {len(pkts)}: {pkts}"
    assert pkts[0]["pid"] == 0xE1 and pkts[0]["crc_ok"] and pkts[0]["se0_bits"] >= 2
    assert pkts[0]["addr"] == addr7 and pkts[0]["endp"] == endp4
    assert pkts[1]["pid"] == 0xC3 and pkts[1]["crc_ok"] and pkts[1]["se0_bits"] >= 2
    assert pkts[1]["payload"] == payload
    assert pkts[2]["pid"] == 0xD2 and pkts[2]["pid_ok"] and pkts[2]["se0_bits"] >= 2

    assert await read_pmem_word(dut, 0x30) == usb_crc5((endp4 << 7) | addr7)
    assert await read_pmem_word(dut, 0x31) == usb_crc16(payload)
    assert await read_pmem_word(dut, 0x32) == 0x00D2  # Host received ACK PID
    assert await read_pmem_word(dut, 0x37) == 0x7EFF  # Device received exact payload
    assert await dbg_rd(dut, 0x03) == 0x4FFE          # Exact USB CRC-16 good residue


@cocotb.test()
async def test_06_can_fd_arbitration_brs_and_crc17_21(dut):
    """CAN-FD wired-AND arbitration race, mid-frame BRS rate switch, and CRC-17 + CRC-21 checks."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    # Subcase A: CAN-FD CRC-17 + Dual-PE Contention Arbitration (0x123 beats 0x127 at bit 9)
    await reset_dut(dut)
    payload2 = b"\xA5\x5A"
    tx17, pre_bits17 = fw.build_can_fd_tx(arb_id11=0x123, payload=payload2, arb_div=30, data_div=10, crc_mode=17)
    await load_program_spi(dut, 0, tx17.assemble())
    await load_program_spi(dut, 1, fw.build_can_fd_contender(arb_id11=0x127, arb_div=30).assemble())
    samples17 = await run_until_halt(dut, max_cycles=3500)
    write_ascii_and_vcd("06a_canfd_crc17_arb", samples17, ["CAN_BUS"] + [f"P{k}" for k in range(1, 8)], ARTIFACTS_DIR)

    # PE1 must lose at exact bit index 9 (ID[2]: PE0=0 vs PE1=1) and set 0xB009
    assert await dbg_rd(dut, 0x03) == 0xB009, f"Expected PE1 loss at bit 9 (0xB009), got 0x{await dbg_rd(dut, 0x03):04X}"
    # Verify wire CAN-FD BRS frame cleanly with independent CRC-17 check (unstuffed header+payload)
    dec17 = decode_canfd_frame(samples17, pin=0, arb_div=30, data_div=10, brs_switch_after_bits=17, stuff_mode=False)
    assert dec17["found"], "No CAN-FD SOF found on wire"
    bits17 = dec17["bits"]
    # Note: Decode raw stuffed frame via independent CAN unstuffing across the post-ID11 segment too:
    # Build expected pre-CRC logical bit sequence [SOF, ID11, RRS/IDE/FDF/res/BRS(00101), ESI/DLC(00010), 0xA5, 0x5A]
    exp_bits17 = (
        [0]
        + [((0x123 >> s) & 1) for s in range(10, -1, -1)]
        + [0, 0, 1, 0, 1]
        + [0, 0, 0, 1, 0]
        + [((b >> s) & 1) for b in payload2 for s in range(7, -1, -1)]
    )
    assert len(exp_bits17) == pre_bits17
    exp_crc17 = canfd_crc17(exp_bits17)
    hw_crc17 = (await read_pmem_word(dut, 0x40)) | ((await read_pmem_word(dut, 0x41)) << 16)
    assert hw_crc17 == exp_crc17, f"CAN-FD CRC-17 mismatch: RTL=0x{hw_crc17:05X} != REF=0x{exp_crc17:05X}"

    # Verify wire bits against dynamically stuffed CAN-FD frame (arb@30, data@10 with CRC-17 appended!)
    dec17_s = decode_canfd_frame(samples17, pin=0, arb_div=30, data_div=10, brs_switch_after_bits=17, stuff_mode=True)
    # Wait: SOF+ID11 used PRET unstuffed + [Ctrl..CRC] stuffed -> verify data+CRC bits match exp_crc17!
    wire_crc17 = 0
    crc17_wire_bits = dec17_s["bits"][pre_bits17 : pre_bits17 + 17]
    for b in crc17_wire_bits:
        wire_crc17 = (wire_crc17 << 1) | b
    assert dec17_s["bits"][:pre_bits17] == exp_bits17
    assert wire_crc17 == exp_crc17, f"Wire CRC-17 0x{wire_crc17:05X} != 0x{exp_crc17:05X}"

    # Subcase B: CAN-FD CRC-21 with 4-byte payload triggering 5-same bit stuffing in fast data phase
    await reset_dut(dut)
    payload4 = b"\x12\x34\x00\xFF"
    tx21, pre_bits21 = fw.build_can_fd_tx(arb_id11=0x2A5, payload=payload4, arb_div=30, data_div=10, crc_mode=21)
    await load_program_spi(dut, 0, tx21.assemble())
    samples21 = await run_until_halt(dut, run_mask=0x1, max_cycles=3500)
    write_ascii_and_vcd("06b_canfd_crc21_brs", samples21, ["CAN_BUS"] + [f"P{k}" for k in range(1, 8)], ARTIFACTS_DIR)

    exp_bits21 = (
        [0]
        + [((0x2A5 >> s) & 1) for s in range(10, -1, -1)]
        + [0, 0, 1, 0, 1]
        + [0, 0, 1, 0, 0]
        + [((b >> s) & 1) for b in payload4 for s in range(7, -1, -1)]
    )
    assert len(exp_bits21) == pre_bits21
    exp_crc21 = canfd_crc21(exp_bits21)
    hw_crc21 = (await read_pmem_word(dut, 0x40)) | ((await read_pmem_word(dut, 0x41)) << 16)
    assert hw_crc21 == exp_crc21, f"CAN-FD CRC-21 mismatch: RTL=0x{hw_crc21:06X} != REF=0x{exp_crc21:06X}"

    dec21_s = decode_canfd_frame(samples21, pin=0, arb_div=30, data_div=10, brs_switch_after_bits=17, stuff_mode=True)
    assert dec21_s["bits"][:pre_bits21] == exp_bits21
    wire_crc21 = 0
    for b in dec21_s["bits"][pre_bits21 : pre_bits21 + 21]:
        wire_crc21 = (wire_crc21 << 1) | b
    assert wire_crc21 == exp_crc21, f"Wire CRC-21 0x{wire_crc21:06X} != 0x{exp_crc21:06X}"


@cocotb.test()
async def test_07_triggered_edge_timestamp_sniffer(dut):
    """Reverse-engineering demo: Hardware Pattern Matcher arms Edge-Timestamp Trace Unit into PMEM."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    await load_program_spi(dut, 0, fw.build_sniffer_target_tx().assemble())
    await load_program_spi(dut, 1, fw.build_sniffer_trigger_pe(pmem_word_base=0x80).assemble())
    samples = await run_until_halt(dut, max_cycles=2000)
    write_ascii_and_vcd("07_triggered_sniffer", samples, ["CH0", "CH1"] + [f"P{k}" for k in range(2, 8)], ARTIFACTS_DIR)

    wr_off = await dbg_rd(dut, 0x04)
    assert wr_off >= 5, f"Expected >=5 RLE trace entries in PMEM, got {wr_off}"
    raw_words = [await read_pmem_word(dut, 0x80 + idx) for idx in range(wr_off)]
    rle_events = decode_rle_trace(raw_words)
    pins_seq = [pins & 0x3 for _, pins in rle_events]
    # Pre-trigger edges (0x1, 0x2) were skipped; post-trigger burst (0x1, 0x2, 0x0, 0x3, 0x0) was captured!
    assert pins_seq[-5:] == [0x1, 0x2, 0x0, 0x3, 0x0], f"Unexpected RLE pin sequence: {pins_seq} ({rle_events})"
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1
    assert await dbg_rd(dut, 0x03) == 0xCAFE


@cocotb.test()
async def test_08_dual_core_mitm_fault_injector(dut):
    """Reverse-engineering demo: PE0 matches target byte 0xA5 and triggers PE1 @DEADLINE glitch."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    glitch_width = 20
    await load_program_spi(dut, 0, fw.build_mitm_snoop_pe(target_byte=0xA5).assemble())
    await load_program_spi(dut, 1, fw.build_mitm_injector_pe(glitch_delay_cyc=16, glitch_width_cyc=glitch_width).assemble())

    samples: List[Tuple[int, int]] = []
    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0003)  # Run PE0 + PE1

    async def drive_victim_byte(val: int, bit_cyc: int = 20) -> None:
        frame = [0] + [(val >> b) & 1 for b in range(8)] + [1]
        for bit in frame:
            dut.uio_in.value = 0xFF if bit else 0xFE
            for _ in range(bit_cyc):
                samples.append((int(dut.uio_pad.value), int(dut.uio_oe.value)))
                await RisingEdge(dut.clk)

    # Idle high while PEs initialize
    dut.uio_in.value = 0xFF
    for _ in range(30):
        samples.append((int(dut.uio_pad.value), int(dut.uio_oe.value)))
        await RisingEdge(dut.clk)

    # Non-target frame 0x55 (must NOT trigger glitch)
    await drive_victim_byte(0x55)
    assert (int(dut.uio_oe.value) & 0x01) == 0
    st_mid = await spi_xfer_48_sampled(dut, samples, CMD_DBG_RD, 0x00, 0x00, 0x0000)
    assert (st_mid & 0x03) == 0x00

    # Target frame 0xA5 (must trigger PE0 -> PE1 1-cycle cross-core trigger + 20-cycle dominant low glitch)
    await drive_victim_byte(0xA5)
    dut.uio_in.value = 0xFF
    for _ in range(120):
        samples.append((int(dut.uio_pad.value), int(dut.uio_oe.value)))
        await RisingEdge(dut.clk)
    st_end = await spi_xfer_48_sampled(dut, samples, CMD_DBG_RD, 0x00, 0x00, 0x0000)
    assert (st_end & 0x03) == 0x03, f"Expected both PEs halted after MITM glitch, got st=0x{st_end:04X}"

    write_ascii_and_vcd("08_mitm_fault_inject", samples, ["BUS_P0"] + [f"P{k}" for k in range(1, 8)], ARTIFACTS_DIR)

    # Measure exact PE1 glitch pulse duration on P[0]
    glitch_cycles = sum(1 for pad, oe in samples if (oe & 0x01) == 1 and (pad & 0x01) == 0)
    assert glitch_cycles == glitch_width, f"Expected exact {glitch_width}-cycle fault pulse, got {glitch_cycles}"
    assert await dbg_rd(dut, 0x02) == 0x00A5
    assert await dbg_rd(dut, 0x03) == 0xFA17
    assert ((int(dut.uo_out.value) >> 1) & 1) == 1
