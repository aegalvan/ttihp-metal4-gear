"""Verilator + cocotb RTL verification for Metal Gear UAV Demo Firmware (zero src/ edits)."""

from __future__ import annotations

import os
import struct
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
TOOLS_DIR = os.path.join(ROOT_DIR, "tools")
WS_DIR = os.path.join(TOOLS_DIR, "wireshark")
FW_UAV_DIR = os.path.join(ROOT_DIR, "firmware", "uav")

for _d in (ROOT_DIR, TOOLS_DIR, WS_DIR, os.path.dirname(__file__)):
    if _d not in sys.path:
        sys.path.insert(0, _d)

from asm import assemble_asm_file  # noqa: E402
from metal4_extcap import (  # noqa: E402
    FLAG_CRC_OK,
    FLAG_FAULT,
    FLAG_MOD,
    FLAG_PPS_LOCK,
    FW_DRONECAN,
    FW_DSHOT_SBUS,
    FW_MAVLINK,
    MODE_FAULT,
    MODE_MOD,
    MODE_PASS,
    PMEM_CAP_RING,
    PMEM_CTRL_FW_ID,
    PMEM_CTRL_MODE,
    PMEM_CTRL_SEQ,
    PROTO_DRONECAN,
    PROTO_DSHOT,
    PROTO_MAVLINK,
    PROTO_SBUS,
    decode_pmem_records,
)
from protocol_checkers import canfd_crc17  # noqa: E402
from test import (  # noqa: E402
    CMD_CTRL_WR,
    CMD_DBG_RD,
    CMD_READ_16,
    CMD_WRITE_16,
    load_program_spi,
    reset_dut,
    spi_xfer_48,
)


def mavlink_x25_crc(frame_bytes_no_stx_no_crc: bytes, crc_extra: int) -> int:
    """Independent pure-Python MAVLink v2 CRC-16/MCRF4XX (X.25)."""
    crc = 0xFFFF
    for b in frame_bytes_no_stx_no_crc + bytes([crc_extra]):
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def dshot_crc4(val12: int) -> int:
    return (val12 ^ (val12 >> 4) ^ (val12 >> 8)) & 0xF


def unpack_sbus_channels(payload: bytes) -> list[int]:
    chs = []
    for idx in range(16):
        bit_pos = idx * 11
        val = 0
        for b in range(11):
            byte_off = 1 + (bit_pos + b) // 8
            bit_in_byte = (bit_pos + b) % 8
            val |= ((payload[byte_off] >> bit_in_byte) & 1) << b
        chs.append(val)
    return chs


async def write_pmem(dut, addr: int, val: int) -> None:
    bank = 2 if addr < 256 else 3
    await spi_xfer_48(dut, CMD_WRITE_16, bank << 6, addr & 0xFF, val & 0xFFFF)


async def read_pmem(dut, addr: int) -> int:
    bank = 2 if addr < 256 else 3
    return await spi_xfer_48(dut, CMD_READ_16, bank << 6, addr & 0xFF, 0x0000)


async def load_and_run_uav(dut, asm_name: str, mode: int, max_cycles: int = 120_000, pps_hi: bool = True) -> list[int]:
    path = os.path.join(FW_UAV_DIR, asm_name)
    img = assemble_asm_file(path)
    assert len(img.pe0_words) <= 256, f"{asm_name} PE0 exceeds 256 words"
    assert len(img.pe1_words) <= 256, f"{asm_name} PE1 exceeds 256 words"

    await reset_dut(dut)
    # Drive I[0] = ui_in[3] (1PPS lock input) and commit before spi_xfer_48 reads ui_in
    if pps_hi:
        dut.ui_in.value = int(dut.ui_in.value) | 0x08
    else:
        dut.ui_in.value = int(dut.ui_in.value) & ~0x08
    await ClockCycles(dut.clk, 1)

    await load_program_spi(dut, 0, img.pe0_words)
    await load_program_spi(dut, 1, img.pe1_words)
    for addr, val in img.pmem_init.items():
        await write_pmem(dut, addr, val)
    await write_pmem(dut, PMEM_CTRL_MODE, mode)
    await write_pmem(dut, PMEM_CTRL_SEQ, 0)

    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0003)

    cyc = 0
    step = 2000
    while cyc < max_cycles:
        await ClockCycles(dut.clk, step)
        cyc += step
        st = await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x00, 0x0000)
        if (st & 0x3) == 0x3:
            break
    else:
        pc = await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x01, 0x0000)
        raise AssertionError(
            f"{asm_name} mode={mode} timed out after {max_cycles} cyc (pc0=0x{pc & 0xFF:02X}, pc1=0x{(pc >> 8) & 0xFF:02X})"
        )

    pmem = [0] * 256
    nrecs = await read_pmem(dut, PMEM_CTRL_SEQ)
    pmem[PMEM_CTRL_SEQ] = nrecs
    for a in range(PMEM_CAP_RING, min(256, PMEM_CAP_RING + 100)):
        pmem[a] = await read_pmem(dut, a)
    return pmem


@cocotb.test()
async def test_01_mavlink_v2_mitm_modes(dut):
    """Verify mavlink_v2_demo.asm in Pass-Through, MOD Payload, and Fault Inject on real RTL."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    for mode in (MODE_PASS, MODE_MOD, MODE_FAULT):
        pmem = await load_and_run_uav(dut, "mavlink_v2_demo.asm", mode=mode, max_cycles=80_000, pps_hi=True)
        recs = decode_pmem_records(pmem, fw_id=FW_MAVLINK, mode=mode)
        assert len(recs) == 2, f"mode={mode}: expected 2 MAVLink records, got {len(recs)}"

        hb, att = recs[0], recs[1]
        assert hb.proto == PROTO_MAVLINK and att.proto == PROTO_MAVLINK
        assert hb.meta16 == 0 and att.meta16 == 30
        assert (hb.flags & FLAG_PPS_LOCK) and (att.flags & FLAG_PPS_LOCK)
        assert att.timer_cyc24 > hb.timer_cyc24

        # HEARTBEAT must ALWAYS have valid CRC-16 X.25 (CRC_EXTRA=50)
        assert len(hb.payload) == 21 and hb.payload[0] == 0xFD
        hb_crc_wire = int.from_bytes(hb.payload[-2:], "little")
        assert hb_crc_wire == mavlink_x25_crc(hb.payload[1:-2], 50)
        assert (hb.flags & FLAG_CRC_OK) != 0

        # ATTITUDE (LEN=28 -> 40 bytes total)
        assert len(att.payload) == 40 and att.payload[0] == 0xFD
        att_crc_wire = int.from_bytes(att.payload[-2:], "little")
        att_crc_calc = mavlink_x25_crc(att.payload[1:-2], 39)
        roll, pitch = struct.unpack("<ff", att.payload[14:22])

        if mode == MODE_PASS:
            assert att_crc_wire == att_crc_calc, f"PASS CRC mismatch: 0x{att_crc_wire:04X} != 0x{att_crc_calc:04X}"
            assert abs(roll - 0.10) < 1e-4 and abs(pitch - (-0.05)) < 1e-4
            assert (att.flags & FLAG_CRC_OK) != 0 and (att.flags & FLAG_MOD) == 0
        elif mode == MODE_MOD:
            assert att_crc_wire == att_crc_calc, f"MOD CRC mismatch: 0x{att_crc_wire:04X} != 0x{att_crc_calc:04X}"
            assert abs(roll - 0.7854) < 1e-3 and abs(pitch - (-0.5236)) < 1e-3
            assert (att.flags & FLAG_MOD) != 0 and (att.flags & FLAG_CRC_OK) != 0
        else:  # MODE_FAULT
            assert att_crc_wire != att_crc_calc, "FAULT mode must corrupt ATTITUDE CRC-16"
            assert (att_crc_wire ^ att_crc_calc) == 0x00FF
            assert (att.flags & FLAG_FAULT) != 0 and (att.flags & FLAG_CRC_OK) == 0


@cocotb.test()
async def test_02_dronecan_fd_nodestatus(dut):
    """Verify dronecan_demo.asm (29-bit ext CAN-FD, BRS, NodeStatus, HW CRC-17)."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    for mode in (MODE_PASS, MODE_MOD, MODE_FAULT):
        pmem = await load_and_run_uav(dut, "dronecan_demo.asm", mode=mode, max_cycles=40_000, pps_hi=True)
        recs = decode_pmem_records(pmem, fw_id=FW_DRONECAN, mode=mode)
        assert len(recs) == 1, f"mode={mode}: expected 1 DroneCAN record, got {len(recs)}"
        dc = recs[0]
        assert dc.proto == PROTO_DRONECAN
        assert (dc.flags & FLAG_PPS_LOCK) != 0
        assert dc.can_id == 0x1001552A, f"Unexpected CAN ID 0x{dc.can_id:08X}"
        assert len(dc.payload) == 8
        assert dc.payload[0:4] == bytes([0x78, 0x00, 0x00, 0x00])  # uptime = 120s
        assert dc.payload[7] == 0xC1  # UAVCAN single-frame tail byte

        exp_health = 0xD0 if mode == MODE_MOD else 0x00
        assert dc.payload[4] == exp_health, f"mode={mode}: byte4=0x{dc.payload[4]:02X} != 0x{exp_health:02X}"

        # Independent CAN-FD CRC-17 calculation across all 105 pre-CRC bits
        cid = 0x1001552A
        w1 = (0 << 11) | ((cid >> 18) & 0x7FF)
        w2 = (1 << 13) | (1 << 12) | ((cid >> 6) & 0xFFF)
        w3 = ((cid & 0x3F) << 4) | 0b0101
        bit_str = f"{w1:012b}{w2:014b}{w3:010b}{0x08:05b}" + "".join(f"{b:08b}" for b in dc.payload)
        exp_crc17 = canfd_crc17([int(c) for c in bit_str])

        if mode in (MODE_PASS, MODE_MOD):
            assert dc.extra == exp_crc17, f"mode={mode}: wire CRC17 0x{dc.extra:05X} != 0x{exp_crc17:05X}"
            assert (dc.flags & FLAG_CRC_OK) != 0
        else:
            assert dc.extra == (exp_crc17 ^ 0x1), f"mode=FAULT: expected flipped LSB CRC17"
            assert (dc.flags & FLAG_FAULT) != 0 and (dc.flags & FLAG_CRC_OK) == 0


@cocotb.test()
async def test_03_dshot600_and_sbus(dut):
    """Verify dshot_sbus_demo.asm (DShot600 pulse-width + HW CRC-4 + inverted 8E2 SBUS)."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())

    for mode in (MODE_PASS, MODE_MOD, MODE_FAULT):
        pmem = await load_and_run_uav(dut, "dshot_sbus_demo.asm", mode=mode, max_cycles=320_000, pps_hi=True)
        recs = decode_pmem_records(pmem, fw_id=FW_DSHOT_SBUS, mode=mode)
        assert len(recs) == 2, f"mode={mode}: expected 2 records (DShot+SBUS), got {len(recs)}"

        ds, sb = recs[0], recs[1]
        assert ds.proto == PROTO_DSHOT and len(ds.payload) == 2
        assert (ds.flags & FLAG_PPS_LOCK) != 0 and (sb.flags & FLAG_PPS_LOCK) != 0
        w = int.from_bytes(ds.payload, "big")
        throttle = (w >> 5) & 0x7FF
        telem = (w >> 4) & 0x1
        crc_rx = w & 0xF
        exp_throttle = 1848 if mode == MODE_MOD else 1048
        exp_crc = dshot_crc4((exp_throttle << 1) | 1)
        assert throttle == exp_throttle and telem == 1
        if mode == MODE_FAULT:
            assert crc_rx == (exp_crc ^ 1)
            assert (ds.flags & FLAG_FAULT) != 0
        else:
            assert crc_rx == exp_crc
            assert (ds.flags & FLAG_CRC_OK) != 0

        assert sb.proto == PROTO_SBUS and len(sb.payload) == 25
        assert sb.payload[0] == 0x0F and sb.payload[24] == 0x00
        assert sb.meta16 == 0, f"Expected 0 SBUS 8E2 parity errors, got {sb.meta16}"
        chs = unpack_sbus_channels(sb.payload)
        assert chs[:4] == [1500, 992, 1720, 1000], f"Unexpected SBUS channels: {chs[:4]}"
        assert sb.payload[23] == (0x0C if mode == MODE_FAULT else 0x00)
