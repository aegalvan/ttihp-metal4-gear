"""MIPI I3C Basic (SDR) Controller + Target Firmware (Tier 2 on Frozen GDS)."""

from __future__ import annotations

import os
import sys
from typing import Sequence

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, PinGroup, PinRdSrc

I3C_SCL = 0  # P[0], bit mask 0x1
I3C_SDA = 1  # P[1], bit mask 0x2


def _od_low(p: Program, mask: int) -> None:
    p.pin_set(PinGroup.P_LO, mask, 0x0, oe=1)


def _od_rel(p: Program, mask: int) -> None:
    p.pin_set(PinGroup.P_LO, mask, 0x0, oe=0)


def _pp_set(p: Program, mask: int, val4: int) -> None:
    p.pin_set(PinGroup.P_LO, mask, val4, oe=1)


def build_i3c_controller(
    dyn_addr7: int = 0x2A,
    data_bytes: Sequence[int] = (0xA5, 0x5B),
    half_cyc_od: int = 16,
    half_cyc_pp: int = 6,
    pmem_base: int = 0x30,
    startup_wait: int = 24,
    corrupt_tbit_idx: int = -1,
) -> Program:
    """MIPI I3C Basic SDR Controller:

    1. Open-Drain START -> 0x7E+W broadcast header (oe=0 for '1') -> Open-Drain ACK.
    2. Push-Pull switch -> Repeated START (Sr) -> dyn_addr7+W (oe=1 push-pull) -> ACK.
    3. Fast Push-Pull SDR Data bytes + 9th-clock Odd-Parity T-Bit (active push-pull) -> STOP.
    4. Stores ACK bitmap R4 ([1]=0x7E_ack, [0]=addr_ack) to PMEM[pmem_base] & HOST_MAILBOX.
    """
    p = Program("i3c_ctrl")
    p.cfg_pins(own_p=0x03, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1
    _od_rel(p, 0x3)
    p.wait_cyc(min(64, max(1, startup_wait)))

    # 1. Open-Drain START
    _od_low(p, 0x2)
    p.wait_cyc(half_cyc_od)
    _od_low(p, 0x1)
    p.wait_cyc(half_cyc_od)

    p.movi(R4, 0)       # ACK bitmap
    p.movi(R5, 0x0080)  # MSB mask

    # 2. Open-Drain 0x7E+W (0xFC) broadcast header
    p.movi(R0, 0xFC)
    p.loop_set(8)
    p.label("od_hdr_bit")
    p.tst(R0, R5)
    p.br_ne("od_hdr_sda1")
    _od_low(p, 0x2)
    p.wait_cyc(half_cyc_od)
    _od_rel(p, 0x1)
    p.wait_cyc(half_cyc_od)
    p.jmp("od_hdr_clk_dn")
    p.label("od_hdr_sda1")
    _od_rel(p, 0x2)
    p.wait_cyc(half_cyc_od)
    _od_rel(p, 0x1)
    p.wait_cyc(half_cyc_od)
    p.label("od_hdr_clk_dn")
    _od_low(p, 0x1)
    p.wait_cyc(half_cyc_od)
    p.shl(R0, R0, amt=1)
    p.loop_end("od_hdr_bit")

    # Open-Drain 9th ACK clock for 0x7E+W
    _od_rel(p, 0x2)
    p.wait_cyc(half_cyc_od)
    _od_rel(p, 0x1)
    p.wait_cyc(max(1, half_cyc_od // 2))
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.wait_cyc(max(1, half_cyc_od - (half_cyc_od // 2)))
    _od_low(p, 0x1)
    p.wait_cyc(half_cyc_od)
    p.shr(R2, R2, amt=1)
    p.or_(R4, R2)

    # 3. Transition to Push-Pull SDR & issue Repeated START (Sr)
    _pp_set(p, 0x2, 0x2)  # SDA = 1 push-pull while SCL = 0
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x1, 0x1)  # SCL = 1 push-pull
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x2, 0x0)  # SDA = 0 push-pull (Sr!)
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x1, 0x0)  # SCL = 0 push-pull
    p.wait_cyc(half_cyc_pp)

    # 4. Push-Pull Dynamic Address + W(0)
    addr_byte = ((dyn_addr7 & 0x7F) << 1) | 0x0
    p.movi(R0, addr_byte)
    p.loop_set(8)
    p.label("pp_addr_bit")
    p.tst(R0, R5)
    p.br_ne("pp_addr_sda1")
    _pp_set(p, 0x2, 0x0)
    p.jmp("pp_addr_clk")
    p.label("pp_addr_sda1")
    _pp_set(p, 0x2, 0x2)
    p.label("pp_addr_clk")
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x1, 0x1)
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x1, 0x0)
    p.wait_cyc(half_cyc_pp)
    p.shl(R0, R0, amt=1)
    p.loop_end("pp_addr_bit")

    # 9th ACK clock after Dynamic Address (Controller hands SDA to Target, drives SCL push-pull)
    _od_rel(p, 0x2)
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x1, 0x1)
    p.wait_cyc(max(1, half_cyc_pp // 2))
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.wait_cyc(max(1, half_cyc_pp - (half_cyc_pp // 2)))
    _pp_set(p, 0x1, 0x0)
    p.wait_cyc(half_cyc_pp)
    p.shl(R4, R4, amt=1)
    p.shr(R2, R2, amt=1)
    p.or_(R4, R2)

    # 5. Fast Push-Pull SDR Data bytes + 9th-clock Odd-Parity T-Bit (stored in PMEM pre-loaded or inline)
    # Using inline MOVI per byte keeps byte payload flexible cleanly within <= 120 words.
    p.movi(R6, 0x0001)
    for b_idx, b_val in enumerate(data_bytes):
        b_u8 = b_val & 0xFF
        p.movi(R0, b_u8)
        p.popcnt(R1, R0)
        p.and_(R1, R6)
        if b_idx != corrupt_tbit_idx:
            p.xor(R1, R6)  # Odd parity T-bit = (1 ^ popcount(byte)) & 1
        # Send 8 data bits MSB-first in Push-Pull
        p.loop_set(8)
        p.label(f"sdr_d_{b_idx}")
        p.tst(R0, R5)
        p.br_ne(f"sdr_d1_{b_idx}")
        _pp_set(p, 0x2, 0x0)
        p.jmp(f"sdr_clk_{b_idx}")
        p.label(f"sdr_d1_{b_idx}")
        _pp_set(p, 0x2, 0x2)
        p.label(f"sdr_clk_{b_idx}")
        p.wait_cyc(half_cyc_pp)
        _pp_set(p, 0x1, 0x1)
        p.wait_cyc(half_cyc_pp)
        _pp_set(p, 0x1, 0x0)
        p.wait_cyc(half_cyc_pp)
        p.shl(R0, R0, amt=1)
        p.loop_end(f"sdr_d_{b_idx}")

        # 9th clock: Controller actively drives Push-Pull T-Bit
        p.tst(R1, R6)
        p.br_ne(f"sdr_t1_{b_idx}")
        _pp_set(p, 0x2, 0x0)
        p.jmp(f"sdr_tclk_{b_idx}")
        p.label(f"sdr_t1_{b_idx}")
        _pp_set(p, 0x2, 0x2)
        p.label(f"sdr_tclk_{b_idx}")
        p.wait_cyc(half_cyc_pp)
        _pp_set(p, 0x1, 0x1)
        p.wait_cyc(half_cyc_pp)
        _pp_set(p, 0x1, 0x0)
        p.wait_cyc(min(64, max(28, half_cyc_pp * 2)))

    # 6. Push-Pull STOP: SDA=0 -> SCL=1 -> wait for Target stop-arm -> SDA=1 -> release bus
    _pp_set(p, 0x2, 0x0)
    p.wait_cyc(half_cyc_pp)
    _pp_set(p, 0x1, 0x1)
    p.wait_cyc(min(64, max(24, half_cyc_pp * 2)))
    _pp_set(p, 0x2, 0x2)
    p.wait_cyc(half_cyc_pp)
    _od_rel(p, 0x3)

    p.movi(R3, pmem_base)
    p.pmem_st(R4, R3)
    p.csr_wr(R4, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_i3c_target(
    dyn_addr7: int = 0x2A,
    num_bytes: int = 2,
    pmem_base: int = 0x34,
) -> Program:
    """MIPI I3C Basic SDR Target:

    1. Detects Open-Drain START, receives 0x7E+W (0xFC), drives ACK.
    2. Detects Repeated START (Sr), matches dyn_addr7+W, drives ACK.
    3. Captures `num_bytes` SDR bytes + 9th-clock Odd-Parity T-Bit.
    4. Stores `(parity_ok << 8) | rx_byte` into PMEM[pmem_base + idx]; sets HOST_MAILBOX
       to `(byte0 << 8) | byte1` (for >=2 bytes OK) or `0xE000 | last_byte` on T-Bit error.
    """
    p = Program("i3c_targ")
    p.cfg_pins(own_p=0x03, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1
    _od_rel(p, 0x3)

    # 1. Wait for Open-Drain START (SDA fall while SCL==1)
    p.label("wait_start")
    p.wait_fall(I3C_SDA)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x1)
    p.br_eq("wait_start")
    p.wait_fall(I3C_SCL)

    # Shift 0x7E+W header
    p.movi(R0, 0)
    p.loop_set(8)
    p.label("hdr_bit")
    p.wait_rise(I3C_SCL)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.shl(R0, R0, amt=1)
    p.shr(R2, R2, amt=1)
    p.or_(R0, R2)
    p.wait_fall(I3C_SCL)
    p.loop_end("hdr_bit")

    p.movi(R5, 0xFC)
    p.cmp(R0, R5)
    p.br_ne("bad_hdr")

    # Drive 0x7E ACK across 9th clock
    _od_low(p, 0x2)
    p.wait_rise(I3C_SCL)
    p.wait_fall(I3C_SCL)
    _od_rel(p, 0x2)

    # 2. Wait for Push-Pull Repeated START (Sr: SDA fall while SCL==1)
    p.label("wait_sr")
    p.wait_fall(I3C_SDA)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x1)
    p.br_eq("wait_sr")
    p.wait_fall(I3C_SCL)

    # Shift dyn_addr7+W
    p.movi(R0, 0)
    p.loop_set(8)
    p.label("addr_bit")
    p.wait_rise(I3C_SCL)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.shl(R0, R0, amt=1)
    p.shr(R2, R2, amt=1)
    p.or_(R0, R2)
    p.wait_fall(I3C_SCL)
    p.loop_end("addr_bit")

    p.shr(R1, R0, amt=1)
    p.movi(R5, 0x007F)
    p.and_(R1, R5)
    p.movi(R5, dyn_addr7 & 0x7F)
    p.cmp(R1, R5)
    p.br_ne("bad_hdr")

    # Drive Dynamic Address ACK across 9th clock
    _od_low(p, 0x2)
    p.wait_rise(I3C_SCL)
    p.wait_fall(I3C_SCL)
    _od_rel(p, 0x2)

    # 3. Receive `num_bytes` push-pull SDR bytes + Odd-Parity T-Bit (outer DJNZ R7 loop)
    p.movi(R3, pmem_base)
    p.movi(R4, 0)      # Packed byte0<<8 | byte1 for quick mailbox report
    p.movi(R5, 0)      # Bit15 error latch (0xE000 if any T-bit fails)
    p.movi(R7, max(1, num_bytes))

    p.label("byte_loop")
    p.movi(R0, 0)
    p.loop_set(8)
    p.label("data_bit")
    p.wait_rise(I3C_SCL)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.shl(R0, R0, amt=1)
    p.shr(R2, R2, amt=1)
    p.or_(R0, R2)
    p.wait_fall(I3C_SCL)
    p.loop_end("data_bit")

    # Sample 9th-clock T-bit
    p.wait_rise(I3C_SCL)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.shr(R2, R2, amt=1)
    p.wait_fall(I3C_SCL)

    # Compute expected odd parity via hardware POPCNT(R0): parity_ok = ((popcnt(R0) ^ t_bit) & 1)
    p.popcnt(R1, R0)
    p.xor(R1, R2)
    p.movi(R6, 0x0001)
    p.and_(R1, R6)      # R1 = 1 if odd-parity T-bit valid, else 0

    # Pack (R1 << 8) | R0 into PMEM[R3++]
    p.mov(R6, R1)
    p.shl(R6, R6, amt=4)
    p.shl(R6, R6, amt=4)
    p.or_(R6, R0)
    p.pmem_st(R6, R3, off5=0, post_inc=True)

    # Accumulate latest bytes in R4 = (R4 << 8) | R0
    p.shl(R4, R4, amt=4)
    p.shl(R4, R4, amt=4)
    p.or_(R4, R0)

    # Check if R1 == 0 -> parity error!
    p.movi(R6, 0)
    p.cmp(R1, R6)
    p.br_ne("parity_ok")
    p.movi(R5, 0xE000)
    p.or_(R5, R0)
    p.label("parity_ok")
    p.djnz_r7("byte_loop")

    # Wait for STOP (SDA rise while SCL==1) before halting
    p.label("wait_stop")
    p.wait_rise(I3C_SDA)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x1)
    p.br_eq("wait_stop")

    p.movi(R6, 0)
    p.cmp(R5, R6)
    p.br_ne("report_err")
    p.csr_wr(R4, CSR.HOST_MAILBOX)
    p.halt()

    p.label("report_err")
    p.csr_wr(R5, CSR.HOST_MAILBOX)
    p.halt()

    p.label("bad_hdr")
    p.movi(R6, 0xDEAD)
    p.csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p
