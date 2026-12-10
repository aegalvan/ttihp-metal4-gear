"""SPI (Modes 0-3) and QSPI (4-bit Nibble) Controller/Target Firmware for WireForge-16 v2."""

from __future__ import annotations

import os
import sys
from typing import Sequence

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, PinGroup, PinRdSrc

# Default pin mapping (fits in P_LO P[3:0] for SPI; P[5:0] for QSPI)
SPI_SCK, SPI_MOSI, SPI_MISO, SPI_CSN = 0, 1, 2, 3


def build_spi_controller(
    mode: int,
    tx_bytes: Sequence[int],
    half_cyc: int = 8,
    pmem_base: int = 0x00,
    startup_wait: int = 24,
) -> Program:
    """Build SPI Controller supporting Mode 0..3 (CPOL=mode>>1, CPHA=mode&1)."""
    assert 0 <= mode <= 3
    cpol = (mode >> 1) & 1
    cpha = mode & 1

    p = Program(f"spi_ctrl_m{mode}")
    # Own SCK(0), MOSI(1), CS_N(3) -> 0x0B
    p.cfg_pins(own_p=0x0B, own_o=0x00)
    idle_val = 0x8 | (cpol << SPI_SCK)
    p.pin_set(PinGroup.P_LO, 0xB, idle_val, oe=1)
    p.wait_cyc(min(64, max(1, startup_wait)))

    # Assert CS_N = 0 while holding SCK = cpol
    p.pin_set(PinGroup.P_LO, 0xB, cpol << SPI_SCK, oe=1)
    p.wait_cyc(max(2, half_cyc // 2))

    p.movi(R3, pmem_base)
    p.movi(R4, 0x00FF)
    for b_idx, b in enumerate(tx_bytes):
        # Prepare R0 = byte[7:0], R1 = rx_acc, R5 = 0x80 bit mask
        p.movi(R0, b & 0xFF)
        p.movi(R1, 0)
        p.movi(R5, 0x0080)

        p.loop_set(8)
        p.label(f"b_m{mode}_{b_idx}")
        # Determine current MOSI bit via (R0 & 0x80)
        p.tst(R0, R5)
        lbl_one = f"m1_{mode}_{b_idx}"
        lbl_after_drive = f"mad_{mode}_{b_idx}"
        p.br_ne(lbl_one)

        # Bit = 0 path
        if cpha == 0:
            p.pin_set(PinGroup.P_LO, 0x3, (0 << SPI_MOSI) | (cpol << SPI_SCK), oe=1)
            p.wait_cyc(half_cyc)
            p.pin_set(PinGroup.P_LO, 0x1, ((cpol ^ 1) << SPI_SCK), oe=1)
            p.pin_rd(R2, PinRdSrc.P_IN, 1 << SPI_MISO)
            p.wait_cyc(half_cyc)
            p.pin_set(PinGroup.P_LO, 0x1, (cpol << SPI_SCK), oe=1)
        else:
            p.pin_set(PinGroup.P_LO, 0x3, (0 << SPI_MOSI) | ((cpol ^ 1) << SPI_SCK), oe=1)
            p.wait_cyc(half_cyc)
            p.pin_set(PinGroup.P_LO, 0x1, (cpol << SPI_SCK), oe=1)
            p.pin_rd(R2, PinRdSrc.P_IN, 1 << SPI_MISO)
            p.wait_cyc(half_cyc)
        p.jmp(lbl_after_drive)

        # Bit = 1 path
        p.label(lbl_one)
        if cpha == 0:
            p.pin_set(PinGroup.P_LO, 0x3, (1 << SPI_MOSI) | (cpol << SPI_SCK), oe=1)
            p.wait_cyc(half_cyc)
            p.pin_set(PinGroup.P_LO, 0x1, ((cpol ^ 1) << SPI_SCK), oe=1)
            p.pin_rd(R2, PinRdSrc.P_IN, 1 << SPI_MISO)
            p.wait_cyc(half_cyc)
            p.pin_set(PinGroup.P_LO, 0x1, (cpol << SPI_SCK), oe=1)
        else:
            p.pin_set(PinGroup.P_LO, 0x3, (1 << SPI_MOSI) | ((cpol ^ 1) << SPI_SCK), oe=1)
            p.wait_cyc(half_cyc)
            p.pin_set(PinGroup.P_LO, 0x1, (cpol << SPI_SCK), oe=1)
            p.pin_rd(R2, PinRdSrc.P_IN, 1 << SPI_MISO)
            p.wait_cyc(half_cyc)

        p.label(lbl_after_drive)
        # Shift RX bit into R1 LSB: R1 = (R1 << 1) | ((R2 >> 2) & 1)
        p.shl(R1, R1, amt=1)
        p.shr(R2, R2, amt=2)
        p.or_(R1, R2)
        p.shl(R0, R0, amt=1)  # next TX bit
        p.loop_end(f"b_m{mode}_{b_idx}")

        p.and_(R1, R4)
        p.pmem_st(R1, R3, post_inc=True)

    p.wait_cyc(max(2, half_cyc // 2))
    p.pin_set(PinGroup.P_LO, 0xB, idle_val, oe=1)
    p.movi(R6, len(tx_bytes)).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_spi_target(
    mode: int,
    tx_bytes: Sequence[int],
    pmem_base: int = 0x10,
) -> Program:
    """Build SPI Target responding on P[2]=MISO for any Mode 0..3."""
    assert 0 <= mode <= 3
    cpol = (mode >> 1) & 1
    cpha = mode & 1
    sample_on_rise = (cpol == cpha)

    p = Program(f"spi_targ_m{mode}")
    # Only owns MISO (bit 2 -> 0x04); enable sync_bypass for crisp SCK edges
    p.cfg_pins(own_p=0x04, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)
    p.pin_set(PinGroup.P_LO, 0x4, 0x0, oe=0)  # Hi-Z MISO while CS_N high
    p.movi(R3, pmem_base)
    p.movi(R4, 0x00FF)
    p.movi(R5, 0x0080)

    # Wait for CS_N falling edge
    p.wait_fall(SPI_CSN)
    if cpha == 0:
        # CPHA=0: first bit driven as soon as CS_N drops
        b0_hi = 1 if (tx_bytes[0] & 0x80) else 0
        p.pin_set(PinGroup.P_LO, 0x4, b0_hi << SPI_MISO, oe=1)

    for byte_idx, tx_b in enumerate(tx_bytes):
        p.movi(R0, tx_b & 0xFF)
        if cpha == 0:
            p.shl(R0, R0, amt=1)
        p.movi(R1, 0)

        for bit_idx in range(8):
            if cpha == 1:
                # Wait for setup edge before driving MISO
                if cpol == 0:
                    p.wait_rise(SPI_SCK)
                else:
                    p.wait_fall(SPI_SCK)
                p.tst(R0, R5)
                lbl1 = f"t1_{byte_idx}_{bit_idx}"
                lbl_d = f"td_{byte_idx}_{bit_idx}"
                p.br_ne(lbl1)
                p.pin_set(PinGroup.P_LO, 0x4, 0x0, oe=1)
                p.jmp(lbl_d)
                p.label(lbl1)
                p.pin_set(PinGroup.P_LO, 0x4, 0x4, oe=1)
                p.label(lbl_d)
                p.shl(R0, R0, amt=1)

            # Wait for sample edge to latch MOSI (P[1])
            if sample_on_rise:
                p.wait_rise(SPI_SCK)
            else:
                p.wait_fall(SPI_SCK)
            p.pin_rd(R2, PinRdSrc.P_IN, 1 << SPI_MOSI)
            p.shl(R1, R1, amt=1)
            p.shr(R2, R2, amt=1)
            p.or_(R1, R2)

            if cpha == 0:
                # Setup edge for NEXT bit (trailing edge of SCK)
                if cpol == 0:
                    p.wait_fall(SPI_SCK)
                else:
                    p.wait_rise(SPI_SCK)
                is_last_bit_all = (byte_idx == len(tx_bytes) - 1) and (bit_idx == 7)
                if not is_last_bit_all:
                    if bit_idx == 7:
                        # Preload first bit of NEXT byte!
                        nxt_hi = 1 if (tx_bytes[byte_idx + 1] & 0x80) else 0
                        p.pin_set(PinGroup.P_LO, 0x4, nxt_hi << SPI_MISO, oe=1)
                    else:
                        p.tst(R0, R5)
                        lbl1 = f"t0_1_{byte_idx}_{bit_idx}"
                        lbl_d = f"t0_d_{byte_idx}_{bit_idx}"
                        p.br_ne(lbl1)
                        p.pin_set(PinGroup.P_LO, 0x4, 0x0, oe=1)
                        p.jmp(lbl_d)
                        p.label(lbl1)
                        p.pin_set(PinGroup.P_LO, 0x4, 0x4, oe=1)
                        p.label(lbl_d)
                        p.shl(R0, R0, amt=1)

        p.and_(R1, R4)
        p.pmem_st(R1, R3, post_inc=True)

    p.wait_high(SPI_CSN)
    p.pin_set(PinGroup.P_LO, 0x4, 0x0, oe=0)
    p.movi(R6, len(tx_bytes)).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_qspi_controller(
    tx_nibbles: Sequence[int],
    half_cyc: int = 8,
    startup_wait: int = 24,
) -> Program:
    """Drive QSPI 4-bit nibbles atomically on P[3:0]=IO[3:0], P[4]=SCK, P[5]=CS_N."""
    p = Program("qspi_ctrl")
    p.cfg_pins(own_p=0x3F, own_o=0x00)
    # Idle: CS_N=1, SCK=0 (P_HI = 0x2)
    p.pin_set(PinGroup.P_HI, 0x3, 0x2, oe=1)
    p.pin_set(PinGroup.P_LO, 0xF, 0x0, oe=1)
    p.wait_cyc(min(64, max(1, startup_wait)))

    # Assert CS_N=0
    p.pin_set(PinGroup.P_HI, 0x3, 0x0, oe=1)
    p.wait_cyc(half_cyc)
    for nib in tx_nibbles:
        p.pin_set(PinGroup.P_LO, 0xF, nib & 0xF, oe=1)
        p.wait_cyc(half_cyc)
        p.pin_set(PinGroup.P_HI, 0x1, 0x1, oe=1)  # SCK=1
        p.wait_cyc(half_cyc)
        p.pin_set(PinGroup.P_HI, 0x1, 0x0, oe=1)  # SCK=0
    p.wait_cyc(half_cyc)
    p.pin_set(PinGroup.P_HI, 0x3, 0x2, oe=1)  # CS_N=1
    p.movi(R6, len(tx_nibbles)).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_qspi_target(n_nibbles: int, pmem_base: int = 0x20) -> Program:
    """Capture QSPI 4-bit nibbles atomically on rising SCK (P[4]) into PMEM."""
    p = Program("qspi_targ")
    p.cfg_pins(own_p=0x00, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1
    p.movi(R3, pmem_base)
    p.wait_fall(5)  # CS_N fall
    p.loop_set(n_nibbles)
    p.label("qspi_rx_nib")
    p.wait_rise(4)  # SCK rise
    p.pin_rd(R1, PinRdSrc.P_IN, 0x0F)
    p.pmem_st(R1, R3, post_inc=True)
    p.loop_end("qspi_rx_nib")
    p.wait_high(5)
    p.movi(R6, n_nibbles).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p
