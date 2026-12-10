"""CAN-FD Firmware (Arbitration + Mid-Frame BRS + Hardware CRC-15 / CRC-17 / CRC-21)."""

from __future__ import annotations

import os
import sys
from typing import Tuple

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, LineCode, PinGroup, PinRdSrc, StuffMode


def _cfg_can_crc(p: Program, crc_mode: int) -> None:
    if crc_mode == 15:
        p.cfg_crc(width=15, poly=0x4599, init=0x0000, xor_out=0x0000, ref_in=False, ref_out=False)
    elif crc_mode == 17:
        p.cfg_crc(width=17, poly=0x1685B, init=0x10000, xor_out=0x00000, ref_in=False, ref_out=False)
    elif crc_mode == 21:
        p.cfg_crc(width=21, poly=0x102899, init=0x100000, xor_out=0x000000, ref_in=False, ref_out=False)
    else:
        raise ValueError(f"Unsupported CAN CRC width: {crc_mode} (expected 15, 17, or 21)")


def _wait_cycles(p: Program, cycles: int) -> None:
    """Emit minimal sequence of wait_cyc(<=64) instructions for delays > 64 cycles."""
    rem = max(0, cycles)
    while rem > 0:
        step = min(64, rem)
        p.wait_cyc(step)
        rem -= step


def _emit_pret_arbitration(
    p: Program, arb_id11: int, arb_div: int, sync_rx_crc: bool
) -> None:
    """Emit SOF + 11-bit ID in bit-locked PRET deadlines while sampling recessive bits for arbitration.

    When `sync_rx_crc` is True (winning TX), arms SHIFT_RX(12, blk=False, crc=True, edge_start=True)
    so the bus SOF+ID11 bits also feed `crc32_prog` in real hardware before BRS/data phase.
    """
    half = arb_div // 2
    # Bit stream: [0 (SOF), ID10, ID9, ..., ID0] (12 bits MSB-first)
    arb_bits = [0] + [((arb_id11 >> sh) & 1) for sh in range(10, -1, -1)]

    if sync_rx_crc:
        # Listen on P[0] via SHIFT_RX so hardware CRC ingests exact wire SOF+ID11
        p.codec_flush()
        p.shift_rx(R1, 12, blk=False, crc=True, edge_start=True)

    # Lock both PEs to identical clock boundary via 1-cycle cross-core trigger
    p.movi(R7, arb_div)
    if sync_rx_crc:
        p.trig_set(0x1)
        p.dl_now(12)
        p.wait_deadline()
        # Lock TX NCO phase cleanly to bit 0 (SOF) start!
        p.nco_rst()
    else:
        p.wait_trig(0x1)
        p.trig_clr(0x1)
        p.dl_now(9)
        p.wait_deadline()

    for bit_idx, b in enumerate(arb_bits):
        p.movi(R5, bit_idx)
        if b == 0:
            p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=1)  # Dominant 0
            p.dl_add_r(R7)
        else:
            p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)  # Recessive 1 (open-drain release)
            p.dl_add_r(R7)
            _wait_cycles(p, max(1, half - 3))
            p.pin_rd(R2, PinRdSrc.P_IN, 0x1)
            p.br_eq("arb_lost")
        if sync_rx_crc and bit_idx == 11:
            # Ensure we are past mid-bit 11 (11.5 * arb_div) so SHIFT_RX has pushed all 12 bits
            if b == 0:
                _wait_cycles(p, half + 2)
            else:
                p.wait_cyc(3)
            # Push [RRS=0, IDE=0, FDF=1, res=0, BRS=1] = 0x05 while TX NCO aligns at exact bit 12!
            p.movi(R0, 0x05)
            p.shift_tx(R0, 5, blk=False, crc=True)
        p.wait_deadline()


def build_can_fd_tx(
    arb_id11: int = 0x123,
    payload: bytes = b"\xA5\x5A",
    arb_div: int = 30,
    data_div: int = 10,
    crc_mode: int = 17,
    pmem_base: int = 0x40,
    startup_idle_cyc: int = 24,
) -> Tuple[Program, int]:
    """Build PE0 CAN-FD Transmitter with real wired-AND arbitration, BRS switch, and CRC-15/17/21.

    Returns `(program, pre_crc_bit_count)` where `pre_crc_bit_count` is the total unstuffed bit count
    from SOF through payload (12 arb + 5 ctrl + 5 ESI/DLC + 8*len(payload)).
    """
    assert len(payload) in (2, 4), "Compact demo supports 2 or 4 payload bytes"
    p = Program(f"canfd_tx_crc{crc_mode}")
    p.cfg_pins(tx0=0, rx0=0, arb_pin=0, own_p=0x01, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1
    _cfg_can_crc(p, crc_mode)
    p.movi(R7, arb_div)
    p.csr_wr(R7, CSR.BIT_DIV_INT)
    p.movi(R6, 0).csr_wr(R6, CSR.BIT_DIV_FRAC)

    # Open-drain NRZ + 5-same dynamic bit stuffing + MSB-first
    p.cfg_codec(
        line_code=LineCode.NRZ,
        stuff_mode=StuffMode.SAME,
        stuff_len=5,
        msb_first=True,
        open_drain=True,
    )

    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)  # Bus idle HIGH (recessive)
    p.wait_cyc(min(64, max(1, startup_idle_cyc)))

    # 1. Arbitration Phase @ arb_div (12 bits: SOF + ID11) + auto-queued Control+BRS @ bit 12
    _emit_pret_arbitration(p, arb_id11, arb_div, sync_rx_crc=True)

    # 2. Wait for Control+BRS [RRS, IDE, FDF, res, BRS] TX finish, hold BRS full arb_div, then switch BIT_DIV_INT = data_div!
    p.wait_tx_empty()
    _wait_cycles(p, max(0, arb_div - data_div - 4))
    p.movi(R6, data_div).csr_wr(R6, CSR.BIT_DIV_INT)
    p.nco_rst()

    # 4. Data Phase Control: 5 bits MSB-first = [ESI=0, DLC=len(payload)]
    dlc = len(payload) & 0xF
    p.movi(R0, dlc)
    p.shift_tx(R0, 5, blk=True, crc=True)

    # 5. Data Phase Payload bytes (each 8 bits MSB-first) feeding hardware CRC
    for b in payload:
        p.movi(R0, b & 0xFF)
        p.shift_tx(R0, 8, blk=True, crc=True)
    p.wait_tx_empty()

    # 6. Read hardware CRC-15 / CRC-17 / CRC-21 and transmit MSB-first (without stepping CRC again)
    p.csr_rd(R1, CSR.CRC_VAL_LO)
    p.csr_rd(R2, CSR.CRC_VAL_HI)
    p.movi(R3, pmem_base)
    p.pmem_st(R1, R3, off5=0)
    p.pmem_st(R2, R3, off5=1)

    if crc_mode <= 16:
        p.shift_tx(R1, crc_mode, blk=True, crc=False)
    else:
        hi_bits = crc_mode - 16
        p.shift_tx(R2, hi_bits, blk=True, crc=False)
        p.shift_tx(R1, 16, blk=True, crc=False)

    # CRC delimiter + ACK slot (recessive) + EOF (recessive) -> release open-drain bus
    p.movi(R0, 0x3F)
    p.shift_tx(R0, 6, blk=True, crc=False, raw=True)
    p.wait_tx_empty()
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)

    # Publish CRC_LO into HOST_MAILBOX (clean win!)
    p.csr_wr(R1, CSR.HOST_MAILBOX)
    p.halt()

    p.label("arb_lost")
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)
    p.movi(R6, 0xDEAD)
    p.csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()

    pre_crc_bits = 12 + 5 + 5 + 8 * len(payload)
    return p, pre_crc_bits


def build_can_fd_contender(
    arb_id11: int = 0x127,
    arb_div: int = 30,
    startup_idle_cyc: int = 24,
) -> Program:
    """PE1 losing CAN-FD contender: races PE0 in arbitration, backs off cleanly on arbitration loss."""
    p = Program("canfd_contender")
    p.cfg_pins(own_p=0x01, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1
    p.movi(R7, arb_div)

    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)
    p.wait_cyc(4)

    _emit_pret_arbitration(p, arb_id11, arb_div, sync_rx_crc=False)

    # Should only reach here if this contender WON arbitration
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)
    p.movi(R6, 0x1111).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()

    p.label("arb_lost")
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)
    p.movi(R6, 0xB000)
    p.or_(R5, R6)  # 0xB000 | losing_bit_idx
    p.csr_wr(R5, CSR.HOST_MAILBOX)
    p.halt()
    return p
