"""10BASE-T Ethernet (NLP + Manchester Preamble/SFD + Frame + HW CRC-32 FCS + TP_IDL) Firmware."""

from __future__ import annotations

import os
import struct
import sys
import zlib
from typing import List, Tuple

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, LineCode, PinGroup, PinRdSrc

ETH_TDP = 2  # P[2], bit mask 0x4 (TD+)
ETH_TDM = 3  # P[3], bit mask 0x8 (TD-)
ETH_PAIR_MASK = 0xC


def build_eth_frame_words(
    dst_mac: bytes = b"\xff\xff\xff\xff\xff\xff",
    src_mac: bytes = b"\x02\x57\x46\x00\x00\x02",
    ethertype: int = 0x88B5,
    payload: bytes = b"WF10",
) -> Tuple[bytes, List[int]]:
    """Build an IEEE 802.3 Ethernet frame (without Preamble/SFD/FCS) and 16-bit LE word list."""
    if len(dst_mac) != 6 or len(src_mac) != 6:
        raise ValueError("MAC addresses must be exactly 6 bytes")
    frame = dst_mac + src_mac + struct.pack(">H", ethertype & 0xFFFF) + payload
    if len(frame) % 2 != 0:
        raise ValueError("Frame length must be even to stream cleanly in 16-bit codec chunks")
    words = [int.from_bytes(frame[i : i + 2], "little") for i in range(0, len(frame), 2)]
    return frame, words


def eth_fcs32(frame: bytes) -> int:
    """Standard IEEE 802.3 Ethernet FCS-32 (LSB-first 32-bit CRC transmitted LE)."""
    return zlib.crc32(frame) & 0xFFFFFFFF


def build_eth_10base_t_tx(
    num_words: int = 9,
    clk_hz: int = 60_000_000,
    baud_hz: int = 5_000_000,
    nlp_cyc: int = 12,
    nlp_gap_cyc: int = 36,
    pmem_base: int = 0x50,
    startup_wait: int = 24,
) -> Program:
    """10BASE-T Ethernet Transmitter on P[2]/P[3] (TD+/TD-).

    Sequence:
      1. Differential 0V idle (P[3:2]=00) for `startup_wait`.
      2. IEEE 802.3i Normal Link Pulse (NLP: TD+=1, TD-=0 for `nlp_cyc`), then link idle gap.
      3. Manchester Preamble (7 x 0x55) + SFD (0xD5) with CRC disabled.
      4. `num_words` 16-bit LE Ethernet words read from PMEM[pmem_base..] into HW CRC-32.
      5. 4-byte HW CRC-32 FCS (LSB-first) + TP_IDL (TD+=1, TD-=0 for 12 cyc -> 00 idle).
      6. Saves TX CRC-32 to PMEM[pmem_base+0x10..0x11] and CRC_LO to HOST_MAILBOX.
    """
    p = Program("eth10_tx")
    p.cfg_pins(tx0=ETH_TDP, tx1=ETH_TDM, own_p=ETH_PAIR_MASK, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1

    # Differential idle (TD+=0, TD-=0)
    p.pin_set(PinGroup.P_LO, ETH_PAIR_MASK, 0x0, oe=1)
    p.wait_cyc(min(64, max(1, startup_wait)))

    # 1. Normal Link Pulse (NLP: TD+=1, TD-=0)
    p.pin_set(PinGroup.P_LO, ETH_PAIR_MASK, 0x4, oe=1)
    p.wait_cyc(min(64, max(2, nlp_cyc)))
    p.pin_set(PinGroup.P_LO, ETH_PAIR_MASK, 0x0, oe=1)
    p.wait_cyc(min(64, max(6, nlp_gap_cyc)))

    # 2. Configure PRL-Codec for Manchester (BIT_DIV=12 -> 6+6 cyc half-bits) + IEEE CRC-32
    p.cfg_baud(clk_hz, baud_hz)
    p.cfg_codec(line_code=LineCode.MANCHESTER, msb_first=False, diff_pair=True)
    p.cfg_crc(
        width=32,
        poly=0x04C11DB7,
        init=0xFFFFFFFF,
        xor_out=0xFFFFFFFF,
        ref_in=True,
        ref_out=True,
    )
    p.nco_rst()

    # 3. 7-byte Preamble (0x55) + 1-byte SFD (0xD5) = 0x5555, 0x5555, 0x5555, 0xD555
    p.movi(R0, 0x5555)
    p.shift_tx(R0, 16, blk=True, crc=False)
    p.shift_tx(R0, 16, blk=True, crc=False)
    p.shift_tx(R0, 16, blk=True, crc=False)
    p.movi(R0, 0xD555)
    p.shift_tx(R0, 16, blk=True, crc=False)

    # 4. Stream Ethernet frame words from PMEM[pmem_base..] with HW CRC-32 enabled
    p.movi(R3, pmem_base)
    p.loop_set(num_words)
    p.label("tx_body")
    p.pmem_ld(R0, R3, off5=0, post_inc=True)
    p.shift_tx(R0, 16, blk=True, crc=True)
    p.loop_end("tx_body")

    # 5. Wait for frame body to finish shifting into HW CRC-32, then append 32-bit FCS (LO then HI)
    p.wait_tx_empty()
    p.csr_rd(R1, CSR.CRC_VAL_LO)
    p.shift_tx(R1, 16, blk=True, crc=False)
    p.csr_rd(R2, CSR.CRC_VAL_HI)
    p.shift_tx(R2, 16, blk=True, crc=False)
    p.wait_tx_empty()

    # 6. IEEE 802.3i TP_IDL: drive TD+=1, TD-=0 (~2 bit-times = 24 cyc) then differential 00 idle
    p.pin_set(PinGroup.P_LO, ETH_PAIR_MASK, 0x4, oe=1)
    p.wait_cyc(24)
    p.pin_set(PinGroup.P_LO, ETH_PAIR_MASK, 0x0, oe=1)

    p.movi(R3, pmem_base + 0x10)
    p.pmem_st(R1, R3, off5=0, post_inc=True)
    p.pmem_st(R2, R3, off5=1)
    p.csr_wr(R1, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_eth_10base_t_rx(
    num_words: int = 9,
    clk_hz: int = 60_000_000,
    baud_hz: int = 5_000_000,
    pmem_base: int = 0x70,
) -> Program:
    """10BASE-T Ethernet Receiver on P[2] (TD+).

    Sequence:
      1. Detects initial Normal Link Pulse (NLP) rising edge and measures its high width.
      2. Locks onto Manchester Preamble high pulses and detects the narrow 3-cycle SFD bit-6->7 pulse.
      3. Synchronizes edge_start RX shifter on SFD bit-7 -> Byte-0 boundary, capturing `num_words` into HW CRC-32.
      4. Captures 4-byte wire FCS (without CRC stepping) and verifies wire FCS == computed HW CRC-32.
      5. Writes frame words to PMEM[pmem_base..], wire+computed CRCs to PMEM[pmem_base+0x10..0x13],
         NLP count to PMEM[pmem_base+0x1E], and sets HOST_MAILBOX = 0xE101 (match) or 0xE100 (mismatch).
    """
    p = Program("eth10_rx")
    p.cfg_pins(rx0=ETH_TDP, own_p=0x00, own_o=0x00)
    p.cfg_baud(clk_hz, baud_hz)
    p.cfg_codec(line_code=LineCode.MANCHESTER, msb_first=False, diff_pair=False)
    p.cfg_crc(
        width=32,
        poly=0x04C11DB7,
        init=0xFFFFFFFF,
        xor_out=0xFFFFFFFF,
        ref_in=True,
        ref_out=True,
    )
    # sync_bypass=0, dpll_en=1, edge_mode=0 (both), gain_shift=0 (hard edge re-lock on every transition)
    p.movi(R7, 0x0001).csr_wr(R7, CSR.DPLL_CFG)

    # 1. Measure Normal Link Pulse (NLP) high duration
    p.wait_rise(ETH_TDP)
    p.movi(R5, 0)
    p.label("nlp_cnt")
    p.addi(R5, 1)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x4)
    p.br_ne("nlp_cnt")

    # 2. Preamble + SFD (0xD5) lock: with div=12 (6+6 cyc half-bits), Preamble highs last ~12 cyc;
    #    SFD bit-6->7 high is ~6 cyc. Checking P[2] ~5-6 cyc after wait_rise reads 1 in Preamble, 0 in SFD.
    p.movi(R3, pmem_base)
    p.label("sfd_search")
    p.wait_rise(ETH_TDP)
    p.wait_cyc(5)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x4)
    p.br_ne("sfd_search")

    # Now inside SFD bit-7's low first half -> wait for mid-bit rise, then arm edge_start on Byte 0!
    p.wait_rise(ETH_TDP)
    p.wait_cyc(2)
    p.shift_rx(R0, 16, blk=True, crc=True, edge_start=True)
    p.pmem_st(R0, R3, off5=0, post_inc=True)

    for _ in range(max(0, num_words - 1)):
        p.shift_rx(R0, 16, blk=True, crc=True, edge_start=False)
        p.pmem_st(R0, R3, off5=0, post_inc=True)

    # Capture 4-byte wire FCS (crc=False so HW CRC-32 remains the computed frame FCS)
    p.shift_rx(R6, 16, blk=True, crc=False)
    p.shift_rx(R7, 16, blk=True, crc=False)
    p.csr_rd(R4, CSR.CRC_VAL_LO)
    p.csr_rd(R1, CSR.CRC_VAL_HI)

    # Save wire FCS (R6, R7), computed CRC (R4, R1), and NLP width count (R5) to PMEM
    p.movi(R3, pmem_base + 0x10)
    p.pmem_st(R6, R3, off5=0)
    p.pmem_st(R7, R3, off5=1)
    p.pmem_st(R4, R3, off5=2)
    p.pmem_st(R1, R3, off5=3)
    p.pmem_st(R5, R3, off5=14)  # pmem_base + 0x1E

    # Verify wire FCS == HW CRC-32
    p.cmp(R6, R4)
    p.br_ne("fcs_fail")
    p.cmp(R7, R1)
    p.br_ne("fcs_fail")
    p.movi(R0, 0xE101)
    p.csr_wr(R0, CSR.HOST_MAILBOX)
    p.halt()

    p.label("fcs_fail")
    p.movi(R0, 0xE100)
    p.csr_wr(R0, CSR.HOST_MAILBOX)
    p.halt()
    return p
