"""USB 1.1 Full-Speed (12 Mbps @ 60 MHz, NRZI-0 + 6-ones stuffing + CRC5/16 + SE0) Firmware."""

from __future__ import annotations

import os
import sys

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, LineCode, PinGroup, StuffMode

USB_PID_OUT   = 0xE1  # PID 0x1, ~PID 0xE -> 0xE1 LSB-first
USB_PID_DATA0 = 0xC3  # PID 0x3, ~PID 0xC -> 0xC3 LSB-first
USB_PID_ACK   = 0xD2  # PID 0x2, ~PID 0xD -> 0xD2 LSB-first
USB_SYNC      = 0x80  # KJKJKJKK LSB-first


def build_usb_fs_host_tx(
    addr7: int = 0x15,
    endp4: int = 0x2,
    payload: bytes = b"\xFF\x7E",
    clk_hz: int = 60_000_000,
    pmem_base: int = 0x30,
) -> Program:
    """PE0 USB 1.1 Full-Speed Host: sends Token OUT -> Data0 -> receives ACK on P[0]=D+, P[1]=D-."""
    assert len(payload) == 2, "payload must be 2 bytes for single-word DATA0 framing"
    p = Program("usb_fs_host_tx")
    p.cfg_baud(clk_hz, 12_000_000)  # Exact integer divisor 5 @ 60 MHz
    p.cfg_codec(
        line_code=LineCode.NRZI_0,
        stuff_mode=StuffMode.ONES,
        stuff_len=6,
        msb_first=False,
        diff_pair=True,
    )
    p.cfg_pins(tx0=0, tx1=1, rx0=0, own_p=0x03, own_o=0x00)
    p.movi(R7, 0x0100).csr_wr(R7, CSR.DPLL_CFG)  # sync_bypass=1, DPLL off (exact 5 cyc/bit)

    # Hold Idle J (D+=1, D-=0) for 30 cycles while PE1 initializes
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)
    p.wait_cyc(30)

    # --- Packet 1: TOKEN OUT (SYNC + PID_OUT + 11-bit addr/endp + CRC5 + SE0 EOP) ---
    p.cfg_crc(width=5, poly=0x05, init=0x1F, xor_out=0x1F, ref_in=True, ref_out=True)
    p.codec_flush()
    p.nco_rst()
    tok11 = ((endp4 & 0xF) << 7) | (addr7 & 0x7F)
    p.movi(R0, USB_SYNC)
    p.shift_tx(R0, 8, blk=True, crc=False)
    p.movi(R0, USB_PID_OUT)
    p.shift_tx(R0, 8, blk=True, crc=False)
    p.movi(R0, tok11)
    p.shift_tx(R0, 11, blk=True, crc=True)
    p.wait_tx_empty()
    p.csr_rd(R1, CSR.CRC_VAL_LO)
    p.shift_tx(R1, 5, blk=True, crc=False, eop_flush=True)
    p.wait_tx_empty()
    p.wait_cyc(6)  # Hold SE0 >= 2 bit-times (10+ cycles)
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)  # Back to J idle
    p.movi(R6, pmem_base)
    p.pmem_st(R1, R6, off5=0)  # Save TX Token CRC5
    p.wait_cyc(30)  # Inter-packet gap (allows PE1 to re-arm)

    # --- Packet 2: DATA0 (SYNC + PID_DATA0 + 2-byte payload + CRC16 + SE0 EOP) ---
    p.cfg_crc(width=16, poly=0x8005, init=0xFFFF, xor_out=0xFFFF, ref_in=True, ref_out=True)
    p.codec_flush()
    p.nco_rst()
    data16 = payload[0] | (payload[1] << 8)
    p.movi(R0, USB_SYNC)
    p.shift_tx(R0, 8, blk=True, crc=False)
    p.movi(R0, USB_PID_DATA0)
    p.shift_tx(R0, 8, blk=True, crc=False)
    p.movi(R0, data16)
    p.shift_tx(R0, 16, blk=True, crc=True)
    p.wait_tx_empty()
    p.csr_rd(R2, CSR.CRC_VAL_LO)
    p.shift_tx(R2, 16, blk=True, crc=False, eop_flush=True)
    p.wait_tx_empty()
    p.wait_cyc(6)
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)  # J idle
    p.pmem_st(R2, R6, off5=1)  # Save TX Data CRC16

    # --- Turnaround: release bus, notify Device via Trigger 0, receive ACK Handshake ---
    p.codec_flush()
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=0)  # Tristate D+/D- so Device can reply
    p.trig_set(0x1)
    p.shift_rx(R3, 8, blk=True, crc=False, edge_start=True)  # ACK SYNC
    p.shift_rx(R4, 8, blk=True, crc=False)                   # ACK PID
    p.pmem_st(R4, R6, off5=2)
    p.csr_wr(R4, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_usb_fs_device_rx(
    clk_hz: int = 60_000_000,
    pmem_base: int = 0x34,
) -> Program:
    """PE1 USB 1.1 Full-Speed Device: receives Token OUT + Data0, checks CRCs, sends ACK."""
    p = Program("usb_fs_dev_rx")
    p.cfg_baud(clk_hz, 12_000_000)
    p.cfg_codec(
        line_code=LineCode.NRZI_0,
        stuff_mode=StuffMode.ONES,
        stuff_len=6,
        msb_first=False,
        diff_pair=True,
    )
    p.cfg_pins(tx0=0, tx1=1, rx0=0, own_p=0x03, own_o=0x00)
    p.movi(R7, 0x0100).csr_wr(R7, CSR.DPLL_CFG)  # sync_bypass=1
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=0)     # Listen only initially

    # --- Receive Packet 1: TOKEN OUT ---
    p.cfg_crc(width=5, poly=0x05, init=0x1F, xor_out=0x1F, ref_in=True, ref_out=True)
    p.wait_high(0)
    p.codec_flush()
    p.shift_rx(R0, 8, blk=True, crc=False, edge_start=True)   # SYNC
    p.shift_rx(R1, 8, blk=True, crc=False)                    # PID_OUT
    p.shift_rx(R2, 11, blk=True, crc=True)                    # tok11
    p.shift_rx(R3, 5, blk=True, crc=True)                     # crc5
    p.csr_rd(R4, CSR.CRC_VAL_LO)                              # CRC5 residue
    p.movi(R6, pmem_base)
    p.pmem_st(R1, R6, off5=0)
    p.pmem_st(R2, R6, off5=1)
    p.pmem_st(R4, R6, off5=2)

    # --- Receive Packet 2: DATA0 ---
    p.cfg_crc(width=16, poly=0x8005, init=0xFFFF, xor_out=0xFFFF, ref_in=True, ref_out=True)
    p.wait_high(0)  # Wait for Host SE0 -> J recovery before arming DATA0
    p.codec_flush()
    p.shift_rx(R0, 8, blk=True, crc=False, edge_start=True)   # SYNC
    p.shift_rx(R1, 8, blk=True, crc=False)                    # PID_DATA0
    p.shift_rx(R2, 16, blk=True, crc=True)                    # 2-byte payload
    p.shift_rx(R3, 16, blk=True, crc=True)                    # crc16
    p.csr_rd(R5, CSR.CRC_VAL_LO)                              # CRC16 residue (expect 0x4FFE)
    p.pmem_st(R2, R6, off5=3)
    p.pmem_st(R5, R6, off5=4)

    # --- Wait for Host turnaround release trigger, then transmit Handshake ACK ---
    p.wait_trig(0x1)
    p.codec_flush()
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)  # Claim J on D+/D-
    p.wait_cyc(12)
    p.nco_rst()
    p.movi(R0, USB_SYNC)
    p.shift_tx(R0, 8, blk=True, crc=False)
    p.movi(R0, USB_PID_ACK)
    p.shift_tx(R0, 8, blk=True, crc=False, eop_flush=True)
    p.wait_tx_empty()
    p.wait_cyc(6)
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)  # Return J
    p.csr_wr(R5, CSR.HOST_MAILBOX)
    p.halt()
    return p
