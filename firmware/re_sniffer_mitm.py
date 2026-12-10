"""Dual-Core Reverse-Engineering Demos: Triggered RLE Sniffer + Cycle-Exact MITM Fault Injector."""

from __future__ import annotations

import os
import sys

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, PinGroup


def build_sniffer_target_tx() -> Program:
    """PE0 emits preamble transitions, then 2'b11 marker on P[1:0], then a timed edge burst."""
    p = Program("sniff_target_tx")
    p.cfg_pins(own_p=0x03, own_o=0x00)
    p.pin_set(PinGroup.P_LO, 0x3, 0x0, oe=1)
    p.wait_cyc(20)  # Give PE1 time to arm PAT_CFG

    # Pre-trigger edges (should NOT appear in Triggered Trace Capture!)
    p.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)
    p.wait_cyc(8)
    p.pin_set(PinGroup.P_LO, 0x3, 0x2, oe=1)
    p.wait_cyc(8)

    # Trigger marker: P[1:0] = 0x3
    p.pin_set(PinGroup.P_LO, 0x3, 0x3, oe=1)
    p.wait_cyc(12)

    # Post-trigger edge burst captured by Hardware Edge-Timestamp Trace Unit
    for val, dur in ((0x1, 10), (0x2, 16), (0x0, 20), (0x3, 14), (0x0, 10)):
        p.pin_set(PinGroup.P_LO, 0x3, val, oe=1)
        p.wait_cyc(dur)

    p.movi(R6, 0x5A00).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_sniffer_trigger_pe(pmem_word_base: int = 0x80) -> Program:
    """PE1 arms hardware pattern matcher for P[1:0]==0x3, arms RLE Trace Unit into PMEM, and raises IRQ."""
    p = Program("sniff_trigger_rx")
    p.cfg_pins(own_p=0x00, own_o=0x00)
    p.movi(R7, 0x0100).csr_wr(R7, CSR.DPLL_CFG)  # sync_bypass=1

    # Reset trace offset & keep disarmed before trigger fires
    p.movi(R0, 0x0002).csr_wr(R0, CSR.TRACE_CFG)
    p.movi(R0, 0x0000).csr_wr(R0, CSR.TRACE_CFG)

    # Arm Hardware Pattern Matcher on P[1:0] == 2'b11
    p.movi(R1, 0x0003).csr_wr(R1, CSR.PAT_MASK)
    p.movi(R1, 0x0003).csr_wr(R1, CSR.PAT_VAL)
    p.movi(R1, 0x0001).csr_wr(R1, CSR.PAT_CFG)

    # Hardware-stall until P[1:0] == 0x3 occurs
    p.wait_pat()

    # Arm Trace Unit writing to PMEM[pmem_word_base..]
    trace_cfg_arm = ((pmem_word_base & 0xFF) << 8) | 0x01
    p.movi(R2, trace_cfg_arm).csr_wr(R2, CSR.TRACE_CFG)

    # Capture entire post-trigger window (approx 90 cycles across 2 wait_cyc)
    p.wait_cyc(50)
    p.wait_cyc(45)

    # Disarm Trace Unit cleanly
    p.movi(R2, 0x0000).csr_wr(R2, CSR.TRACE_CFG)
    p.irq_host(0xCA)
    p.movi(R6, 0xCAFE).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_mitm_snoop_pe(
    target_byte: int = 0xA5,
    baud_hz: int = 3_000_000,
    clk_hz: int = 60_000_000,
) -> Program:
    """PE0 MITM Snoop: decodes serial frame on P[0], fires 1-cycle TRIG_SET 0x1 when byte == target_byte."""
    p = Program("mitm_snoop")
    p.cfg_baud(clk_hz, baud_hz)
    p.cfg_pins(rx0=0, own_p=0x00, own_o=0x00)
    p.movi(R7, 0x0100).csr_wr(R7, CSR.DPLL_CFG)  # sync_bypass=1

    p.wait_high(0)
    p.movi(R4, target_byte & 0xFF)
    p.movi(R6, 0x00FF)

    p.label("snoop_next")
    p.shift_rx(R1, 10, blk=True, raw=True, edge_start=True)
    p.shr(R2, R1, amt=1)
    p.and_(R2, R6)
    p.cmp(R2, R4)
    p.br_ne("snoop_next")

    # Exact target byte matched -> 1-cycle cross-core trigger to PE1!
    p.trig_set(0x1)
    p.csr_wr(R2, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_mitm_injector_pe(
    glitch_delay_cyc: int = 16,
    glitch_width_cyc: int = 20,
) -> Program:
    """PE1 MITM Fault Injector: stalls on TRIG[0], pulls P[0]=0 after `glitch_delay_cyc` for `glitch_width_cyc`."""
    assert glitch_delay_cyc >= 4 and glitch_width_cyc >= 4
    p = Program("mitm_injector")
    p.cfg_pins(own_p=0x01, own_o=0x00)
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0)  # Hi-Z open-drain bus until trigger fires

    p.wait_trig(0x1)
    p.trig_clr(0x1)

    # Schedule cycle-exact glitch assert using PRET @DEADLINE
    p.dl_now(glitch_delay_cyc)
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=1, at_dl=True)
    p.wait_deadline()

    # Hold dominant low glitch for exact `glitch_width_cyc` cycles from previous deadline
    p.movi(R7, glitch_width_cyc)
    p.dl_add_r(R7)
    p.pin_set(PinGroup.P_LO, 0x1, 0x0, oe=0, at_dl=True)
    p.wait_deadline()

    p.irq_host(0xFA)
    p.movi(R6, 0xFA17).csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p
