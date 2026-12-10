"""UART 8N1 TX/RX Loopback + Framing-Error Firmware for WireForge-16 v2."""

from __future__ import annotations

import os
import sys

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, LineCode, PinGroup


def build_uart_tx(
    msg: bytes = b"WF",
    baud_hz: int = 3_000_000,
    clk_hz: int = 60_000_000,
    inject_framing_err: bool = False,
    pin: int = 0,
    startup_idle_cyc: int = 30,
) -> Program:
    """Emit 8N1 UART frames on P[pin]; optionally drive stop=0 on last byte."""
    p = Program("uart_tx")
    p.cfg_baud(clk_hz, baud_hz)
    p.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
    p.cfg_pins(tx0=pin, own_p=(1 << pin), own_o=0x00)
    mask4 = (1 << (pin & 3))
    grp = PinGroup.P_LO if pin < 4 else PinGroup.P_HI
    p.pin_set(grp, mask4, mask4, oe=1)  # Idle high
    p.wait_cyc(min(64, max(1, startup_idle_cyc)))
    p.nco_rst()

    for idx, b in enumerate(msg):
        stop_bit = 0 if (inject_framing_err and idx == len(msg) - 1) else 1
        frame10 = (stop_bit << 9) | ((b & 0xFF) << 1) | 0x000  # start=0, 8b LSB-first, stop
        p.movi(R0, frame10)
        p.shift_tx(R0, 10, blk=True)
        p.wait_tx_empty()
        if idx < len(msg) - 1:
            p.wait_cyc(max(4, round(clk_hz / baud_hz)))

    if not inject_framing_err:
        p.pin_set(grp, mask4, mask4, oe=1)
    p.movi(R6, len(msg))
    p.csr_wr(R6, CSR.HOST_MAILBOX)
    p.irq_host(len(msg) & 0xFF)
    p.halt()
    return p


def build_uart_rx(
    nbytes: int = 2,
    baud_hz: int = 3_000_000,
    clk_hz: int = 60_000_000,
    pin: int = 0,
    pmem_base: int = 0,
    sync_bypass: bool = True,
) -> Program:
    """Receive `nbytes` 8N1 UART frames on P[pin], store bytes to PMEM, flag stop-bit errors."""
    p = Program("uart_rx")
    p.cfg_baud(clk_hz, baud_hz)
    p.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
    p.cfg_pins(rx0=pin, own_p=0x00, own_o=0x00)
    # sync_bypass[8] without aggressive DPLL distortion for clean half-bit center sampling
    dpll_val = 0x0100 if sync_bypass else 0x0000
    p.movi(R6, dpll_val).csr_wr(R6, CSR.DPLL_CFG)

    p.movi(R3, pmem_base)  # PMEM write pointer
    p.movi(R5, 0)          # count | (0x8000 if framing error)
    p.movi(R4, 0x0200)     # bit 9 = stop bit mask
    p.movi(R6, 0x00FF)

    # Ensure line starts idle HIGH before arming start-bit falling edge
    p.wait_high(pin)
    p.loop_set(nbytes)
    p.label("rx_byte_loop")
    p.shift_rx(R1, 10, blk=True, raw=True, edge_start=True)
    # R2 = (R1 >> 1) & 0xFF
    p.shr(R2, R1, amt=1)
    p.and_(R2, R6)
    p.pmem_st(R2, R3, post_inc=True)
    p.addi(R5, 1)
    p.tst(R1, R4)
    p.br_ne("stop_ok")
    p.movi(R2, 0x8000)
    p.or_(R5, R2)
    p.label("stop_ok")
    p.loop_end("rx_byte_loop")

    p.csr_wr(R5, CSR.HOST_MAILBOX)
    p.halt()
    return p
