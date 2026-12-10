"""I2C Open-Drain Controller + Target (with Clock Stretching & Arbitration) Firmware."""

from __future__ import annotations

import os
import sys

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, PinGroup, PinRdSrc

I2C_SCL = 0  # P[0], bit mask 0x1
I2C_SDA = 1  # P[1], bit mask 0x2


def _od_low(p: Program, mask: int) -> None:
    p.pin_set(PinGroup.P_LO, mask, 0x0, oe=1)


def _od_rel(p: Program, mask: int) -> None:
    p.pin_set(PinGroup.P_LO, mask, 0x0, oe=0)


def build_i2c_controller(
    addr7: int,
    data_byte: int,
    half_cyc: int = 12,
    pmem_base: int = 0x20,
    startup_wait: int = 24,
) -> Program:
    """Open-drain I2C Controller: START -> addr7+W -> ACK (supports SCL stretch) -> data -> ACK -> STOP.

    If arbitration is lost while transmitting recessive SDA=1 (bus reads 0), releases bus,
    sets bit 15 of HOST_MAILBOX (`0x8000 | bit_pos`), and halts cleanly.
    """
    p = Program("i2c_ctrl")
    p.cfg_pins(own_p=0x03, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)  # sync_bypass=1 for open-drain sensing
    _od_rel(p, 0x3)  # Idle SCL=Z(1), SDA=Z(1)
    p.wait_cyc(min(64, max(1, startup_wait)))

    # START: pull SDA low while SCL high, then pull SCL low
    _od_low(p, 0x2)
    p.wait_cyc(half_cyc)
    _od_low(p, 0x1)
    p.wait_cyc(half_cyc)

    p.movi(R4, 0)       # ACK status bits: [0]=addr_ack, [1]=data_ack
    p.movi(R5, 0x0080)  # MSB mask
    p.movi(R6, 0)       # Bit counter (for arbitration diagnostics)

    addr_byte = ((addr7 & 0x7F) << 1) | 0x0  # Write transaction
    for byte_idx, tx_val in enumerate((addr_byte, data_byte & 0xFF)):
        p.movi(R0, tx_val)
        p.loop_set(8)
        p.label(f"i2c_bit_{byte_idx}")
        p.tst(R0, R5)
        lbl_hi = f"sda1_{byte_idx}"
        lbl_clk = f"scl_pulse_{byte_idx}"
        p.br_ne(lbl_hi)
        _od_low(p, 0x2)
        p.wait_cyc(half_cyc)
        _od_rel(p, 0x1)
        p.wait_high(I2C_SCL)  # Honor Target clock stretching!
        p.wait_cyc(half_cyc)
        p.jmp(lbl_clk)

        p.label(lbl_hi)
        _od_rel(p, 0x2)
        p.wait_cyc(half_cyc)
        _od_rel(p, 0x1)
        p.wait_high(I2C_SCL)  # Honor Target clock stretching!
        p.wait_cyc(half_cyc // 2)
        # Arbitration check at sample point when sending recessive 1
        p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
        p.br_eq("arb_lost")
        p.wait_cyc(max(1, half_cyc - (half_cyc // 2)))

        p.label(lbl_clk)
        _od_low(p, 0x1)
        p.wait_cyc(half_cyc)
        p.shl(R0, R0, amt=1)
        p.addi(R6, 1)
        p.loop_end(f"i2c_bit_{byte_idx}")

        # Release SDA and sample 9th ACK bit while allowing Target clock stretching
        _od_rel(p, 0x2)
        p.wait_cyc(half_cyc)
        _od_rel(p, 0x1)
        p.wait_high(I2C_SCL)
        p.wait_cyc(half_cyc // 2)
        p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
        p.wait_cyc(half_cyc // 2)
        _od_low(p, 0x1)
        p.wait_cyc(half_cyc)
        # Shift ACK bit ((R2 >> 1) & 1) into R4
        p.shl(R4, R4, amt=1)
        p.shr(R2, R2, amt=1)
        p.or_(R4, R2)

    # STOP: pull SDA low while SCL low, release SCL, wait, release SDA
    _od_low(p, 0x2)
    p.wait_cyc(half_cyc)
    _od_rel(p, 0x1)
    p.wait_high(I2C_SCL)
    p.wait_cyc(half_cyc)
    _od_rel(p, 0x2)
    p.wait_cyc(half_cyc)

    # Save status word into PMEM[pmem_base] & HOST_MAILBOX
    p.movi(R3, pmem_base)
    p.pmem_st(R4, R3)
    p.csr_wr(R4, CSR.HOST_MAILBOX)
    p.halt()

    p.label("arb_lost")
    _od_rel(p, 0x3)
    p.movi(R7, 0x8000)
    p.or_(R6, R7)
    p.csr_wr(R6, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_i2c_target(
    own_addr7: int,
    stretch_cyc: int = 24,
    pmem_base: int = 0x22,
) -> Program:
    """Open-drain I2C Target: detects START, stretches SCL low for `stretch_cyc`, ACKs on addr match."""
    p = Program("i2c_targ")
    p.cfg_pins(own_p=0x03, own_o=0x00)
    p.movi(R6, 0x0100).csr_wr(R6, CSR.DPLL_CFG)
    _od_rel(p, 0x3)

    # Wait for SDA fall while SCL=1 (START condition)
    p.label("wait_start")
    p.wait_fall(I2C_SDA)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x1)
    p.br_eq("wait_start")  # SCL was low; wait for real START

    p.wait_fall(I2C_SCL)

    # Shift 8 address+RW bits on SCL rising edges
    p.movi(R0, 0)
    p.loop_set(8)
    p.label("addr_bit")
    p.wait_rise(I2C_SCL)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.shl(R0, R0, amt=1)
    p.shr(R2, R2, amt=1)
    p.or_(R0, R2)
    p.wait_fall(I2C_SCL)
    p.loop_end("addr_bit")

    # Compare addr7: (R0 >> 1) & 0x7F == own_addr7 -> stretch SCL & drive ACK!
    p.shr(R1, R0, amt=1)
    p.movi(R5, 0x007F)
    p.and_(R1, R5)
    p.movi(R5, own_addr7 & 0x7F)
    p.cmp(R1, R5)
    p.br_ne("no_match")

    # Hold SCL low (hardware clock stretching) AND drive SDA=0 (ACK)
    _od_low(p, 0x1)
    _od_low(p, 0x2)
    p.wait_cyc(min(64, max(1, stretch_cyc)))
    _od_rel(p, 0x1)  # Release SCL so controller clocks ACK
    p.wait_rise(I2C_SCL)
    p.wait_fall(I2C_SCL)
    _od_rel(p, 0x2)  # Release SDA for controller data bits

    # Shift 8 data bits
    p.movi(R4, 0)
    p.loop_set(8)
    p.label("data_bit")
    p.wait_rise(I2C_SCL)
    p.pin_rd(R2, PinRdSrc.P_IN, 0x2)
    p.shl(R4, R4, amt=1)
    p.shr(R2, R2, amt=1)
    p.or_(R4, R2)
    p.wait_fall(I2C_SCL)
    p.loop_end("data_bit")

    # Drive data ACK on 9th clock
    _od_low(p, 0x2)
    p.wait_rise(I2C_SCL)
    p.wait_fall(I2C_SCL)
    _od_rel(p, 0x2)

    # Store (0x0100 | rx_byte) into PMEM[pmem_base] & HOST_MAILBOX
    p.movi(R5, 0x0100)
    p.or_(R4, R5)
    p.movi(R3, pmem_base)
    p.pmem_st(R4, R3)
    p.csr_wr(R4, CSR.HOST_MAILBOX)
    p.halt()

    p.label("no_match")
    p.csr_wr(R0, CSR.HOST_MAILBOX)
    p.halt()
    return p
