"""Gate 1B self-test suite for WireForge-16 v2 ISA, WCET verifier, and golden simulator."""

from __future__ import annotations

import os
import random
import tempfile
import unittest
import zlib

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7, verify_wcet
from wf_isa import (
    AluOp,
    CSR,
    Cond,
    CtrlJSub,
    LineCode,
    Op,
    PinGroup,
    PinRdSrc,
    StuffMode,
    SysSub,
    TimeSub,
    WaitEv,
    decode,
    encode_addi,
    encode_alu_rr,
    encode_br_cond,
    encode_csr,
    encode_ctrl_j,
    encode_movi_hi,
    encode_movi_lo,
    encode_pin_rd,
    encode_pin_set,
    encode_pmem_ld,
    encode_pmem_st,
    encode_shift_rx,
    encode_shift_tx,
    encode_sys,
    encode_time_op,
    encode_wait_ev,
)
from wf_sim import WireForgeSim


def _crc16_usb(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        for i in range(8):
            bit = (b >> i) & 1
            fb = (crc ^ bit) & 1
            crc = (crc >> 1) ^ (0xA001 if fb else 0)
    return crc ^ 0xFFFF


class TestWireForgeToolchain(unittest.TestCase):
    def test_isa_encode_decode_roundtrip(self) -> None:
        rng = random.Random(20270118)
        for _ in range(500):
            r1 = rng.randint(0, 7)
            r2 = rng.randint(0, 7)
            tgt = rng.randint(0, 255)
            cases = [
                (encode_sys(rng.choice(list(SysSub)), rng.randint(0, 255)), Op.SYS),
                (encode_alu_rr(r1, r2, rng.choice(list(AluOp)), rng.randint(0, 3)), Op.ALU_RR),
                (encode_addi(r1, rng.randint(-256, 255)), Op.ADDI),
                (encode_movi_lo(r1, rng.randint(0, 511)), Op.MOVI_LO),
                (encode_movi_hi(r1, rng.randint(0, 255)), Op.MOVI_HI),
                (encode_csr(r1, rng.randint(0, 1), rng.randint(0, 255)), Op.CSR),
                (encode_pmem_ld(r1, r2, rng.randint(0, 1), rng.randint(0, 31)), Op.PMEM_LD),
                (encode_pmem_st(r1, r2, rng.randint(0, 1), rng.randint(0, 31)), Op.PMEM_ST),
                (encode_pin_set(rng.randint(0, 3), rng.randint(0, 15), rng.randint(0, 15), rng.randint(0, 1), rng.randint(0, 1)), Op.PIN_SET),
                (encode_pin_rd(r1, rng.randint(0, 5), rng.randint(0, 63)), Op.PIN_RD),
                (encode_shift_tx(r1, rng.randint(1, 16), rng.randint(0, 1), rng.randint(0, 1), rng.randint(0, 7)), Op.SHIFT_TX),
                (encode_shift_rx(r1, rng.randint(1, 16), rng.randint(0, 1), rng.randint(0, 1), rng.randint(0, 7)), Op.SHIFT_RX),
                (encode_wait_ev(rng.choice(list(WaitEv)), rng.randint(0, 255), rng.randint(0, 1)), Op.WAIT_EV),
                (encode_time_op(rng.choice(list(TimeSub)), r1, rng.randint(0, 63)), Op.TIME_OP),
                (encode_ctrl_j(rng.choice(list(CtrlJSub)), tgt), Op.CTRL_J),
                (encode_br_cond(rng.choice(list(Cond)), tgt), Op.BR_COND),
            ]
            for word, expected_op in cases:
                self.assertEqual(word & 0xFFFF, word)
                dec = decode(word)
                self.assertEqual(dec.op, expected_op)

    def test_wcet_verifier_pass_and_fail(self) -> None:
        p = Program("wcet_usb_byte_loop")
        p.label("byte_iter")
        p.pmem_ld(R1, R2, post_inc=True)        # worst = 4 cyc
        p.shift_tx(R1, 8, blk=False, crc=True)  # non-blocking = 1 cyc
        p.addi(R3, -1)                          # 1 cyc
        p.br_ne("byte_done")                    # taken = 2 cyc, fallthrough = 1 cyc
        p.nop()                                 # 1 cyc
        p.label("byte_done")
        p.halt()

        ok = verify_wcet(p, "byte_iter", "byte_done", max_cycles=12, pmem_worst_cyc=4)
        self.assertTrue(ok.passed, ok.format_report())
        self.assertEqual(ok.wcet_cycles, 11)  # 6 (PMEM_LD worst) + 1 + 1 + 3 (taken BR_COND) vs 6+1+1+1+1=10
        self.assertEqual(ok.bcet_cycles, 7)   # 3 (PMEM_LD best) + 1 + 1 + 1 + 1 = 7

        fail = verify_wcet(p, "byte_iter", "byte_done", max_cycles=9, pmem_worst_cyc=4)
        self.assertFalse(fail.passed)

    def test_dual_pe_uart_loopback_and_ascii_vcd(self) -> None:
        clk_hz = 60_000_000
        baud = 3_000_000  # 20 cycles/bit -> fast simulation with real framing

        # PE0: UART TX on P0 (8N1: start=0, 8 data bits LSB-first, stop=1)
        tx = Program("uart_tx")
        tx.cfg_baud(clk_hz, baud)
        tx.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
        tx.cfg_pins(tx0=0, own_p=0x01)
        tx.pin_set(PinGroup.P_LO, 0x1, 0x1, oe=1)  # idle high
        tx.wait_cyc(20)
        tx.movi(R0, 0x0155)  # {stop=1, data=0xA5 (wait: bit0=0 start -> shift 10b)}
        # Build 10-bit UART frame for 0xA5: (1 << 9) | (0xA5 << 1) | 0 = 0x34A
        tx.movi(R0, 0x034A)
        tx.shift_tx(R0, 10, blk=True)
        tx.wait_tx_empty()
        tx.irq_host(0x11)
        tx.halt()

        # PE1: UART RX on P0 (wait for start falling edge, DPLL center-samples 8 data bits)
        rx = Program("uart_rx")
        rx.cfg_baud(clk_hz, baud)
        rx.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
        rx.cfg_pins(rx0=0, own_p=0x00)  # input only!
        rx.movi(R7, 0x0001)             # DPLL enable, both-edge sync, gain=0 (center lock)
        rx.csr_wr(R7, CSR.DPLL_CFG)
        rx.wait_fall(0)                 # wait for start bit falling edge (DPLL sets rx_phase=10)
        rx.wait_cyc(14)                 # let start-bit center sample pass while rx_active=0
        rx.shift_rx(R1, 8, blk=True, raw=True)
        rx.movi(R2, 0)
        rx.pmem_st(R1, R2)              # store received byte at PMEM[0]
        rx.halt()

        sim = WireForgeSim()
        sim.load_program(0, tx.assemble(), start_halted=False)
        sim.load_program(1, rx.assemble(), start_halted=False)
        sim.run(600, stop_on_halt=True)

        self.assertTrue(sim.pes[0].halted)
        self.assertTrue(sim.pes[1].halted)
        self.assertEqual(sim.pmem[0], 0x00A5)

        ascii_wave = sim.render_ascii([("UART_P0", "p0"), ("OE0", "oe0"), ("IRQ", "irq")], start_cyc=0, end_cyc=360, stride=4)
        self.assertIn("UART_P0", ascii_wave)
        self.assertIn("|", ascii_wave)

        with tempfile.TemporaryDirectory() as td:
            vcd_path = os.path.join(td, "uart.vcd")
            sim.write_vcd(vcd_path)
            self.assertTrue(os.path.exists(vcd_path))
            self.assertGreater(os.path.getsize(vcd_path), 500)

    def test_prl_codec_usb_nrzi_stuff_and_crc16(self) -> None:
        # Payload with 7 consecutive 1s (0xFF, 0x7E) to trigger 6-ones bit stuffing!
        payload = bytes([0xFF, 0x7E])
        expected_crc = _crc16_usb(payload)

        # PE0 transmits USB SYNC (0x80) + 16 payload bits (0xFF, 0x7E) via NRZI-0 + 6-ones stuffing + CRC16-USB
        tx = Program("usb_tx")
        tx.cfg_baud(60_000_000, 12_000_000)  # 5 cyc/bit
        tx.cfg_codec(line_code=LineCode.NRZI_0, stuff_mode=StuffMode.ONES, stuff_len=6, msb_first=False, diff_pair=True)
        tx.cfg_crc(width=16, poly=0x8005, init=0xFFFF, xor_out=0xFFFF, ref_in=True, ref_out=True)
        tx.cfg_pins(tx0=0, tx1=1, own_p=0x03)
        tx.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)  # J idle (D+=1, D-=0)
        tx.wait_cyc(15)
        tx.nco_rst()
        tx.movi(R0, 0x0080)  # USB SYNC byte (KJKJKJKK)
        tx.shift_tx(R0, 8, blk=True, crc=False)
        tx.movi(R0, 0x7EFF)  # LSB byte 0xFF (triggers bit-stuffing!), then 0x7E
        tx.shift_tx(R0, 16, blk=True, crc=True)
        tx.wait_tx_empty()
        tx.csr_rd(R1, CSR.CRC_VAL_LO)
        tx.shift_tx(R1, 16, blk=True, crc=False, eop_flush=True)
        tx.wait_tx_empty()
        tx.halt()

        # PE1 locks DPLL onto USB SYNC edge, receives SYNC (0x80) + 16 payload bits + 16 CRC bits
        rx = Program("usb_rx")
        rx.cfg_baud(60_000_000, 12_000_000)
        rx.cfg_codec(line_code=LineCode.NRZI_0, stuff_mode=StuffMode.ONES, stuff_len=6, msb_first=False)
        rx.cfg_crc(width=16, poly=0x8005, init=0xFFFF, xor_out=0xFFFF, ref_in=True, ref_out=True)
        rx.cfg_pins(rx0=0, own_p=0x00)
        rx.movi(R7, 0x0001)  # DPLL enable (center-locks on every J/K edge)
        rx.csr_wr(R7, CSR.DPLL_CFG)
        rx.wait_cyc(10)      # wait until J idle is settled on sync2
        rx.shift_rx(R5, 8, blk=True, crc=False, edge_start=True)  # SYNC (0x80)
        rx.shift_rx(R1, 16, blk=True, crc=True)
        rx.shift_rx(R2, 16, blk=True, crc=True)
        rx.movi(R3, 0)
        rx.pmem_st(R1, R3, post_inc=True)
        rx.pmem_st(R2, R3, post_inc=True)
        rx.csr_rd(R4, CSR.CRC_VAL_LO)
        rx.pmem_st(R4, R3)
        rx.halt()

        sim = WireForgeSim()
        sim.load_program(0, tx.assemble(), start_halted=False)
        sim.load_program(1, rx.assemble(), start_halted=False)
        sim.run(800, stop_on_halt=True)

        self.assertEqual(sim.pes[0].read_csr(CSR.CRC_VAL_LO), expected_crc)
        self.assertEqual(sim.pes[1].regs[R5], 0x80)
        self.assertEqual(sim.pmem[0], 0x7EFF)
        self.assertEqual(sim.pmem[1], expected_crc)
        self.assertEqual(sim.pes[1].status & 0x8, 0, "Unexpected bit-stuffing error")
        # Reflected USB CRC-16 with final XOR=0xFFFF yields constant residue 0xB001 ^ 0xFFFF = 0x4FFE
        self.assertEqual(sim.pmem[2], 0x4FFE)

    def test_prl_codec_manchester_and_crc32(self) -> None:
        # Verify PRL-Codec Manchester + programmable 32-bit CRC32 matches Python zlib.crc32
        tx_word = 0xA55A
        expected_crc32 = zlib.crc32(tx_word.to_bytes(2, "little")) & 0xFFFFFFFF

        tx = Program("manchester_tx")
        tx.cfg_pins(tx0=2, own_p=0x04)
        tx.pin_set(PinGroup.P_LO, 0x4, 0x0, oe=1)  # idle 0 early before RX arms
        tx.cfg_baud(60_000_000, 10_000_000)  # 6 cyc/bit = 3 cyc/half-bit
        tx.cfg_codec(line_code=LineCode.MANCHESTER, msb_first=False)
        tx.cfg_crc(width=32, poly=0x04C11DB7, init=0xFFFFFFFF, xor_out=0xFFFFFFFF, ref_in=True, ref_out=True)
        tx.wait_cyc(20)
        tx.nco_rst()
        tx.movi(R0, 0x0)  # 1-bit preamble '0' (1->0) to lock receiver half-bit phase
        tx.shift_tx(R0, 1, blk=True, crc=False)
        tx.movi(R0, tx_word)
        tx.shift_tx(R0, 16, blk=True, crc=True)
        tx.wait_tx_empty()
        tx.csr_rd(R1, CSR.CRC_VAL_LO)
        tx.csr_rd(R2, CSR.CRC_VAL_HI)
        tx.movi(R3, 10)
        tx.pmem_st(R1, R3, post_inc=True)
        tx.pmem_st(R2, R3)
        tx.halt()

        rx = Program("manchester_rx")
        rx.cfg_baud(60_000_000, 10_000_000)
        rx.cfg_codec(line_code=LineCode.MANCHESTER, msb_first=False)
        rx.cfg_pins(rx0=2, own_p=0x00)
        rx.movi(R7, 0x0001)  # DPLL enable (center-locks each 3-cycle half-bit)
        rx.csr_wr(R7, CSR.DPLL_CFG)
        rx.wait_cyc(25)      # wait until idle=0 is settled on sync2
        rx.shift_rx(R5, 1, blk=True, crc=False, edge_start=True)
        rx.shift_rx(R4, 16, blk=True, crc=False)
        rx.movi(R3, 12)
        rx.pmem_st(R4, R3)
        rx.halt()

        sim = WireForgeSim()
        sim.load_program(0, tx.assemble(), start_halted=False)
        sim.load_program(1, rx.assemble(), start_halted=False)
        sim.run(400, stop_on_halt=True)

        got_crc32 = sim.pmem[10] | (sim.pmem[11] << 16)
        self.assertEqual(got_crc32, expected_crc32)
        self.assertEqual(sim.pes[1].regs[R5], 0)
        self.assertEqual(sim.pmem[12], tx_word)

    def test_pret_deadline_and_cross_trigger(self) -> None:
        # PE0 sets a deadline +20 cycles from now, commits O[0]=1 at exact deadline,
        # and fires cross-core trigger 0x2 to wake PE1.
        p0 = Program("pret_pe0")
        p0.cfg_pins(own_o=0x3F)
        p0.dl_now(20)
        p0.pin_set(PinGroup.O_LO, 0x1, 0x1, at_dl=True)
        p0.wait_deadline()
        p0.rd_tmr_lo(R1)
        p0.trig_set(0x2)
        p0.movi(R2, 0)
        p0.pmem_st(R1, R2)
        p0.halt()

        # PE1 waits for trigger 0x2, or times out cleanly if deadline expires
        p1 = Program("pret_pe1")
        p1.dl_now(50)
        p1.wait_trig(0x2, timeout=True)
        p1.br_timeout("timed_out")
        p1.rd_tmr_lo(R1)
        p1.movi(R2, 1)
        p1.pmem_st(R1, R2)
        p1.halt()
        p1.label("timed_out")
        p1.movi(R1, 0xDEAD)
        p1.movi(R2, 1)
        p1.pmem_st(R1, R2)
        p1.halt()

        sim = WireForgeSim()
        sim.load_program(0, p0.assemble(), start_halted=False)
        sim.load_program(1, p1.assemble(), start_halted=False)
        sim.run(120, stop_on_halt=True)

        self.assertTrue(sim.pes[0].halted)
        self.assertTrue(sim.pes[1].halted)
        self.assertEqual(sim.o_out & 1, 1)
        self.assertNotEqual(sim.pmem[1], 0xDEAD)
        self.assertGreater(sim.pmem[1], sim.pmem[0])


if __name__ == "__main__":
    unittest.main()
