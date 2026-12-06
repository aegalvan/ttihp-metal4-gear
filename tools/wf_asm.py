"""WireForge-16 v2 Python Macro-DSL Assembler & Static WCET Timing Verifier."""

from __future__ import annotations

import json
from dataclasses import dataclass
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Set, Tuple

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

# Register aliases
R0, R1, R2, R3, R4, R5, R6, R7 = range(8)

IMEM_DEPTH = 256


@dataclass
class _PendingInsn:
    pc: int
    line: str
    emitter: Callable[[Dict[str, int]], int]
    target_label: Optional[str] = None


@dataclass(frozen=True)
class WcetResult:
    passed: bool
    start_label: str
    end_labels: Tuple[str, ...]
    wcet_cycles: int
    bcet_cycles: int
    max_budget: int
    critical_path: List[Tuple[int, str, int]]
    reason: str

    def format_report(self) -> str:
        status = "PROVEN PASS" if self.passed else "FAIL"
        return (
            f"[WCET {status}] {self.start_label} -> {list(self.end_labels)}: "
            f"WCET={self.wcet_cycles} cyc (BCET={self.bcet_cycles} cyc) <= {self.max_budget} cyc "
            f"({self.reason})"
        )


class Program:
    """Fluent Python macro-DSL assembler for WireForge-16 v2."""

    def __init__(self, name: str = "unnamed") -> None:
        self.name = name
        self._insns: List[_PendingInsn] = []
        self._labels: Dict[str, int] = {}
        self._pc_labels: Dict[int, List[str]] = {}
        self._words: Optional[List[int]] = None

    @property
    def pc(self) -> int:
        return len(self._insns)

    def label(self, name: str) -> "Program":
        if name in self._labels:
            raise ValueError(f"Duplicate label '{name}'")
        self._labels[name] = self.pc
        self._pc_labels.setdefault(self.pc, []).append(name)
        self._words = None
        return self

    def _emit(
        self,
        desc: str,
        emitter: Callable[[Dict[str, int]], int],
        target_label: Optional[str] = None,
    ) -> "Program":
        if self.pc >= IMEM_DEPTH:
            raise ValueError(f"Program '{self.name}' exceeds {IMEM_DEPTH}-word IMEM capacity")
        self._insns.append(_PendingInsn(self.pc, desc, emitter, target_label))
        self._words = None
        return self

    def _resolve_target(self, target: int | str, labels: Dict[str, int]) -> int:
        if isinstance(target, int):
            if not (0 <= target < IMEM_DEPTH):
                raise ValueError(f"Branch target {target} out of range 0..{IMEM_DEPTH - 1}")
            return target
        if target not in labels:
            raise KeyError(f"Undefined label '{target}' in program '{self.name}'")
        return labels[target]

    # --- SYS (0x0) ---
    def nop(self) -> "Program":
        return self._emit("NOP", lambda _: encode_sys(SysSub.NOP))

    def halt(self) -> "Program":
        return self._emit("HALT", lambda _: encode_sys(SysSub.HALT))

    def irq_host(self, code: int = 0) -> "Program":
        return self._emit(f"IRQ_HOST {code}", lambda _: encode_sys(SysSub.IRQ_HOST, code))

    def trig_set(self, mask4: int) -> "Program":
        return self._emit(f"TRIG_SET 0x{mask4:X}", lambda _: encode_sys(SysSub.TRIG_SET, mask4 & 0xF))

    def trig_clr(self, mask4: int) -> "Program":
        return self._emit(f"TRIG_CLR 0x{mask4:X}", lambda _: encode_sys(SysSub.TRIG_CLR, mask4 & 0xF))

    def crc_rst(self) -> "Program":
        return self._emit("CRC_RST", lambda _: encode_sys(SysSub.CRC_RST))

    def codec_flush(self) -> "Program":
        return self._emit("CODEC_FLUSH", lambda _: encode_sys(SysSub.CODEC_FLUSH))

    def dpll_sync(self) -> "Program":
        return self._emit("DPLL_SYNC", lambda _: encode_sys(SysSub.DPLL_SYNC))

    def loop_set(self, count: int) -> "Program":
        return self._emit(f"LOOP_SET {count}", lambda _: encode_sys(SysSub.LOOP_SET, count))

    def ret(self) -> "Program":
        return self._emit("RET", lambda _: encode_sys(SysSub.RET))

    # --- ALU_RR (0x1) & Immediate (0x2..0x4) ---
    def mov(self, rd: int, rs: int) -> "Program":
        return self._emit(f"MOV R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.MOV))

    def add(self, rd: int, rs: int) -> "Program":
        return self._emit(f"ADD R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.ADD))

    def sub(self, rd: int, rs: int) -> "Program":
        return self._emit(f"SUB R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.SUB))

    def and_(self, rd: int, rs: int) -> "Program":
        return self._emit(f"AND R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.AND))

    def or_(self, rd: int, rs: int) -> "Program":
        return self._emit(f"OR R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.OR))

    def xor(self, rd: int, rs: int) -> "Program":
        return self._emit(f"XOR R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.XOR))

    def not_(self, rd: int, rs: int) -> "Program":
        return self._emit(f"NOT R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.NOT))

    def shl(self, rd: int, rs: int, amt: int = 1) -> "Program":
        if not (1 <= amt <= 4):
            raise ValueError("Immediate shift amt must be 1..4")
        return self._emit(f"SHL R{rd}, R{rs}, {amt}", lambda _: encode_alu_rr(rd, rs, AluOp.SHL, amt - 1))

    def shr(self, rd: int, rs: int, amt: int = 1) -> "Program":
        if not (1 <= amt <= 4):
            raise ValueError("Immediate shift amt must be 1..4")
        return self._emit(f"SHR R{rd}, R{rs}, {amt}", lambda _: encode_alu_rr(rd, rs, AluOp.SHR, amt - 1))

    def shl_r(self, rd: int, rs: int) -> "Program":
        return self._emit(f"SHL_R R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.SHL_R))

    def shr_r(self, rd: int, rs: int) -> "Program":
        return self._emit(f"SHR_R R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.SHR_R))

    def bitrev(self, rd: int, rs: int) -> "Program":
        return self._emit(f"BITREV R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.BITREV))

    def swapb(self, rd: int, rs: int) -> "Program":
        return self._emit(f"SWAPB R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.SWAPB))

    def cmp(self, rd: int, rs: int) -> "Program":
        return self._emit(f"CMP R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.CMP))

    def tst(self, rd: int, rs: int) -> "Program":
        return self._emit(f"TST R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.TST))

    def popcnt(self, rd: int, rs: int) -> "Program":
        return self._emit(f"POPCNT R{rd}, R{rs}", lambda _: encode_alu_rr(rd, rs, AluOp.POPCNT))

    def addi(self, rd: int, simm9: int) -> "Program":
        return self._emit(f"ADDI R{rd}, {simm9}", lambda _: encode_addi(rd, simm9))

    def movi_lo(self, rd: int, uimm9: int) -> "Program":
        return self._emit(f"MOVI_LO R{rd}, 0x{uimm9:X}", lambda _: encode_movi_lo(rd, uimm9))

    def movi_hi(self, rd: int, uimm8: int) -> "Program":
        return self._emit(f"MOVI_HI R{rd}, 0x{uimm8:X}", lambda _: encode_movi_hi(rd, uimm8))

    def movi(self, rd: int, val16: int) -> "Program":
        """Macro: load any 16-bit unsigned literal into Rd (1 insn if <512, else 2)."""
        val16 &= 0xFFFF
        if val16 <= 0x1FF:
            return self.movi_lo(rd, val16)
        self.movi_lo(rd, val16 & 0xFF)
        return self.movi_hi(rd, (val16 >> 8) & 0xFF)

    # --- CSR (0x5) & PMEM (0x6..0x7) ---
    def csr_rd(self, rd: int, csr_addr: int) -> "Program":
        name = CSR(csr_addr).name if csr_addr in CSR._value2member_map_ else f"0x{csr_addr:02X}"
        return self._emit(f"CSR_RD R{rd}, {name}", lambda _: encode_csr(rd, 0, csr_addr))

    def csr_wr(self, rs: int, csr_addr: int) -> "Program":
        name = CSR(csr_addr).name if csr_addr in CSR._value2member_map_ else f"0x{csr_addr:02X}"
        return self._emit(f"CSR_WR {name}, R{rs}", lambda _: encode_csr(rs, 1, csr_addr))

    def pmem_ld(self, rd: int, ra: int, off5: int = 0, post_inc: bool = False) -> "Program":
        return self._emit(
            f"PMEM_LD R{rd}, [R{ra}+{off5}]" + ("++" if post_inc else ""),
            lambda _: encode_pmem_ld(rd, ra, int(post_inc), off5),
        )

    def pmem_st(self, rs: int, ra: int, off5: int = 0, post_inc: bool = False) -> "Program":
        return self._emit(
            f"PMEM_ST [R{ra}+{off5}]" + ("++" if post_inc else "") + f", R{rs}",
            lambda _: encode_pmem_st(rs, ra, int(post_inc), off5),
        )

    # --- PIN_SET (0x8) & PIN_RD (0x9) ---
    def pin_set(self, grp: int, mask4: int, val4: int, oe: int = 1, at_dl: bool = False) -> "Program":
        dl_s = " @DL" if at_dl else ""
        return self._emit(
            f"PIN_SET grp={grp} m=0x{mask4:X} v=0x{val4:X} oe={oe}{dl_s}",
            lambda _: encode_pin_set(grp, mask4, val4, oe, int(at_dl)),
        )

    def pin_rd(self, rd: int, src: int, mask6: int = 0x3F) -> "Program":
        return self._emit(
            f"PIN_RD R{rd}, src={src}, m=0x{mask6:02X}",
            lambda _: encode_pin_rd(rd, src, mask6),
        )

    # --- SHIFT_TX (0xA) & SHIFT_RX (0xB) ---
    def shift_tx(
        self, rs: int, nbits: int, blk: bool = True, crc: bool = False,
        raw: bool = False, arb_check: bool = False, eop_flush: bool = False,
    ) -> "Program":
        mode3 = (int(eop_flush) << 2) | (int(arb_check) << 1) | int(raw)
        return self._emit(
            f"SHIFT_TX R{rs}, {nbits}b blk={int(blk)} crc={int(crc)} m={mode3}",
            lambda _: encode_shift_tx(rs, nbits, int(blk), int(crc), mode3),
        )

    def shift_rx(
        self, rd: int, nbits: int, blk: bool = True, crc: bool = False,
        raw: bool = False, edge_start: bool = False, abort_to: bool = False,
    ) -> "Program":
        mode3 = (int(abort_to) << 2) | (int(edge_start) << 1) | int(raw)
        return self._emit(
            f"SHIFT_RX R{rd}, {nbits}b blk={int(blk)} crc={int(crc)} m={mode3}",
            lambda _: encode_shift_rx(rd, nbits, int(blk), int(crc), mode3),
        )

    # --- WAIT_EV (0xC) ---
    def wait_rise(self, pin: int, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_RISE pin={pin} to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.RISE, pin, int(timeout)))

    def wait_fall(self, pin: int, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_FALL pin={pin} to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.FALL, pin, int(timeout)))

    def wait_high(self, pin: int, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_HIGH pin={pin} to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.HIGH, pin, int(timeout)))

    def wait_low(self, pin: int, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_LOW pin={pin} to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.LOW, pin, int(timeout)))

    def wait_pat(self, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_PAT to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.PAT, 0, int(timeout)))

    def wait_trig(self, mask4: int, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_TRIG 0x{mask4:X} to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.TRIG, mask4 & 0xF, int(timeout)))

    def wait_tick(self, ticks: int = 1, timeout: bool = False) -> "Program":
        if not (1 <= ticks <= 255):
            raise ValueError("wait_tick ticks must be 1..255")
        return self._emit(f"WAIT_TICK {ticks} to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.BIT_TICK, ticks, int(timeout)))

    def wait_deadline(self) -> "Program":
        return self._emit("WAIT_DEADLINE", lambda _: encode_wait_ev(WaitEv.DEADLINE, 0, 0))

    def wait_tx_empty(self, timeout: bool = False) -> "Program":
        return self._emit(f"WAIT_TX_EMPTY to={int(timeout)}", lambda _: encode_wait_ev(WaitEv.DEADLINE, 1, int(timeout)))

    # --- TIME_OP (0xD) ---
    def dl_now(self, offset: int = 0) -> "Program":
        return self._emit(f"DL_NOW +{offset}", lambda _: encode_time_op(TimeSub.DL_NOW, 0, offset))

    def dl_add_r(self, rs: int) -> "Program":
        return self._emit(f"DL_ADD_R R{rs}", lambda _: encode_time_op(TimeSub.DL_ADD_R, rs, 0))

    def dl_add_tick(self, ticks: int = 1) -> "Program":
        if not (1 <= ticks <= 64):
            raise ValueError("dl_add_tick ticks must be 1..64")
        return self._emit(f"DL_ADD_TICK {ticks}", lambda _: encode_time_op(TimeSub.DL_ADD_TICK, 0, ticks - 1))

    def rd_tmr_lo(self, rd: int) -> "Program":
        return self._emit(f"RD_TMR_LO R{rd}", lambda _: encode_time_op(TimeSub.RD_TMR_LO, rd, 0))

    def rd_tmr_hi(self, rd: int) -> "Program":
        return self._emit(f"RD_TMR_HI R{rd}", lambda _: encode_time_op(TimeSub.RD_TMR_HI, rd, 0))

    def wait_cyc(self, cycles: int) -> "Program":
        if not (1 <= cycles <= 64):
            raise ValueError("wait_cyc cycles must be 1..64")
        return self._emit(f"WAIT_CYC {cycles}", lambda _: encode_time_op(TimeSub.WAIT_CYC, 0, cycles - 1))

    def nco_rst(self) -> "Program":
        return self._emit("NCO_RST", lambda _: encode_time_op(TimeSub.NCO_RST, 0, 0))

    def dl_set_r(self, rs: int) -> "Program":
        return self._emit(f"DL_SET_R R{rs}", lambda _: encode_time_op(TimeSub.DL_SET_R, rs, 0))

    # --- CTRL_J (0xE) & BR_COND (0xF) ---
    def jmp(self, target: int | str) -> "Program":
        t_lbl = target if isinstance(target, str) else None
        return self._emit(
            f"JMP {target}",
            lambda lbls: encode_ctrl_j(CtrlJSub.JMP, self._resolve_target(target, lbls)),
            t_lbl,
        )

    def call(self, target: int | str) -> "Program":
        t_lbl = target if isinstance(target, str) else None
        return self._emit(
            f"CALL {target}",
            lambda lbls: encode_ctrl_j(CtrlJSub.CALL, self._resolve_target(target, lbls)),
            t_lbl,
        )

    def jmp_ind(self, reg: int) -> "Program":
        return self._emit(f"JMP_IND R{reg}", lambda _: encode_ctrl_j(CtrlJSub.JMP_IND, reg & 0x7))

    def loop_end(self, start_target: int | str) -> "Program":
        t_lbl = start_target if isinstance(start_target, str) else None
        return self._emit(
            f"LOOP_END {start_target}",
            lambda lbls: encode_ctrl_j(CtrlJSub.LOOP_END, self._resolve_target(start_target, lbls)),
            t_lbl,
        )

    def br(self, cond: Cond, target: int | str) -> "Program":
        t_lbl = target if isinstance(target, str) else None
        return self._emit(
            f"BR.{cond.name} {target}",
            lambda lbls: encode_br_cond(cond, self._resolve_target(target, lbls)),
            t_lbl,
        )

    def br_eq(self, t: int | str) -> "Program": return self.br(Cond.EQ, t)
    def br_ne(self, t: int | str) -> "Program": return self.br(Cond.NE, t)
    def br_cs(self, t: int | str) -> "Program": return self.br(Cond.CS, t)
    def br_cc(self, t: int | str) -> "Program": return self.br(Cond.CC, t)
    def br_timeout(self, t: int | str) -> "Program": return self.br(Cond.TIMEOUT, t)
    def br_n_timeout(self, t: int | str) -> "Program": return self.br(Cond.N_TIMEOUT, t)
    def br_arb_lost(self, t: int | str) -> "Program": return self.br(Cond.ARB_LOST, t)
    def br_crc_ok(self, t: int | str) -> "Program": return self.br(Cond.CRC_OK, t)
    def br_stuff_err(self, t: int | str) -> "Program": return self.br(Cond.STUFF_ERR, t)
    def br_rx_rdy(self, t: int | str) -> "Program": return self.br(Cond.RX_RDY, t)
    def br_tx_rdy(self, t: int | str) -> "Program": return self.br(Cond.TX_RDY, t)
    def br_pat_hit(self, t: int | str) -> "Program": return self.br(Cond.PAT_HIT, t)
    def br_trig_hit(self, t: int | str) -> "Program": return self.br(Cond.TRIG_HIT, t)
    def br_pin_hi(self, t: int | str) -> "Program": return self.br(Cond.PIN_HI, t)
    def br_pin_lo(self, t: int | str) -> "Program": return self.br(Cond.PIN_LO, t)
    def djnz_r7(self, t: int | str) -> "Program": return self.br(Cond.DJNZ_R7, t)

    # --- High-Level Protocol Setup Macros ---
    def cfg_baud(self, clk_hz: int, baud_hz: int, scratch: int = R7) -> "Program":
        """Compute exact Q16.8 divider for clk_hz / baud_hz and write BIT_DIV_INT/FRAC."""
        scaled = round((clk_hz * 256) / baud_hz)
        div_int = max(1, (scaled >> 8) & 0xFFFF)
        div_frac = scaled & 0xFF
        self.movi(scratch, div_int)
        self.csr_wr(scratch, CSR.BIT_DIV_INT)
        self.movi(scratch, div_frac)
        return self.csr_wr(scratch, CSR.BIT_DIV_FRAC)

    def cfg_codec(
        self,
        line_code: LineCode = LineCode.NRZ,
        stuff_mode: StuffMode = StuffMode.OFF,
        stuff_len: int = 0,
        fixed_stuff: bool = False,
        msb_first: bool = False,
        lane_width: int = 1,
        diff_pair: bool = False,
        bmc: bool = False,
        open_drain: bool = False,
        scratch: int = R7,
    ) -> "Program":
        lane_code = {1: 0, 2: 1, 4: 2}[lane_width]
        val = (
            (int(line_code) & 0x3)
            | ((int(stuff_mode) & 0x3) << 2)
            | ((stuff_len & 0x7) << 4)
            | (int(fixed_stuff) << 7)
            | (int(msb_first) << 8)
            | (lane_code << 9)
            | (int(diff_pair) << 11)
            | (int(bmc) << 12)
            | (int(open_drain) << 13)
        )
        self.movi(scratch, val)
        return self.csr_wr(scratch, CSR.CODEC_CFG)

    def cfg_crc(
        self,
        width: int,
        poly: int,
        init: int = 0,
        xor_out: int = 0,
        ref_in: bool = True,
        ref_out: bool = True,
        msb_feed: bool = False,
        scratch: int = R7,
    ) -> "Program":
        if not (1 <= width <= 32):
            raise ValueError("CRC width must be 1..32")
        inv_out = 1 if (xor_out == ((1 << width) - 1)) else 0
        cfg = (
            ((width - 1) & 0x1F)
            | (int(ref_in) << 5)
            | (int(ref_out) << 6)
            | (inv_out << 7)
            | (int(msb_feed) << 8)
        )
        for csr_id, v in (
            (CSR.CRC_CFG, cfg),
            (CSR.CRC_POLY_LO, poly & 0xFFFF),
            (CSR.CRC_POLY_HI, (poly >> 16) & 0xFFFF),
            (CSR.CRC_VAL_LO, init & 0xFFFF),
            (CSR.CRC_VAL_HI, (init >> 16) & 0xFFFF),
            (CSR.CRC_XOR_LO, xor_out & 0xFFFF),
            (CSR.CRC_XOR_HI, (xor_out >> 16) & 0xFFFF),
        ):
            self.movi(scratch, v)
            self.csr_wr(scratch, csr_id)
        return self

    def cfg_pins(
        self,
        tx0: int = 0, tx1: int = 1, clk_pin: int = 2,
        rx0: int = 0, rx1: int = 1, arb_pin: int = 0, cond_pin: int = 0,
        own_p: int = 0xFF, own_o: int = 0x3F,
        scratch: int = R7,
    ) -> "Program":
        tx_map = (tx0 & 0xF) | ((tx1 & 0xF) << 4) | ((clk_pin & 0xF) << 8)
        rx_map = (rx0 & 0xF) | ((rx1 & 0xF) << 4) | ((arb_pin & 0xF) << 8) | ((cond_pin & 0xF) << 12)
        own = (own_p & 0xFF) | ((own_o & 0x3F) << 8)
        self.movi(scratch, tx_map).csr_wr(scratch, CSR.PIN_MAP_TX)
        self.movi(scratch, rx_map).csr_wr(scratch, CSR.PIN_MAP_RX)
        self.movi(scratch, own).csr_wr(scratch, CSR.PIN_OWN_MASK)
        return self

    # --- Assembly & Export ---
    def assemble(self) -> List[int]:
        if self._words is None:
            self._words = [insn.emitter(self._labels) & 0xFFFF for insn in self._insns]
        return list(self._words)

    def to_hex(self, pad_to: int = IMEM_DEPTH) -> str:
        words = self.assemble()
        if len(words) < pad_to:
            words = words + [0] * (pad_to - len(words))
        return "\n".join(f"{w:04X}" for w in words) + "\n"

    def to_json(self) -> str:
        words = self.assemble()
        return json.dumps({
            "name": self.name,
            "labels": self._labels,
            "words": words,
            "disasm": [
                {"pc": i, "word": f"0x{w:04X}", "asm": self._insns[i].line}
                for i, w in enumerate(words)
            ],
        }, indent=2)

    def disasm(self) -> str:
        words = self.assemble()
        lines = []
        for pc, w in enumerate(words):
            for lbl in self._pc_labels.get(pc, []):
                lines.append(f"{lbl}:")
            lines.append(f"  {pc:03d} (0x{w:04X}): {self._insns[pc].line:<32s} ; {decode(w)}")
        return "\n".join(lines)


def verify_wcet(
    prog: Program,
    start_label: str,
    end_labels: Sequence[str] | str,
    max_cycles: int,
    pmem_worst_cyc: int = 4,
    allow_blocking: bool = False,
) -> WcetResult:
    """
    Static CFG-based Worst-Case & Best-Case Execution Time (WCET/BCET) verifier.

    Models WireForge-16 v2's 2-stage deterministic pipeline:
      - Normal single-cycle instructions: 1 cyc
      - PMEM_LD / PMEM_ST: best=1 cyc, worst=pmem_worst_cyc (4-port RR bound)
      - Taken JMP / CALL / BR_COND: 2 cyc (1-cycle fetch flush); fall-through BR_COND: 1 cyc
      - TIME.WAIT_CYC(N): N cyc
      - Blocking WAIT_EV / blocking SHIFT_{TX,RX}: rejected unless allow_blocking=True
    End labels terminate paths (allowing exact per-iteration loop WCET proofs).
    """
    if isinstance(end_labels, str):
        end_tuple = (end_labels,)
    else:
        end_tuple = tuple(end_labels)

    words = prog.assemble()
    if start_label not in prog._labels:
        raise KeyError(f"Unknown start_label '{start_label}'")
    for lbl in end_tuple:
        if lbl not in prog._labels:
            raise KeyError(f"Unknown end_label '{lbl}'")

    start_pc = prog._labels[start_label]
    end_pcs: Set[int] = {prog._labels[lbl] for lbl in end_tuple}
    n = len(words)

    def edges_for(pc: int) -> List[Tuple[int, int, int]]:
        """Return list of (next_pc, min_cyc, max_cyc) from instruction at pc."""
        d = decode(words[pc])
        op = d.op

        if op == Op.SYS and d.fields["sub"] == SysSub.HALT:
            return []
        if op == Op.SYS and d.fields["sub"] == SysSub.RET:
            raise ValueError(f"PC {pc}: dynamic RET cannot be statically bounded inside WCET window")
        if op == Op.CTRL_J and d.fields["sub2"] == CtrlJSub.JMP_IND:
            raise ValueError(f"PC {pc}: dynamic JMP_IND cannot be statically bounded inside WCET window")
        if op == Op.WAIT_EV:
            if not allow_blocking:
                raise ValueError(f"PC {pc} ({d.mnemonic}): unbounded blocking WAIT_EV inside deterministic WCET slice")
            return [(pc + 1, 1, 1)] if pc + 1 < n else []
        if op in (Op.SHIFT_TX, Op.SHIFT_RX) and d.fields["blk"] == 1 and not allow_blocking:
            raise ValueError(f"PC {pc} ({d.mnemonic}): blocking SHIFT with blk=1 inside deterministic WCET slice")

        if op in (Op.PMEM_LD, Op.PMEM_ST):
            best = 3 if op == Op.PMEM_LD else 1
            worst = (pmem_worst_cyc + 2) if op == Op.PMEM_LD else pmem_worst_cyc
            return [(pc + 1, best, worst)] if pc + 1 < n else []

        if op == Op.TIME_OP and d.fields["sub3"] == TimeSub.WAIT_CYC:
            cyc = d.fields["imm6"] + 1
            return [(pc + 1, cyc, cyc)] if pc + 1 < n else []

        if op == Op.CTRL_J:
            sub2 = d.fields["sub2"]
            tgt = d.fields["tgt8"]
            if sub2 == CtrlJSub.JMP:
                return [(tgt, 3, 3)]
            if sub2 == CtrlJSub.CALL:
                return [(tgt, 3, 3)]
            # LOOP_END: may branch back (3 cyc) or fall through (1 cyc)
            out = [(tgt, 3, 3)]
            if pc + 1 < n:
                out.append((pc + 1, 1, 1))
            return out

        if op == Op.BR_COND:
            tgt = d.fields["tgt8"]
            out = [(tgt, 3, 3)]
            if pc + 1 < n:
                out.append((pc + 1, 1, 1))
            return out

        return [(pc + 1, 1, 1)] if pc + 1 < n else []

    # DFS with memoization + cycle detection (end_pcs act as absorbing sinks after start)
    memo_max: Dict[int, Tuple[int, List[Tuple[int, str, int]]]] = {}
    memo_min: Dict[int, int] = {}
    visiting: Set[int] = set()

    def solve(pc: int, is_start: bool = False) -> Tuple[int, int, List[Tuple[int, str, int]]]:
        if not is_start and pc in end_pcs:
            return (0, 0, [])
        if pc in visiting:
            raise ValueError(f"Unbounded internal cycle detected reaching PC {pc} ({prog._insns[pc].line})")
        if not is_start and pc in memo_max:
            return (memo_max[pc][0], memo_min[pc], memo_max[pc][1])

        visiting.add(pc)
        try:
            succs = edges_for(pc)
        except ValueError:
            visiting.remove(pc)
            raise

        if not succs:
            visiting.remove(pc)
            raise ValueError(f"Path starting at '{start_label}' terminated/halted at PC {pc} without reaching {end_tuple}")

        best_max = -1
        best_min = 10**9
        best_path: List[Tuple[int, str, int]] = []
        insn_txt = prog._insns[pc].line

        for nxt, cmin, cmax in succs:
            sub_max, sub_min, sub_path = solve(nxt, is_start=False)
            if cmax + sub_max > best_max:
                best_max = cmax + sub_max
                best_path = [(pc, insn_txt, cmax)] + sub_path
            if cmin + sub_min < best_min:
                best_min = cmin + sub_min

        visiting.remove(pc)
        if not is_start:
            memo_max[pc] = (best_max, best_path)
            memo_min[pc] = best_min
        return (best_max, best_min, best_path)

    try:
        wcet, bcet, path = solve(start_pc, is_start=True)
    except ValueError as exc:
        return WcetResult(False, start_label, end_tuple, -1, -1, max_cycles, [], str(exc))

    passed = wcet <= max_cycles
    reason = "within cycle budget" if passed else f"exceeds budget by {wcet - max_cycles} cyc"
    return WcetResult(passed, start_label, end_tuple, wcet, bcet, max_cycles, path, reason)
