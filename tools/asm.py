#!/usr/bin/env python3
"""WireForge-16 v2 Text Assembler (.asm) built directly on tools/wf_asm.py & tools/wf_isa.py.

Supports:
  - Directives: .equ NAME EXPR, .pe0, .pe1, .pmem <addr>, .word v0, ..., .bytes_u16 b0, ...
  - Labels: `name:` and comments: `;`, `#`, `//`
  - Every WireForge-16 v2 ISA mnemonic plus convenience macros:
      CFG_BAUD, CFG_CODEC, CFG_CRC, CFG_PINS, MOVI
  - Strict 256-word IMEM enforcement per PE
"""

from __future__ import annotations

import argparse
import ast
import json
import os
import re
import sys
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from wf_asm import IMEM_DEPTH, Program  # noqa: E402
from wf_isa import (  # noqa: E402
    CSR,
    Cond,
    LineCode,
    PinGroup,
    PinRdSrc,
    StuffMode,
)


@dataclass
class AssembledImage:
    """Result of assembling a dual-PE .asm source file."""

    name: str
    source_path: Optional[str]
    pe0_prog: Program
    pe1_prog: Program
    pe0_words: List[int]
    pe1_words: List[int]
    pmem_init: Dict[int, int] = field(default_factory=dict)
    equs: Dict[str, int] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, object]:
        return {
            "name": self.name,
            "pe0_len": len(self.pe0_words),
            "pe1_len": len(self.pe1_words),
            "pe0_words": [f"0x{w:04X}" for w in self.pe0_words],
            "pe1_words": [f"0x{w:04X}" for w in self.pe1_words],
            "pe0_labels": dict(self.pe0_prog._labels),
            "pe1_labels": dict(self.pe1_prog._labels),
            "pmem_init": {f"0x{k:03X}": f"0x{v:04X}" for k, v in sorted(self.pmem_init.items())},
        }


# ---------------------------------------------------------------------------
# Safe integer expression evaluator for .equ and operands
# ---------------------------------------------------------------------------

_ENUM_NAMES: Dict[str, int] = {}
for _enum_cls in (CSR, LineCode, StuffMode, PinGroup, PinRdSrc):
    for _m in _enum_cls:
        _ENUM_NAMES[_m.name] = int(_m.value)
        _ENUM_NAMES[f"{_enum_cls.__name__}.{_m.name}"] = int(_m.value)

_ENUM_NAMES.update({f"R{i}": i for i in range(8)})
_ENUM_NAMES.update({f"r{i}": i for i in range(8)})
_ENUM_NAMES.update({"TRUE": 1, "FALSE": 0, "True": 1, "False": 0, "true": 1, "false": 0})


def _safe_eval_int(expr: str, symbols: Dict[str, int]) -> int:
    expr = expr.strip()
    if not expr:
        raise ValueError("Empty integer expression")
    tree = ast.parse(expr, mode="eval")

    def _eval(node: ast.AST) -> int:
        if isinstance(node, ast.Expression):
            return _eval(node.body)
        if isinstance(node, ast.Constant):
            if isinstance(node.value, bool):
                return int(node.value)
            if isinstance(node.value, int):
                return node.value
            raise ValueError(f"Unsupported constant: {node.value!r}")
        if isinstance(node, ast.Name):
            if node.id in symbols:
                return int(symbols[node.id])
            if node.id.upper() in symbols:
                return int(symbols[node.id.upper()])
            if node.id in _ENUM_NAMES:
                return int(_ENUM_NAMES[node.id])
            if node.id.upper() in _ENUM_NAMES:
                return int(_ENUM_NAMES[node.id.upper()])
            raise ValueError(f"Undefined symbol '{node.id}' in expression '{expr}'")
        if isinstance(node, ast.Attribute):
            full = f"{_attr_name(node)}"
            if full in _ENUM_NAMES:
                return int(_ENUM_NAMES[full])
            raise ValueError(f"Undefined enum attribute '{full}' in expression '{expr}'")
        if isinstance(node, ast.UnaryOp):
            v = _eval(node.operand)
            if isinstance(node.op, ast.USub):
                return -v
            if isinstance(node.op, ast.UAdd):
                return +v
            if isinstance(node.op, ast.Invert):
                return ~v
            raise ValueError(f"Unsupported unary op: {node.op}")
        if isinstance(node, ast.BinOp):
            a, b = _eval(node.left), _eval(node.right)
            if isinstance(node.op, ast.Add):
                return a + b
            if isinstance(node.op, ast.Sub):
                return a - b
            if isinstance(node.op, ast.Mult):
                return a * b
            if isinstance(node.op, ast.FloorDiv):
                return a // b
            if isinstance(node.op, ast.Div):
                return a // b
            if isinstance(node.op, ast.Mod):
                return a % b
            if isinstance(node.op, ast.LShift):
                return a << b
            if isinstance(node.op, ast.RShift):
                return a >> b
            if isinstance(node.op, ast.BitOr):
                return a | b
            if isinstance(node.op, ast.BitAnd):
                return a & b
            if isinstance(node.op, ast.BitXor):
                return a ^ b
            raise ValueError(f"Unsupported binary op: {node.op}")
        raise ValueError(f"Unsupported expression syntax: {ast.dump(node)}")

    def _attr_name(node: ast.AST) -> str:
        if isinstance(node, ast.Name):
            return node.id
        if isinstance(node, ast.Attribute):
            return f"{_attr_name(node.value)}.{node.attr}"
        raise ValueError(f"Unsupported attribute root: {node}")

    return int(_eval(tree))


def _strip_comment(line: str) -> str:
    """Strip ';', '#', or '//' comments outside quotes (none needed for integer asm)."""
    idx = len(line)
    for tok in (";", "#", "//"):
        p = line.find(tok)
        if p != -1 and p < idx:
            idx = p
    return line[:idx].strip()


def _split_args(arg_str: str) -> List[str]:
    if not arg_str.strip():
        return []
    out: List[str] = []
    cur: List[str] = []
    depth = 0
    for ch in arg_str:
        if ch in "([":
            depth += 1
        elif ch in ")]":
            depth = max(0, depth - 1)
        if ch == "," and depth == 0:
            part = "".join(cur).strip()
            if part:
                out.append(part)
            cur = []
        else:
            cur.append(ch)
    tail = "".join(cur).strip()
    if tail:
        out.append(tail)
    return out


def _parse_reg(tok: str, symbols: Dict[str, int]) -> int:
    t = tok.strip()
    # Allow register alias defined via .equ
    if t in symbols:
        val = symbols[t]
        if 0 <= val <= 7:
            return val
    m = re.fullmatch(r"[Rr]([0-7])", t)
    if m:
        return int(m.group(1))
    raise ValueError(f"Expected register R0..R7, got '{tok}'")


def _parse_csr(tok: str, symbols: Dict[str, int]) -> int:
    t = tok.strip()
    if t.upper() in CSR.__members__:
        return int(CSR[t.upper()].value)
    if t.upper().startswith("CSR.") and t[4:].upper() in CSR.__members__:
        return int(CSR[t[4:].upper()].value)
    return _safe_eval_int(t, symbols)


def _parse_pin_grp(tok: str, symbols: Dict[str, int]) -> int:
    t = tok.strip()
    up = t.upper()
    if up in PinGroup.__members__:
        return int(PinGroup[up].value)
    if up.startswith("PINGROUP.") and up[9:] in PinGroup.__members__:
        return int(PinGroup[up[9:]].value)
    return _safe_eval_int(t, symbols)


def _parse_pin_src(tok: str, symbols: Dict[str, int]) -> int:
    t = tok.strip()
    up = t.upper()
    if up in PinRdSrc.__members__:
        return int(PinRdSrc[up].value)
    if up.startswith("PINRDSRC.") and up[9:] in PinRdSrc.__members__:
        return int(PinRdSrc[up[9:]].value)
    return _safe_eval_int(t, symbols)


def _parse_mem_operand(tok: str, symbols: Dict[str, int]) -> Tuple[int, int, bool]:
    """Parse `[Ra]`, `[Ra+off]`, `[Ra]++`, or `[Ra+off]++` -> (ra, off5, post_inc)."""
    t = tok.strip()
    post_inc = False
    if t.endswith("++"):
        post_inc = True
        t = t[:-2].strip()
    if not (t.startswith("[") and t.endswith("]")):
        raise ValueError(f"Expected memory operand [Ra(+off)](++), got '{tok}'")
    inner = t[1:-1].strip()
    if "+" in inner:
        left, right = inner.split("+", 1)
        ra = _parse_reg(left, symbols)
        off = _safe_eval_int(right, symbols)
    elif "-" in inner:
        left, right = inner.split("-", 1)
        ra = _parse_reg(left, symbols)
        off = -_safe_eval_int(right, symbols)
    else:
        ra = _parse_reg(inner, symbols)
        off = 0
    if not (0 <= off <= 31):
        raise ValueError(f"PMEM offset {off} out of range 0..31 in '{tok}'")
    return ra, off, post_inc


def _parse_pos_and_kw(args: List[str], symbols: Dict[str, int]) -> Tuple[List[str], Dict[str, int]]:
    pos: List[str] = []
    kw: Dict[str, int] = {}
    for a in args:
        if "=" in a:
            k, v = a.split("=", 1)
            kw[k.strip().lower()] = _safe_eval_int(v.strip(), symbols)
        else:
            pos.append(a)
    return pos, kw


def _parse_target(tok: str, symbols: Dict[str, int]) -> int | str:
    t = tok.strip()
    if t in symbols:
        return symbols[t]
    try:
        return _safe_eval_int(t, symbols)
    except ValueError:
        return t


def _emit_insn(
    prog: Program,
    mnemonic: str,
    arg_str: str,
    symbols: Dict[str, int],
    lineno: int,
) -> None:
    op = mnemonic.upper()
    args = _split_args(arg_str)

    try:
        # --- SYS (0x0) ---
        if op == "NOP":
            prog.nop()
        elif op == "HALT":
            prog.halt()
        elif op == "IRQ_HOST":
            code = _safe_eval_int(args[0], symbols) if args else 0
            prog.irq_host(code)
        elif op == "TRIG_SET":
            prog.trig_set(_safe_eval_int(args[0], symbols))
        elif op == "TRIG_CLR":
            prog.trig_clr(_safe_eval_int(args[0], symbols))
        elif op == "CRC_RST":
            prog.crc_rst()
        elif op == "CODEC_FLUSH":
            prog.codec_flush()
        elif op == "DPLL_SYNC":
            prog.dpll_sync()
        elif op == "LOOP_SET":
            prog.loop_set(_safe_eval_int(args[0], symbols))
        elif op == "RET":
            prog.ret()

        # --- ALU_RR (0x1) ---
        elif op in ("MOV", "ADD", "SUB", "AND", "OR", "XOR", "NOT", "SHL_R", "SHR_R", "BITREV", "SWAPB", "CMP", "TST", "POPCNT"):
            rd = _parse_reg(args[0], symbols)
            rs = _parse_reg(args[1], symbols) if len(args) > 1 else rd
            fn_name = {"AND": "and_", "OR": "or_", "NOT": "not_"}.get(op, op.lower())
            getattr(prog, fn_name)(rd, rs)
        elif op in ("SHL", "SHR"):
            rd = _parse_reg(args[0], symbols)
            rs = _parse_reg(args[1], symbols)
            amt = _safe_eval_int(args[2], symbols) if len(args) >= 3 else 1
            getattr(prog, op.lower())(rd, rs, amt)

        # --- Immediates (0x2..0x4) ---
        elif op == "ADDI":
            prog.addi(_parse_reg(args[0], symbols), _safe_eval_int(args[1], symbols))
        elif op == "MOVI_LO":
            prog.movi_lo(_parse_reg(args[0], symbols), _safe_eval_int(args[1], symbols))
        elif op == "MOVI_HI":
            prog.movi_hi(_parse_reg(args[0], symbols), _safe_eval_int(args[1], symbols))
        elif op == "MOVI":
            prog.movi(_parse_reg(args[0], symbols), _safe_eval_int(args[1], symbols))

        # --- CSR (0x5) ---
        elif op == "CSR_RD":
            prog.csr_rd(_parse_reg(args[0], symbols), _parse_csr(args[1], symbols))
        elif op == "CSR_WR":
            # Support both canonical `CSR_WR CSR, Rs` and `CSR_WR Rs, CSR`
            if args[0].strip().upper() in CSR.__members__ or args[0].strip().upper().startswith("CSR."):
                prog.csr_wr(_parse_reg(args[1], symbols), _parse_csr(args[0], symbols))
            else:
                try:
                    rs = _parse_reg(args[1], symbols)
                    csr_addr = _parse_csr(args[0], symbols)
                except ValueError:
                    rs = _parse_reg(args[0], symbols)
                    csr_addr = _parse_csr(args[1], symbols)
                prog.csr_wr(rs, csr_addr)

        # --- PMEM (0x6..0x7) ---
        elif op == "PMEM_LD":
            rd = _parse_reg(args[0], symbols)
            ra, off5, post_inc = _parse_mem_operand(args[1], symbols)
            prog.pmem_ld(rd, ra, off5=off5, post_inc=post_inc)
        elif op == "PMEM_ST":
            ra, off5, post_inc = _parse_mem_operand(args[0], symbols)
            rs = _parse_reg(args[1], symbols)
            prog.pmem_st(rs, ra, off5=off5, post_inc=post_inc)

        # --- PIN_SET (0x8) & PIN_RD (0x9) ---
        elif op == "PIN_SET":
            at_dl = False
            cleaned = []
            for a in args:
                if a.strip().upper() in ("@DL", "AT_DL"):
                    at_dl = True
                else:
                    cleaned.append(a)
            pos, kw = _parse_pos_and_kw(cleaned, symbols)
            grp = _parse_pin_grp(pos[0], symbols)
            mask4 = _safe_eval_int(pos[1], symbols)
            val4 = _safe_eval_int(pos[2], symbols)
            oe = kw.get("oe", _safe_eval_int(pos[3], symbols) if len(pos) > 3 else 1)
            at_dl = at_dl or bool(kw.get("at_dl", 0))
            prog.pin_set(grp, mask4, val4, oe=oe, at_dl=at_dl)
        elif op == "PIN_RD":
            rd = _parse_reg(args[0], symbols)
            src = _parse_pin_src(args[1], symbols)
            mask6 = _safe_eval_int(args[2], symbols) if len(args) > 2 else 0x3F
            prog.pin_rd(rd, src, mask6)

        # --- SHIFT_TX (0xA) & SHIFT_RX (0xB) ---
        elif op == "SHIFT_TX":
            pos, kw = _parse_pos_and_kw(args, symbols)
            rs = _parse_reg(pos[0], symbols)
            nbits = _safe_eval_int(pos[1], symbols)
            prog.shift_tx(
                rs,
                nbits,
                blk=bool(kw.get("blk", 1)),
                crc=bool(kw.get("crc", 0)),
                raw=bool(kw.get("raw", 0)),
                arb_check=bool(kw.get("arb_check", 0)),
                eop_flush=bool(kw.get("eop_flush", 0)),
            )
        elif op == "SHIFT_RX":
            pos, kw = _parse_pos_and_kw(args, symbols)
            rd = _parse_reg(pos[0], symbols)
            nbits = _safe_eval_int(pos[1], symbols)
            prog.shift_rx(
                rd,
                nbits,
                blk=bool(kw.get("blk", 1)),
                crc=bool(kw.get("crc", 0)),
                raw=bool(kw.get("raw", 0)),
                edge_start=bool(kw.get("edge_start", 0)),
                abort_to=bool(kw.get("abort_to", 0)),
            )

        # --- WAIT_EV (0xC) ---
        elif op in ("WAIT_RISE", "WAIT_FALL", "WAIT_HIGH", "WAIT_LOW"):
            pos, kw = _parse_pos_and_kw(args, symbols)
            pin = _safe_eval_int(pos[0], symbols)
            to = bool(kw.get("to", kw.get("timeout", 0)))
            getattr(prog, op.lower())(pin, timeout=to)
        elif op == "WAIT_PAT":
            _, kw = _parse_pos_and_kw(args, symbols)
            prog.wait_pat(timeout=bool(kw.get("to", kw.get("timeout", 0))))
        elif op == "WAIT_TRIG":
            pos, kw = _parse_pos_and_kw(args, symbols)
            prog.wait_trig(_safe_eval_int(pos[0], symbols), timeout=bool(kw.get("to", kw.get("timeout", 0))))
        elif op == "WAIT_TICK":
            pos, kw = _parse_pos_and_kw(args, symbols)
            ticks = _safe_eval_int(pos[0], symbols) if pos else 1
            prog.wait_tick(ticks, timeout=bool(kw.get("to", kw.get("timeout", 0))))
        elif op == "WAIT_DEADLINE":
            prog.wait_deadline()
        elif op == "WAIT_TX_EMPTY":
            _, kw = _parse_pos_and_kw(args, symbols)
            prog.wait_tx_empty(timeout=bool(kw.get("to", kw.get("timeout", 0))))

        # --- TIME_OP (0xD) ---
        elif op == "DL_NOW":
            off = _safe_eval_int(args[0], symbols) if args else 0
            prog.dl_now(off)
        elif op == "DL_ADD_R":
            prog.dl_add_r(_parse_reg(args[0], symbols))
        elif op == "DL_ADD_TICK":
            ticks = _safe_eval_int(args[0], symbols) if args else 1
            prog.dl_add_tick(ticks)
        elif op == "RD_TMR_LO":
            prog.rd_tmr_lo(_parse_reg(args[0], symbols))
        elif op == "RD_TMR_HI":
            prog.rd_tmr_hi(_parse_reg(args[0], symbols))
        elif op == "WAIT_CYC":
            cyc = _safe_eval_int(args[0], symbols)
            # Support convenience values > 64 by splitting cleanly into <= 64 chunks
            while cyc > 64:
                prog.wait_cyc(64)
                cyc -= 64
            if cyc > 0:
                prog.wait_cyc(cyc)
        elif op == "NCO_RST":
            prog.nco_rst()
        elif op == "DL_SET_R":
            prog.dl_set_r(_parse_reg(args[0], symbols))

        # --- CTRL_J (0xE) & BR_COND (0xF) ---
        elif op == "JMP":
            prog.jmp(_parse_target(args[0], symbols))
        elif op == "CALL":
            prog.call(_parse_target(args[0], symbols))
        elif op == "JMP_IND":
            prog.jmp_ind(_parse_reg(args[0], symbols))
        elif op == "LOOP_END":
            prog.loop_end(_parse_target(args[0], symbols))
        elif op.startswith("BR."):
            cond_name = op[3:]
            if cond_name not in Cond.__members__:
                raise ValueError(f"Unknown branch condition '{cond_name}'")
            prog.br(Cond[cond_name], _parse_target(args[0], symbols))

        # --- High-level setup macros (lowered to wf_asm.Program) ---
        elif op == "CFG_BAUD":
            pos, kw = _parse_pos_and_kw(args, symbols)
            clk_hz = _safe_eval_int(pos[0], symbols)
            baud_hz = _safe_eval_int(pos[1], symbols)
            prog.cfg_baud(clk_hz, baud_hz, scratch=kw.get("scratch", 7))
        elif op == "CFG_CODEC":
            _, kw = _parse_pos_and_kw(args, symbols)
            prog.cfg_codec(
                line_code=LineCode(kw.get("line_code", 0)),
                stuff_mode=StuffMode(kw.get("stuff_mode", 0)),
                stuff_len=kw.get("stuff_len", 0),
                fixed_stuff=bool(kw.get("fixed_stuff", 0)),
                msb_first=bool(kw.get("msb_first", 0)),
                lane_width=kw.get("lane_width", 1),
                diff_pair=bool(kw.get("diff_pair", 0)),
                bmc=bool(kw.get("bmc", 0)),
                open_drain=bool(kw.get("open_drain", 0)),
                scratch=kw.get("scratch", 7),
            )
        elif op == "CFG_CRC":
            _, kw = _parse_pos_and_kw(args, symbols)
            prog.cfg_crc(
                width=kw["width"],
                poly=kw["poly"],
                init=kw.get("init", 0),
                xor_out=kw.get("xor_out", 0),
                ref_in=bool(kw.get("ref_in", 1)),
                ref_out=bool(kw.get("ref_out", 1)),
                msb_feed=bool(kw.get("msb_feed", 0)),
                scratch=kw.get("scratch", 7),
            )
        elif op == "CFG_PINS":
            _, kw = _parse_pos_and_kw(args, symbols)
            prog.cfg_pins(
                tx0=kw.get("tx0", 0),
                tx1=kw.get("tx1", 1),
                clk_pin=kw.get("clk_pin", 2),
                rx0=kw.get("rx0", 0),
                rx1=kw.get("rx1", 1),
                arb_pin=kw.get("arb_pin", 0),
                cond_pin=kw.get("cond_pin", 0),
                own_p=kw.get("own_p", 0xFF),
                own_o=kw.get("own_o", 0x3F),
                scratch=kw.get("scratch", 7),
            )
        else:
            raise ValueError(f"Unknown mnemonic '{mnemonic}'")
    except Exception as exc:
        raise ValueError(f"Line {lineno}: `{mnemonic} {arg_str}` -> {exc}") from exc


def assemble_asm_text(text: str, name: str = "unnamed", source_path: Optional[str] = None) -> AssembledImage:
    """Assemble WireForge-16 v2 .asm source text into PE0/PE1 IMEM images + PMEM init dict."""
    pe0_prog = Program(f"{name}_pe0")
    pe1_prog = Program(f"{name}_pe1")
    pmem_init: Dict[int, int] = {}
    symbols: Dict[str, int] = {}

    section: Optional[str] = None  # "pe0", "pe1", "pmem"
    pmem_ptr = 0

    for lineno, raw_line in enumerate(text.splitlines(), start=1):
        line = _strip_comment(raw_line)
        if not line:
            continue

        # Handle labels at start of line (may precede instruction on same line)
        while True:
            m_lbl = re.match(r"^([A-Za-z_][A-Za-z0-9_]*)\s*:\s*(.*)$", line)
            if not m_lbl:
                break
            lbl, rest = m_lbl.group(1), m_lbl.group(2).strip()
            if section == "pe0":
                pe0_prog.label(lbl)
            elif section == "pe1":
                pe1_prog.label(lbl)
            elif section == "pmem":
                symbols[lbl] = pmem_ptr
            else:
                raise ValueError(f"Line {lineno}: label '{lbl}' outside .pe0/.pe1/.pmem section")
            line = rest
            if not line:
                break
        if not line:
            continue

        # Directives
        if line.startswith("."):
            parts = line.split(None, 1)
            dir_name = parts[0].lower()
            rest = parts[1].strip() if len(parts) > 1 else ""
            if dir_name == ".equ":
                # Accept `.equ NAME EXPR` or `.equ NAME, EXPR`
                if "," in rest:
                    k, v = rest.split(",", 1)
                else:
                    kv = rest.split(None, 1)
                    if len(kv) != 2:
                        raise ValueError(f"Line {lineno}: invalid .equ directive '{line}'")
                    k, v = kv[0], kv[1]
                symbols[k.strip()] = _safe_eval_int(v.strip(), symbols)
            elif dir_name == ".pe0":
                section = "pe0"
            elif dir_name == ".pe1":
                section = "pe1"
            elif dir_name == ".pmem":
                section = "pmem"
                pmem_ptr = _safe_eval_int(rest, symbols) if rest else 0
                if not (0 <= pmem_ptr < 512):
                    raise ValueError(f"Line {lineno}: .pmem base 0x{pmem_ptr:X} out of range 0..0x1FF")
            elif dir_name == ".word":
                if section != "pmem":
                    raise ValueError(f"Line {lineno}: .word outside .pmem section")
                for tok in _split_args(rest):
                    if pmem_ptr >= 512:
                        raise ValueError(f"Line {lineno}: PMEM overflow at 0x{pmem_ptr:X}")
                    pmem_init[pmem_ptr] = _safe_eval_int(tok, symbols) & 0xFFFF
                    pmem_ptr += 1
            elif dir_name == ".bytes_u16":
                if section != "pmem":
                    raise ValueError(f"Line {lineno}: .bytes_u16 outside .pmem section")
                for tok in _split_args(rest):
                    if pmem_ptr >= 512:
                        raise ValueError(f"Line {lineno}: PMEM overflow at 0x{pmem_ptr:X}")
                    pmem_init[pmem_ptr] = _safe_eval_int(tok, symbols) & 0x00FF
                    pmem_ptr += 1
            else:
                raise ValueError(f"Line {lineno}: unknown directive '{dir_name}'")
            continue

        # Instruction
        if section not in ("pe0", "pe1"):
            raise ValueError(f"Line {lineno}: instruction '{line}' outside .pe0 or .pe1 section")
        parts = line.split(None, 1)
        mnem = parts[0]
        arg_str = parts[1].strip() if len(parts) > 1 else ""
        target_prog = pe0_prog if section == "pe0" else pe1_prog
        _emit_insn(target_prog, mnem, arg_str, symbols, lineno)

    pe0_words = pe0_prog.assemble()
    pe1_words = pe1_prog.assemble()
    if len(pe0_words) > IMEM_DEPTH:
        raise ValueError(f"{name}: PE0 program has {len(pe0_words)} words (> {IMEM_DEPTH})")
    if len(pe1_words) > IMEM_DEPTH:
        raise ValueError(f"{name}: PE1 program has {len(pe1_words)} words (> {IMEM_DEPTH})")

    return AssembledImage(
        name=name,
        source_path=source_path,
        pe0_prog=pe0_prog,
        pe1_prog=pe1_prog,
        pe0_words=pe0_words,
        pe1_words=pe1_words,
        pmem_init=pmem_init,
        equs=symbols,
    )


def assemble_asm_file(path: str) -> AssembledImage:
    """Read and assemble a `.asm` file from disk."""
    with open(path, "r", encoding="utf-8") as fh:
        text = fh.read()
    name = os.path.splitext(os.path.basename(path))[0]
    return assemble_asm_text(text, name=name, source_path=os.path.abspath(path))


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="WireForge-16 v2 Text Assembler (.asm)")
    parser.add_argument("asm_file", help="Path to .asm source file")
    parser.add_argument("--check", action="store_true", help="Verify assembly & IMEM limits")
    parser.add_argument("--disasm", action="store_true", help="Print disassembly of PE0 and PE1")
    parser.add_argument("--json", dest="json_out", help="Write assembled image JSON to file")
    args = parser.parse_args(argv)

    img = assemble_asm_file(args.asm_file)
    print(
        f"OK {img.name}: PE0={len(img.pe0_words)}/{IMEM_DEPTH} words, "
        f"PE1={len(img.pe1_words)}/{IMEM_DEPTH} words, "
        f"PMEM_init={len(img.pmem_init)} words"
    )
    if args.disasm:
        print("\n=== PE0 ===")
        print(img.pe0_prog.disasm())
        print("\n=== PE1 ===")
        print(img.pe1_prog.disasm())
    if args.json_out:
        with open(args.json_out, "w", encoding="utf-8") as fh:
            json.dump(img.to_dict(), fh, indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
