"""Single Source of Truth for the WireForge-16 v2 ISA encoding, CSRs, and decoder."""

from __future__ import annotations

from dataclasses import dataclass
from enum import IntEnum
from typing import Any, Dict, Tuple


class Op(IntEnum):
    SYS      = 0x0
    ALU_RR   = 0x1
    ADDI     = 0x2
    MOVI_LO  = 0x3
    MOVI_HI  = 0x4
    CSR      = 0x5
    PMEM_LD  = 0x6
    PMEM_ST  = 0x7
    PIN_SET  = 0x8
    PIN_RD   = 0x9
    SHIFT_TX = 0xA
    SHIFT_RX = 0xB
    WAIT_EV  = 0xC
    TIME_OP  = 0xD
    CTRL_J   = 0xE
    BR_COND  = 0xF


class SysSub(IntEnum):
    NOP         = 0x0
    HALT        = 0x1
    IRQ_HOST    = 0x2
    TRIG_SET    = 0x3
    TRIG_CLR    = 0x4
    CRC_RST     = 0x5
    CODEC_FLUSH = 0x6
    DPLL_SYNC   = 0x7
    LOOP_SET    = 0x8
    RET         = 0x9


class AluOp(IntEnum):
    MOV    = 0x0
    ADD    = 0x1
    SUB    = 0x2
    AND    = 0x3
    OR     = 0x4
    XOR    = 0x5
    NOT    = 0x6
    SHL    = 0x7
    SHR    = 0x8
    SHL_R  = 0x9
    SHR_R  = 0xA
    BITREV = 0xB
    SWAPB  = 0xC
    CMP    = 0xD
    TST    = 0xE
    POPCNT = 0xF


class PinGroup(IntEnum):
    P_LO = 0  # uio[3:0]
    P_HI = 1  # uio[7:4]
    O_LO = 2  # uo_out[5:2] -> O[3:0]
    O_HI = 3  # uo_out[7:6] -> O[5:4] (mask[1:0], val[1:0])


class PinRdSrc(IntEnum):
    P_IN      = 0  # synced P[7:0]
    I_IN      = 1  # synced I[4:0]
    P_OE      = 2  # current uio_oe[7:0]
    ARB_DIFF  = 3  # TX-vs-RX arbitration comparator state
    PAT_STATE = 4  # pattern matcher state
    TRIG_BUS  = 5  # 4-line cross-core trigger bus


class WaitEv(IntEnum):
    RISE     = 0
    FALL     = 1
    HIGH     = 2
    LOW      = 3
    PAT      = 4
    TRIG     = 5
    BIT_TICK = 6
    DEADLINE = 7  # arg8[0]==1 waits for TX_EMPTY, else DEADLINE


class TimeSub(IntEnum):
    DL_NOW      = 0  # DEADLINE <= TIMER + imm6
    DL_ADD_R    = 1  # DEADLINE <= DEADLINE + R
    DL_ADD_TICK = 2  # DEADLINE <= DEADLINE + (imm6+1) NCO bit ticks
    RD_TMR_LO   = 3  # R <= TIMER[15:0]
    RD_TMR_HI   = 4  # R <= {8'b0, TIMER[23:16]}
    WAIT_CYC    = 5  # Stall exactly (imm6+1) cycles
    NCO_RST     = 6  # Reset NCO phase accumulator
    DL_SET_R    = 7  # DEADLINE <= {TIMER[23:16], R} or R (sets low 16b, or 24b from DL_HI)


class CtrlJSub(IntEnum):
    JMP      = 0
    CALL     = 1
    JMP_IND  = 2
    LOOP_END = 3


class Cond(IntEnum):
    EQ        = 0x0
    NE        = 0x1
    CS        = 0x2  # Carry / GEU
    CC        = 0x3  # No Carry / LTU
    TIMEOUT   = 0x4
    ARB_LOST  = 0x5
    CRC_OK    = 0x6
    STUFF_ERR = 0x7
    RX_RDY    = 0x8
    TX_RDY    = 0x9
    PAT_HIT   = 0xA
    TRIG_HIT  = 0xB
    PIN_HI    = 0xC
    PIN_LO    = 0xD
    DJNZ_R7   = 0xE
    N_TIMEOUT = 0xF


class LineCode(IntEnum):
    NRZ        = 0  # Direct
    NRZI_0     = 1  # Transition on 0 (USB)
    NRZI_1     = 2  # Transition on 1 (HDLC/SDLC NRZI-M)
    MANCHESTER = 3  # Bi-phase / Manchester (0=HL, 1=LH, or BMC when bmc=1)


class StuffMode(IntEnum):
    OFF   = 0
    ONES  = 1  # Insert 0 after N consecutive 1s (USB: N=6)
    ZEROS = 2  # Insert 1 after N consecutive 0s
    SAME  = 3  # Insert opposite bit after N identical bits (CAN: N=5)


class CSR(IntEnum):
    BIT_DIV_INT  = 0x00  # 16-bit integer cycles per bit
    BIT_DIV_FRAC = 0x01  # [7:0] Q0.8 fractional cycles per bit
    DPLL_CFG     = 0x02  # [0]=en, [2:1]=edge_mode(0=both,1=rise,2=fall), [7:4]=gain_shift, [8]=sync_bypass, [9]=glitch_filt
    STATUS       = 0x03  # Read flags; write 1 to clear sticky flags
    CODEC_CFG    = 0x04  # [1:0]=line_code, [3:2]=stuff_mode, [6:4]=stuff_len(1..7), [7]=fixed_stuff, [8]=msb_first, [10:9]=lane_w(0=1b,1=2b,2=4b), [11]=diff_pair, [12]=bmc, [13]=open_drain
    PIN_MAP_TX   = 0x05  # [3:0]=tx0_pin, [7:4]=tx1_pin (or diff_n), [11:8]=clk_pin, [15:12]=pin_sel_aux
    PIN_MAP_RX   = 0x06  # [3:0]=rx0_pin, [7:4]=rx1_pin, [11:8]=arb_pin, [15:12]=cond_pin (for PIN_HI/LO)
    PIN_OWN_MASK = 0x07  # [7:0]=uio P[7:0] ownership mask, [13:8]=O[5:0] ownership mask
    CRC_CFG      = 0x08  # [4:0]=width_m1 (0..31 -> 1..32b), [5]=ref_in, [6]=ref_out, [7]=inv_out, [8]=msb_feed
    CRC_POLY_LO  = 0x09  # Polynomial [15:0]
    CRC_POLY_HI  = 0x0A  # Polynomial [31:16]
    CRC_VAL_LO   = 0x0B  # Current/Seed CRC [15:0]
    CRC_VAL_HI   = 0x0C  # Current/Seed CRC [31:16]
    CRC_XOR_LO   = 0x0D  # Final XOR [15:0]
    CRC_XOR_HI   = 0x0E  # Final XOR [31:16]
    PAT_MASK     = 0x10  # [12:0] mask across {I[4:0], P[7:0]}
    PAT_VAL      = 0x11  # [12:0] expected value across {I[4:0], P[7:0]}
    PAT_CFG      = 0x12  # [0]=arm, [1]=se0_mode, [2]=sticky_clear
    TRACE_CFG    = 0x13  # [0]=arm, [1]=reset_ptr, [7:4]=pin_mask_group, [15:8]=base_word_addr
    LOOP_START   = 0x14  # Hardware loop start PC
    LOOP_END     = 0x15  # Hardware loop end PC
    LOOP_CNT     = 0x16  # Hardware loop remaining iterations
    HOST_MAILBOX = 0x17  # 16-bit host/PE mailbox register
    DL_HI        = 0x18  # [7:0] upper 8 bits of 24-bit deadline


# Pin IDs across the 13 readable pins: P[0..7] = 0..7, I[0..4] = 8..12
PIN_P0, PIN_P1, PIN_P2, PIN_P3, PIN_P4, PIN_P5, PIN_P6, PIN_P7 = range(8)
PIN_I0, PIN_I1, PIN_I2, PIN_I3, PIN_I4 = range(8, 13)


def _ucheck(val: int, bits: int, name: str) -> int:
    lo, hi = 0, (1 << bits) - 1
    if not (lo <= val <= hi):
        raise ValueError(f"{name}={val} out of unsigned {bits}-bit range [0, {hi}]")
    return val


def _scheck(val: int, bits: int, name: str) -> int:
    lo, hi = -(1 << (bits - 1)), (1 << (bits - 1)) - 1
    if not (lo <= val <= hi):
        raise ValueError(f"{name}={val} out of signed {bits}-bit range [{lo}, {hi}]")
    return val & ((1 << bits) - 1)


def _reg(r: int, name: str = "reg") -> int:
    return _ucheck(r, 3, name)


def encode_sys(sub: int, imm8: int = 0) -> int:
    return (Op.SYS << 12) | (_ucheck(sub, 4, "sub") << 8) | _ucheck(imm8, 8, "imm8")


def encode_alu_rr(rd: int, rs: int, alu4: int, sh2: int = 0) -> int:
    return (
        (Op.ALU_RR << 12)
        | (_reg(rd, "rd") << 9)
        | (_reg(rs, "rs") << 6)
        | (_ucheck(alu4, 4, "alu4") << 2)
        | _ucheck(sh2, 2, "sh2")
    )


def encode_addi(rd: int, simm9: int) -> int:
    return (Op.ADDI << 12) | (_reg(rd, "rd") << 9) | _scheck(simm9, 9, "simm9")


def encode_movi_lo(rd: int, uimm9: int) -> int:
    return (Op.MOVI_LO << 12) | (_reg(rd, "rd") << 9) | _ucheck(uimm9, 9, "uimm9")


def encode_movi_hi(rd: int, uimm8: int) -> int:
    return (Op.MOVI_HI << 12) | (_reg(rd, "rd") << 9) | _ucheck(uimm8, 8, "uimm8")


def encode_csr(reg: int, wr: int, addr8: int) -> int:
    return (
        (Op.CSR << 12)
        | (_reg(reg, "reg") << 9)
        | (_ucheck(wr, 1, "wr") << 8)
        | _ucheck(addr8, 8, "addr8")
    )


def encode_pmem_ld(rd: int, ra: int, post_inc: int = 0, off5: int = 0) -> int:
    return (
        (Op.PMEM_LD << 12)
        | (_reg(rd, "rd") << 9)
        | (_reg(ra, "ra") << 6)
        | (_ucheck(post_inc, 1, "post_inc") << 5)
        | _ucheck(off5, 5, "off5")
    )


def encode_pmem_st(rs: int, ra: int, post_inc: int = 0, off5: int = 0) -> int:
    return (
        (Op.PMEM_ST << 12)
        | (_reg(rs, "rs") << 9)
        | (_reg(ra, "ra") << 6)
        | (_ucheck(post_inc, 1, "post_inc") << 5)
        | _ucheck(off5, 5, "off5")
    )


def encode_pin_set(grp2: int, mask4: int, val4: int, oe: int = 1, at_dl: int = 0) -> int:
    return (
        (Op.PIN_SET << 12)
        | (_ucheck(at_dl, 1, "at_dl") << 11)
        | (_ucheck(oe, 1, "oe") << 10)
        | (_ucheck(mask4, 4, "mask4") << 6)
        | (_ucheck(val4, 4, "val4") << 2)
        | _ucheck(grp2, 2, "grp2")
    )


def encode_pin_rd(rd: int, src3: int, mask6: int = 0x3F) -> int:
    return (
        (Op.PIN_RD << 12)
        | (_reg(rd, "rd") << 9)
        | (_ucheck(src3, 3, "src3") << 6)
        | _ucheck(mask6, 6, "mask6")
    )


def encode_shift_tx(rs: int, nbits: int, blk: int = 1, crc: int = 0, mode3: int = 0) -> int:
    if not (1 <= nbits <= 16):
        raise ValueError(f"nbits={nbits} must be in 1..16")
    return (
        (Op.SHIFT_TX << 12)
        | (_reg(rs, "rs") << 9)
        | (_ucheck(blk, 1, "blk") << 8)
        | (_ucheck(crc, 1, "crc") << 7)
        | ((nbits - 1) << 3)
        | _ucheck(mode3, 3, "mode3")
    )


def encode_shift_rx(rd: int, nbits: int, blk: int = 1, crc: int = 0, mode3: int = 0) -> int:
    if not (1 <= nbits <= 16):
        raise ValueError(f"nbits={nbits} must be in 1..16")
    return (
        (Op.SHIFT_RX << 12)
        | (_reg(rd, "rd") << 9)
        | (_ucheck(blk, 1, "blk") << 8)
        | (_ucheck(crc, 1, "crc") << 7)
        | ((nbits - 1) << 3)
        | _ucheck(mode3, 3, "mode3")
    )


def encode_wait_ev(ev3: int, arg8: int = 0, use_to: int = 0) -> int:
    return (
        (Op.WAIT_EV << 12)
        | (_ucheck(ev3, 3, "ev3") << 9)
        | (_ucheck(use_to, 1, "use_to") << 8)
        | _ucheck(arg8, 8, "arg8")
    )


def encode_time_op(sub3: int, reg: int = 0, imm6: int = 0) -> int:
    return (
        (Op.TIME_OP << 12)
        | (_reg(reg, "reg") << 9)
        | (_ucheck(sub3, 3, "sub3") << 6)
        | _ucheck(imm6, 6, "imm6")
    )


def encode_ctrl_j(sub2: int, tgt8: int) -> int:
    return (
        (Op.CTRL_J << 12)
        | (_ucheck(sub2, 2, "sub2") << 10)
        | _ucheck(tgt8, 8, "tgt8")
    )


def encode_br_cond(cond4: int, tgt8: int) -> int:
    return (
        (Op.BR_COND << 12)
        | (_ucheck(cond4, 4, "cond4") << 8)
        | _ucheck(tgt8, 8, "tgt8")
    )


@dataclass(frozen=True)
class DecodedInsn:
    word: int
    op: Op
    mnemonic: str
    fields: Dict[str, Any]

    def __str__(self) -> str:
        kv = ", ".join(f"{k}={v}" for k, v in self.fields.items())
        return f"{self.mnemonic}({kv})"


def _sext(val: int, bits: int) -> int:
    sign = 1 << (bits - 1)
    return (val ^ sign) - sign


def decode(word: int) -> DecodedInsn:
    word &= 0xFFFF
    op = Op((word >> 12) & 0xF)

    if op == Op.SYS:
        sub = SysSub((word >> 8) & 0xF)
        imm8 = word & 0xFF
        return DecodedInsn(word, op, f"SYS.{sub.name}", {"sub": sub, "imm8": imm8})

    if op == Op.ALU_RR:
        rd = (word >> 9) & 0x7
        rs = (word >> 6) & 0x7
        alu4 = AluOp((word >> 2) & 0xF)
        sh2 = word & 0x3
        return DecodedInsn(word, op, f"ALU.{alu4.name}", {"rd": rd, "rs": rs, "alu": alu4, "sh2": sh2})

    if op == Op.ADDI:
        rd = (word >> 9) & 0x7
        simm9 = _sext(word & 0x1FF, 9)
        return DecodedInsn(word, op, "ADDI", {"rd": rd, "simm9": simm9})

    if op == Op.MOVI_LO:
        rd = (word >> 9) & 0x7
        uimm9 = word & 0x1FF
        return DecodedInsn(word, op, "MOVI_LO", {"rd": rd, "uimm9": uimm9})

    if op == Op.MOVI_HI:
        rd = (word >> 9) & 0x7
        uimm8 = word & 0xFF
        return DecodedInsn(word, op, "MOVI_HI", {"rd": rd, "uimm8": uimm8})

    if op == Op.CSR:
        reg = (word >> 9) & 0x7
        wr = (word >> 8) & 0x1
        addr8 = word & 0xFF
        name = "CSR_WR" if wr else "CSR_RD"
        return DecodedInsn(word, op, name, {"reg": reg, "wr": wr, "addr8": addr8})

    if op in (Op.PMEM_LD, Op.PMEM_ST):
        r = (word >> 9) & 0x7
        ra = (word >> 6) & 0x7
        post_inc = (word >> 5) & 0x1
        off5 = word & 0x1F
        return DecodedInsn(word, op, op.name, {"r": r, "ra": ra, "post_inc": post_inc, "off5": off5})

    if op == Op.PIN_SET:
        at_dl = (word >> 11) & 0x1
        oe = (word >> 10) & 0x1
        mask4 = (word >> 6) & 0xF
        val4 = (word >> 2) & 0xF
        grp2 = PinGroup(word & 0x3)
        return DecodedInsn(
            word, op, "PIN_SET",
            {"at_dl": at_dl, "oe": oe, "mask4": mask4, "val4": val4, "grp2": grp2},
        )

    if op == Op.PIN_RD:
        rd = (word >> 9) & 0x7
        src3 = PinRdSrc((word >> 6) & 0x7)
        mask6 = word & 0x3F
        return DecodedInsn(word, op, "PIN_RD", {"rd": rd, "src3": src3, "mask6": mask6})

    if op in (Op.SHIFT_TX, Op.SHIFT_RX):
        r = (word >> 9) & 0x7
        blk = (word >> 8) & 0x1
        crc = (word >> 7) & 0x1
        nbits = ((word >> 3) & 0xF) + 1
        mode3 = word & 0x7
        return DecodedInsn(
            word, op, op.name,
            {"r": r, "blk": blk, "crc": crc, "nbits": nbits, "mode3": mode3},
        )

    if op == Op.WAIT_EV:
        ev3 = WaitEv((word >> 9) & 0x7)
        use_to = (word >> 8) & 0x1
        arg8 = word & 0xFF
        return DecodedInsn(word, op, f"WAIT.{ev3.name}", {"ev3": ev3, "use_to": use_to, "arg8": arg8})

    if op == Op.TIME_OP:
        reg = (word >> 9) & 0x7
        sub3 = TimeSub((word >> 6) & 0x7)
        imm6 = word & 0x3F
        return DecodedInsn(word, op, f"TIME.{sub3.name}", {"reg": reg, "sub3": sub3, "imm6": imm6})

    if op == Op.CTRL_J:
        sub2 = CtrlJSub((word >> 10) & 0x3)
        tgt8 = word & 0xFF
        return DecodedInsn(word, op, f"CTRL.{sub2.name}", {"sub2": sub2, "tgt8": tgt8})

    # Op.BR_COND
    cond4 = Cond((word >> 8) & 0xF)
    tgt8 = word & 0xFF
    return DecodedInsn(word, op, f"BR.{cond4.name}", {"cond4": cond4, "tgt8": tgt8})
