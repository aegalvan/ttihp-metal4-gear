"""Cycle-accurate golden ISA simulator, ASCII waveform renderer, and VCD writer for WireForge-16 v2."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Deque, Dict, List, Optional, Tuple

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
)


def _bitrev(val: int, width: int) -> int:
    out = 0
    for _ in range(width):
        out = (out << 1) | (val & 1)
        val >>= 1
    return out


class ProgCrc:
    """Programmable 1..32-bit GF(2) CRC / LFSR engine."""

    def __init__(self) -> None:
        self.cfg: int = 0x0007  # default 8-bit
        self.poly: int = 0x07
        self.val: int = 0
        self.xor_out: int = 0

    @property
    def width(self) -> int:
        return (self.cfg & 0x1F) + 1

    @property
    def mask(self) -> int:
        return (1 << self.width) - 1

    @property
    def ref_in(self) -> bool:
        return bool((self.cfg >> 5) & 1)

    @property
    def ref_out(self) -> bool:
        return bool((self.cfg >> 6) & 1)

    @property
    def inv_out(self) -> bool:
        return bool((self.cfg >> 7) & 1)

    def reset_state(self, init_val: int = 0) -> None:
        self.val = init_val & self.mask

    def step_bit(self, bit: int) -> None:
        bit &= 1
        w = self.width
        m = self.mask
        if self.ref_in:
            # Reflected LSB-first step using bit-reversed polynomial
            rpoly = _bitrev(self.poly & m, w)
            fb = (self.val ^ bit) & 1
            self.val = (self.val >> 1) ^ (rpoly if fb else 0)
        else:
            # Normal MSB-first step
            msb = (self.val >> (w - 1)) & 1
            fb = msb ^ bit
            self.val = ((self.val << 1) & m) ^ ((self.poly & m) if fb else 0)

    def finalized(self) -> int:
        w = self.width
        m = self.mask
        v = self.val & m
        if self.ref_out != self.ref_in:
            v = _bitrev(v, w)
        if self.inv_out:
            v ^= m
        else:
            v ^= (self.xor_out & m)
        return v & m

    def is_ok(self) -> bool:
        return self.finalized() == 0


@dataclass
class TxEntry:
    data: int
    nbits: int
    crc: bool
    raw: bool
    arb_check: bool
    eop_flush: bool


@dataclass
class RxWait:
    rd: int
    nbits: int
    crc: bool
    raw: bool
    abort_to: bool


class ProtocolEngine:
    """Single Protocol Engine (PE0 or PE1) with 2-stage pipeline, NCO/DPLL, PRL-Codec, and CRC."""

    def __init__(self, pe_id: int) -> None:
        self.pe_id = pe_id
        self.imem: List[int] = [0] * 256
        self.regs: List[int] = [0] * 8
        self.pc: int = 0
        self.halted: bool = True
        self.flag_z: bool = False
        self.flag_c: bool = False
        self.status: int = 0  # [0]=TIMEOUT,[1]=ARB_LOST,[2]=CRC_OK,[3]=STUFF_ERR,[4]=PAT_HIT

        self.call_stack: List[int] = []
        self.csrs: Dict[int, int] = {
            CSR.BIT_DIV_INT: 10,
            CSR.BIT_DIV_FRAC: 0,
            CSR.DPLL_CFG: 0,
            CSR.CODEC_CFG: 0,
            CSR.PIN_MAP_TX: 0x0210,
            CSR.PIN_MAP_RX: 0x0010,
            CSR.PIN_OWN_MASK: 0x3FFF,
            CSR.TRACE_CFG: 0,
            CSR.HOST_MAILBOX: 0,
        }
        self.crc = ProgCrc()

        # Timing & deadlines
        self.deadline: int = 0
        self.stall_cyc: int = 0
        self.wait_ev: Optional[Tuple[WaitEv, int, bool]] = None
        self.wait_pmem: Optional[Tuple[str, int, int, int, int, int]] = None  # ('LD'|'ST', r, addr, post_inc, ra, lat_rem)
        self.wait_rx_pop: Optional[RxWait] = None

        # Pin outputs owned by this PE
        self.p_val: int = 0
        self.p_oe: int = 0
        self.o_val: int = 0
        self.dl_pending_pins: Optional[Tuple[int, int, int, int]] = None  # (grp, mask4, val4, oe)

        # NCO / DPLL state (Q16.8 fixed point)
        self.tx_phase: int = 0
        self.rx_phase: int = 0
        self.rx_prev_raw: int = 0

        # Double-buffered TX / RX shifters & PRL-Codec state
        self.tx_fifo: Deque[TxEntry] = deque()
        self.tx_active: Optional[TxEntry] = None
        self.tx_bit_idx: int = 0
        self.tx_half: int = 0
        self.tx_nrzi_state: int = 1
        self.tx_stuff_cnt: int = 0
        self.tx_stuff_last: int = 1
        self.tx_stuff_pending: Optional[int] = None
        self.tx_eop_ticks: int = 0
        self._tx_cur_bit: int = 0
        self._tx_consumed_payload: bool = False

        self.rx_fifo: Deque[int] = deque()
        self.rx_accum: int = 0
        self.rx_bit_idx: int = 0
        self.rx_target_bits: int = 8
        self.rx_active: bool = False
        self.rx_wait_edge: bool = False
        self.rx_crc_en: bool = False
        self.rx_raw_en: bool = False
        self.rx_half: int = 0
        self.rx_man_first: int = 0
        self.rx_nrzi_prev: int = 1
        self.rx_stuff_cnt: int = 0
        self.rx_stuff_last: int = 1
        self.rx_skip_next_stuff: bool = False
        self.rx_prev_sample_edge_bit: int = 1

        # Pre-posedge snapshots for exact RTL NBA equivalence
        self._pre_tx_full: bool = False
        self._pre_tx_empty: bool = True
        self._pre_rx_ready: bool = False
        self._pre_rx_head: int = 0
        self._pre_tx_phase: int = 0
        self._pre_crc_fin: int = 0
        self._pre_crc_ok: bool = True
        self._pre_status: int = 0
        self._pre_rx_pushed: Optional[int] = None

    # --- CSR helpers ---
    def _bit_div_q8(self) -> int:
        return max(256, ((self.csrs[CSR.BIT_DIV_INT] & 0xFFFF) << 8) | (self.csrs[CSR.BIT_DIV_FRAC] & 0xFF))

    def _codec_fields(self) -> Dict[str, int]:
        c = self.csrs[CSR.CODEC_CFG]
        return {
            "line_code": c & 0x3,
            "stuff_mode": (c >> 2) & 0x3,
            "stuff_len": (c >> 4) & 0x7,
            "fixed_stuff": (c >> 7) & 1,
            "msb_first": (c >> 8) & 1,
            "lane_w": {0: 1, 1: 2, 2: 4, 3: 4}[(c >> 9) & 0x3],
            "diff_pair": (c >> 11) & 1,
            "bmc": (c >> 12) & 1,
            "open_drain": (c >> 13) & 1,
        }

    def snapshot_pre_posedge(self) -> None:
        self._pre_tx_full = len(self.tx_fifo) >= 2
        self._pre_tx_empty = (len(self.tx_fifo) == 0 and self.tx_active is None and self.tx_eop_ticks == 0)
        self._pre_rx_ready = len(self.rx_fifo) > 0
        self._pre_rx_head = self.rx_fifo[0] if self.rx_fifo else 0
        self._pre_tx_phase = self.tx_phase
        self._pre_crc_fin = self.crc.finalized()
        self._pre_crc_ok = self.crc.is_ok()
        self._pre_status = self.status
        self._pre_rx_pushed = None

    def read_csr(self, addr: int, use_pre: bool = False) -> int:
        if addr == CSR.STATUS:
            return self._pre_status if use_pre else self.status
        if addr == CSR.CRC_CFG:
            return self.crc.cfg
        if addr == CSR.CRC_POLY_LO:
            return self.crc.poly & 0xFFFF
        if addr == CSR.CRC_POLY_HI:
            return (self.crc.poly >> 16) & 0xFFFF
        if addr == CSR.CRC_VAL_LO:
            v = self._pre_crc_fin if use_pre else self.crc.finalized()
            return v & 0xFFFF
        if addr == CSR.CRC_VAL_HI:
            v = self._pre_crc_fin if use_pre else self.crc.finalized()
            return (v >> 16) & 0xFFFF
        if addr == CSR.CRC_XOR_LO:
            return self.crc.xor_out & 0xFFFF
        if addr == CSR.CRC_XOR_HI:
            return (self.crc.xor_out >> 16) & 0xFFFF
        if addr == CSR.DL_HI:
            return (self.deadline >> 16) & 0xFF
        return self.csrs.get(addr, 0)

    def write_csr(self, addr: int, val: int) -> None:
        val &= 0xFFFF
        if addr == CSR.STATUS:
            self.status &= ~val  # W1C
        elif addr == CSR.CRC_CFG:
            self.crc.cfg = val
        elif addr == CSR.CRC_POLY_LO:
            self.crc.poly = (self.crc.poly & 0xFFFF0000) | val
        elif addr == CSR.CRC_POLY_HI:
            self.crc.poly = (self.crc.poly & 0x0000FFFF) | (val << 16)
        elif addr == CSR.CRC_VAL_LO:
            self.crc.val = ((self.crc.val & 0xFFFF0000) | val) & self.crc.mask
        elif addr == CSR.CRC_VAL_HI:
            self.crc.val = ((self.crc.val & 0x0000FFFF) | (val << 16)) & self.crc.mask
        elif addr == CSR.CRC_XOR_LO:
            self.crc.xor_out = (self.crc.xor_out & 0xFFFF0000) | val
        elif addr == CSR.CRC_XOR_HI:
            self.crc.xor_out = (self.crc.xor_out & 0x0000FFFF) | (val << 16)
        elif addr == CSR.DL_HI:
            self.deadline = (self.deadline & 0x00FFFF) | ((val & 0xFF) << 16)
        else:
            self.csrs[addr] = val

    def apply_pin_set(self, grp: int, mask4: int, val4: int, oe: int) -> None:
        own_p = self.csrs[CSR.PIN_OWN_MASK] & 0xFF
        own_o = (self.csrs[CSR.PIN_OWN_MASK] >> 8) & 0x3F
        if grp == PinGroup.P_LO:
            m = mask4 & own_p & 0xF
            self.p_val = (self.p_val & ~m) | (val4 & m)
            self.p_oe = (self.p_oe & ~m) | ((0xF if oe else 0x0) & m)
        elif grp == PinGroup.P_HI:
            m = (mask4 << 4) & own_p & 0xF0
            self.p_val = (self.p_val & ~m) | ((val4 << 4) & m)
            self.p_oe = (self.p_oe & ~m) | ((0xF0 if oe else 0x00) & m)
        elif grp == PinGroup.O_LO:
            m = mask4 & own_o & 0xF
            self.o_val = (self.o_val & ~m) | (val4 & m)
        elif grp == PinGroup.O_HI:
            m = ((mask4 & 0x3) << 4) & own_o & 0x30
            self.o_val = (self.o_val & ~m) | (((val4 & 0x3) << 4) & m)

    def _drive_tx_pin(self, bit: int, oe_force: bool = True) -> None:
        tx0 = self.csrs[CSR.PIN_MAP_TX] & 0xF
        tx1 = (self.csrs[CSR.PIN_MAP_TX] >> 4) & 0xF
        cfg = self._codec_fields()
        own_p = self.csrs[CSR.PIN_OWN_MASK] & 0xFF
        if tx0 < 8 and ((own_p >> tx0) & 1):
            if cfg["open_drain"]:
                # Open-drain: drive 0 with OE=1 when bit==0, Hi-Z (OE=0) when bit==1
                self.p_val = (self.p_val & ~(1 << tx0))
                self.p_oe = (self.p_oe & ~(1 << tx0)) | ((0 if bit else 1) << tx0)
            else:
                self.p_val = (self.p_val & ~(1 << tx0)) | ((bit & 1) << tx0)
                if oe_force:
                    self.p_oe |= (1 << tx0)
        if cfg["diff_pair"] and tx1 < 8 and ((own_p >> tx1) & 1):
            nbit = 0 if bit else 1
            self.p_val = (self.p_val & ~(1 << tx1)) | (nbit << tx1)
            if oe_force:
                self.p_oe |= (1 << tx1)

    def _encode_line_bit(self, raw_bit: int, half: int, cfg: Dict[str, int]) -> int:
        lc = cfg["line_code"]
        if lc == LineCode.NRZ:
            return raw_bit
        if lc == LineCode.NRZI_0:
            if half == 0 and raw_bit == 0:
                self.tx_nrzi_state ^= 1
            return self.tx_nrzi_state
        if lc == LineCode.NRZI_1:
            if half == 0 and raw_bit == 1:
                self.tx_nrzi_state ^= 1
            return self.tx_nrzi_state
        # Manchester / Differential BMC
        if cfg["bmc"]:
            if half == 0:
                self.tx_nrzi_state ^= 1
            elif raw_bit == 1:
                self.tx_nrzi_state ^= 1
            return self.tx_nrzi_state
        # IEEE 802.3 Manchester: 0 -> H then L (1->0), 1 -> L then H (0->1)
        return (1 - raw_bit) if half == 0 else raw_bit

    def step_codec_and_nco(self, synced_p: int, synced_i: int) -> Tuple[bool, bool]:
        """Advance NCO/DPLL and PRL-Codec TX/RX by 1 clock cycle. Returns (tx_tick, rx_tick)."""
        div_q8 = self._bit_div_q8()
        cfg = self._codec_fields()
        dpll_cfg = self.csrs[CSR.DPLL_CFG]
        dpll_en = bool(dpll_cfg & 1)
        edge_mode = (dpll_cfg >> 1) & 0x3
        gain_shift = (dpll_cfg >> 4) & 0x7

        rx_pin = self.csrs[CSR.PIN_MAP_RX] & 0xF
        rx_in_bit = ((synced_p >> rx_pin) & 1) if rx_pin < 8 else ((synced_i >> (rx_pin - 8)) & 1)
        rx_edge = (rx_in_bit != self.rx_prev_raw)
        rx_rise = (rx_in_bit == 1 and self.rx_prev_raw == 0)
        rx_fall = (rx_in_bit == 0 and self.rx_prev_raw == 1)
        self.rx_prev_raw = rx_in_bit

        is_biphase = (cfg["line_code"] == LineCode.MANCHESTER)
        step_limit = (div_q8 >> 1) if is_biphase else div_q8

        # Arm RX on first pin edge when SHIFT_RX(..., edge_start=True) is waiting
        arm_edge_now = False
        if self.rx_wait_edge and rx_edge:
            self.rx_wait_edge = False
            self.rx_active = True
            self.rx_half = 0
            self.rx_phase = step_limit >> 1
            arm_edge_now = True

        # TX NCO
        self.tx_phase += 256
        tx_tick = False
        if self.tx_phase >= step_limit:
            self.tx_phase -= step_limit
            tx_tick = True

        # RX DPLL
        if dpll_en and not arm_edge_now:
            en_edge = (
                (edge_mode == 0 and rx_edge)
                or (edge_mode == 1 and rx_rise)
                or (edge_mode == 2 and rx_fall)
            )
            if en_edge:
                if gain_shift == 0:
                    self.rx_phase = step_limit >> 1  # Hard center align from edge
                else:
                    # Target phase = 0 at edge so midpoint sampling occurs at step_limit/2
                    err = self.rx_phase if self.rx_phase < (step_limit >> 1) else (self.rx_phase - step_limit)
                    self.rx_phase = max(0, self.rx_phase - (err >> gain_shift))

        self.rx_phase += 256
        rx_tick = False
        if self.rx_phase >= step_limit:
            self.rx_phase -= step_limit
            rx_tick = True

        # --- TX Shifter + PRL-Codec ---
        tx_stepped_crc = False
        if tx_tick:
            if self.tx_eop_ticks > 0:
                # SE0 flush pulse on diff pair (D+=0, D-=0)
                tx0 = self.csrs[CSR.PIN_MAP_TX] & 0xF
                tx1 = (self.csrs[CSR.PIN_MAP_TX] >> 4) & 0xF
                own_p = self.csrs[CSR.PIN_OWN_MASK] & 0xFF
                if tx0 < 8 and ((own_p >> tx0) & 1):
                    self.p_val &= ~(1 << tx0)
                    self.p_oe |= (1 << tx0)
                if cfg["diff_pair"] and tx1 < 8 and ((own_p >> tx1) & 1):
                    self.p_val &= ~(1 << tx1)
                    self.p_oe |= (1 << tx1)
                self.tx_eop_ticks -= 1
            else:
                if self.tx_active is None and self.tx_fifo:
                    self.tx_active = self.tx_fifo.popleft()
                    self.tx_bit_idx = 0
                    self.tx_half = 0

                if self.tx_active is not None:
                    ent = self.tx_active
                    if ent.raw:
                        bit = self._extract_tx_bit(ent, cfg)
                        self._drive_tx_pin(bit)
                        self.tx_bit_idx += 1
                        if self.tx_bit_idx >= ent.nbits:
                            self.tx_active = None
                    else:
                        if not is_biphase or self.tx_half == 0:
                            if self.tx_stuff_pending is not None:
                                out_bit = self.tx_stuff_pending
                                self.tx_stuff_pending = None
                                self._tx_cur_bit = out_bit
                                self._tx_consumed_payload = False
                            else:
                                out_bit = self._extract_tx_bit(ent, cfg)
                                self._tx_cur_bit = out_bit
                                self._tx_consumed_payload = True
                                if ent.crc:
                                    self.crc.step_bit(out_bit)
                                    tx_stepped_crc = True
                                # Check bit-stuffing insertion for next bit
                                sm = cfg["stuff_mode"]
                                sl = cfg["stuff_len"]
                                if sm != StuffMode.OFF and sl > 0:
                                    if sm == StuffMode.ONES:
                                        self.tx_stuff_cnt = (self.tx_stuff_cnt + 1) if out_bit == 1 else 0
                                        if self.tx_stuff_cnt >= sl:
                                            self.tx_stuff_pending = 0
                                            self.tx_stuff_cnt = 0
                                    elif sm == StuffMode.ZEROS:
                                        self.tx_stuff_cnt = (self.tx_stuff_cnt + 1) if out_bit == 0 else 0
                                        if self.tx_stuff_cnt >= sl:
                                            self.tx_stuff_pending = 1
                                            self.tx_stuff_cnt = 0
                                    elif sm == StuffMode.SAME:
                                        if out_bit == self.tx_stuff_last:
                                            self.tx_stuff_cnt += 1
                                        else:
                                            self.tx_stuff_cnt = 1
                                            self.tx_stuff_last = out_bit
                                        if self.tx_stuff_cnt >= sl:
                                            self.tx_stuff_pending = 1 - out_bit
                                            self.tx_stuff_cnt = 1
                                            self.tx_stuff_last = 1 - out_bit

                        line_lvl = self._encode_line_bit(self._tx_cur_bit, self.tx_half if is_biphase else 0, cfg)
                        self._drive_tx_pin(line_lvl)

                        if ent.arb_check:
                            arb_pin = (self.csrs[CSR.PIN_MAP_RX] >> 8) & 0xF
                            arb_bit = ((synced_p >> arb_pin) & 1) if arb_pin < 8 else ((synced_i >> (arb_pin - 8)) & 1)
                            if line_lvl == 1 and arb_bit == 0:
                                self.status |= (1 << 1)  # ARB_LOST

                        if is_biphase and self.tx_half == 0:
                            self.tx_half = 1
                        else:
                            self.tx_half = 0
                            if self._tx_consumed_payload:
                                self.tx_bit_idx += 1
                                if self.tx_bit_idx >= ent.nbits:
                                    if ent.eop_flush:
                                        self.tx_eop_ticks = 2
                                    self.tx_active = None

        # --- RX Shifter + PRL-Codec ---
        if rx_tick and self.rx_active:
            if self.rx_raw_en:
                self._push_rx_bit(rx_in_bit, cfg)
            else:
                decoded_ready = False
                dec_bit = rx_in_bit
                lc = cfg["line_code"]
                if lc == LineCode.NRZ:
                    decoded_ready = True
                    dec_bit = rx_in_bit
                elif lc == LineCode.NRZI_0:
                    decoded_ready = True
                    dec_bit = 0 if (rx_in_bit != self.rx_nrzi_prev) else 1
                    self.rx_nrzi_prev = rx_in_bit
                elif lc == LineCode.NRZI_1:
                    decoded_ready = True
                    dec_bit = 1 if (rx_in_bit != self.rx_nrzi_prev) else 0
                    self.rx_nrzi_prev = rx_in_bit
                elif lc == LineCode.MANCHESTER:
                    if self.rx_half == 0:
                        self.rx_man_first = rx_in_bit
                        self.rx_half = 1
                    else:
                        self.rx_half = 0
                        decoded_ready = True
                        if cfg["bmc"]:
                            # BMC: transition inside cell = 1, no transition = 0
                            dec_bit = 1 if (rx_in_bit != self.rx_man_first) else 0
                        else:
                            # IEEE 802.3: H->L (1->0) = 0, L->H (0->1) = 1
                            dec_bit = 1 if (self.rx_man_first == 0 and rx_in_bit == 1) else 0

                if decoded_ready:
                    sm = cfg["stuff_mode"]
                    sl = cfg["stuff_len"]
                    if self.rx_skip_next_stuff:
                        self.rx_skip_next_stuff = False
                        expected = (
                            0 if sm == StuffMode.ONES
                            else (1 if sm == StuffMode.ZEROS else (1 - self.rx_stuff_last))
                        )
                        if dec_bit != expected:
                            self.status |= (1 << 3)  # STUFF_ERR
                        if sm == StuffMode.SAME:
                            self.rx_stuff_cnt = 1
                            self.rx_stuff_last = dec_bit
                    else:
                        if sm == StuffMode.ONES and sl > 0:
                            if dec_bit == 1:
                                self.rx_stuff_cnt += 1
                                if self.rx_stuff_cnt >= sl:
                                    self.rx_skip_next_stuff = True
                                    self.rx_stuff_cnt = 0
                            else:
                                self.rx_stuff_cnt = 0
                        elif sm == StuffMode.ZEROS and sl > 0:
                            if dec_bit == 0:
                                self.rx_stuff_cnt += 1
                                if self.rx_stuff_cnt >= sl:
                                    self.rx_skip_next_stuff = True
                                    self.rx_stuff_cnt = 0
                            else:
                                self.rx_stuff_cnt = 0
                        elif sm == StuffMode.SAME and sl > 0:
                            if dec_bit == self.rx_stuff_last:
                                self.rx_stuff_cnt += 1
                            else:
                                self.rx_stuff_cnt = 1
                                self.rx_stuff_last = dec_bit
                            if self.rx_stuff_cnt >= sl:
                                self.rx_skip_next_stuff = True
                                self.rx_stuff_cnt = 0

                        if self.rx_crc_en and not tx_stepped_crc:
                            self.crc.step_bit(dec_bit)
                        self._push_rx_bit(dec_bit, cfg)

        return tx_tick, rx_tick

    def _extract_tx_bit(self, ent: TxEntry, cfg: Dict[str, int]) -> int:
        idx = (ent.nbits - 1 - self.tx_bit_idx) if cfg["msb_first"] else self.tx_bit_idx
        return (ent.data >> idx) & 1

    def _push_rx_bit(self, bit: int, cfg: Dict[str, int]) -> None:
        if cfg["msb_first"]:
            self.rx_accum = ((self.rx_accum << 1) | (bit & 1)) & 0xFFFF
        else:
            self.rx_accum |= ((bit & 1) << self.rx_bit_idx)
        self.rx_bit_idx += 1
        if self.rx_bit_idx >= self.rx_target_bits:
            self._pre_rx_pushed = self.rx_accum & ((1 << self.rx_target_bits) - 1)
            self.rx_accum = 0
            self.rx_bit_idx = 0
            self.rx_active = False

    def flush_codec(self) -> None:
        self.tx_fifo.clear()
        self.tx_active = None
        self.tx_bit_idx = 0
        self.tx_half = 0
        self.tx_nrzi_state = 1
        self.tx_stuff_cnt = 0
        self.tx_stuff_last = 1
        self.tx_stuff_pending = None
        self.tx_eop_ticks = 0
        self.rx_fifo.clear()
        self._pre_rx_pushed = None
        self.rx_accum = 0
        self.rx_bit_idx = 0
        self.rx_active = False
        self.rx_wait_edge = False
        self.rx_half = 0
        self.rx_nrzi_prev = 1
        self.rx_stuff_cnt = 0
        self.rx_stuff_last = 1
        self.rx_skip_next_stuff = False


class WireForgeSim:
    """Cycle-accurate full-chip simulator for WireForge-16 v2 (Dual PE + PMEM + PinMatrix + Trace)."""

    def __init__(self) -> None:
        self.pes = [ProtocolEngine(0), ProtocolEngine(1)]
        self.pmem: List[int] = [0] * 512
        self.timer: int = 0
        self.trig_bus: int = 0
        self.host_irq: bool = False

        # Pin states
        self.raw_p: int = 0
        self.raw_i: int = 0
        self.sync1_p: int = 0
        self.sync2_p: int = 0
        self.prev_p: int = 0
        self.sync1_i: int = 0
        self.sync2_i: int = 0
        self.prev_i: int = 0
        self.uio_oe: int = 0
        self.uio_out: int = 0
        self.o_out: int = 0

        # Deterministic 4-port round-robin PMEM arbiter
        self._rr_ptr: int = 0
        self._pending_pmem_wr: Optional[Tuple[int, int]] = None
        self._pre_trig: int = 0
        self._trig_set_acc: int = 0
        self._trig_clr_acc: int = 0

        # Trace recording for ASCII waveform & VCD
        self.trace_history: List[Dict[str, int]] = []

    def load_program(self, pe_idx: int, words: List[int], start_halted: bool = False) -> None:
        pe = self.pes[pe_idx]
        for i in range(256):
            pe.imem[i] = words[i] if i < len(words) else 0
        pe.pc = 0
        pe.halted = start_halted
        pe.stall_cyc = 0 if start_halted else 2  # 2-cycle registered SRAM startup refill

    def _read_pin(self, pin_id: int) -> int:
        if pin_id < 8:
            return (self.sync2_p >> pin_id) & 1
        return (self.sync2_i >> (pin_id - 8)) & 1

    def _pin_rise(self, pin_id: int) -> bool:
        if pin_id < 8:
            return bool(((self.sync2_p & ~self.prev_p) >> pin_id) & 1)
        return bool(((self.sync2_i & ~self.prev_i) >> (pin_id - 8)) & 1)

    def _pin_fall(self, pin_id: int) -> bool:
        if pin_id < 8:
            return bool(((~self.sync2_p & self.prev_p) >> pin_id) & 1)
        return bool(((~self.sync2_i & self.prev_i) >> (pin_id - 8)) & 1)

    def _pat_hit(self, pe: ProtocolEngine) -> bool:
        cfg = pe.csrs.get(CSR.PAT_CFG, 0)
        if not (cfg & 1):
            return False
        bus = ((self.sync2_i & 0x1F) << 8) | (self.sync2_p & 0xFF)
        m = pe.csrs.get(CSR.PAT_MASK, 0) & 0x1FFF
        v = pe.csrs.get(CSR.PAT_VAL, 0) & 0x1FFF
        return (bus & m) == (v & m)

    def step(
        self,
        ext_p_in: int = 0xFF,
        ext_i_in: int = 0x00,
        pull_up_p: int = 0xFF,
        record: bool = True,
    ) -> None:
        """Advance chip by exactly 1 clock cycle."""
        # 1. Resolve physical wires from registered PE outputs + external inputs
        p0, p1 = self.pes[0], self.pes[1]

        comb_oe = (p0.p_oe | p1.p_oe) & 0xFF
        comb_val = 0
        for b in range(8):
            d0 = (p0.p_oe >> b) & 1
            d1 = (p1.p_oe >> b) & 1
            v0 = (p0.p_val >> b) & 1
            v1 = (p1.p_val >> b) & 1
            if d0 and d1:
                bit = v0 & v1  # wired-AND if both drive
            elif d0:
                bit = v0
            elif d1:
                bit = v1
            else:
                bit = (ext_p_in & pull_up_p >> b) if False else ((ext_p_in >> b) & 1)
            comb_val |= (bit << b)

        self.uio_oe = comb_oe
        self.uio_out = ((p0.p_val & p0.p_oe) | (p1.p_val & p1.p_oe)) & 0xFF
        self.o_out = (p0.o_val | p1.o_val) & 0x3F
        self.raw_p = comb_val & 0xFF
        self.raw_i = ext_i_in & 0x1F

        # 2. Update 2-FF synchronizers (keep previous cycle's sync2 visible during this cycle)
        next_sync2_p = self.sync1_p
        next_sync1_p = self.raw_p
        next_sync2_i = self.sync1_i
        next_sync1_i = self.raw_i

        # 3. Snapshot pre-posedge PE states and advance NCO/DPLL/PRL-Codec
        self._pre_trig = self.trig_bus
        self._trig_set_acc = 0
        self._trig_clr_acc = 0
        for pe in self.pes:
            pe.snapshot_pre_posedge()
            pe.step_codec_and_nco(self.sync2_p, self.sync2_i)
            if self._pat_hit(pe):
                pe.status |= (1 << 4)

        # 4. Deterministic PMEM Round-Robin Arbiter (1 grant per cycle when bus is free)
        # Commit any previous-cycle ST write at Stage T+1 (exact pmem_arbiter_reg timing)
        if self._pending_pmem_wr is not None:
            wr_a, wr_v = self._pending_pmem_wr
            self.pmem[wr_a] = wr_v
            self._pending_pmem_wr = None

        pmem_granted: Optional[int] = None
        for offset in range(2):
            idx = (self._rr_ptr + offset) & 1
            wp = self.pes[idx].wait_pmem
            if wp is not None and wp[5] == 0:
                pmem_granted = idx
                self._rr_ptr = (idx + 1) & 1
                break

        # 5. Commit @DEADLINE pin writes and execute 1 pipeline cycle per PE (FFs update for next cycle)
        for pe in self.pes:
            if pe.dl_pending_pins is not None and self.timer == pe.deadline:
                grp, mask4, val4, oe = pe.dl_pending_pins
                pe.apply_pin_set(grp, mask4, val4, oe)
                pe.dl_pending_pins = None
        for pe_idx, pe in enumerate(self.pes):
            self._step_pe(pe, pmem_granted == pe_idx)

        # Complete guarded RX FIFO pushes & registered trigger bus NBA update
        for pe in self.pes:
            if pe._pre_rx_pushed is not None and len(pe.rx_fifo) < 2:
                pe.rx_fifo.append(pe._pre_rx_pushed)
        self.trig_bus = (self._pre_trig | self._trig_set_acc) & ~self._trig_clr_acc

        # 6. Record trace before advancing timer & sync registers
        if record:
            self.trace_history.append({
                "cyc": self.timer,
                "p": self.raw_p,
                "oe": self.uio_oe,
                "o": self.o_out,
                "i": self.raw_i,
                "pc0": self.pes[0].pc,
                "pc1": self.pes[1].pc,
                "trig": self.trig_bus,
                "irq": int(self.host_irq),
            })

        self.prev_p = self.sync2_p
        self.sync2_p = next_sync2_p
        self.sync1_p = next_sync1_p
        self.prev_i = self.sync2_i
        self.sync2_i = next_sync2_i
        self.sync1_i = next_sync1_i
        self.timer = (self.timer + 1) & 0xFFFFFF

    def run(
        self,
        cycles: int,
        stim_fn: Optional[Callable[[int, "WireForgeSim"], Tuple[int, int]]] = None,
        stop_on_halt: bool = False,
        record: bool = True,
    ) -> int:
        ran = 0
        for _ in range(cycles):
            ext_p, ext_i = (0xFF, 0x00) if stim_fn is None else stim_fn(self.timer, self)
            self.step(ext_p_in=ext_p, ext_i_in=ext_i, record=record)
            ran += 1
            if stop_on_halt and all(p.halted for p in self.pes):
                break
        return ran

    def _step_pe(self, pe: ProtocolEngine, pmem_grant: bool) -> None:
        if pe.halted:
            return

        # Handle PMEM arbiter wait (ST commits write on next cycle T+1; LD samples memory on T+1 and writes Rd on T+2)
        if pe.wait_pmem is not None:
            kind, r, addr, post_inc, ra, lat_rem = pe.wait_pmem[:6]
            if lat_rem > 0:
                if lat_rem == 2:
                    sampled = self.pmem[addr & 0x1FF] & 0xFFFF
                    pe.wait_pmem = (kind, r, addr, post_inc, ra, 1, sampled)
                elif lat_rem == 1:
                    sampled = pe.wait_pmem[6]
                    pe.regs[r] = sampled
                    if post_inc:
                        pe.regs[ra] = (pe.regs[ra] + 1) & 0xFFFF
                    pe.wait_pmem = None
                    pe.pc = (pe.pc + 1) & 0xFF
                return
            if not pmem_grant:
                return
            if kind == "LD":
                pe.wait_pmem = (kind, r, addr, post_inc, ra, 2, 0)
                return
            self._pending_pmem_wr = (addr & 0x1FF, pe.regs[r] & 0xFFFF)
            if post_inc:
                pe.regs[ra] = (pe.regs[ra] + 1) & 0xFFFF
            pe.wait_pmem = None
            pe.pc = (pe.pc + 1) & 0xFF
            return

        # Handle RX FIFO blocking wait
        if pe.wait_rx_pop is not None:
            w = pe.wait_rx_pop
            if pe._pre_rx_ready:
                pe.regs[w.rd] = pe.rx_fifo.popleft() & 0xFFFF
                pe.flag_z = (pe.regs[w.rd] == 0)
                pe.wait_rx_pop = None
                pe.pc = (pe.pc + 1) & 0xFF
            elif w.abort_to and self.timer == pe.deadline:
                pe.status |= 0x1  # TIMEOUT
                pe.rx_active = False
                pe.wait_rx_pop = None
                pe.pc = (pe.pc + 1) & 0xFF
            return

        # Handle fixed cycle stall / branch flush bubble
        if pe.stall_cyc > 0:
            pe.stall_cyc -= 1
            return

        # Handle event wait
        if pe.wait_ev is not None:
            ev, arg, use_to = pe.wait_ev
            fired = False
            if ev == WaitEv.RISE:
                fired = self._pin_rise(arg & 0xF)
            elif ev == WaitEv.FALL:
                fired = self._pin_fall(arg & 0xF)
            elif ev == WaitEv.HIGH:
                fired = self._read_pin(arg & 0xF) == 1
            elif ev == WaitEv.LOW:
                fired = self._read_pin(arg & 0xF) == 0
            elif ev == WaitEv.PAT:
                fired = self._pat_hit(pe)
            elif ev == WaitEv.TRIG:
                fired = bool(self._pre_trig & (arg & 0xF))
            elif ev == WaitEv.BIT_TICK:
                # Count down bit ticks cleanly using tx_phase wrap proxy or deadline
                fired = (pe._pre_tx_phase < 256)
                if fired:
                    if arg > 1:
                        pe.wait_ev = (ev, arg - 1, use_to)
                        fired = False
            elif ev == WaitEv.DEADLINE:
                if arg & 1:
                    fired = pe._pre_tx_empty
                else:
                    fired = (self.timer == pe.deadline)

            if fired:
                pe.wait_ev = None
                pe.pc = (pe.pc + 1) & 0xFF
            elif use_to and self.timer == pe.deadline:
                pe.status |= 0x1  # TIMEOUT
                pe.wait_ev = None
                pe.pc = (pe.pc + 1) & 0xFF
            return

        # Fetch & Execute 1 instruction
        word = pe.imem[pe.pc]
        d = decode(word)
        op = d.op
        f = d.fields
        next_pc = (pe.pc + 1) & 0xFF

        if op == Op.SYS:
            sub, imm8 = f["sub"], f["imm8"]
            if sub == SysSub.NOP:
                pass
            elif sub == SysSub.HALT:
                pe.halted = True
                return
            elif sub == SysSub.IRQ_HOST:
                self.host_irq = True
                pe.csrs[CSR.HOST_MAILBOX] = (pe.csrs.get(CSR.HOST_MAILBOX, 0) & 0xFF00) | imm8
            elif sub == SysSub.TRIG_SET:
                self._trig_set_acc |= (imm8 & 0xF)
            elif sub == SysSub.TRIG_CLR:
                self._trig_clr_acc |= (imm8 & 0xF)
            elif sub == SysSub.CRC_RST:
                pe.crc.reset_state(0)
            elif sub == SysSub.CODEC_FLUSH:
                pe.flush_codec()
            elif sub == SysSub.DPLL_SYNC:
                pe.rx_phase = 0
                pe.tx_phase = 0
            elif sub == SysSub.LOOP_SET:
                pe.csrs[CSR.LOOP_CNT] = imm8
                pe.csrs[CSR.LOOP_START] = next_pc
            elif sub == SysSub.RET:
                if pe.call_stack:
                    pe.pc = pe.call_stack.pop()
                    pe.stall_cyc = 2
                    return

        elif op == Op.ALU_RR:
            rd, rs, alu, sh2 = f["rd"], f["rs"], f["alu"], f["sh2"]
            a, b = pe.regs[rd], pe.regs[rs]
            res = a
            if alu == AluOp.MOV:
                res = b
            elif alu == AluOp.ADD:
                s = a + b
                pe.flag_c = s > 0xFFFF
                res = s & 0xFFFF
            elif alu == AluOp.SUB:
                s = a - b
                pe.flag_c = a >= b
                res = s & 0xFFFF
            elif alu == AluOp.AND:
                res = a & b
            elif alu == AluOp.OR:
                res = a | b
            elif alu == AluOp.XOR:
                res = a ^ b
            elif alu == AluOp.NOT:
                res = (~b) & 0xFFFF
            elif alu == AluOp.SHL:
                amt = sh2 + 1
                pe.flag_c = bool((b >> (16 - amt)) & 1)
                res = (b << amt) & 0xFFFF
            elif alu == AluOp.SHR:
                amt = sh2 + 1
                pe.flag_c = bool((b >> (amt - 1)) & 1)
                res = (b >> amt) & 0xFFFF
            elif alu == AluOp.SHL_R:
                amt = b & 0xF
                res = (a << amt) & 0xFFFF
            elif alu == AluOp.SHR_R:
                amt = b & 0xF
                res = (a >> amt) & 0xFFFF
            elif alu == AluOp.BITREV:
                res = _bitrev(b, 16)
            elif alu == AluOp.SWAPB:
                res = ((b & 0xFF) << 8) | ((b >> 8) & 0xFF)
            elif alu == AluOp.CMP:
                s = a - b
                pe.flag_c = a >= b
                pe.flag_z = ((s & 0xFFFF) == 0)
                pe.pc = next_pc
                return
            elif alu == AluOp.TST:
                pe.flag_z = ((a & b) == 0)
                pe.pc = next_pc
                return
            elif alu == AluOp.POPCNT:
                res = bin(b).count("1")
            pe.regs[rd] = res & 0xFFFF
            pe.flag_z = (pe.regs[rd] == 0)

        elif op == Op.ADDI:
            rd, simm9 = f["rd"], f["simm9"]
            s = pe.regs[rd] + simm9
            pe.flag_c = (s > 0xFFFF) if simm9 >= 0 else (pe.regs[rd] >= (-simm9))
            pe.regs[rd] = s & 0xFFFF
            pe.flag_z = (pe.regs[rd] == 0)

        elif op == Op.MOVI_LO:
            pe.regs[f["rd"]] = f["uimm9"] & 0x1FF

        elif op == Op.MOVI_HI:
            rd = f["rd"]
            pe.regs[rd] = ((f["uimm8"] & 0xFF) << 8) | (pe.regs[rd] & 0xFF)

        elif op == Op.CSR:
            if f["wr"]:
                hw_set = pe.status & ~pe._pre_status
                pe.write_csr(f["addr8"], pe.regs[f["reg"]])
                if f["addr8"] == CSR.STATUS:
                    pe.status = (pe._pre_status & ~(pe.regs[f["reg"]] & 0x1F)) | hw_set
            else:
                pe.regs[f["reg"]] = pe.read_csr(f["addr8"], use_pre=True)

        elif op in (Op.PMEM_LD, Op.PMEM_ST):
            ra = f["ra"]
            addr = (pe.regs[ra] + f["off5"]) & 0x1FF
            kind = "LD" if op == Op.PMEM_LD else "ST"
            pe.wait_pmem = (kind, f["r"], addr, f["post_inc"], ra, 0)
            return

        elif op == Op.PIN_SET:
            if f["at_dl"]:
                if self.timer == pe.deadline:
                    pe.apply_pin_set(f["grp2"], f["mask4"], f["val4"], f["oe"])
                else:
                    pe.dl_pending_pins = (f["grp2"], f["mask4"], f["val4"], f["oe"])
            else:
                pe.apply_pin_set(f["grp2"], f["mask4"], f["val4"], f["oe"])

        elif op == Op.PIN_RD:
            src, mask6 = f["src3"], f["mask6"]
            val = 0
            if src == PinRdSrc.P_IN:
                val = self.sync2_p
            elif src == PinRdSrc.I_IN:
                val = self.sync2_i
            elif src == PinRdSrc.P_OE:
                val = self.uio_oe
            elif src == PinRdSrc.ARB_DIFF:
                val = (pe._pre_status >> 1) & 1
            elif src == PinRdSrc.PAT_STATE:
                val = int(self._pat_hit(pe))
            elif src == PinRdSrc.TRIG_BUS:
                val = self._pre_trig & 0xF
            pe.regs[f["rd"]] = val & ((mask6 << 2) | 0x3 if False else 0xFFFF)
            if src in (PinRdSrc.P_IN, PinRdSrc.I_IN, PinRdSrc.P_OE):
                # mask6 acts on low 6 bits if <0x3F, else full 8 bits when 0x3F
                if mask6 != 0x3F:
                    pe.regs[f["rd"]] = val & mask6
            pe.flag_z = (pe.regs[f["rd"]] == 0)

        elif op == Op.SHIFT_TX:
            if f["blk"] and pe._pre_tx_full:
                return  # Stall until FIFO space opens
            m = f["mode3"]
            if len(pe.tx_fifo) < 2:
                pe.tx_fifo.append(TxEntry(
                    data=pe.regs[f["r"]] & ((1 << f["nbits"]) - 1),
                    nbits=f["nbits"],
                    crc=bool(f["crc"]),
                    raw=bool(m & 1),
                    arb_check=bool((m >> 1) & 1),
                    eop_flush=bool((m >> 2) & 1),
                ))

        elif op == Op.SHIFT_RX:
            pe.rx_target_bits = f["nbits"]
            pe.rx_crc_en = bool(f["crc"])
            m = f["mode3"]
            pe.rx_raw_en = bool(m & 1)
            if (m >> 1) & 1:
                pe.rx_wait_edge = True
                pe.rx_active = False
            else:
                pe.rx_active = True
            if f["blk"]:
                if pe._pre_rx_ready:
                    pe.regs[f["r"]] = pe.rx_fifo.popleft() & 0xFFFF
                    pe.flag_z = (pe.regs[f["r"]] == 0)
                else:
                    pe.wait_rx_pop = RxWait(f["r"], f["nbits"], bool(f["crc"]), bool(m & 1), bool((m >> 2) & 1))
                    return
            elif pe._pre_rx_ready:
                pe.regs[f["r"]] = pe.rx_fifo.popleft() & 0xFFFF
                pe.flag_z = (pe.regs[f["r"]] == 0)

        elif op == Op.WAIT_EV:
            pe.wait_ev = (f["ev3"], f["arg8"], bool(f["use_to"]))
            return

        elif op == Op.TIME_OP:
            sub3, reg, imm6 = f["sub3"], f["reg"], f["imm6"]
            if sub3 == TimeSub.DL_NOW:
                pe.deadline = (self.timer + imm6) & 0xFFFFFF
            elif sub3 == TimeSub.DL_ADD_R:
                pe.deadline = (pe.deadline + pe.regs[reg]) & 0xFFFFFF
            elif sub3 == TimeSub.DL_ADD_TICK:
                cyc = ((imm6 + 1) * pe._bit_div_q8()) >> 8
                pe.deadline = (pe.deadline + cyc) & 0xFFFFFF
            elif sub3 == TimeSub.RD_TMR_LO:
                pe.regs[reg] = self.timer & 0xFFFF
            elif sub3 == TimeSub.RD_TMR_HI:
                pe.regs[reg] = (self.timer >> 16) & 0xFF
            elif sub3 == TimeSub.WAIT_CYC:
                pe.stall_cyc = imm6  # 1 cycle already spent executing WAIT_CYC -> total imm6+1
            elif sub3 == TimeSub.NCO_RST:
                pe.tx_phase = 0
                pe.rx_phase = 0
            elif sub3 == TimeSub.DL_SET_R:
                pe.deadline = (pe.deadline & 0xFF0000) | (pe.regs[reg] & 0xFFFF)

        elif op == Op.CTRL_J:
            sub2, tgt8 = f["sub2"], f["tgt8"]
            if sub2 == CtrlJSub.JMP:
                pe.pc = tgt8
                pe.stall_cyc = 2
                return
            if sub2 == CtrlJSub.CALL:
                if len(pe.call_stack) < 4:
                    pe.call_stack.append(next_pc)
                pe.pc = tgt8
                pe.stall_cyc = 2
                return
            if sub2 == CtrlJSub.JMP_IND:
                pe.pc = pe.regs[tgt8 & 0x7] & 0xFF
                pe.stall_cyc = 2
                return
            if sub2 == CtrlJSub.LOOP_END:
                cnt = pe.csrs.get(CSR.LOOP_CNT, 0)
                if cnt > 1:
                    pe.csrs[CSR.LOOP_CNT] = cnt - 1
                    pe.pc = tgt8
                    pe.stall_cyc = 2
                    return

        elif op == Op.BR_COND:
            cond, tgt8 = f["cond4"], f["tgt8"]
            cond_pin = (pe.csrs[CSR.PIN_MAP_RX] >> 12) & 0xF
            take = False
            if cond == Cond.EQ:
                take = pe.flag_z
            elif cond == Cond.NE:
                take = not pe.flag_z
            elif cond == Cond.CS:
                take = pe.flag_c
            elif cond == Cond.CC:
                take = not pe.flag_c
            elif cond == Cond.TIMEOUT:
                take = bool(pe._pre_status & 0x1)
            elif cond == Cond.ARB_LOST:
                take = bool(pe._pre_status & 0x2)
            elif cond == Cond.CRC_OK:
                take = pe._pre_crc_ok
            elif cond == Cond.STUFF_ERR:
                take = bool(pe._pre_status & 0x8)
            elif cond == Cond.RX_RDY:
                take = pe._pre_rx_ready
            elif cond == Cond.TX_RDY:
                take = not pe._pre_tx_full
            elif cond == Cond.PAT_HIT:
                take = self._pat_hit(pe) or bool(pe._pre_status & 0x10)
            elif cond == Cond.TRIG_HIT:
                take = self._pre_trig != 0
            elif cond == Cond.PIN_HI:
                take = self._read_pin(cond_pin) == 1
            elif cond == Cond.PIN_LO:
                take = self._read_pin(cond_pin) == 0
            elif cond == Cond.DJNZ_R7:
                pe.regs[7] = (pe.regs[7] - 1) & 0xFFFF
                pe.flag_z = (pe.regs[7] == 0)
                take = (pe.regs[7] != 0)
            elif cond == Cond.N_TIMEOUT:
                take = not bool(pe._pre_status & 0x1)

            if take:
                pe.pc = tgt8
                pe.stall_cyc = 2
                return

        pe.pc = next_pc

    # --- ASCII Waveform Renderer & VCD Writer ---
    def render_ascii(
        self,
        signals: List[Tuple[str, str]],
        start_cyc: int = 0,
        end_cyc: Optional[int] = None,
        stride: int = 1,
    ) -> str:
        """
        Render digital ASCII waveforms from recorded trace_history.
        signals: list of (label, selector), where selector is e.g. 'p0', 'p1', 'oe0', 'o0', 'trig0', 'irq'.
        """
        if not self.trace_history:
            return "(empty trace)"
        samples = self.trace_history[start_cyc:end_cyc:stride]
        if not samples:
            return "(no samples in range)"

        def extract(row: Dict[str, int], sel: str) -> int:
            if sel == "irq":
                return row["irq"]
            if sel.startswith("p"):
                return (row["p"] >> int(sel[1:])) & 1
            if sel.startswith("oe"):
                return (row["oe"] >> int(sel[2:])) & 1
            if sel.startswith("o"):
                return (row["o"] >> int(sel[1:])) & 1
            if sel.startswith("i"):
                return (row["i"] >> int(sel[1:])) & 1
            if sel.startswith("trig"):
                return (row["trig"] >> int(sel[4:])) & 1
            raise KeyError(f"Unknown waveform selector '{sel}'")

        lines = [f"Cycle {samples[0]['cyc']}..{samples[-1]['cyc']} (stride={stride}, {len(samples)} cols):"]
        for label, sel in signals:
            bits = [extract(r, sel) for r in samples]
            glyphs = []
            for idx, b in enumerate(bits):
                if idx > 0 and b != bits[idx - 1]:
                    glyphs.append("/" if b else "\\")
                else:
                    glyphs.append("¯" if b else "_")
            lines.append(f"{label:<10s} |{''.join(glyphs)}|")
        return "\n".join(lines)

    def write_vcd(self, path: str, timescale: str = "16670ps") -> None:
        """Export recorded trace_history as a standard IEEE-1364 VCD waveform file."""
        var_defs = [
            ("clk", 1, "!"),
            ("p", 8, "\""),
            ("oe", 8, "#"),
            ("o", 6, "$"),
            ("i", 5, "%"),
            ("pc0", 8, "&"),
            ("pc1", 8, "'"),
            ("trig", 4, "("),
            ("irq", 1, ")"),
        ]
        with open(path, "w", encoding="utf-8") as fh:
            fh.write(f"$timescale {timescale} $end\n")
            fh.write("$scope module wireforge $end\n")
            for name, width, code in var_defs:
                fh.write(f"$var wire {width} {code} {name} $end\n")
            fh.write("$upscope $end\n$enddefinitions $end\n")
            for t_idx, row in enumerate(self.trace_history):
                fh.write(f"#{t_idx * 2}\n1!\n")
                for name, width, code in var_defs[1:]:
                    if width == 1:
                        fh.write(f"{row[name] & 1}{code}\n")
                    else:
                        fh.write(f"b{row[name]:0{width}b} {code}\n")
                fh.write(f"#{t_idx * 2 + 1}\n0!\n")
