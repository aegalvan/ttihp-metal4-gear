"""Gate 2A: Verilator Differential Fuzzer (1,000+ randomized programs vs wf_sim.py)."""

import os
import random
import sys
from typing import List, Tuple

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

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

CMD_WRITE_16 = 0x02
CMD_CTRL_WR  = 0x05

NUM_FAST_FUZZ = 1000
NUM_SPI_FUZZ  = 10


def gen_random_program(rng: random.Random, pe_idx: int, enable_codec: bool = True) -> List[int]:
    """Generate a guaranteed-terminating randomized WireForge-16 v2 program."""
    words: List[int] = []
    # Disjoint P pin ownership for dual-PE fuzzing: PE0 owns P[3:0] & O[2:0], PE1 owns P[7:4] & O[5:3]
    own_mask = 0x070F if pe_idx == 0 else 0x38F0
    tx0_pin = rng.choice([0, 1, 2, 3]) if pe_idx == 0 else rng.choice([4, 5, 6, 7])
    tx1_pin = (tx0_pin ^ 1)
    rx0_pin = rng.randrange(0, 13)
    cond_pin = rng.randrange(0, 13)

    # Preamble: configure unique ownership, pin map, baud divisor, codec, and CRC
    words.append(encode_movi_lo(7, own_mask & 0xFF))
    words.append(encode_movi_hi(7, (own_mask >> 8) & 0xFF))
    words.append(encode_csr(7, 1, CSR.PIN_OWN_MASK))

    tx_map = tx0_pin | (tx1_pin << 4) | (tx0_pin << 8)
    rx_map = rx0_pin | (rx0_pin << 4) | (rx0_pin << 8) | (cond_pin << 12)
    words.append(encode_movi_lo(6, tx_map & 0xFF))
    words.append(encode_movi_hi(6, (tx_map >> 8) & 0xFF))
    words.append(encode_csr(6, 1, CSR.PIN_MAP_TX))
    words.append(encode_movi_lo(6, rx_map & 0xFF))
    words.append(encode_movi_hi(6, (rx_map >> 8) & 0xFF))
    words.append(encode_csr(6, 1, CSR.PIN_MAP_RX))

    bit_div = rng.choice([2, 3, 4, 6])
    words.append(encode_movi_lo(5, bit_div))
    words.append(encode_csr(5, 1, CSR.BIT_DIV_INT))

    if enable_codec:
        lc = rng.choice([LineCode.NRZ, LineCode.NRZI_0, LineCode.NRZI_1, LineCode.MANCHESTER])
        sm = rng.choice([StuffMode.OFF, StuffMode.ONES, StuffMode.SAME]) if lc != LineCode.MANCHESTER else StuffMode.OFF
        sl = rng.choice([3, 5, 6]) if sm != StuffMode.OFF else 0
        msb = rng.randint(0, 1)
        od = rng.randint(0, 1)
        codec_val = lc | (sm << 2) | (sl << 4) | (msb << 8) | (od << 13)
        words.append(encode_movi_lo(5, codec_val & 0xFF))
        words.append(encode_movi_hi(5, (codec_val >> 8) & 0xFF))
        words.append(encode_csr(5, 1, CSR.CODEC_CFG))

        crc_w = rng.choice([7, 15, 31])  # CRC8, CRC16, CRC32 (width - 1 in bits [4:0])
        crc_cfg_val = crc_w | (rng.randint(0, 1) << 5) | (rng.randint(0, 1) << 6) | (rng.randint(0, 1) << 7)
        words.append(encode_movi_lo(5, crc_cfg_val & 0xFF))
        words.append(encode_csr(5, 1, CSR.CRC_CFG))
        words.append(encode_movi_lo(5, 0x2F))
        words.append(encode_movi_hi(5, 0x80))
        words.append(encode_csr(5, 1, CSR.CRC_POLY_LO))
        words.append(encode_sys(SysSub.CRC_RST, 0))

    # Seed R0..R6 with small PMEM-safe & arithmetic values
    for r in range(7):
        val = rng.randint(0, 0xFFFF)
        words.append(encode_movi_lo(r, val & 0xFF))
        if val > 0x1FF:
            words.append(encode_movi_hi(r, (val >> 8) & 0xFF))

    # Reserve PMEM pointer in R6 safely within [pe_idx*64 .. pe_idx*64+63] or shared window
    pmem_base = rng.randint(0, 31) if (rng.random() < 0.3) else (pe_idx * 64 + rng.randint(0, 16))
    words.append(encode_movi_lo(6, pmem_base))

    # Random body of 18..36 forward-progressing instructions
    n_body = rng.randint(18, 36)
    did_call = False
    sub_pc = None

    for _ in range(n_body):
        kind = rng.choices(
            ["alu", "addi", "movi", "csr_rd", "pmem", "pin_set", "pin_rd", "trig", "dl", "wait_cyc", "shift_tx", "shift_rx", "loop", "br_fwd", "wait_ev"],
            weights=[20, 8, 8, 5, 12, 10, 8, 4, 8, 5, 8, 5, 4, 8, 4],
            k=1,
        )[0]
        rd = rng.randint(0, 5)
        rs = rng.randint(0, 6)

        if kind == "alu":
            alu = rng.choice([
                AluOp.MOV, AluOp.ADD, AluOp.SUB, AluOp.AND, AluOp.OR, AluOp.XOR,
                AluOp.NOT, AluOp.SHL, AluOp.SHR, AluOp.SHL_R, AluOp.SHR_R,
                AluOp.BITREV, AluOp.SWAPB, AluOp.CMP, AluOp.TST, AluOp.POPCNT,
            ])
            sh2 = rng.randint(0, 3) if alu in (AluOp.SHL, AluOp.SHR) else 0
            words.append(encode_alu_rr(rd, rs, alu, sh2))
        elif kind == "addi":
            words.append(encode_addi(rd, rng.randint(-256, 255)))
        elif kind == "movi":
            if rng.randint(0, 1):
                words.append(encode_movi_lo(rd, rng.randint(0, 511)))
            else:
                words.append(encode_movi_hi(rd, rng.randint(0, 255)))
        elif kind == "csr_rd":
            csr_a = rng.choice([
                CSR.BIT_DIV_INT, CSR.CODEC_CFG, CSR.PIN_MAP_TX, CSR.PIN_MAP_RX,
                CSR.PIN_OWN_MASK, CSR.CRC_CFG, CSR.CRC_VAL_LO, CSR.CRC_VAL_HI,
                CSR.STATUS, CSR.LOOP_CNT,
            ])
            words.append(encode_csr(rd, 0, csr_a))
        elif kind == "pmem":
            # Avoid ra == rd with post_inc=1 per ISA constraint
            pinc = rng.randint(0, 1)
            ra = 6
            if rng.randint(0, 1):
                ld_rd = rng.randint(0, 5) if pinc else rd
                words.append(encode_pmem_ld(ld_rd, ra, post_inc=pinc, off5=rng.randint(0, 15)))
            else:
                words.append(encode_pmem_st(rs, ra, post_inc=pinc, off5=rng.randint(0, 15)))
            # Keep R6 bounded to avoid wrapping into strange offsets unless intended
            if pinc:
                words.append(encode_movi_lo(5, 0xFF))
                words.append(encode_alu_rr(6, 5, AluOp.AND))
        elif kind == "pin_set":
            grp = rng.choice([PinGroup.P_LO, PinGroup.P_HI, PinGroup.O_LO, PinGroup.O_HI])
            at_dl = 1 if rng.random() < 0.2 else 0
            if at_dl:
                words.append(encode_time_op(TimeSub.DL_NOW, 0, rng.randint(2, 8)))
            words.append(encode_pin_set(grp, rng.randint(0, 15), rng.randint(0, 15), oe=rng.randint(0, 1), at_dl=at_dl))
        elif kind == "pin_rd":
            src = rng.choice([PinRdSrc.P_IN, PinRdSrc.I_IN, PinRdSrc.P_OE, PinRdSrc.ARB_DIFF, PinRdSrc.TRIG_BUS])
            mask6 = rng.choice([0x3F, rng.randint(0, 0x3E)])
            words.append(encode_pin_rd(rd, src, mask6))
        elif kind == "trig":
            if rng.randint(0, 1):
                words.append(encode_sys(SysSub.TRIG_SET, rng.randint(1, 15)))
            else:
                words.append(encode_sys(SysSub.TRIG_CLR, rng.randint(1, 15)))
        elif kind == "dl":
            sub = rng.choice([TimeSub.DL_NOW, TimeSub.DL_ADD_R, TimeSub.DL_ADD_TICK, TimeSub.RD_TMR_LO, TimeSub.RD_TMR_HI, TimeSub.DL_SET_R])
            words.append(encode_time_op(sub, rs, rng.randint(1, 12)))
        elif kind == "wait_cyc":
            words.append(encode_time_op(TimeSub.WAIT_CYC, 0, rng.randint(1, 8)))
        elif kind == "shift_tx" and enable_codec:
            nb = rng.randint(1, 12)
            # Non-blocking so TX never deadlocks even if FIFO is already full
            words.append(encode_shift_tx(rs, nb, blk=0, crc=rng.randint(0, 1), mode3=rng.randint(0, 7)))
        elif kind == "shift_rx" and enable_codec:
            nb = rng.randint(1, 8)
            words.append(encode_shift_rx(rd, nb, blk=0, crc=rng.randint(0, 1), mode3=rng.randint(0, 3)))
        elif kind == "loop":
            cnt = rng.randint(2, 4)
            loop_start = len(words) + 1
            words.append(encode_sys(SysSub.LOOP_SET, cnt))
            words.append(encode_addi(rd, rng.randint(1, 5)))
            words.append(encode_ctrl_j(CtrlJSub.LOOP_END, loop_start))
        elif kind == "br_fwd":
            # Forward-only branch (guaranteed termination, no backward loops)
            cur_pc = len(words)
            cond = rng.choice([Cond.EQ, Cond.NE, Cond.CS, Cond.CC, Cond.TX_RDY, Cond.RX_RDY, Cond.TRIG_HIT, Cond.PIN_HI, Cond.PIN_LO, Cond.DJNZ_R7])
            if cond == Cond.DJNZ_R7:
                words.append(encode_movi_lo(7, rng.randint(1, 3)))
                cur_pc = len(words)
            skip = rng.randint(1, 3)
            words.append(encode_br_cond(cond, cur_pc + 1 + skip))
            for _ in range(skip):
                words.append(encode_addi(rd, 1))
        elif kind == "wait_ev":
            # Always use short timeout so WAIT_EV is bounded
            words.append(encode_time_op(TimeSub.DL_NOW, 0, rng.randint(4, 10)))
            ev = rng.choice([0, 1, 2, 3, 5])  # WaitEv RISE/FALL/HIGH/LOW/TRIG with timeout
            arg = rng.randint(0, 12) if ev != 5 else rng.randint(1, 15)
            words.append(encode_wait_ev(ev, arg, use_to=1))

    # Exercise CALL / RET once via unconditional jump over subroutine
    if not did_call and len(words) < 220:
        call_site = len(words)
        sub_pc = call_site + 2
        words.append(encode_ctrl_j(CtrlJSub.CALL, sub_pc))
        words.append(encode_ctrl_j(CtrlJSub.JMP, sub_pc + 2))
        words.append(encode_addi(0, 7))
        words.append(encode_sys(SysSub.RET, 0))

    # Optional flush or TX drain
    if enable_codec and rng.random() < 0.35:
        words.append(encode_sys(SysSub.CODEC_FLUSH, 0))

    words.append(encode_sys(SysSub.HALT, 0))
    return words[:255] + ([encode_sys(SysSub.HALT, 0)] if len(words) >= 256 else [])


def spi_word_bits(cmd: int, ctrl: int, addr: int, data16: int) -> int:
    return ((cmd & 0xFF) << 40) | ((ctrl & 0xFF) << 32) | ((addr & 0xFF) << 24) | (data16 & 0xFFFF)


async def step_one_cycle(dut, sim: WireForgeSim, ext_p: int, ext_i: int, ui_low3: int) -> None:
    """Drive external pin stimuli, sample outputs before posedge, and step sim in lockstep."""
    dut.ui_in.value = ((ext_i & 0x1F) << 3) | (ui_low3 & 0x7)
    dut.uio_in.value = ext_p & 0xFF
    await FallingEdge(dut.clk)

    # Synchronize unhalt exactly at the cycle RTL pe_core transitions halted_o 1 -> 0
    for pe_i, rtl_pe in enumerate((dut.user_project.u_pe0, dut.user_project.u_pe1)):
        if sim.pes[pe_i].halted and int(rtl_pe.halted_o.value) == 0:
            # Startup wait: 1 remaining stall cycle (this cycle is T+1->T+2, exec starts T+3->T+4)
            # Wait: at T+1 FallingEdge, RTL executes imem[0] at T+3->T+4, which is 2 sim steps away if stall_cyc=2
            sim.pes[pe_i].halted = False
            sim.pes[pe_i].pc = 0
            sim.pes[pe_i].stall_cyc = 2

    rtl_oe = int(dut.uio_oe.value)
    rtl_uo = int(dut.uio_out.value)
    rtl_o = (int(dut.uo_out.value) >> 2) & 0x3F
    rtl_irq = (int(dut.uo_out.value) >> 1) & 1

    rtl_tmr = int(dut.user_project.timer_q.value)
    rtl_pc0 = int(dut.user_project.u_pe0.pc_o.value)
    rtl_pc1 = int(dut.user_project.u_pe1.pc_o.value)
    sim_pc0 = sim.pes[0].pc
    sim_pc1 = sim.pes[1].pc
    for pe_i, rtl_pe in enumerate((dut.user_project.u_pe0, dut.user_project.u_pe1)):
        if (
            (not sim.pes[pe_i].halted)
            and sim.pes[pe_i].stall_cyc == 0
            and sim.pes[pe_i].wait_ev is None
            and sim.pes[pe_i].wait_pmem is None
            and sim.pes[pe_i].wait_rx_pop is None
            and int(rtl_pe.u_reg.ir_valid_q.value) == 1
        ):
            rpc = int(rtl_pe.pc_o.value)
            spc = sim.pes[pe_i].pc
            if rpc != spc:
                ctx = " ".join(f"{k}:0x{sim.pes[pe_i].imem[k]:04X}" for k in range(max(0, min(rpc, spc) - 4), min(256, max(rpc, spc) + 4)))
                raise AssertionError(
                    f"cyc={sim.timer} PE{pe_i} PC skew: rpc={rpc} (ir=0x{int(rtl_pe.u_reg.ir_q.value):04X}) != spc={spc} ctx=[{ctx}]"
                )
        if not sim.pes[pe_i].halted:
            rc = int(rtl_pe.crc_final_o.value)
            sc = sim.pes[pe_i].crc.finalized()
            if rc != sc:
                prev_pc = (sim.pes[pe_i].pc - 1) & 0xFF
                ctx_insns = " ".join(f"{k}:0x{sim.pes[pe_i].imem[k]:04X}" for k in range(max(0, sim.pes[pe_i].pc - 8), min(256, sim.pes[pe_i].pc + 2)))
                raise AssertionError(
                    f"cyc={sim.timer} rpc={int(rtl_pe.pc_o.value)} spc={sim.pes[pe_i].pc} prev_ir=0x{sim.pes[pe_i].imem[prev_pc]:04X}: "
                    f"PE{pe_i} CRC RTL=0x{rc:08X} != SIM=0x{sc:08X} (rtl_val=0x{int(rtl_pe.u_crc.u_reg.val_q.value):08X}, sim_val=0x{sim.pes[pe_i].crc.val:08X}, "
                    f"insns=[{ctx_insns}], tx_act=({int(rtl_pe.u_codec.u_reg.tx_active_q.value)},{sim.pes[pe_i].tx_active is not None}), "
                    f"rx_act=({int(rtl_pe.u_codec.u_reg.rx_active_q.value)},{sim.pes[pe_i].rx_active}), codec_cfg=0x{sim.pes[pe_i].csrs[CSR.CODEC_CFG]:04X})"
                )
    sim.step(ext_p_in=ext_p, ext_i_in=ext_i, record=False)

    info = f"cyc={sim.timer-1} rtl_tmr={rtl_tmr} rpc=({rtl_pc0},{rtl_pc1}) spc=({sim_pc0},{sim_pc1})"
    assert rtl_oe == sim.uio_oe, (
        f"{info}: uio_oe RTL=0x{rtl_oe:02X} != SIM=0x{sim.uio_oe:02X} "
        f"(pe1_prv=0x{sim.pes[1].imem[(sim_pc1-1)&0xFF]:04X}, pe1_ir=0x{int(dut.user_project.u_pe1.u_reg.ir_q.value):04X}, "
        f"pe1_dl=({int(dut.user_project.u_pe1.u_reg.dl_pin_pend_q.value)},{sim.pes[1].dl_pending_pins}), "
        f"pe0_prv=0x{sim.pes[0].imem[(sim_pc0-1)&0xFF]:04X})"
    )
    assert rtl_uo == sim.uio_out, (
        f"{info}: uio_out RTL=0x{rtl_uo:02X} != SIM=0x{sim.uio_out:02X} "
        f"(oe=0x{rtl_oe:02X}, pe0_tx_drv={int(dut.user_project.pe0_tx_drv_en.value)}, pe0_pwr={int(dut.user_project.pe0_pin_wr.value)}, "
        f"pe0_ir=0x{int(dut.user_project.u_pe0.u_reg.ir_q.value):04X}, pe0_prv=0x{sim.pes[0].imem[(sim_pc0-1)&0xFF]:04X}, "
        f"pe0_txa=({int(dut.user_project.u_pe0.u_codec.u_reg.tx_active_q.value)},{sim.pes[0].tx_active is not None}), "
        f"pe0_cod=0x{sim.pes[0].csrs[CSR.CODEC_CFG]:04X}, pe0_txm=0x{sim.pes[0].csrs[CSR.PIN_MAP_TX]:04X})"
    )
    assert rtl_o == sim.o_out, f"{info}: o_out RTL=0x{rtl_o:02X} != SIM=0x{sim.o_out:02X}"
    assert rtl_irq == int(sim.host_irq), f"{info}: irq RTL={rtl_irq} != SIM={int(sim.host_irq)}"

    await RisingEdge(dut.clk)


async def run_lockstep_case(
    dut, rng: random.Random, words0: List[int], words1: List[int], init_pmem: List[int], use_spi_load: bool
) -> None:
    """Reset DUT, load dual-PE programs (hierarchical or SPI), unhalt via SPI, and check cycle-by-cycle."""
    dut.ena.value = 1
    dut.ui_in.value = 0x02  # CS_N=1
    dut.uio_in.value = 0xFF
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)

    sim = WireForgeSim()
    sim.load_program(0, words0, start_halted=True)
    sim.load_program(1, words1, start_halted=True)
    sim.pmem = list(init_pmem)

    mlo = dut.user_project.pmem_lo.i_SRAM_1P_behavioral_bm_bist.memory
    mhi = dut.user_project.pmem_hi.i_SRAM_1P_behavioral_bm_bist.memory
    if not use_spi_load:
        m0 = dut.user_project.imem0.i_SRAM_1P_behavioral_bm_bist.memory
        m1 = dut.user_project.imem1.i_SRAM_1P_behavioral_bm_bist.memory
        for i in range(256):
            m0[i].value = words0[i] if i < len(words0) else 0
            m1[i].value = words1[i] if i < len(words1) else 0
            mlo[i].value = init_pmem[i]
            mhi[i].value = init_pmem[256 + i]
    else:
        # Ensure untouched upper PMEM locations match init_pmem before exercising Host SPI writes
        for i in range(256):
            mlo[i].value = init_pmem[i]
            mhi[i].value = init_pmem[256 + i]

    dut.rst_n.value = 1

    async def spi_send_lockstep(cmd: int, ctrl: int, addr: int, data16: int) -> None:
        frame = spi_word_bits(cmd, ctrl, addr, data16)
        await step_one_cycle(dut, sim, 0xFF, 0x00, 0x0 | (((frame >> 47) & 1) << 2))
        for bit_idx in range(47, -1, -1):
            mosi = (frame >> bit_idx) & 1
            await step_one_cycle(dut, sim, 0xFF, 0x00, (mosi << 2) | 0x0)
            await step_one_cycle(dut, sim, 0xFF, 0x00, (mosi << 2) | 0x1)
            await step_one_cycle(dut, sim, 0xFF, 0x00, (mosi << 2) | 0x0)
        await step_one_cycle(dut, sim, 0xFF, 0x00, 0x2)
        await step_one_cycle(dut, sim, 0xFF, 0x00, 0x2)

    if use_spi_load:
        for a, w in enumerate(words0):
            await spi_send_lockstep(CMD_WRITE_16, 0 << 6, a, w)
        for a, w in enumerate(words1):
            await spi_send_lockstep(CMD_WRITE_16, 1 << 6, a, w)
        # Seed PMEM windows over real Host SPI CMD_WRITE_16
        for a in range(96):
            await spi_send_lockstep(CMD_WRITE_16, 2 << 6, a, init_pmem[a])
        for a in range(32):
            await spi_send_lockstep(CMD_WRITE_16, 3 << 6, a, init_pmem[256 + a])

    # Clear IRQ and trigger PE0+PE1 start via CMD_CTRL_WR (0x0003) while running lockstep
    await spi_send_lockstep(CMD_CTRL_WR, 0x00, 0x00, 0x0003)

    # Wait until both PEs unhalt in lockstep (detected cleanly at FallingEdge inside step_one_cycle)
    for _ in range(10):
        if (not sim.pes[0].halted) and (not sim.pes[1].halted):
            break
        await step_one_cycle(dut, sim, 0xFF, 0x00, 0x2)
    assert (not sim.pes[0].halted) and (not sim.pes[1].halted), "PEs failed to unhalt after CMD_CTRL_WR(0x0003)"

    # Execute lockstep with randomized external pin stimuli until both halt
    for _ in range(250):
        ext_p = rng.randint(0, 0xFF)
        ext_i = rng.randint(0, 0x1F)
        await step_one_cycle(dut, sim, ext_p, ext_i, 0x2)
        if sim.pes[0].halted and sim.pes[1].halted:
            break
    else:
        raise AssertionError("Fuzzed program exceeded 250-cycle safety budget")

    # Wait 1 half-cycle so all NBA register updates from final RisingEdge settle in Verilator
    await FallingEdge(dut.clk)
    h0_v = int(dut.user_project.u_pe0.halted_o.value)
    h1_v = int(dut.user_project.u_pe1.halted_o.value)
    assert h0_v == 1, (
        f"PE0 failed to halt in sync with wf_sim (tmr={int(dut.user_project.timer_q.value)}, "
        f"pe0_pc=0x{int(dut.user_project.u_pe0.pc_o.value):02X}, ir=0x{int(dut.user_project.u_pe0.u_reg.ir_q.value):04X}, "
        f"sim_pc=0x{sim.pes[0].pc:02X})"
    )
    assert h1_v == 1, (
        f"PE1 failed to halt in sync with wf_sim (tmr={int(dut.user_project.timer_q.value)}, "
        f"pe1_pc=0x{int(dut.user_project.u_pe1.pc_o.value):02X}, ir=0x{int(dut.user_project.u_pe1.u_reg.ir_q.value):04X}, "
        f"sim_pc=0x{sim.pes[1].pc:02X})"
    )

    # End-state architectural comparison: R0..R7, STATUS, CRC_FINAL, PMEM
    rtl_regs = [
        [
            int(dut.user_project.u_pe0.r0_o.value), int(dut.user_project.u_pe0.r1_o.value),
            int(dut.user_project.u_pe0.r2_o.value), int(dut.user_project.u_pe0.r3_o.value),
            int(dut.user_project.u_pe0.r4_o.value), int(dut.user_project.u_pe0.r5_o.value),
            int(dut.user_project.u_pe0.r6_o.value), int(dut.user_project.u_pe0.r7_o.value),
        ],
        [
            int(dut.user_project.u_pe1.r0_o.value), int(dut.user_project.u_pe1.r1_o.value),
            int(dut.user_project.u_pe1.r2_o.value), int(dut.user_project.u_pe1.r3_o.value),
            int(dut.user_project.u_pe1.r4_o.value), int(dut.user_project.u_pe1.r5_o.value),
            int(dut.user_project.u_pe1.r6_o.value), int(dut.user_project.u_pe1.r7_o.value),
        ],
    ]
    for p_idx in range(2):
        for r_idx in range(8):
            assert rtl_regs[p_idx][r_idx] == sim.pes[p_idx].regs[r_idx], (
                f"PE{p_idx} R{r_idx} mismatch: RTL=0x{rtl_regs[p_idx][r_idx]:04X} != "
                f"SIM=0x{sim.pes[p_idx].regs[r_idx]:04X}"
            )
    assert int(dut.user_project.u_pe0.crc_final_o.value) == sim.pes[0].crc.finalized()
    assert int(dut.user_project.u_pe1.crc_final_o.value) == sim.pes[1].crc.finalized()
    assert int(dut.user_project.u_pe0.status_o.value) == (sim.pes[0].status & 0x1F)
    assert int(dut.user_project.u_pe1.status_o.value) == (sim.pes[1].status & 0x1F)

    mlo = dut.user_project.pmem_lo.i_SRAM_1P_behavioral_bm_bist.memory
    mhi = dut.user_project.pmem_hi.i_SRAM_1P_behavioral_bm_bist.memory
    for a in range(512):
        rtl_w = int(mlo[a].value) if a < 256 else int(mhi[a - 256].value)
        assert rtl_w == (sim.pmem[a] & 0xFFFF), f"PMEM[0x{a:03X}] RTL=0x{rtl_w:04X} != SIM=0x{sim.pmem[a]:04X}"


@cocotb.test()
async def test_gate2a_differential_fuzzer(dut):
    """Gate 2A: Fuzz 1,010 randomized dual-PE programs (1,000 direct + 10 Host SPI) vs wf_sim.py."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    rng = random.Random(0x20270118)

    total = NUM_FAST_FUZZ + NUM_SPI_FUZZ
    for idx in range(total):
        use_spi = idx >= NUM_FAST_FUZZ
        words0 = gen_random_program(rng, 0, enable_codec=True)
        words1 = gen_random_program(rng, 1, enable_codec=True)
        init_pmem = [rng.randint(0, 0xFFFF) for _ in range(512)]
        try:
            await run_lockstep_case(dut, rng, words0, words1, init_pmem, use_spi_load=use_spi)
        except Exception as exc:
            raise AssertionError(f"Differential fuzz failure at case {idx}/{total} (spi={use_spi}): {exc}") from exc
        if (idx + 1) % 200 == 0 or (idx + 1) == total:
            dut._log.info("Gate 2A Differential Fuzzer progress: %d/%d cases PASSED cleanly.", idx + 1, total)
