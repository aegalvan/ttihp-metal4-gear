"""Phase 2 cocotb verification suite for full WireForge v2 RTL."""

import os
import sys
import zlib

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

TOOLS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "tools"))
if TOOLS_DIR not in sys.path:
    sys.path.insert(0, TOOLS_DIR)

from wf_asm import Program, R0, R1, R2, R3, R4, R5, R6, R7
from wf_isa import CSR, LineCode, PinGroup, StuffMode

CMD_READ_ID  = 0x01
CMD_WRITE_16 = 0x02
CMD_READ_16  = 0x03
CMD_WRITE_BM = 0x04
CMD_CTRL_WR  = 0x05
CMD_DBG_RD   = 0x06

CHIP_ID = 0x5746


async def spi_xfer_48(dut, cmd: int, ctrl: int, addr: int, data16: int, half_period_clks: int = 4) -> int:
    """Execute one 48-bit Host SPI Mode-0 frame at f_clk / (3 * half_period_clks)."""
    tx_val = (
        ((cmd & 0xFF) << 40)
        | ((ctrl & 0xFF) << 32)
        | ((addr & 0xFF) << 24)
        | (0x00 << 16)
        | (data16 & 0xFFFF)
    )

    def set_spi(sck: int, csn: int, mosi: int) -> None:
        cur = int(dut.ui_in.value) & 0xF8
        dut.ui_in.value = cur | ((mosi & 1) << 2) | ((csn & 1) << 1) | (sck & 1)

    set_spi(0, 0, (tx_val >> 47) & 1)
    await ClockCycles(dut.clk, half_period_clks)

    rx_val = 0
    for bit_idx in range(47, -1, -1):
        mosi = (tx_val >> bit_idx) & 1
        set_spi(0, 0, mosi)
        await ClockCycles(dut.clk, half_period_clks)
        set_spi(1, 0, mosi)
        miso = int(dut.uo_out.value) & 1
        rx_val = (rx_val << 1) | miso
        await ClockCycles(dut.clk, half_period_clks)
        set_spi(0, 0, mosi)
        await ClockCycles(dut.clk, half_period_clks)

    set_spi(0, 1, 0)
    await ClockCycles(dut.clk, half_period_clks * 2)
    return rx_val & 0xFFFF


async def reset_dut(dut) -> None:
    dut.ena.value = 1
    dut.ui_in.value = 0x02  # CS_N = 1
    dut.uio_in.value = 0xFF
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    assert int(dut.uio_oe.value) == 0x00
    assert int(dut.uio_out.value) == 0x00
    assert int(dut.uo_out.value) == 0x00
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)


async def load_program_spi(dut, bank: int, words: list[int]) -> None:
    for addr, word in enumerate(words):
        await spi_xfer_48(dut, CMD_WRITE_16, bank << 6, addr, word)


async def wait_both_halted(dut, max_cycles: int = 2000) -> None:
    st = 0
    for _ in range(max_cycles // 20):
        await ClockCycles(dut.clk, 20)
        st = await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x00, 0x0000)
        if (st & 0x3) == 0x3:
            return
    pc = await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x01, 0x0000)
    raise AssertionError(
        f"Timed out waiting for PE0 and PE1 to halt (st=0x{st:04X}, pe0_pc=0x{pc & 0xFF:02X}, pe1_pc=0x{(pc >> 8) & 0xFF:02X}, "
        f"pe1_ir=0x{int(dut.user_project.u_pe1.u_reg.ir_q.value):04X}, "
        f"pe1_wev_cfg=0x{int(dut.user_project.u_pe1.u_reg.wait_ev_cfg_q.value):03X}, "
        f"pe0_wait_ev={int(dut.user_project.u_pe0.u_reg.wait_ev_active_q.value)}, "
        f"pe1_wait_ev={int(dut.user_project.u_pe1.u_reg.wait_ev_active_q.value)}, "
        f"uio_out=0x{int(dut.uio_out.value):02X}, uio_oe=0x{int(dut.uio_oe.value):02X}, "
        f"pe1_wait_rx={int(dut.user_project.u_pe1.u_reg.wait_rx_active_q.value)}, "
        f"pe1_pmem_g={int(dut.user_project.u_pe1.u_reg.pmem_wait_gnt_q.value)})"
    )


@cocotb.test()
async def test_01_host_spi_and_4x_sram(dut):
    """Verify reset safety, Chip ID, IRQ control, and all 4 SRAM banks + byte masks."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    chip_id = await spi_xfer_48(dut, CMD_READ_ID, 0x00, 0x00, 0x0000)
    assert chip_id == CHIP_ID, f"Expected 0x{CHIP_ID:04X}, got 0x{chip_id:04X}"

    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0040)  # irq_set
    assert (int(dut.uo_out.value) >> 1) & 1 == 1
    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0080)  # irq_clr
    assert (int(dut.uo_out.value) >> 1) & 1 == 0

    vectors = [
        (0, 0x00, 0xCAFE), (0, 0xFF, 0x1234),
        (1, 0x01, 0xBEEF), (1, 0x7A, 0xA55A),
        (2, 0x10, 0xDEAD), (2, 0x88, 0x55AA),
        (3, 0x20, 0xF00D), (3, 0xFE, 0x9988),
    ]
    for bank, addr, val in vectors:
        await spi_xfer_48(dut, CMD_WRITE_16, bank << 6, addr, val)
    for bank, addr, exp in vectors:
        got = await spi_xfer_48(dut, CMD_READ_16, bank << 6, addr, 0x0000)
        assert got == exp, f"Bank {bank} addr 0x{addr:02X}: expected 0x{exp:04X}, got 0x{got:04X}"

    await spi_xfer_48(dut, CMD_WRITE_BM, (2 << 6) | 0x01, 0x10, 0x0077)
    assert await spi_xfer_48(dut, CMD_READ_16, 2 << 6, 0x10, 0x0000) == 0xDE77


@cocotb.test()
async def test_02_dual_pe_uart_and_pret_deadline(dut):
    """Run UART TX->RX loopback + PRET @DEADLINE + Cross-Trigger on real RTL."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    tx = Program("uart_tx")
    tx.cfg_baud(60_000_000, 3_000_000)
    tx.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
    tx.cfg_pins(tx0=0, own_p=0x01, own_o=0x3F)
    tx.pin_set(PinGroup.P_LO, 0x1, 0x1, oe=1)
    tx.dl_now(40)
    tx.pin_set(PinGroup.O_LO, 0x1, 0x1, at_dl=True)
    tx.wait_deadline()
    tx.movi(R0, 0x034A)  # start=0, 0xA5, stop=1
    tx.shift_tx(R0, 10, blk=True)
    tx.wait_tx_empty()
    tx.trig_set(0x2)
    tx.irq_host(0x42)
    tx.halt()

    rx = Program("uart_rx")
    rx.cfg_baud(60_000_000, 3_000_000)
    rx.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
    rx.cfg_pins(rx0=0, own_p=0x00, own_o=0x00)
    rx.movi(R7, 0x0001)  # DPLL enable
    rx.csr_wr(R7, CSR.DPLL_CFG)
    rx.wait_fall(0)
    rx.wait_cyc(14)
    rx.shift_rx(R1, 8, blk=True, raw=True)
    rx.movi(R2, 0)
    rx.pmem_st(R1, R2)
    rx.wait_trig(0x2)
    rx.movi(R3, 0x1234)
    rx.halt()

    await load_program_spi(dut, 0, tx.assemble())
    await load_program_spi(dut, 1, rx.assemble())
    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0003)  # run PE0 + PE1
    await wait_both_halted(dut)

    assert (int(dut.uo_out.value) >> 2) & 1 == 1, "Expected O[0] set at deadline"
    assert (int(dut.uo_out.value) >> 1) & 1 == 1, "Expected HOST_IRQ set"
    assert await spi_xfer_48(dut, CMD_READ_16, 2 << 6, 0x00, 0x0000) == 0x00A5
    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x19, 0x0000) == 0x00A5  # PE1 R1
    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x1B, 0x0000) == 0x1234  # PE1 R3
    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x02, 0x0000) == 0x0042  # PE0 mailbox


@cocotb.test()
async def test_03_prl_codec_usb_nrzi_stuff_crc16(dut):
    """Run USB 1.1 NRZI-0 + 6-ones bit-stuffing + CRC-16 loopback on real RTL."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    tx = Program("usb_tx")
    tx.cfg_baud(60_000_000, 12_000_000)
    tx.cfg_codec(line_code=LineCode.NRZI_0, stuff_mode=StuffMode.ONES, stuff_len=6, msb_first=False, diff_pair=True)
    tx.cfg_crc(width=16, poly=0x8005, init=0xFFFF, xor_out=0xFFFF, ref_in=True, ref_out=True)
    tx.cfg_pins(tx0=0, tx1=1, own_p=0x03)
    tx.pin_set(PinGroup.P_LO, 0x3, 0x1, oe=1)  # J idle
    tx.wait_cyc(25)
    tx.nco_rst()
    tx.movi(R0, 0x0080)  # SYNC
    tx.shift_tx(R0, 8, blk=True, crc=False)
    tx.movi(R0, 0x7EFF)  # triggers 6-ones bit-stuffing!
    tx.shift_tx(R0, 16, blk=True, crc=True)
    tx.wait_tx_empty()
    tx.csr_rd(R1, CSR.CRC_VAL_LO)
    tx.shift_tx(R1, 16, blk=True, crc=False, eop_flush=True)
    tx.wait_tx_empty()
    tx.halt()

    rx = Program("usb_rx")
    rx.cfg_baud(60_000_000, 12_000_000)
    rx.cfg_codec(line_code=LineCode.NRZI_0, stuff_mode=StuffMode.ONES, stuff_len=6, msb_first=False)
    rx.cfg_crc(width=16, poly=0x8005, init=0xFFFF, xor_out=0xFFFF, ref_in=True, ref_out=True)
    rx.cfg_pins(rx0=0, own_p=0x00)
    rx.movi(R7, 0x0001)
    rx.csr_wr(R7, CSR.DPLL_CFG)
    rx.wait_cyc(12)
    rx.shift_rx(R5, 8, blk=True, crc=False, edge_start=True)
    rx.shift_rx(R1, 16, blk=True, crc=True)
    rx.shift_rx(R2, 16, blk=True, crc=True)
    rx.csr_rd(R4, CSR.CRC_VAL_LO)
    rx.halt()

    await load_program_spi(dut, 0, tx.assemble())
    await load_program_spi(dut, 1, rx.assemble())
    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0003)
    await wait_both_halted(dut)

    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x1D, 0x0000) == 0x0080  # PE1 R5 SYNC
    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x19, 0x0000) == 0x7EFF  # PE1 R1 payload
    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x1C, 0x0000) == 0x4FFE  # PE1 R4 USB CRC16 residue


@cocotb.test()
async def test_04_prl_codec_manchester_crc32(dut):
    """Run Manchester + GF(2) CRC-32 loopback on real RTL and match Python zlib.crc32."""
    cocotb.start_soon(Clock(dut.clk, 16.67, unit="ns").start())
    await reset_dut(dut)

    tx_word = 0xA55A
    expected_crc32 = zlib.crc32(tx_word.to_bytes(2, "little")) & 0xFFFFFFFF

    tx = Program("man_tx")
    tx.cfg_pins(tx0=2, own_p=0x04)
    tx.pin_set(PinGroup.P_LO, 0x4, 0x0, oe=1)
    tx.cfg_baud(60_000_000, 10_000_000)
    tx.cfg_codec(line_code=LineCode.MANCHESTER, msb_first=False)
    tx.cfg_crc(width=32, poly=0x04C11DB7, init=0xFFFFFFFF, xor_out=0xFFFFFFFF, ref_in=True, ref_out=True)
    tx.wait_cyc(25)
    tx.nco_rst()
    tx.movi(R0, 0)
    tx.shift_tx(R0, 1, blk=True, crc=False)
    tx.movi(R0, tx_word)
    tx.shift_tx(R0, 16, blk=True, crc=True)
    tx.wait_tx_empty()
    tx.halt()

    rx = Program("man_rx")
    rx.cfg_baud(60_000_000, 10_000_000)
    rx.cfg_codec(line_code=LineCode.MANCHESTER, msb_first=False)
    rx.cfg_pins(rx0=2, own_p=0x00)
    rx.movi(R7, 0x0001)
    rx.csr_wr(R7, CSR.DPLL_CFG)
    rx.wait_cyc(25)
    rx.shift_rx(R5, 1, blk=True, crc=False, edge_start=True)
    rx.shift_rx(R4, 16, blk=True, crc=False)
    rx.halt()

    await load_program_spi(dut, 0, tx.assemble())
    await load_program_spi(dut, 1, rx.assemble())
    await spi_xfer_48(dut, CMD_CTRL_WR, 0x00, 0x00, 0x0003)
    await wait_both_halted(dut)

    crc_lo = await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x20, 0x0000)
    crc_hi = await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x21, 0x0000)
    assert (crc_lo | (crc_hi << 16)) == expected_crc32
    assert await spi_xfer_48(dut, CMD_DBG_RD, 0x00, 0x1C, 0x0000) == tx_word  # PE1 R4
