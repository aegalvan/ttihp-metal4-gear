"""Phase 1 cocotb testbench verifying the 4x IHP SRAM shell and Host SPI bridge."""

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge

CMD_READ_ID  = 0x01
CMD_WRITE_16 = 0x02
CMD_READ_16  = 0x03
CMD_WRITE_BM = 0x04
CMD_SET_IRQ  = 0x05

CHIP_ID = 0x5746


async def spi_xfer_48(dut, cmd: int, ctrl: int, addr: int, data16: int, half_period_clks: int = 4) -> int:
    """Execute one 48-bit Host SPI Mode-0 frame at f_clk / (2 * half_period_clks)."""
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

    # Assert CS_N low with SCK low
    set_spi(0, 0, (tx_val >> 47) & 1)
    await ClockCycles(dut.clk, half_period_clks)

    rx_val = 0
    for bit_idx in range(47, -1, -1):
        mosi = (tx_val >> bit_idx) & 1
        set_spi(0, 0, mosi)
        await ClockCycles(dut.clk, half_period_clks)

        # Rising edge of SCK: DUT samples MOSI, master samples MISO
        set_spi(1, 0, mosi)
        miso = int(dut.uo_out.value) & 1
        rx_val = (rx_val << 1) | miso
        await ClockCycles(dut.clk, half_period_clks)

        # Falling edge of SCK: DUT shifts MISO
        set_spi(0, 0, mosi)
        await ClockCycles(dut.clk, half_period_clks)

    # Deassert CS_N
    set_spi(0, 1, 0)
    await ClockCycles(dut.clk, half_period_clks * 2)
    return rx_val & 0xFFFF


@cocotb.test()
async def test_phase1_4x_sram_shell(dut):
    """Verify reset safety, Chip ID readback, and 4-bank IHP SRAM read/write/bit-mask."""
    clock = Clock(dut.clk, 16.67, unit="ns")  # 60 MHz
    cocotb.start_soon(clock.start())

    dut.ena.value = 1
    dut.ui_in.value = 0x02  # HOST_CS_N = 1, SCK = 0, MOSI = 0
    dut.uio_in.value = 0x00
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)

    # 1. Reset safety checks
    assert int(dut.uio_oe.value) == 0x00, f"Expected uio_oe==0 during reset, got {dut.uio_oe.value}"
    assert int(dut.uio_out.value) == 0x00, f"Expected uio_out==0 during reset, got {dut.uio_out.value}"
    assert int(dut.uo_out.value) == 0x00, f"Expected uo_out==0 during reset, got {dut.uo_out.value}"

    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    assert int(dut.uio_oe.value) == 0x00

    # 2. Chip ID check
    chip_id = await spi_xfer_48(dut, CMD_READ_ID, 0x00, 0x00, 0x0000)
    assert chip_id == CHIP_ID, f"Expected CHIP_ID=0x{CHIP_ID:04X}, got 0x{chip_id:04X}"

    # 3. IRQ pulse check
    await spi_xfer_48(dut, CMD_SET_IRQ, 0x00, 0x00, 0x0001)
    assert (int(dut.uo_out.value) >> 1) & 1 == 1, "Expected HOST_IRQ == 1"
    await spi_xfer_48(dut, CMD_SET_IRQ, 0x00, 0x00, 0x0000)
    assert (int(dut.uo_out.value) >> 1) & 1 == 0, "Expected HOST_IRQ == 0"

    # 4. Write unique words to all 4 SRAM macros (imem0, imem1, pmem_lo, pmem_hi)
    test_vectors = [
        (0, 0x00, 0xCAFE),
        (0, 0xFF, 0x1234),
        (1, 0x01, 0xBEEF),
        (1, 0x7A, 0xA55A),
        (2, 0x10, 0xDEAD),
        (2, 0x88, 0x55AA),
        (3, 0x20, 0xF00D),
        (3, 0xFE, 0x9988),
    ]
    for bank, addr, val in test_vectors:
        await spi_xfer_48(dut, CMD_WRITE_16, bank << 6, addr, val)

    # Read back & verify zero cross-bank aliasing
    for bank, addr, expected in test_vectors:
        got = await spi_xfer_48(dut, CMD_READ_16, bank << 6, addr, 0x0000)
        assert got == expected, f"Bank {bank} addr 0x{addr:02X}: expected 0x{expected:04X}, got 0x{got:04X}"

    # 5. Byte-masked write verification (A_BM) on pmem_lo and imem1
    await spi_xfer_48(dut, CMD_WRITE_BM, (2 << 6) | 0x01, 0x10, 0x0077)  # low byte only -> 0xDE77
    got = await spi_xfer_48(dut, CMD_READ_16, 2 << 6, 0x10, 0x0000)
    assert got == 0xDE77, f"Byte-mask low failed: expected 0xDE77, got 0x{got:04X}"

    await spi_xfer_48(dut, CMD_WRITE_BM, (1 << 6) | 0x02, 0x01, 0x4200)  # high byte only -> 0x42EF
    got = await spi_xfer_48(dut, CMD_READ_16, 1 << 6, 0x01, 0x0000)
    assert got == 0x42EF, f"Byte-mask high failed: expected 0x42EF, got 0x{got:04X}"

    await RisingEdge(dut.clk)
    dut._log.info("Phase 1 4x IHP SRAM + Host SPI shell passed all checks!")
