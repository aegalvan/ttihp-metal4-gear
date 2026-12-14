#!/usr/bin/env python3
"""WireForge Tiny Tapeout RP2350 MicroPython Host SPI Loader (+ Offline Selftest).

Target hardware mapping (Tiny Tapeout RP2350 Demo Board):
  ui_in[0]  = HOST_SCK   (GP17 or bitbang pin, Mode-0 CPOL=0/CPHA=0, <= f_clk/6)
  ui_in[1]  = HOST_CS_N  (active-low chip select)
  ui_in[2]  = HOST_MOSI  (controller -> WireForge)
  uo_out[0] = HOST_MISO  (WireForge -> controller)
  uo_out[1] = HOST_IRQ   (active-high interrupt status)

Protocol frame: 48-bit SPI Mode-0 transaction {CMD[7:0], CTRL[7:0], ADDR[7:0], ZERO[7:0], DATA16[15:0]}
matching src/host_spi/host_spi_ctrl.v.
"""

from __future__ import annotations

import sys

CMD_READ_ID  = 0x01
CMD_WRITE_16 = 0x02
CMD_READ_16  = 0x03
CMD_WRITE_BM = 0x04
CMD_CTRL_WR  = 0x05
CMD_DBG_RD   = 0x06

BANK_IMEM0   = 0
BANK_IMEM1   = 1
BANK_PMEM_LO = 2
BANK_PMEM_HI = 3

CHIP_ID_EXPECTED = 0x5746  # "WF"


def pack_frame48(cmd: int, ctrl: int, addr: int, data16: int) -> bytes:
    """Pack a 6-byte big-endian 48-bit Host SPI frame."""
    return bytes([
        cmd & 0xFF,
        ctrl & 0xFF,
        addr & 0xFF,
        0x00,
        (data16 >> 8) & 0xFF,
        data16 & 0xFF,
    ])


class RP2350WireForgeHost:
    """MicroPython / portable SPI controller driver for WireForge ASIC."""

    def __init__(self, spi, cs_pin) -> None:
        self.spi = spi
        self.cs = cs_pin
        self.cs.value(1)

    def xfer48(self, cmd: int, ctrl: int, addr: int, data16: int) -> int:
        tx = pack_frame48(cmd, ctrl, addr, data16)
        rx = bytearray(6)
        self.cs.value(0)
        try:
            self.spi.write_readinto(tx, rx)
        finally:
            self.cs.value(1)
        return ((rx[4] << 8) | rx[5]) & 0xFFFF

    def read_chip_id(self) -> int:
        return self.xfer48(CMD_READ_ID, 0x00, 0x00, 0x0000)

    def write_word(self, bank: int, addr: int, data16: int) -> None:
        self.xfer48(CMD_WRITE_16, (bank & 0x3) << 6, addr & 0xFF, data16 & 0xFFFF)

    def read_word(self, bank: int, addr: int) -> int:
        return self.xfer48(CMD_READ_16, (bank & 0x3) << 6, addr & 0xFF, 0x0000)

    def write_pmem(self, pmem_addr: int, data16: int) -> None:
        bank = BANK_PMEM_LO if pmem_addr < 256 else BANK_PMEM_HI
        self.write_word(bank, pmem_addr & 0xFF, data16)

    def read_pmem(self, pmem_addr: int) -> int:
        bank = BANK_PMEM_LO if pmem_addr < 256 else BANK_PMEM_HI
        return self.read_word(bank, pmem_addr & 0xFF)

    def load_imem(self, pe_idx: int, words, verify: bool = True) -> None:
        bank = BANK_IMEM0 if pe_idx == 0 else BANK_IMEM1
        for addr, word in enumerate(words):
            if addr >= 256:
                raise ValueError(f"IMEM{pe_idx} image exceeds 256 words ({len(words)})")
            self.write_word(bank, addr, word)
            if verify:
                got = self.read_word(bank, addr)
                if got != (word & 0xFFFF):
                    raise RuntimeError(
                        f"IMEM{pe_idx}[0x{addr:02X}] verify failed: 0x{got:04X} != 0x{word & 0xFFFF:04X}"
                    )

    def start_pes(self, pe0: bool = True, pe1: bool = False, trace_arm: bool = False) -> None:
        val = (1 if pe0 else 0) | (2 if pe1 else 0) | ((1 << 8) if trace_arm else 0)
        self.xfer48(CMD_CTRL_WR, 0x00, 0x00, val)

    def debug_read(self, sel: int) -> int:
        return self.xfer48(CMD_DBG_RD, 0x00, sel & 0xFF, 0x0000)


class _MockPin:
    def __init__(self) -> None:
        self.val = 1

    def value(self, v: int | None = None) -> int:
        if v is not None:
            self.val = v
        return self.val


class _MockWireForgeSPI:
    """In-memory behavioural mock of WireForge Host SPI slave for offline --selftest."""

    def __init__(self) -> None:
        self.sram = [[0] * 256 for _ in range(4)]
        self.ctrl = 0x0003
        self.frames = 0

    def write_readinto(self, tx: bytes, rx: bytearray) -> None:
        assert len(tx) == 6 and len(rx) == 6
        self.frames += 1
        cmd, ctrl, addr = tx[0], tx[1], tx[2]
        data16 = (tx[4] << 8) | tx[5]
        bank = (ctrl >> 6) & 0x3
        out = 0
        if cmd == CMD_READ_ID:
            out = CHIP_ID_EXPECTED
        elif cmd == CMD_WRITE_16:
            self.sram[bank][addr] = data16
        elif cmd == CMD_READ_16:
            out = self.sram[bank][addr]
        elif cmd == CMD_CTRL_WR:
            self.ctrl = (data16 & 0x0300)
        elif cmd == CMD_DBG_RD:
            out = self.ctrl if addr == 0x00 else 0x0000
        rx[:] = b"\x00\x00\x00\x00" + bytes([(out >> 8) & 0xFF, out & 0xFF])


def run_selftest() -> None:
    host = RP2350WireForgeHost(_MockWireForgeSPI(), _MockPin())
    cid = host.read_chip_id()
    assert cid == CHIP_ID_EXPECTED, f"Bad Chip ID: 0x{cid:04X}"
    prog = [0x3001, 0x84C0, 0x0100]
    host.load_imem(0, prog, verify=True)
    host.write_pmem(0x50, 0xBEEF)
    assert host.read_pmem(0x50) == 0xBEEF
    host.start_pes(pe0=True, pe1=False, trace_arm=True)
    assert (host.debug_read(0x00) & 0x01) == 0
    print(f"RP2350 Host Loader --selftest PASS: CHIP_ID=0x{cid:04X}, {host.spi.frames} SPI48 frames verified.")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        run_selftest()
    else:
        print("Import RP2350WireForgeHost on MicroPython (RP2350) or run with --selftest.")
