#!/usr/bin/env python3
"""WireForge Zybo Z7-10 USB-UART Hardware-in-the-Loop (HIL) Host Runner."""

from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Dict, List, Optional

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
if SCRIPT_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

from wf_asm import Program, R0, R1  # noqa: E402
from wf_isa import CSR, PinGroup  # noqa: E402

# Host SPI Mode-0 48-bit commands (matching src/host_spi/host_spi_ctrl.v)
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


def pack_spi_frame(cmd: int, ctrl: int, addr: int, data16: int) -> int:
    """Pack a 48-bit Host SPI Mode-0 transaction frame."""
    return (
        ((cmd & 0xFF) << 40)
        | ((ctrl & 0xFF) << 32)
        | ((addr & 0xFF) << 24)
        | (data16 & 0xFFFF)
    )


def format_spi_cmd(cmd: int, ctrl: int, addr: int, data16: int) -> str:
    """Format the 12-hex-digit UART SPI line accepted by Vitis ps_app/main.c."""
    return f"SPI {pack_spi_frame(cmd, ctrl, addr, data16):012X}"


class MockZyboTransport:
    """Cycle-free dry-run mock mirroring Vitis main.c + tt_um_wireforge SPI registers."""

    def __init__(self) -> None:
        self.rst_n = 1
        self.imem0 = [0] * 256
        self.imem1 = [0] * 256
        self.pmem = [0] * 512
        self.ctrl_reg = 0
        self.tx_log: List[str] = []

    def exchange(self, line: str) -> str:
        line = line.strip()
        self.tx_log.append(line)
        if line == "PING":
            return "PONG WF-ZYBO"
        if line.startswith("RST "):
            self.rst_n = int(line.split()[1]) & 1
            return f"OK RST {self.rst_n}"
        if line == "STAT":
            return "OK IRQ=0 O=0x00"
        if line.startswith("SPI "):
            frame = int(line.split()[1], 16)
            cmd = (frame >> 40) & 0xFF
            ctrl = (frame >> 32) & 0xFF
            addr = (frame >> 24) & 0xFF
            wdata = frame & 0xFFFF
            bank = (ctrl >> 6) & 0x3
            rdata = 0
            if cmd == CMD_READ_ID:
                rdata = CHIP_ID_EXPECTED
            elif cmd == CMD_WRITE_16:
                if bank == BANK_IMEM0:
                    self.imem0[addr] = wdata
                elif bank == BANK_IMEM1:
                    self.imem1[addr] = wdata
                elif bank == BANK_PMEM_LO:
                    self.pmem[addr] = wdata
                else:
                    self.pmem[256 + addr] = wdata
            elif cmd == CMD_READ_16:
                if bank == BANK_IMEM0:
                    rdata = self.imem0[addr]
                elif bank == BANK_IMEM1:
                    rdata = self.imem1[addr]
                elif bank == BANK_PMEM_LO:
                    rdata = self.pmem[addr]
                else:
                    rdata = self.pmem[256 + addr]
            elif cmd == CMD_CTRL_WR:
                self.ctrl_reg = wdata
            elif cmd == CMD_DBG_RD:
                if addr == 0x00:
                    halted0 = 0 if (self.ctrl_reg & 0x01) else 1
                    halted1 = 0 if (self.ctrl_reg & 0x02) else 1
                    rdata = (halted1 << 1) | halted0
                elif addr == 0x10:
                    rdata = 0x1234
            return f"OK {rdata:012X}"
        return "ERR UNKNOWN_CMD"


class SerialZyboTransport:
    """Real USB-UART transport via pyserial to Zybo Z7-10 MIO48/49 UART1."""

    def __init__(self, port: str, baud: int = 115200, timeout: float = 2.0) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "pyserial is required for hardware runs: pip install pyserial"
            ) from exc
        self._ser = serial.Serial(port=port, baudrate=baud, timeout=timeout)
        time.sleep(0.05)
        self._ser.reset_input_buffer()

    def exchange(self, line: str) -> str:
        self._ser.write((line.strip() + "\n").encode("ascii"))
        reply = self._ser.readline().decode("ascii", errors="replace").strip()
        if not reply:
            raise TimeoutError(f"No UART response for command: {line}")
        return reply

    def close(self) -> None:
        self._ser.close()


class ZyboHilClient:
    """High-level WireForge HIL driver built atop 48-bit SPI-over-UART."""

    def __init__(self, transport) -> None:
        self.tr = transport

    def ping(self) -> str:
        resp = self.tr.exchange("PING")
        if resp != "PONG WF-ZYBO":
            raise RuntimeError(f"Unexpected PING reply: {resp}")
        return resp

    def reset_pulse(self) -> None:
        assert self.tr.exchange("RST 0") == "OK RST 0"
        assert self.tr.exchange("RST 1") == "OK RST 1"

    def spi_rw(self, cmd: int, ctrl: int, addr: int, data16: int) -> int:
        resp = self.tr.exchange(format_spi_cmd(cmd, ctrl, addr, data16))
        if not resp.startswith("OK "):
            raise RuntimeError(f"SPI error: {resp}")
        miso = int(resp.split()[1], 16)
        return miso & 0xFFFF

    def read_chip_id(self) -> int:
        return self.spi_rw(CMD_READ_ID, 0, 0, 0)

    def write_word(self, bank: int, addr: int, data16: int) -> None:
        self.spi_rw(CMD_WRITE_16, (bank & 0x3) << 6, addr & 0xFF, data16 & 0xFFFF)

    def read_word(self, bank: int, addr: int) -> int:
        return self.spi_rw(CMD_READ_16, (bank & 0x3) << 6, addr & 0xFF, 0)

    def load_program(self, pe_idx: int, words: List[int], verify: bool = True) -> None:
        bank = BANK_IMEM0 if pe_idx == 0 else BANK_IMEM1
        for addr, word in enumerate(words):
            self.write_word(bank, addr, word)
            if verify:
                got = self.read_word(bank, addr)
                if got != (word & 0xFFFF):
                    raise RuntimeError(
                        f"IMEM{pe_idx}[0x{addr:02X}] verify mismatch: wrote 0x{word:04X}, read 0x{got:04X}"
                    )

    def start_pes(self, pe0: bool = True, pe1: bool = False, trace_arm: bool = False) -> None:
        val = (1 if pe0 else 0) | (2 if pe1 else 0) | ((1 << 8) if trace_arm else 0)
        self.spi_rw(CMD_CTRL_WR, 0, 0, val)

    def debug_read(self, reg_sel: int) -> int:
        return self.spi_rw(CMD_DBG_RD, 0, reg_sel & 0xFF, 0)


def run_dry_run_selftest() -> None:
    """Assemble a tiny WireForge-16 program via wf_asm and verify all HIL SPI frames."""
    p = Program("zybo_selftest")
    (
        p.movi(R0, 0x1234)
        .movi(R1, 0x00FF)
        .csr_wr(R1, CSR.PIN_OWN_MASK)
        .pin_set(PinGroup.P_LO, mask4=0xF, val4=0x5, oe=1)
        .halt()
    )

    words = p.assemble()
    client = ZyboHilClient(MockZyboTransport())
    assert client.ping() == "PONG WF-ZYBO"
    client.reset_pulse()
    cid = client.read_chip_id()
    assert cid == CHIP_ID_EXPECTED, f"Bad chip ID: 0x{cid:04X}"
    client.load_program(0, words, verify=True)
    client.start_pes(pe0=True, pe1=False, trace_arm=True)
    status = client.debug_read(0x00)
    assert (status & 0x01) == 0, f"PE0 expected running, got status=0x{status:04X}"
    r0_val = client.debug_read(0x10)
    assert r0_val == 0x1234
    print(
        f"Zybo HIL --dry-run PASS: assembled {len(words)} words, "
        f"CHIP_ID=0x{cid:04X}, verified {len(client.tr.tx_log)} UART/SPI frames."
    )


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="WireForge Zybo Z7-10 HIL Runner")
    parser.add_argument("--dry-run", action="store_true", help="Run protocol/SPI packing self-test offline")
    parser.add_argument("--port", help="Serial port (e.g. COM4 or /dev/ttyUSB1)")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    args = parser.parse_args(argv)

    if args.dry_run:
        run_dry_run_selftest()
        return 0

    if not args.port:
        parser.error("Either --dry-run or --port <SERIAL_PORT> is required")

    tr = SerialZyboTransport(args.port, baud=args.baud)
    try:
        client = ZyboHilClient(tr)
        print("Ping:", client.ping())
        client.reset_pulse()
        cid = client.read_chip_id()
        print(f"WireForge CHIP_ID = 0x{cid:04X} (expected 0x{CHIP_ID_EXPECTED:04X})")
        if cid != CHIP_ID_EXPECTED:
            return 1
        print("Status:", tr.exchange("STAT"))
    finally:
        tr.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
