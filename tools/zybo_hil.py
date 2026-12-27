#!/usr/bin/env python3
"""Metal Gear Zybo Z7-10 USB-UART Hardware-in-the-Loop (HIL) Host Runner."""

from __future__ import annotations

import argparse
import os
import sys
import time
from typing import Dict, List, Optional

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
for _p in (SCRIPT_DIR, ROOT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import firmware as fw  # noqa: E402
from wf_asm import Program, R0, R1  # noqa: E402
from wf_isa import CSR, LineCode, PinGroup  # noqa: E402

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
    """Cycle-free dry-run mock mirroring Vitis main.c + tt_um_metal4_gear SPI registers."""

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
    """High-level Metal Gear HIL driver built atop 48-bit SPI-over-UART."""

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

    def read_pmem_word(self, pmem_addr: int) -> int:
        bank = BANK_PMEM_LO if pmem_addr < 256 else BANK_PMEM_HI
        return self.read_word(bank, pmem_addr & 0xFF)

    def write_pmem_word(self, pmem_addr: int, data16: int) -> None:
        bank = BANK_PMEM_LO if pmem_addr < 256 else BANK_PMEM_HI
        self.write_word(bank, pmem_addr & 0xFF, data16 & 0xFFFF)


DEMO_CHOICES = (
    "uart",
    "uart_err",
    "spi",
    "qspi",
    "i2c",
    "i3c",
    "i3c_err",
    "usb",
    "canfd",
    "eth10",
    "sniffer",
    "mitm",
)


def _build_mitm_target_tx_with_trig(target_byte: int = 0xA5, baud_hz: int = 3_000_000, clk_hz: int = 60_000_000) -> Program:
    """PE0 self-contained MITM helper: transmits UART `target_byte` on P[0], releases P[0], and fires TRIG[0]."""
    p = Program("mitm_tx_trig")
    p.cfg_baud(clk_hz, baud_hz)
    p.cfg_codec(line_code=LineCode.NRZ, msb_first=False)
    p.cfg_pins(tx0=0, own_p=0x01, own_o=0x00)
    p.pin_set(PinGroup.P_LO, 0x1, 0x1, oe=1)
    p.wait_cyc(24)
    p.nco_rst()
    frame10 = (1 << 9) | ((target_byte & 0xFF) << 1) | 0x000
    p.movi(R0, frame10).shift_tx(R0, 10, blk=True).wait_tx_empty()
    p.pin_set(PinGroup.P_LO, 0x1, 0x1, oe=0)  # Release bus (pull-up holds idle high)
    p.trig_set(0x1)
    p.movi(R0, target_byte & 0xFF).csr_wr(R0, CSR.HOST_MAILBOX)
    p.halt()
    return p


def build_demo_programs(demo: str) -> tuple[list[int], list[int]]:
    """Build dual-PE IMEM images for the named protocol demo."""
    if demo == "uart":
        return (
            fw.build_uart_tx(msg=b"WF").assemble(),
            fw.build_uart_rx(nbytes=2).assemble(),
        )
    if demo == "uart_err":
        return (
            fw.build_uart_tx(msg=b"E", inject_framing_err=True).assemble(),
            fw.build_uart_rx(nbytes=1).assemble(),
        )
    if demo == "spi":
        return (
            fw.build_spi_controller(mode=0, tx_bytes=[0xA5, 0x3C], half_cyc=8).assemble(),
            fw.build_spi_target(mode=0, tx_bytes=[0x5A, 0xC3]).assemble(),
        )
    if demo == "qspi":
        return (
            fw.build_qspi_controller(tx_nibbles=[0xA, 0x5, 0xC, 0x3], half_cyc=8).assemble(),
            fw.build_qspi_target(n_nibbles=4, pmem_base=0x20).assemble(),
        )
    if demo == "i2c":
        return (
            fw.build_i2c_controller(addr7=0x52, data_byte=0xA5, half_cyc=12).assemble(),
            fw.build_i2c_target(own_addr7=0x52, stretch_cyc=32, pmem_base=0x22).assemble(),
        )
    if demo == "usb":
        return (
            fw.build_usb_fs_host_tx(addr7=0x15, endp4=0x2, payload=b"\xFF\x7E").assemble(),
            fw.build_usb_fs_device_rx().assemble(),
        )
    if demo == "canfd":
        tx_prog, _ = fw.build_can_fd_tx(
            arb_id11=0x123, payload=b"\xA5\x5A", arb_div=120, data_div=30, crc_mode=17
        )
        return (
            tx_prog.assemble(),
            fw.build_can_fd_contender(arb_id11=0x127, arb_div=120).assemble(),
        )
    if demo == "sniffer":
        return (
            fw.build_sniffer_target_tx().assemble(),
            fw.build_sniffer_trigger_pe(pmem_word_base=0x80).assemble(),
        )
    if demo == "i3c":
        return (
            fw.build_i3c_controller(
                dyn_addr7=0x2A, data_bytes=(0xA5, 0x5B), half_cyc_od=64, half_cyc_pp=8
            ).assemble(),
            fw.build_i3c_target(dyn_addr7=0x2A, num_bytes=2, pmem_base=0x34).assemble(),
        )
    if demo == "i3c_err":
        return (
            fw.build_i3c_controller(
                dyn_addr7=0x2A, data_bytes=(0xA5, 0x5B), half_cyc_od=64, half_cyc_pp=8, corrupt_tbit_idx=1
            ).assemble(),
            fw.build_i3c_target(dyn_addr7=0x2A, num_bytes=2, pmem_base=0x34).assemble(),
        )
    if demo == "mitm":
        return (
            _build_mitm_target_tx_with_trig(0xA5).assemble(),
            fw.build_mitm_injector_pe(glitch_delay_cyc=16, glitch_width_cyc=20).assemble(),
        )
    if demo == "eth10":
        _, words = fw.build_eth_frame_words()
        return (
            fw.build_eth_10base_t_tx(num_words=len(words)).assemble(),
            fw.build_eth_10base_t_rx(num_words=len(words), pmem_base=0x70).assemble(),
        )
    raise ValueError(f"Unknown demo '{demo}'")


def run_demo(client: ZyboHilClient, demo: str, timeout_s: float = 2.0) -> Dict[str, object]:
    """Reset chip, bootload dual-PE demo over Host SPI, wait for halt, and read results."""
    w0, w1 = build_demo_programs(demo)
    client.reset_pulse()
    cid = client.read_chip_id()
    if cid != CHIP_ID_EXPECTED:
        raise RuntimeError(f"Unexpected CHIP_ID=0x{cid:04X}")

    client.load_program(0, w0, verify=True)
    client.load_program(1, w1, verify=True)
    if demo == "eth10":
        _, eth_words = fw.build_eth_frame_words()
        for i, word in enumerate(eth_words):
            client.write_pmem_word(0x50 + i, word)
    client.start_pes(pe0=True, pe1=True, trace_arm=False)

    deadline = time.monotonic() + timeout_s
    st = client.debug_read(0x00)
    while (st & 0x3) != 0x3:
        if time.monotonic() >= deadline:
            pc = client.debug_read(0x01)
            raise TimeoutError(f"Demo '{demo}' timed out waiting for halt (st=0x{st:04X}, pc=0x{pc:04X})")
        time.sleep(0.01)
        st = client.debug_read(0x00)

    mbox0 = client.debug_read(0x02)
    mbox1 = client.debug_read(0x03)
    res: Dict[str, object] = {
        "demo": demo,
        "imem0_words": len(w0),
        "imem1_words": len(w1),
        "status": f"0x{st:04X}",
        "pe0_mailbox": f"0x{mbox0:04X}",
        "pe1_mailbox": f"0x{mbox1:04X}",
    }
    if demo == "uart":
        res["rx_bytes"] = [chr(client.read_pmem_word(i) & 0xFF) for i in range(2)]
    elif demo == "uart_err":
        res["rx_word"] = hex(client.read_pmem_word(0))
    elif demo == "spi":
        res["ctrl_rx"] = [hex(client.read_pmem_word(i)) for i in range(2)]
        res["targ_rx"] = [hex(client.read_pmem_word(0x10 + i)) for i in range(2)]
    elif demo == "qspi":
        res["qspi_nibbles"] = [hex(client.read_pmem_word(0x20 + i)) for i in range(4)]
    elif demo == "i2c":
        res["targ_pmem"] = hex(client.read_pmem_word(0x22))
    elif demo == "usb":
        res["tx_crc5"] = hex(client.read_pmem_word(0x30))
        res["tx_crc16"] = hex(client.read_pmem_word(0x31))
        res["ack_pid"] = hex(client.read_pmem_word(0x32))
        res["rx_data16"] = hex(client.read_pmem_word(0x37))
    elif demo == "canfd":
        crc_lo = client.read_pmem_word(0x40)
        crc_hi = client.read_pmem_word(0x41)
        res["hw_crc17"] = hex(crc_lo | (crc_hi << 16))
    elif demo == "sniffer":
        wr_off = client.debug_read(0x04)
        res["trace_words"] = wr_off
        res["rle_events"] = [
            (f"+{(w >> 8) & 0xFF}", f"P=0x{w & 0xFF:02X}")
            for w in (client.read_pmem_word(0x80 + i) for i in range(min(wr_off, 8)))
        ]
    elif demo in ("i3c", "i3c_err"):
        res["targ_pmem"] = [hex(client.read_pmem_word(0x34 + i)) for i in range(2)]
    elif demo == "eth10":
        frame, eth_words = fw.build_eth_frame_words()
        rx_words = [client.read_pmem_word(0x70 + i) for i in range(len(eth_words))]
        wire_fcs = client.read_pmem_word(0x80) | (client.read_pmem_word(0x81) << 16)
        calc_crc = client.read_pmem_word(0x82) | (client.read_pmem_word(0x83) << 16)
        exp_fcs = fw.eth_fcs32(frame)
        res["rx_match"] = rx_words == eth_words
        res["wire_fcs"] = f"0x{wire_fcs:08X}"
        res["calc_crc"] = f"0x{calc_crc:08X}"
        res["exp_fcs"] = f"0x{exp_fcs:08X}"
        res["nlp_count"] = client.read_pmem_word(0x8E)
    return res


def run_dry_run_selftest() -> None:
    """Assemble tiny + all Phase 3 demos via wf_asm/firmware and verify HIL SPI frames."""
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

    for demo in DEMO_CHOICES:
        w0, w1 = build_demo_programs(demo)
        assert len(w0) <= 256 and len(w1) <= 256, f"Demo '{demo}' exceeds 256 words"
        client.load_program(0, w0, verify=True)
        client.load_program(1, w1, verify=True)

    print(
        f"Zybo HIL --dry-run PASS: assembled {len(words)} words + {len(DEMO_CHOICES)} protocol demos, "
        f"CHIP_ID=0x{cid:04X}, verified {len(client.tr.tx_log)} UART/SPI frames."
    )


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Metal Gear Zybo Z7-10 HIL Runner")
    parser.add_argument("--dry-run", action="store_true", help="Run protocol/SPI packing self-test offline")
    parser.add_argument("--port", help="Serial port (e.g. COM9 or /dev/ttyUSB1)")
    parser.add_argument("--baud", type=int, default=115200, help="UART baud rate (default: 115200)")
    parser.add_argument("--demo", choices=DEMO_CHOICES, help="Load and execute a Phase 3 dual-PE demo on Zybo")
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
        if args.demo:
            info = run_demo(client, args.demo)
            print(f"Demo {args.demo} result:", info)
        else:
            client.reset_pulse()
            cid = client.read_chip_id()
            print(f"Metal Gear CHIP_ID = 0x{cid:04X} (expected 0x{CHIP_ID_EXPECTED:04X})")
            if cid != CHIP_ID_EXPECTED:
                return 1
            print("Status:", tr.exchange("STAT"))
    finally:
        tr.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
