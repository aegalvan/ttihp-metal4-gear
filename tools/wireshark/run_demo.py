#!/usr/bin/env python3
"""1-Key Live Demo Controller for Metal Gear UAV + Wireshark Demo.

Hot-swaps UAV firmware onto the Digilent Zybo Z7-10 (or offline WireForgeSim)
over Host SPI while streaming CaptureRecords via UDP to Wireshark's extcap
listener (`--source udp:19450`) so Wireshark captures continuously with zero restarts.

Keys:
  [1] MAVLink v2 (UART 3 Mbps + HW X.25 CRC-16 + Inline MITM)
  [2] DroneCAN NodeStatus (CAN-FD BRS + HW CRC-17)
  [3] DShot600 (HW CRC-4) + Inverted 100kbaud SBUS (8E2)
  [m] Toggle MOD Payload mode
  [f] Toggle Fault Inject mode
  [p] Reset to Pass-Through mode
  [q] Quit
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
from typing import List, Optional

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
TOOLS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(TOOLS_DIR, ".."))
for _p in (SCRIPT_DIR, TOOLS_DIR, ROOT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from metal4_extcap import (  # noqa: E402
    DEFAULT_UDP_PORT,
    FW_DRONECAN,
    FW_DSHOT_SBUS,
    FW_MAVLINK,
    FW_NAMES,
    MODE_FAULT,
    MODE_MOD,
    MODE_NAMES,
    MODE_PASS,
    PMEM_CAP_RING,
    PMEM_CTRL_FW_ID,
    PMEM_CTRL_MODE,
    PMEM_CTRL_SEQ,
    CaptureRecord,
    decode_pmem_records,
    load_fw_image,
    run_fw_sim_burst,
)


def _poll_key_nonblocking() -> Optional[str]:
    """Read a single keypress without blocking (Windows msvcrt / POSIX termios)."""
    if os.name == "nt":
        import msvcrt

        if msvcrt.kbhit():
            ch = msvcrt.getwch()
            return ch.lower() if ch else None
        return None
    else:
        import select

        r, _, _ = select.select([sys.stdin], [], [], 0)
        if r:
            ch = sys.stdin.read(1)
            return ch.lower() if ch else None
        return None


class DemoBackend:
    """Unified hardware (Zybo Z7-10 Host SPI) / offline (WireForgeSim) runner."""

    def __init__(self, port: Optional[str], baud: int, sim: bool) -> None:
        self.sim = sim
        self._client = None
        self._tr = None
        self._loaded_fw = -1

        if not sim:
            if not port:
                raise ValueError("Provide --port COMx or --sim")
            from zybo_hil import SerialZyboTransport, ZyboHilClient

            self._tr = SerialZyboTransport(port, baud=baud)
            self._client = ZyboHilClient(self._tr)
            self._client.ping()

    def load_and_run(self, fw_id: int, mode: int) -> List[CaptureRecord]:
        if self.sim:
            return run_fw_sim_burst(fw_id, mode, pps_lock=True)

        assert self._client is not None
        img = load_fw_image(fw_id)
        self._client.reset_pulse()
        if fw_id != self._loaded_fw:
            self._client.load_program(0, img.pe0_words, verify=True)
            self._client.load_program(1, img.pe1_words, verify=True)
            self._loaded_fw = fw_id
        for addr, val in img.pmem_init.items():
            self._client.write_pmem_word(addr, val)
        self._client.write_pmem_word(PMEM_CTRL_MODE, mode)
        self._client.write_pmem_word(PMEM_CTRL_FW_ID, fw_id)
        self._client.write_pmem_word(PMEM_CTRL_SEQ, 0)
        self._client.start_pes(pe0=True, pe1=True, trace_arm=False)

        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            if (self._client.debug_read(0x00) & 0x3) == 0x3:
                break
            time.sleep(0.01)

        nrecs = self._client.read_pmem_word(PMEM_CTRL_SEQ)
        if nrecs == 0:
            return []
        pmem = [0] * 256
        pmem[PMEM_CTRL_SEQ] = nrecs
        for a in range(PMEM_CAP_RING, min(256, PMEM_CAP_RING + 128)):
            pmem[a] = self._client.read_pmem_word(a)
        return decode_pmem_records(pmem, fw_id=fw_id, mode=mode)

    def close(self) -> None:
        if self._tr is not None:
            self._tr.close()


def _banner(fw_id: int, mode: int, udp_host: str, udp_port: int, sim: bool) -> None:
    src = "SIM (WireForgeSim)" if sim else "ZYBO Z7-10 (Host SPI)"
    print(
        f"\r[{src}] FW=[{fw_id}:{FW_NAMES[fw_id]:<10s}] "
        f"MODE=[{MODE_NAMES[mode]:<12s}] UDP={udp_host}:{udp_port}  "
        "| Keys: [1]MAV [2]CAN [3]DS/SB [m]MOD [f]FLT [p]PASS [q]QUIT",
        end="",
        flush=True,
    )


def apply_key(key: str, fw_id: int, mode: int) -> tuple[int, int, bool]:
    """Process one controller key -> (new_fw_id, new_mode, should_quit)."""
    k = key.lower().strip()
    if k == "1":
        return FW_MAVLINK, mode, False
    if k == "2":
        return FW_DRONECAN, mode, False
    if k == "3":
        return FW_DSHOT_SBUS, mode, False
    if k == "m":
        return fw_id, (MODE_PASS if mode == MODE_MOD else MODE_MOD), False
    if k == "f":
        return fw_id, (MODE_PASS if mode == MODE_FAULT else MODE_FAULT), False
    if k == "p":
        return fw_id, MODE_PASS, False
    if k == "q":
        return fw_id, mode, True
    return fw_id, mode, False


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Metal Gear 1-Key UAV Demo Controller")
    parser.add_argument("--port", default=None, help="Zybo Z7-10 USB-UART COM port (e.g. COM9)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--sim", action="store_true", help="Run offline on WireForgeSim")
    parser.add_argument("--udp-host", default="127.0.0.1")
    parser.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    parser.add_argument("--rate", type=float, default=2.0, help="Burst rate in Hz")
    parser.add_argument(
        "--script",
        default=None,
        help="Non-interactive comma-separated key sequence, e.g. '1,m,f,2,3,q'",
    )
    args = parser.parse_args(argv)

    if not args.sim and not args.port:
        parser.error("Provide --port COMx or --sim")

    backend = DemoBackend(args.port, args.baud, args.sim)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    fw_id = FW_MAVLINK
    mode = MODE_PASS
    interval_s = 1.0 / max(0.5, args.rate)
    sent_bursts = 0
    sent_records = 0

    try:
        if args.script:
            keys = [k.strip() for k in args.script.split(",") if k.strip()]
            for k in keys:
                fw_id, mode, quit_flag = apply_key(k, fw_id, mode)
                if quit_flag:
                    break
                recs = backend.load_and_run(fw_id, mode)
                payload = json.dumps({"records": [r.to_json_dict() for r in recs]}).encode("utf-8")
                sock.sendto(payload, (args.udp_host, args.udp_port))
                sent_bursts += 1
                sent_records += len(recs)
            print(
                f"Demo script complete: {sent_bursts} bursts, {sent_records} records "
                f"sent to udp://{args.udp_host}:{args.udp_port}"
            )
            return 0

        print("Metal Gear UAV Live Demo Controller started. Press 'q' to quit.")
        _banner(fw_id, mode, args.udp_host, args.udp_port, args.sim)

        old_term = None
        if os.name != "nt":
            import termios
            import tty

            old_term = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        try:
            while True:
                k = _poll_key_nonblocking()
                if k is not None:
                    fw_id, mode, quit_flag = apply_key(k, fw_id, mode)
                    if quit_flag:
                        print("\nExiting demo controller.")
                        break
                    _banner(fw_id, mode, args.udp_host, args.udp_port, args.sim)

                recs = backend.load_and_run(fw_id, mode)
                if recs:
                    payload = json.dumps({"records": [r.to_json_dict() for r in recs]}).encode("utf-8")
                    sock.sendto(payload, (args.udp_host, args.udp_port))
                time.sleep(interval_s)
        finally:
            if old_term is not None:
                import termios

                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_term)
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        sock.close()
        backend.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
