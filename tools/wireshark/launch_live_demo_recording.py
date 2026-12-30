#!/usr/bin/env python3
"""Option 1: Choreographed 2-Minute Live UAV Demo Launcher (Snipping Tool Ready).

Opens and tiles three windows cleanly across your primary monitor:
  - Top-left    (56% x 60%): Wireshark live-capturing `metal4_gear` (udp:19450)
  - Bottom-left (56% x 40%): PowerShell stage monitor & hardware readout
  - Right       (44% x 100%): Saleae Logic 2 (16 MS/s, active channels only,
                              auto-zoomed digital trigger + live analyzers)

Then waits for you to press Win + Shift + R (Snipping Tool) -> Start -> ENTER,
and steps through the full 2:00 live Zybo Z7-10 + Saleae MCP + Wireshark demo.
"""

from __future__ import annotations

import argparse
import ctypes
import ctypes.wintypes as wt
import json
import os
import socket
import struct
import subprocess
import sys
import time
from typing import Dict, List, Optional, Sequence, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
TOOLS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(TOOLS_DIR, ".."))

for _p in (SCRIPT_DIR, TOOLS_DIR, ROOT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from metal4_extcap import (  # noqa: E402
    DEFAULT_UDP_PORT,
    FLAG_CRC_OK,
    FLAG_FAULT,
    FLAG_MOD,
    FW_DRONECAN,
    FW_DSHOT_SBUS,
    FW_MAVLINK,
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

WIRESHARK_EXE = r"C:\Program Files\Wireshark\Wireshark.exe"
LOGIC_EXE = r"C:\Program Files\Logic\Logic.exe"
DEFAULT_SAMPLE_RATE = 16_000_000

CHANNEL_NAMES = {
    0: "JC0 P[0] MAV/CAN/DShot",
    1: "JC1 P[1] MAVLink MITM",
    2: "JC2 P[2] SBUS Inv 8E2",
}


def stage_analyzers(fw_id: int) -> List[Dict[str, object]]:
    """Return properly-typed Saleae MCP AnalyzerSettingValue configs per stage."""
    if fw_id == FW_MAVLINK:
        return [
            {
                "analyzerName": "Async Serial",
                "analyzerLabel": "P[0] MAVLink ORIG 3Mbps",
                "settings": {
                    "Input Channel": {"numberValue": 0},
                    "Bit Rate (Bits/s)": {"numberValue": 3000000},
                    "Stop Bits": {"stringValue": "2 Stop Bits"},
                },
            },
            {
                "analyzerName": "Async Serial",
                "analyzerLabel": "P[1] MAVLink MITM 3Mbps",
                "settings": {
                    "Input Channel": {"numberValue": 1},
                    "Bit Rate (Bits/s)": {"numberValue": 3000000},
                    "Stop Bits": {"stringValue": "2 Stop Bits"},
                },
            },
        ]
    if fw_id == FW_DRONECAN:
        return [
            {
                "analyzerName": "CAN",
                "analyzerLabel": "P[0] DroneCAN FD 500k->2M",
                "settings": {
                    "CAN": {"numberValue": 0},
                    "Bit Rate (Bits/s)": {"numberValue": 500000},
                    "Inverted (CAN High)": {"boolValue": False},
                },
            },
        ]
    return [
        {
            "analyzerName": "Async Serial",
            "analyzerLabel": "P[2] SBUS Inv 8E2 100k",
            "settings": {
                "Input Channel": {"numberValue": 2},
                "Bit Rate (Bits/s)": {"numberValue": 100000},
                "Stop Bits": {"stringValue": "2 Stop Bits"},
                "Parity Bit": {"stringValue": "Even Parity Bit"},
                "Signal inversion": {"stringValue": "Inverted"},
            },
        },
    ]


def stage_trigger_cfg(fw_id: int) -> Dict[str, object]:
    """Tight triggered capture window so Logic 2 auto-zooms directly onto the burst."""
    if fw_id == FW_MAVLINK:
        return {
            "digitalCaptureMode": {
                "triggerChannelIndex": 0,
                "triggerType": 2,  # falling edge (STX start bit)
                "afterTriggerSeconds": 0.0006,
                "trimDataSeconds": 0.0007,
            }
        }
    if fw_id == FW_DRONECAN:
        return {
            "digitalCaptureMode": {
                "triggerChannelIndex": 0,
                "triggerType": 2,  # falling edge (CAN SOF)
                "afterTriggerSeconds": 0.00018,
                "trimDataSeconds": 0.00022,
            }
        }
    return {
        "digitalCaptureMode": {
            "triggerChannelIndex": 0,
            "triggerType": 1,  # rising edge (DShot600 bit 0)
            "afterTriggerSeconds": 0.0040,
            "trimDataSeconds": 0.0042,
        }
    }


# ---------------------------------------------------------------------------
# Saleae Logic 2 MCP client (16 MS/s, active channels only, triggered zoom)
# ---------------------------------------------------------------------------

class SaleaeLiveViewer:
    def __init__(self, url: str = "http://127.0.0.1:10530/mcp") -> None:
        self.url = url
        self.headers = {
            "Accept": "application/json, text/event-stream",
            "Content-Type": "application/json",
        }
        self._id = 1
        self.device_id: Optional[str] = None
        self.active_cap_id: Optional[int] = None
        self.active_triggered = False
        self.available = False

    def connect(self) -> bool:
        try:
            devs = self._call("get_devices", {"includeSimulationDevices": False}).get("devices", [])
            if devs:
                self.device_id = devs[0]["deviceId"]
                self.available = True
                return True
        except Exception:
            pass
        return False

    def _call(self, name: str, args: Dict[str, object], timeout: float = 15.0) -> Dict[str, object]:
        import httpx
        self._id += 1
        r = httpx.post(
            self.url,
            headers=self.headers,
            json={
                "jsonrpc": "2.0",
                "id": self._id,
                "method": "tools/call",
                "params": {"name": name, "arguments": args},
            },
            timeout=timeout,
        )
        r.raise_for_status()
        data = r.json()
        if "error" in data or data.get("result", {}).get("isError"):
            raise RuntimeError(f"Saleae MCP {name}: {data}")
        res = data["result"]
        if "structuredContent" in res:
            return res["structuredContent"]
        content = res.get("content", [])
        return json.loads(content[0]["text"]) if content and content[0].get("text") else {}

    def start_visible_capture(
        self,
        chs: List[int],
        rate: int = DEFAULT_SAMPLE_RATE,
        trig_cfg: Optional[Dict[str, object]] = None,
    ) -> Optional[int]:
        if not self.available or not self.device_id:
            return None
        self.close_previous()
        self.active_triggered = False

        if trig_cfg:
            try:
                cap = self._call("start_capture", {
                    "deviceId": self.device_id,
                    "logicDeviceConfiguration": {
                        "logicChannels": {"digitalChannels": chs},
                        "digitalSampleRate": rate,
                    },
                    "captureConfiguration": trig_cfg,
                })
                self.active_cap_id = cap.get("captureId")
                self.active_triggered = True
                return self.active_cap_id
            except Exception as exc:
                print(f"  [Saleae] Triggered zoom unavailable ({exc}); falling back to trimmed manual.", flush=True)

        try:
            cap = self._call("start_capture", {
                "deviceId": self.device_id,
                "logicDeviceConfiguration": {
                    "logicChannels": {"digitalChannels": chs},
                    "digitalSampleRate": rate,
                },
                "captureConfiguration": {"manualCaptureMode": {"trimDataSeconds": 0.01}},
            })
            self.active_cap_id = cap.get("captureId")
            return self.active_cap_id
        except Exception:
            self.active_cap_id = None
            return None

    def finish_visible_capture(self, analyzers: Optional[List[Dict[str, object]]] = None) -> None:
        """Finish capture (wait trigger or stop), attach analyzers, and leave tab open."""
        if not self.available or self.active_cap_id is None:
            return
        cid = self.active_cap_id
        if self.active_triggered:
            try:
                self._call("wait_capture", {"captureId": cid}, timeout=6.0)
            except Exception:
                try:
                    self._call("stop_capture", {"captureId": cid})
                except Exception:
                    pass
        else:
            try:
                self._call("stop_capture", {"captureId": cid})
            except Exception:
                pass

        for anz in analyzers or []:
            try:
                self._call("add_analyzer", {"captureId": cid, **anz})
            except Exception as exc:
                print(f"  [Saleae] Analyzer {anz.get('analyzerLabel')} skipped: {exc}", flush=True)

    def close_previous(self) -> None:
        if not self.available or self.active_cap_id is None:
            return
        try:
            self._call("close_capture", {"captureId": self.active_cap_id})
        except Exception:
            pass
        self.active_cap_id = None
        self.active_triggered = False


# ---------------------------------------------------------------------------
# Win32 DPI-Aware Window Tiler
# ---------------------------------------------------------------------------

def _get_work_area() -> Tuple[int, int, int, int]:
    user32 = ctypes.windll.user32
    try:
        user32.SetProcessDPIAware()
    except Exception:
        pass
    rect = wt.RECT()
    if user32.SystemParametersInfoW(0x0030, 0, ctypes.byref(rect), 0):
        return rect.left, rect.top, rect.right - rect.left, rect.bottom - rect.top
    return 0, 0, user32.GetSystemMetrics(0), user32.GetSystemMetrics(1)


def _find_windows_matching(substrings: Sequence[str]) -> List[Tuple[int, str]]:
    user32 = ctypes.windll.user32
    matches: List[Tuple[int, str]] = []
    WNDENUMPROC = ctypes.WINFUNCTYPE(wt.BOOL, wt.HWND, wt.LPARAM)

    def _cb(hwnd, _lparam):
        if not user32.IsWindowVisible(hwnd):
            return True
        length = user32.GetWindowTextLengthW(hwnd)
        if length <= 0:
            return True
        buf = ctypes.create_unicode_buffer(length + 1)
        user32.GetWindowTextW(hwnd, buf, length + 1)
        title = buf.value
        low = title.lower()
        if any(s.lower() in low for s in substrings):
            matches.append((hwnd, title))
        return True

    user32.EnumWindows(WNDENUMPROC(_cb), 0)
    return matches


def _move_window(hwnd: int, x: int, y: int, w: int, h: int) -> None:
    user32 = ctypes.windll.user32
    SW_RESTORE = 9
    SWP_SHOWWINDOW = 0x0040
    user32.ShowWindow(hwnd, SW_RESTORE)
    user32.SetWindowPos(hwnd, 0, x, y, w, h, SWP_SHOWWINDOW)


def tile_demo_windows(udp_port: int, saleae: SaleaeLiveViewer) -> None:
    if os.name != "nt":
        return

    if not saleae.connect() and os.path.exists(LOGIC_EXE):
        print("Launching Saleae Logic 2...", flush=True)
        subprocess.Popen([LOGIC_EXE], close_fds=True)
        for _ in range(25):
            time.sleep(0.5)
            if saleae.connect():
                break

    if os.path.exists(WIRESHARK_EXE):
        print(f"Launching Wireshark capturing metal4_gear (udp:{udp_port})...", flush=True)
        ws_env = os.environ.copy()
        ws_env["METAL4_EXTCAP_SOURCE"] = f"udp:{udp_port}"
        subprocess.Popen(
            [WIRESHARK_EXE, "-k", "-i", "metal4_gear", "-Y", "udp.port == 14550 || canfd || metal4_uav"],
            env=ws_env,
            close_fds=True,
        )
        time.sleep(3.5)

    ax, ay, aw, ah = _get_work_area()
    left_w = int(aw * 0.56)
    right_w = aw - left_w
    ws_h = int(ah * 0.60)
    ps_h = ah - ws_h

    ws_wins = _find_windows_matching(["wireshark"])
    if ws_wins:
        _move_window(ws_wins[0][0], ax, ay, left_w, ws_h)

    lg_wins = _find_windows_matching(["logic"])
    lg_wins = [w for w in lg_wins if "visual studio" not in w[1].lower() and "antigravity" not in w[1].lower()]
    if lg_wins:
        _move_window(lg_wins[0][0], ax + left_w, ay, right_w, ah)

    kernel32 = ctypes.windll.kernel32
    con_hwnd = kernel32.GetConsoleWindow()
    if con_hwnd:
        _move_window(con_hwnd, ax, ay + ws_h, left_w, ps_h)
    else:
        ps_wins = _find_windows_matching(["metal gear 2-minute", "powershell"])
        if ps_wins:
            _move_window(ps_wins[0][0], ax, ay + ws_h, left_w, ps_h)


# ---------------------------------------------------------------------------
# Hardware / Sim Execution Helpers
# ---------------------------------------------------------------------------

class DemoRunner:
    def __init__(self, port: Optional[str], baud: int, sim: bool) -> None:
        self.sim = sim
        self._tr = None
        self._client = None
        self._loaded_fw = -1
        if not sim:
            from zybo_hil import CHIP_ID_EXPECTED, SerialZyboTransport, ZyboHilClient
            self._tr = SerialZyboTransport(port, baud=baud, timeout=2.0)
            self._client = ZyboHilClient(self._tr)
            ping = self._client.ping()
            self._client.reset_pulse()
            cid = self._client.read_chip_id()
            if cid != CHIP_ID_EXPECTED:
                raise RuntimeError(f"Unexpected CHIP_ID=0x{cid:04X}")
            print(f"Zybo Z7-10 READY on {port}: {ping}, CHIP_ID=0x{cid:04X}", flush=True)

    def prepare_fw(self, fw_id: int, mode: int) -> None:
        """Reset & pre-load IMEM/PMEM BEFORE arming Saleae trigger (avoids spurious edges)."""
        if self.sim:
            return
        assert self._client is not None
        img = load_fw_image(fw_id)
        self._client.reset_pulse()
        if fw_id != self._loaded_fw:
            self._client.load_program(0, img.pe0_words, verify=True)
            self._client.load_program(1, img.pe1_words, verify=True)
            self._loaded_fw = fw_id
        for a, v in img.pmem_init.items():
            self._client.write_pmem_word(a, v)
        self._client.write_pmem_word(PMEM_CTRL_MODE, mode)
        self._client.write_pmem_word(PMEM_CTRL_FW_ID, fw_id)
        self._client.write_pmem_word(PMEM_CTRL_SEQ, 0)

    def start_and_read(self, fw_id: int, mode: int) -> List[CaptureRecord]:
        if self.sim:
            return run_fw_sim_burst(fw_id, mode, pps_lock=True)
        assert self._client is not None
        self._client.start_pes(pe0=True, pe1=True, trace_arm=False)
        t0 = time.monotonic()
        st = self._client.debug_read(0x00)
        while (st & 0x3) != 0x3 and time.monotonic() - t0 < 1.5:
            time.sleep(0.01)
            st = self._client.debug_read(0x00)
        nrecs = self._client.read_pmem_word(PMEM_CTRL_SEQ)
        pmem = [0] * 256
        pmem[PMEM_CTRL_SEQ] = nrecs
        for a in range(PMEM_CAP_RING, PMEM_CAP_RING + 100):
            pmem[a] = self._client.read_pmem_word(a)
        return decode_pmem_records(pmem, fw_id=fw_id, mode=mode)

    def run_burst(self, fw_id: int, mode: int) -> List[CaptureRecord]:
        self.prepare_fw(fw_id, mode)
        return self.start_and_read(fw_id, mode)

    def close(self) -> None:
        if self._tr is not None:
            self._tr.close()


def format_record_summary(recs: List[CaptureRecord]) -> str:
    if not recs:
        return "(no records)"
    r = recs[0]
    if r.proto == 1 and len(recs) >= 2:
        att = recs[1]
        roll, pitch = struct.unpack("<ff", att.payload[14:22])
        crc_s = "CRC=OK" if (att.flags & FLAG_CRC_OK) else "CRC=BAD"
        mod_s = " [MOD]" if (att.flags & FLAG_MOD) else (" [FAULT]" if (att.flags & FLAG_FAULT) else "")
        return f"HB(21B) + ATT(40B) roll={roll:+.4f} pitch={pitch:+.4f} {crc_s}{mod_s}"
    if r.proto == 2:
        crc_s = "CRC17=OK" if (r.flags & FLAG_CRC_OK) else "CRC17=BAD"
        return f"CAN-FD ID=0x{r.can_id:08X} byte4=0x{r.payload[4]:02X} tail=0x{r.payload[7]:02X} {crc_s} (0x{r.extra:05X})"
    if r.proto == 3 and len(recs) >= 2:
        w = int.from_bytes(r.payload, "big")
        thr, crc_rx = (w >> 5) & 0x7FF, w & 0xF
        crc_s = "CRC4=OK" if (r.flags & FLAG_CRC_OK) else "CRC4=ERR"
        sb = recs[1]
        fs = " FAILSAFE" if (sb.payload[23] & 0x08) else ""
        return f"DShot600 thr={thr} ({thr/2047*100:.1f}%) crc=0x{crc_rx:X} {crc_s} | SBUS 25B par_err={sb.meta16}{fs}"
    return f"proto={r.proto} len={len(r.payload)}"


def _fmt_clock(sec: float) -> str:
    s = max(0, int(sec))
    return f"{s // 60:02d}:{s % 60:02d}"


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Metal Gear 2-Minute Live Demo Choreographer (Option 1)")
    parser.add_argument("--port", default="COM9")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    parser.add_argument("--saleae-url", default="http://127.0.0.1:10530/mcp")
    parser.add_argument("--sample-rate", type=int, default=DEFAULT_SAMPLE_RATE, help="Saleae digital sample rate (default: 16000000)")
    parser.add_argument("--sim", action="store_true", help="Run offline on WireForgeSim")
    parser.add_argument("--no-gui", action="store_true", help="Skip launching/tiling Wireshark & Logic 2")
    parser.add_argument("--auto-start", action="store_true", help="Do not wait for ENTER before starting")
    parser.add_argument("--fast-test", action="store_true", help="Run 1 burst per stage quickly for smoke test")
    args = parser.parse_args(argv)

    saleae = SaleaeLiveViewer(args.saleae_url)
    if not args.no_gui:
        tile_demo_windows(args.udp_port, saleae)
    else:
        saleae.connect()

    runner = DemoRunner(args.port, args.baud, args.sim)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    stages = [
        ("MAVLink v2 — PASS_THROUGH (Baseline)", 20, [0, 1], [(FW_MAVLINK, MODE_PASS)]),
        ("MAVLink v2 — Inline MITM MOD_PAYLOAD (Spoof Roll/Pitch + Valid HW CRC-16)", 25, [0, 1], [(FW_MAVLINK, MODE_MOD)]),
        ("MAVLink v2 — Inline MITM FAULT_INJECT (Corrupted CRC-16, XOR 0x00FF)", 20, [0, 1], [(FW_MAVLINK, MODE_FAULT)]),
        ("DroneCAN NodeStatus — CAN-FD BRS (500k -> 2M, HW CRC-17 Cycle)", 30, [0], [
            (FW_DRONECAN, MODE_PASS), (FW_DRONECAN, MODE_MOD), (FW_DRONECAN, MODE_FAULT),
        ]),
        ("DShot600 (HW CRC-4) + Inverted 100kbaud SBUS 8E2 (Cycle)", 25, [0, 2], [
            (FW_DSHOT_SBUS, MODE_PASS), (FW_DSHOT_SBUS, MODE_MOD), (FW_DSHOT_SBUS, MODE_FAULT),
        ]),
    ]

    try:
        print("\n" + "=" * 78)
        print("  METAL GEAR (tt_um_metal4_gear) — 2-MINUTE LIVE UAV DEMO (SNIPPING TOOL)")
        print("=" * 78)
        print(f"  Source   : {'WireForgeSim (offline)' if args.sim else f'Zybo Z7-10 ({args.port}, 60 MHz)'}")
        print(f"  Wireshark: udp://127.0.0.1:{args.udp_port}  (filter: udp.port==14550 || canfd || metal4_uav)")
        print(f"  Saleae   : {f'Logic 2 MCP ({saleae.device_id}) @ {args.sample_rate/1e6:.0f} MS/s' if saleae.available else 'Not connected (optional)'}")
        print("  Channels : Ch0='JC0 P[0] MAV/CAN/DShot' | Ch1='JC1 P[1] MAVLink MITM' | Ch2='JC2 P[2] SBUS Inv 8E2'")
        print("-" * 78)
        print("  1. Press  Win + Shift + R  to open Windows Snipping Tool video recorder.")
        print("  2. Drag across all 3 tiled windows (or pick Full Screen) and click Start.")
        print("  3. Wait for the 3-2-1 countdown, then press ENTER right here to go LIVE!")
        print("=" * 78, flush=True)

        if not args.auto_start:
            input("\n>>> Press ENTER to begin the 2:00 live demo... ")

        demo_start = time.monotonic()
        total_dur = sum(s[1] for s in stages)

        for idx, (title, dur_s, chs, steps) in enumerate(stages, start=1):
            stage_start = time.monotonic()
            elapsed = stage_start - demo_start
            ch_desc = ", ".join(f"Ch{c}={CHANNEL_NAMES[c]}" for c in chs)
            print(f"\n[{_fmt_clock(elapsed)} / {_fmt_clock(total_dur)}] STAGE {idx}/{len(stages)}: {title}", flush=True)
            print(f"  Saleae {args.sample_rate/1e6:.0f} MS/s | Active: {ch_desc}", flush=True)

            first_fw, first_mode = steps[0]
            runner.prepare_fw(first_fw, first_mode)
            if saleae.available and not args.fast_test:
                saleae.start_visible_capture(chs, rate=args.sample_rate, trig_cfg=stage_trigger_cfg(first_fw))
                time.sleep(0.25)

            recs = runner.start_and_read(first_fw, first_mode)
            if saleae.available and not args.fast_test:
                time.sleep(0.10)
                saleae.finish_visible_capture(analyzers=stage_analyzers(first_fw))

            sock.sendto(json.dumps({"records": [r.to_json_dict() for r in recs]}).encode("utf-8"), ("127.0.0.1", args.udp_port))
            print(f"  [{_fmt_clock(time.monotonic() - demo_start)}] {MODE_NAMES[first_mode]:<12s} | {format_record_summary(recs)}", flush=True)

            if args.fast_test:
                for fw_id, mode in steps[1:]:
                    recs = runner.run_burst(fw_id, mode)
                    sock.sendto(json.dumps({"records": [r.to_json_dict() for r in recs]}).encode("utf-8"), ("127.0.0.1", args.udp_port))
                    print(f"  [FAST] {MODE_NAMES[mode]:<12s} | {format_record_summary(recs)}", flush=True)
                continue

            step_idx = 1
            while (time.monotonic() - stage_start) < dur_s:
                fw_id, mode = steps[step_idx % len(steps)]
                step_idx += 1
                time.sleep(1.5)
                if (time.monotonic() - stage_start) >= dur_s:
                    break
                recs = runner.run_burst(fw_id, mode)
                sock.sendto(json.dumps({"records": [r.to_json_dict() for r in recs]}).encode("utf-8"), ("127.0.0.1", args.udp_port))
                print(f"  [{_fmt_clock(time.monotonic() - demo_start)}] {MODE_NAMES[mode]:<12s} | {format_record_summary(recs)}", flush=True)

        print("\n" + "=" * 78)
        print("  === 2:00 LIVE DEMO COMPLETE — PRESS STOP IN SNIPPING TOOL ===")
        print("=" * 78, flush=True)
        return 0
    finally:
        sock.close()
        runner.close()


if __name__ == "__main__":
    raise SystemExit(main())
