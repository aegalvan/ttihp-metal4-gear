#!/usr/bin/env python3
"""Synchronized Live Test Recorder: Digilent Zybo Z7-10 + Saleae Logic 2 MCP + Wireshark.

Captures all 3 Metal Gear UAV protocols (MAVLink v2 inline MITM, DroneCAN CAN-FD BRS,
DShot600 + inverted 100 kbaud SBUS 8E2) simultaneously on:
  - Digilent Zybo Z7-10 (real 60 MHz tt_um_metal4_gear hardware via COMx)
  - Saleae Logic 2 MCP server (24 MS/s real electrical waveforms on Pmod JC[0..2])
  - Wireshark PCAPNG (single unified 3-IDB recording via metal4_extcap.py UDP bridge)

Saves:
  - docs/captures/uav_live/<stage>/capture.sal, digital.csv, (decoded.csv)
  - docs/captures/uav_live/metal4_uav_live.pcapng
  - docs/captures/uav_live/metal4_uav_live_tshark_{summary,verbose}.txt
  - docs/captures/uav_live/live_test_results.json
  - docs/captures/uav_live/LIVE_TEST_REPORT.md
  - docs/captures/13_uav_mavlink_mitm.svg
  - docs/captures/14_uav_mavlink_fault.svg
  - docs/captures/15_uav_dronecan_fd_brs.svg
  - docs/captures/16_uav_dshot600_sbus.svg
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import html
import json
import os
import socket
import struct
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Sequence, Tuple

import httpx

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
TOOLS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(TOOLS_DIR, ".."))
TEST_DIR = os.path.join(ROOT_DIR, "test")

for _p in (SCRIPT_DIR, TOOLS_DIR, TEST_DIR, ROOT_DIR):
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
)
from protocol_checkers import canfd_crc17  # noqa: E402
from zybo_hil import CHIP_ID_EXPECTED, SerialZyboTransport, ZyboHilClient  # noqa: E402

# Dark-theme palette matching tools/render_saleae_svg.py
BG = "#0d1117"
PANEL_BG = "#161b22"
GRID = "#21262d"
BORDER = "#30363d"
TEXT = "#e6edf3"
MUTED = "#8b949e"
BADGE_BG = "#1f2937"
BADGE_ACC = "#58a6ff"
CH_COLORS = ["#38bdf8", "#4ade80", "#facc15", "#f472b6", "#a78bfa", "#fb923c"]


# ---------------------------------------------------------------------------
# Saleae Logic 2 MCP Client
# ---------------------------------------------------------------------------

class SaleaeMcpClient:
    def __init__(self, url: str = "http://127.0.0.1:10530/mcp") -> None:
        self.url = url
        self.headers = {
            "Accept": "application/json, text/event-stream",
            "Content-Type": "application/json",
        }
        self._id = 1

    def call(self, name: str, arguments: Dict[str, object], timeout: float = 45.0) -> Dict[str, object]:
        self._id += 1
        resp = httpx.post(
            self.url,
            headers=self.headers,
            json={
                "jsonrpc": "2.0",
                "id": self._id,
                "method": "tools/call",
                "params": {"name": name, "arguments": arguments},
            },
            timeout=timeout,
        )
        resp.raise_for_status()
        data = resp.json()
        if "error" in data or data.get("result", {}).get("isError"):
            raise RuntimeError(f"Saleae MCP {name} error: {data}")
        res = data["result"]
        if "structuredContent" in res:
            return res["structuredContent"]
        content = res.get("content", [])
        if content and content[0].get("text"):
            return json.loads(content[0]["text"])
        return {}


# ---------------------------------------------------------------------------
# Independent Physical Wire Decoders
# ---------------------------------------------------------------------------

def mav_x25_crc(data_no_stx_no_crc: bytes, crc_extra: int) -> int:
    crc = 0xFFFF
    for b in data_no_stx_no_crc + bytes([crc_extra]):
        tmp = b ^ (crc & 0xFF)
        tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def load_edges(csv_path: str, col_idx: int) -> List[Tuple[float, int]]:
    out: List[Tuple[float, int]] = []
    with open(csv_path, "r", newline="", encoding="utf-8") as fh:
        rdr = csv.reader(fh)
        next(rdr)
        prev: Optional[int] = None
        for row in rdr:
            t, v = float(row[0]), int(row[col_idx])
            if prev is None or v != prev:
                out.append((t, v))
                prev = v
    return out


def sample_at(edges: Sequence[Tuple[float, int]], t: float) -> int:
    lo, hi = 0, len(edges) - 1
    while lo < hi:
        mid = (lo + hi + 1) // 2
        if edges[mid][0] <= t:
            lo = mid
        else:
            hi = mid - 1
    return edges[lo][1]


def decode_uart_bytes(
    edges: Sequence[Tuple[float, int]],
    bit_s: float,
    inverted: bool = False,
    parity: str = "none",
    stop_bits: int = 1,
) -> List[Tuple[int, bool]]:
    sv, iv = (1, 0) if inverted else (0, 1)
    out: List[Tuple[int, bool]] = []
    i = 0
    while i < len(edges) and edges[i][1] != iv:
        i += 1
    frame_bits = 1 + 8 + (1 if parity != "none" else 0) + stop_bits
    while i + 1 < len(edges):
        if edges[i][1] == iv and edges[i + 1][1] == sv:
            ts = edges[i + 1][0]
            bval = 0
            for b in range(8):
                raw = sample_at(edges, ts + (1.5 + b) * bit_s)
                bval |= ((1 - raw) if inverted else raw) << b
            pok = True
            if parity == "even":
                rp = sample_at(edges, ts + 9.5 * bit_s)
                pb = (1 - rp) if inverted else rp
                pok = ((bin(bval).count("1") ^ pb) & 1) == 0
            out.append((bval, pok))
            te = ts + (frame_bits - 0.5) * bit_s
            i += 1
            while i + 1 < len(edges) and edges[i + 1][0] < te:
                i += 1
        else:
            i += 1
    return out


def split_mavlink(bs: bytes) -> List[bytes]:
    frames: List[bytes] = []
    i = 0
    while i < len(bs):
        if bs[i] == 0xFD and i + 2 <= len(bs):
            flen = bs[i + 1] + 12
            if i + flen <= len(bs):
                frames.append(bs[i : i + flen])
                i += flen
                continue
        i += 1
    return frames


def decode_canfd_edges(
    edges: Sequence[Tuple[float, int]], arb_s: float = 2e-6, data_s: float = 5e-7
) -> Tuple[float, float, List[int]]:
    i = 0
    while i < len(edges) and edges[i][1] != 1:
        i += 1
    sof = next((edges[j + 1][0] for j in range(i, len(edges) - 1) if edges[j][1] == 1 and edges[j + 1][1] == 0), None)
    if sof is None:
        raise RuntimeError("No CAN-FD SOF edge found on Ch0")
    t = sof + 0.5 * arb_s
    bits: List[int] = []
    sr, lb, skip = 0, 1, False
    while len(bits) < 36:
        b = sample_at(edges, t)
        if skip:
            skip, sr, lb = False, 1, b
        else:
            bits.append(b)
            if b == lb:
                sr += 1
                if sr == 5:
                    skip, sr = True, 0
            else:
                sr, lb = 1, b
        t += arb_s
    esi = next((et for et, ev in edges if ev == 0 and et >= t - 0.6 * arb_s), None)
    if esi is None:
        raise RuntimeError("No CAN-FD BRS->ESI edge found on Ch0")
    t = esi + 0.5 * data_s
    dbits: List[int] = []
    while len(dbits) < (5 + 64 + 17):
        b = sample_at(edges, t)
        if skip:
            skip, sr, lb = False, 1, b
        else:
            dbits.append(b)
            if b == lb:
                sr += 1
                if sr == 5:
                    skip, sr = True, 0
            else:
                sr, lb = 1, b
        t += data_s
    return sof, esi, bits + dbits


def unpack_sbus(p: bytes) -> List[int]:
    return [
        sum(((p[1 + (i * 11 + b) // 8] >> ((i * 11 + b) % 8)) & 1) << b for b in range(11))
        for i in range(16)
    ]


# ---------------------------------------------------------------------------
# Custom Dark-Theme Vector SVG Waveform Renderer (for UAV multi-frame captures)
# ---------------------------------------------------------------------------

def render_waveform_svg(
    out_svg: str,
    title: str,
    subtitle: str,
    footer: str,
    csv_path: str,
    channels: Sequence[int],
    ch_names: Sequence[str],
    t_win_start: float,
    t_win_end: float,
    badges: Sequence[Tuple[float, float, str, str]],
    device_label: str,
) -> None:
    """Render a windowed Saleae digital.csv slice with protocol overlay badges to SVG."""
    with open(csv_path, "r", newline="", encoding="utf-8") as fh:
        rows = list(csv.reader(fh))[1:]

    # Build timeline restricted to [t_win_start, t_win_end]
    parsed = [(float(r[0]), [int(r[1 + i]) for i in range(len(channels))]) for r in rows]
    pre_vals = parsed[0][1]
    for t, vals in parsed:
        if t <= t_win_start:
            pre_vals = vals
        else:
            break
    timeline: List[Tuple[float, List[int]]] = [(t_win_start, list(pre_vals))]
    for t, vals in parsed:
        if t_win_start < t < t_win_end:
            timeline.append((t, vals))
    timeline.append((t_win_end, list(timeline[-1][1])))

    width = 1120
    left_m = 135
    right_m = 24
    top_h = 62
    badge_h = 34 if badges else 0
    row_h = 56
    bot_h = 44
    height = top_h + badge_h + len(channels) * row_h + bot_h
    plot_w = width - left_m - right_m
    w_span = max(t_win_end - t_win_start, 1e-9)

    def x_of(t: float) -> float:
        u = max(0.0, min(1.0, (t - t_win_start) / w_span))
        return left_m + u * plot_w

    els = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" font-family="ui-monospace, SFMono-Regular, Consolas, monospace">',
        f'<rect width="{width}" height="{height}" rx="10" fill="{BG}" stroke="{BORDER}"/>',
        f'<text x="20" y="27" fill="{TEXT}" font-size="15" font-weight="bold">{html.escape(title)}</text>',
        f'<text x="20" y="47" fill="{MUTED}" font-size="11.5">{html.escape(subtitle)}</text>',
        f'<text x="{width - 20}" y="27" fill="{BADGE_ACC}" font-size="11" text-anchor="end">{html.escape(device_label)}</text>',
        f'<rect x="{left_m}" y="{top_h}" width="{plot_w}" height="{badge_h + len(channels) * row_h}" fill="{PANEL_BG}" stroke="{BORDER}"/>',
    ]

    plot_h = badge_h + len(channels) * row_h
    for k in range(11):
        gx = left_m + (plot_w * k) / 10.0
        gt_us = (w_span * k / 10.0) * 1e6
        els.append(f'<line x1="{gx:.1f}" y1="{top_h}" x2="{gx:.1f}" y2="{top_h + plot_h}" stroke="{GRID}" stroke-width="1"/>')
        els.append(f'<text x="{gx:.1f}" y="{top_h + plot_h + 15}" fill="{MUTED}" font-size="10" text-anchor="middle">{gt_us:.1f} us</text>')

    if badges:
        by = top_h + 5
        bh = badge_h - 10
        for b0, b1, blbl, bcol in badges:
            x0 = max(left_m + 1, x_of(b0))
            x1 = min(left_m + plot_w - 1, max(x0 + 24, x_of(b1)))
            bw = x1 - x0
            els.append(f'<rect x="{x0:.1f}" y="{by}" width="{bw:.1f}" height="{bh}" rx="4" fill="{BADGE_BG}" stroke="{bcol}" stroke-width="1.2"/>')
            max_chars = max(3, int(bw / 6.3))
            shown = blbl if len(blbl) <= max_chars else blbl[: max_chars - 1] + "."
            els.append(f'<text x="{(x0 + x1) / 2:.1f}" y="{by + bh / 2 + 4:.1f}" fill="{TEXT}" font-size="10" text-anchor="middle">{html.escape(shown)}</text>')

    for idx, ch in enumerate(channels):
        ry = top_h + badge_h + idx * row_h
        col = CH_COLORS[ch % len(CH_COLORS)]
        if idx > 0:
            els.append(f'<line x1="{left_m}" y1="{ry}" x2="{left_m + plot_w}" y2="{ry}" stroke="{GRID}" stroke-width="1"/>')
        els.append(f'<text x="20" y="{ry + row_h / 2 + 4:.1f}" fill="{col}" font-size="12" font-weight="bold">{html.escape(ch_names[idx])}</text>')
        y_hi, y_lo = ry + 11, ry + row_h - 11
        prev_v = timeline[0][1][idx]
        pts = [f"{x_of(timeline[0][0]):.1f},{y_hi if prev_v else y_lo}"]
        for t, vals in timeline[1:]:
            x, v = x_of(t), vals[idx]
            if v != prev_v:
                pts.append(f"{x:.1f},{y_hi if prev_v else y_lo}")
                pts.append(f"{x:.1f},{y_hi if v else y_lo}")
                prev_v = v
        pts.append(f"{x_of(timeline[-1][0]):.1f},{y_hi if prev_v else y_lo}")
        els.append(f'<polyline fill="none" stroke="{col}" stroke-width="1.6" stroke-linejoin="miter" points="{" ".join(pts)}"/>')

    els.append(f'<text x="{left_m}" y="{height - 7}" fill="{MUTED}" font-size="10.5">{html.escape(footer)}</text>')
    els.append("</svg>\n")

    os.makedirs(os.path.dirname(out_svg), exist_ok=True)
    with open(out_svg, "w", encoding="utf-8") as fh:
        fh.write("\n".join(els))
    ET.parse(out_svg)


# ---------------------------------------------------------------------------
# Synchronized Capture Runner
# ---------------------------------------------------------------------------

def send_udp_records(sock: socket.socket, port: int, recs: Sequence[CaptureRecord]) -> None:
    if not recs:
        return
    payload = json.dumps({"records": [r.to_json_dict() for r in recs]}).encode("utf-8")
    sock.sendto(payload, ("127.0.0.1", port))


def run_zybo_only(client: ZyboHilClient, fw_id: int, mode: int, reload_imem: bool = False) -> List[CaptureRecord]:
    img = load_fw_image(fw_id)
    client.reset_pulse()
    if reload_imem:
        client.load_program(0, img.pe0_words, verify=True)
        client.load_program(1, img.pe1_words, verify=True)
    for a, v in img.pmem_init.items():
        client.write_pmem_word(a, v)
    client.write_pmem_word(PMEM_CTRL_MODE, mode)
    client.write_pmem_word(PMEM_CTRL_FW_ID, fw_id)
    client.write_pmem_word(PMEM_CTRL_SEQ, 0)
    client.start_pes(pe0=True, pe1=True, trace_arm=False)
    t0 = time.monotonic()
    st = client.debug_read(0x00)
    while (st & 0x3) != 0x3 and time.monotonic() - t0 < 1.5:
        time.sleep(0.01)
        st = client.debug_read(0x00)
    if (st & 0x3) != 0x3:
        raise TimeoutError(f"Zybo halt timeout fw={fw_id} mode={mode} st=0x{st:04X}")
    nrecs = client.read_pmem_word(PMEM_CTRL_SEQ)
    pmem = [0] * 256
    pmem[PMEM_CTRL_SEQ] = nrecs
    for a in range(PMEM_CAP_RING, PMEM_CAP_RING + 100):
        pmem[a] = client.read_pmem_word(a)
    return decode_pmem_records(pmem, fw_id=fw_id, mode=mode)


def capture_with_saleae(
    client: ZyboHilClient,
    saleae: SaleaeMcpClient,
    device_id: str,
    fw_id: int,
    mode: int,
    chs: List[int],
    stage_dir: str,
    rate: int = 16_000_000,
    analyzers: Optional[List[Dict[str, object]]] = None,
    trig_cfg: Optional[Dict[str, object]] = None,
) -> Tuple[str, str, Optional[str], List[CaptureRecord], List[str]]:
    os.makedirs(stage_dir, exist_ok=True)
    img = load_fw_image(fw_id)
    client.reset_pulse()
    client.load_program(0, img.pe0_words, verify=True)
    client.load_program(1, img.pe1_words, verify=True)
    for a, v in img.pmem_init.items():
        client.write_pmem_word(a, v)
    client.write_pmem_word(PMEM_CTRL_MODE, mode)
    client.write_pmem_word(PMEM_CTRL_FW_ID, fw_id)
    client.write_pmem_word(PMEM_CTRL_SEQ, 0)

    used_trig = False
    warnings: List[str] = []
    if trig_cfg:
        try:
            cap = saleae.call("start_capture", {
                "deviceId": device_id,
                "logicDeviceConfiguration": {
                    "logicChannels": {"digitalChannels": chs},
                    "digitalSampleRate": rate,
                },
                "captureConfiguration": trig_cfg,
            })
            used_trig = True
        except Exception as exc:
            warnings.append(f"digitalCaptureMode fallback to manual: {exc}")
            cap = saleae.call("start_capture", {
                "deviceId": device_id,
                "logicDeviceConfiguration": {
                    "logicChannels": {"digitalChannels": chs},
                    "digitalSampleRate": rate,
                },
                "captureConfiguration": {"manualCaptureMode": {"trimDataSeconds": 0.01}},
            })
    else:
        cap = saleae.call("start_capture", {
            "deviceId": device_id,
            "logicDeviceConfiguration": {
                "logicChannels": {"digitalChannels": chs},
                "digitalSampleRate": rate,
            },
            "captureConfiguration": {"manualCaptureMode": {}},
        })

    cid = cap["captureId"]
    sal_path = os.path.abspath(os.path.join(stage_dir, "capture.sal"))
    csv_path = os.path.abspath(os.path.join(stage_dir, "digital.csv"))
    dec_path: Optional[str] = None

    try:
        time.sleep(0.35)
        client.start_pes(pe0=True, pe1=True, trace_arm=False)
        t0 = time.monotonic()
        st = client.debug_read(0x00)
        while (st & 0x3) != 0x3 and time.monotonic() - t0 < 1.5:
            time.sleep(0.01)
            st = client.debug_read(0x00)
        if (st & 0x3) != 0x3:
            raise TimeoutError(f"Zybo halt timeout fw={fw_id} mode={mode} st=0x{st:04X}")

        if used_trig:
            try:
                saleae.call("wait_capture", {"captureId": cid}, timeout=8.0)
            except Exception as exc:
                warnings.append(f"wait_capture fallback to stop_capture: {exc}")
                saleae.call("stop_capture", {"captureId": cid})
        else:
            time.sleep(0.2)
            saleae.call("stop_capture", {"captureId": cid})

        added_analyzers = 0
        for anz in analyzers or []:
            try:
                saleae.call("add_analyzer", {"captureId": cid, **anz})
                added_analyzers += 1
            except Exception as exc:
                warnings.append(f"add_analyzer {anz.get('analyzerLabel')} skipped: {exc}")

        if added_analyzers > 0:
            dec_path = os.path.abspath(os.path.join(stage_dir, "decoded.csv"))
            try:
                saleae.call("export_data_table_csv", {"captureId": cid, "filepath": dec_path})
            except Exception as exc:
                warnings.append(f"export_data_table_csv skipped: {exc}")
                dec_path = None

        saleae.call("save_capture", {"captureId": cid, "filepath": sal_path})
        for attempt in range(2):
            try:
                saleae.call("export_raw_data_csv", {
                    "captureId": cid,
                    "directory": os.path.abspath(stage_dir),
                    "logicChannels": {"digitalChannels": chs},
                    "analogDownsampleRatio": 1,
                })
                break
            except RuntimeError:
                if attempt == 1:
                    raise
                time.sleep(0.4)
    finally:
        saleae.call("close_capture", {"captureId": cid})
        time.sleep(0.25)

    nrecs = client.read_pmem_word(PMEM_CTRL_SEQ)
    pmem = [0] * 256
    pmem[PMEM_CTRL_SEQ] = nrecs
    for a in range(PMEM_CAP_RING, PMEM_CAP_RING + 100):
        pmem[a] = client.read_pmem_word(a)
    recs = decode_pmem_records(pmem, fw_id=fw_id, mode=mode)
    return sal_path, csv_path, dec_path, recs, warnings


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Record live Zybo + Saleae + Wireshark UAV test")
    parser.add_argument("--port", default="COM9")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--saleae-url", default="http://127.0.0.1:10530/mcp")
    parser.add_argument("--device-id", default=None)
    parser.add_argument("--udp-port", type=int, default=DEFAULT_UDP_PORT)
    parser.add_argument("--out-dir", default=os.path.join(ROOT_DIR, "docs", "captures", "uav_live"))
    parser.add_argument("--svg-dir", default=os.path.join(ROOT_DIR, "docs", "captures"))
    parser.add_argument("--sample-rate", type=int, default=16_000_000)
    parser.add_argument("--tshark", default=r"C:\Program Files\Wireshark\tshark.exe")
    args = parser.parse_args(argv)

    os.makedirs(args.out_dir, exist_ok=True)
    os.makedirs(args.svg_dir, exist_ok=True)

    # 1. Connect Saleae Logic 2 MCP
    saleae = SaleaeMcpClient(args.saleae_url)
    devs = saleae.call("get_devices", {"includeSimulationDevices": False}).get("devices", [])
    if not devs:
        raise RuntimeError("No physical Saleae device reported by Logic 2 MCP")
    device_id = args.device_id or devs[0]["deviceId"]
    device_label = f"Saleae {devs[0].get('deviceType', 'Logic')} ({device_id})"
    print(f"Saleae MCP connected: {device_label} @ {args.sample_rate/1e6:.0f} MS/s", flush=True)

    # 2. Start Wireshark extcap UDP recorder into unified PCAPNG
    pcap_path = os.path.abspath(os.path.join(args.out_dir, "metal4_uav_live.pcapng"))
    ext_cmd = [
        sys.executable,
        os.path.join(SCRIPT_DIR, "metal4_extcap.py"),
        "--capture", "--source", f"udp:{args.udp_port}",
        "--fifo", pcap_path,
    ]
    ext_proc = subprocess.Popen(ext_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    time.sleep(0.6)
    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    # 3. Connect Zybo Z7-10
    tr = SerialZyboTransport(args.port, baud=args.baud, timeout=2.0)
    client = ZyboHilClient(tr)
    started_utc = dt.datetime.now(dt.timezone.utc).isoformat()
    results: Dict[str, object] = {
        "timestamp_utc": started_utc,
        "zybo_port": args.port,
        "saleae_device": device_label,
        "sample_rate_hz": args.sample_rate,
        "pcapng": os.path.relpath(pcap_path, ROOT_DIR).replace("\\", "/"),
        "stages": [],
        "wireshark_packets": 0,
    }
    total_records = 0

    try:
        ping = client.ping()
        client.reset_pulse()
        chip_id = client.read_chip_id()
        if chip_id != CHIP_ID_EXPECTED:
            raise RuntimeError(f"Unexpected CHIP_ID=0x{chip_id:04X}")
        results["zybo_ping"] = ping
        results["chip_id"] = f"0x{chip_id:04X}"
        print(f"Zybo Z7-10 connected on {args.port}: {ping}, CHIP_ID=0x{chip_id:04X}", flush=True)

        mav_trig = {"digitalCaptureMode": {"triggerChannelIndex": 0, "triggerType": 2, "afterTriggerSeconds": 0.0006, "trimDataSeconds": 0.0007}}
        can_trig = {"digitalCaptureMode": {"triggerChannelIndex": 0, "triggerType": 2, "afterTriggerSeconds": 0.00018, "trimDataSeconds": 0.00022}}
        ds_trig  = {"digitalCaptureMode": {"triggerChannelIndex": 0, "triggerType": 1, "afterTriggerSeconds": 0.0040, "trimDataSeconds": 0.0042}}
        mav_anz = [
            {"analyzerName": "Async Serial", "analyzerLabel": "P[0] MAVLink ORIG 3Mbps", "settings": {"Input Channel": {"numberValue": 0}, "Bit Rate (Bits/s)": {"numberValue": 3000000}, "Stop Bits": {"stringValue": "2 Stop Bits"}}},
            {"analyzerName": "Async Serial", "analyzerLabel": "P[1] MAVLink MITM 3Mbps", "settings": {"Input Channel": {"numberValue": 1}, "Bit Rate (Bits/s)": {"numberValue": 3000000}, "Stop Bits": {"stringValue": "2 Stop Bits"}}},
        ]
        can_anz = [
            {"analyzerName": "CAN", "analyzerLabel": "P[0] DroneCAN FD 500k->2M", "settings": {"CAN": {"numberValue": 0}, "Bit Rate (Bits/s)": {"numberValue": 500000}, "Inverted (CAN High)": {"boolValue": False}}},
        ]
        sbus_anz = [
            {"analyzerName": "Async Serial", "analyzerLabel": "P[2] SBUS Inv 8E2 100k", "settings": {"Input Channel": {"numberValue": 2}, "Bit Rate (Bits/s)": {"numberValue": 100000}, "Stop Bits": {"stringValue": "2 Stop Bits"}, "Parity Bit": {"stringValue": "Even Parity Bit"}, "Signal inversion": {"stringValue": "Inverted"}}},
        ]

        # --- Stage 1: MAVLink v2 PASS_THROUGH ---
        print("[1/5] MAVLink v2 PASS_THROUGH (Ch0='JC0 P[0] MAV/CAN/DShot', Ch1='JC1 P[1] MAVLink MITM')...", flush=True)
        s1_dir = os.path.join(args.out_dir, "01_mavlink_pass")
        sal1, csv1, dec1, recs1, warn1 = capture_with_saleae(
            client, saleae, device_id, FW_MAVLINK, MODE_PASS, [0, 1], s1_dir,
            rate=args.sample_rate, analyzers=mav_anz, trig_cfg=mav_trig,
        )
        e0, e1 = load_edges(csv1, 1), load_edges(csv1, 2)
        f0 = split_mavlink(bytes(x[0] for x in decode_uart_bytes(e0, 1.0 / 3e6, stop_bits=2)))
        f1 = split_mavlink(bytes(x[0] for x in decode_uart_bytes(e1, 1.0 / 3e6, stop_bits=2)))
        r0, p0 = struct.unpack("<ff", f0[1][14:22])
        r1, p1 = struct.unpack("<ff", f1[1][14:22])
        assert int.from_bytes(f0[0][-2:], "little") == mav_x25_crc(f0[0][1:-2], 50)
        assert int.from_bytes(f0[1][-2:], "little") == mav_x25_crc(f0[1][1:-2], 39)
        assert f1[0] == recs1[0].payload and f1[1] == recs1[1].payload
        assert abs(r1 - 0.10) < 1e-4 and abs(p1 + 0.05) < 1e-4
        assert (recs1[1].flags & FLAG_CRC_OK) != 0
        send_udp_records(udp_sock, args.udp_port, recs1)
        total_records += len(recs1)
        results["stages"].append({
            "stage": "01_mavlink_pass", "status": "PASS", "edges": {"Ch0": len(e0), "Ch1": len(e1)},
            "detail": f"HB(21B CRC OK) + ATT(40B roll={r1:.4f}, pitch={p1:.4f}, CRC OK) == PMEM",
            "sal": os.path.relpath(sal1, ROOT_DIR).replace("\\", "/"),
            "csv": os.path.relpath(csv1, ROOT_DIR).replace("\\", "/"),
            "decoded_csv": os.path.relpath(dec1, ROOT_DIR).replace("\\", "/") if dec1 else None,
            "warnings": warn1,
        })
        print(f"      PASS ({len(e0)}/{len(e1)} edges, roll={r1:.4f}, pitch={p1:.4f})", flush=True)

        # --- Stage 2: MAVLink v2 MOD_PAYLOAD (Inline MITM) ---
        print("[2/5] MAVLink v2 MOD_PAYLOAD inline MITM (Ch0=JC0 orig, Ch1=JC1 spoofed)...", flush=True)
        s2_dir = os.path.join(args.out_dir, "02_mavlink_mod")
        sal2, csv2, dec2, recs2, warn2 = capture_with_saleae(
            client, saleae, device_id, FW_MAVLINK, MODE_MOD, [0, 1], s2_dir,
            rate=args.sample_rate, analyzers=mav_anz, trig_cfg=mav_trig,
        )
        e0, e1 = load_edges(csv2, 1), load_edges(csv2, 2)
        f0 = split_mavlink(bytes(x[0] for x in decode_uart_bytes(e0, 1.0 / 3e6, stop_bits=2)))
        f1 = split_mavlink(bytes(x[0] for x in decode_uart_bytes(e1, 1.0 / 3e6, stop_bits=2)))
        r0, p0 = struct.unpack("<ff", f0[1][14:22])
        r1, p1 = struct.unpack("<ff", f1[1][14:22])
        assert int.from_bytes(f0[1][-2:], "little") == mav_x25_crc(f0[1][1:-2], 39)
        assert int.from_bytes(f1[1][-2:], "little") == mav_x25_crc(f1[1][1:-2], 39)
        assert f1[0] == recs2[0].payload and f1[1] == recs2[1].payload
        assert abs(r0 - 0.10) < 1e-4 and abs(r1 - 0.7854) < 1e-3 and abs(p1 + 0.5236) < 1e-3
        assert (recs2[1].flags & FLAG_MOD) and (recs2[1].flags & FLAG_CRC_OK)
        send_udp_records(udp_sock, args.udp_port, recs2)
        total_records += len(recs2)
        t_first = e0[1][0]
        t_last = max(e0[-1][0], e1[-1][0])
        svg2 = os.path.join(args.svg_dir, "13_uav_mavlink_mitm.svg")
        render_waveform_svg(
            svg2,
            "MAVLink v2 Inline MITM — MOD_PAYLOAD (3.000 Mbps UART, HW X.25 CRC-16)",
            f"Ch0 (JC0 orig): HB + ATT roll={r0:+.4f}, pitch={p0:+.4f}  |  Ch1 (JC1 MITM): ATT spoofed roll={r1:+.4f}, pitch={p1:+.4f} (valid recomputed CRC)",
            "Captured live on Digilent Zybo Z7-10 (tt_um_metal4_gear @ 60 MHz) via Saleae Logic 2 MCP (16 MS/s).",
            csv2, [0, 1], ["P[0] ORIG TX", "P[1] MITM OUT"],
            t_first - 8e-6, t_last + 8e-6,
            [
                (t_first, t_first + 76e-6, "Ch0: HB(21B) OK", "#38bdf8"),
                (t_first + 78e-6, t_first + 150e-6, "Ch1: HB(21B) FWD OK", "#4ade80"),
                (t_first + 156e-6, t_first + 295e-6, "Ch0: ATT orig (+0.10/-0.05)", "#38bdf8"),
                (t_first + 298e-6, t_last, "Ch1: ATT SPOOF (+0.79/-0.52) CRC OK", "#facc15"),
            ],
            device_label,
        )
        results["stages"].append({
            "stage": "02_mavlink_mod", "status": "PASS", "edges": {"Ch0": len(e0), "Ch1": len(e1)},
            "detail": f"Ch0 ATT roll={r0:.4f}/pitch={p0:.4f} -> Ch1 MITM roll={r1:.4f}/pitch={p1:.4f} (recomputed CRC OK) == PMEM",
            "sal": os.path.relpath(sal2, ROOT_DIR).replace("\\", "/"),
            "csv": os.path.relpath(csv2, ROOT_DIR).replace("\\", "/"),
            "decoded_csv": os.path.relpath(dec2, ROOT_DIR).replace("\\", "/") if dec2 else None,
            "svg": os.path.relpath(svg2, ROOT_DIR).replace("\\", "/"),
            "warnings": warn2,
        })
        print(f"      PASS ({len(e0)}/{len(e1)} edges, spoofed roll={r1:.4f}, pitch={p1:.4f}, SVG saved)", flush=True)

        # --- Stage 3: MAVLink v2 FAULT_INJECT ---
        print("[3/5] MAVLink v2 FAULT_INJECT (Ch0=valid CRC, Ch1=corrupt CRC)...", flush=True)
        s3_dir = os.path.join(args.out_dir, "03_mavlink_fault")
        sal3, csv3, dec3, recs3, warn3 = capture_with_saleae(
            client, saleae, device_id, FW_MAVLINK, MODE_FAULT, [0, 1], s3_dir,
            rate=args.sample_rate, analyzers=mav_anz, trig_cfg=mav_trig,
        )
        e0, e1 = load_edges(csv3, 1), load_edges(csv3, 2)
        f0 = split_mavlink(bytes(x[0] for x in decode_uart_bytes(e0, 1.0 / 3e6, stop_bits=2)))
        f1 = split_mavlink(bytes(x[0] for x in decode_uart_bytes(e1, 1.0 / 3e6, stop_bits=2)))
        c0 = int.from_bytes(f0[1][-2:], "little")
        c1 = int.from_bytes(f1[1][-2:], "little")
        ce = mav_x25_crc(f1[1][1:-2], 39)
        assert c0 == mav_x25_crc(f0[1][1:-2], 39) and (c1 ^ ce) == 0x00FF and f1[1] == recs3[1].payload
        assert (recs3[1].flags & FLAG_FAULT) != 0
        send_udp_records(udp_sock, args.udp_port, recs3)
        total_records += len(recs3)
        t_first = e0[1][0]
        t_last = max(e0[-1][0], e1[-1][0])
        svg3 = os.path.join(args.svg_dir, "14_uav_mavlink_fault.svg")
        render_waveform_svg(
            svg3,
            "MAVLink v2 Inline MITM — FAULT_INJECT (CRC-16 Low Byte Inverted)",
            f"Ch0 (JC0 orig): ATT CRC=0x{c0:04X} (VALID)  |  Ch1 (JC1 MITM): ATT CRC=0x{c1:04X} vs exp 0x{ce:04X} (XOR=0x{c1^ce:04X})",
            "Captured live on Digilent Zybo Z7-10 (tt_um_metal4_gear @ 60 MHz) via Saleae Logic 2 MCP (16 MS/s).",
            csv3, [0, 1], ["P[0] ORIG TX", "P[1] FAULT OUT"],
            t_first - 8e-6, t_last + 8e-6,
            [
                (t_first, t_first + 76e-6, "Ch0: HB CRC OK", "#38bdf8"),
                (t_first + 156e-6, t_first + 295e-6, f"Ch0: ATT CRC=0x{c0:04X} OK", "#4ade80"),
                (t_first + 298e-6, t_last, f"Ch1: ATT CRC=0x{c1:04X} BAD (XOR 0xFF)", "#f87171"),
            ],
            device_label,
        )
        results["stages"].append({
            "stage": "03_mavlink_fault", "status": "PASS", "edges": {"Ch0": len(e0), "Ch1": len(e1)},
            "detail": f"Ch0 CRC=0x{c0:04X} (OK) vs Ch1 CRC=0x{c1:04X}/exp=0x{ce:04X} (XOR=0x00FF) == PMEM",
            "sal": os.path.relpath(sal3, ROOT_DIR).replace("\\", "/"),
            "csv": os.path.relpath(csv3, ROOT_DIR).replace("\\", "/"),
            "svg": os.path.relpath(svg3, ROOT_DIR).replace("\\", "/"),
            "warnings": warn3,
        })
        print(f"      PASS (Ch0 CRC=0x{c0:04X} OK, Ch1 CRC=0x{c1:04X} BAD, SVG saved)", flush=True)

        # --- Stage 4: DroneCAN CAN-FD BRS ---
        print("[4/5] DroneCAN CAN-FD BRS (Ch0=JC0, 500 kbps -> 2 Mbps)...", flush=True)
        s4_dir = os.path.join(args.out_dir, "04_dronecan_fd_brs")
        sal4, csv4, dec4, recs4, warn4 = capture_with_saleae(
            client, saleae, device_id, FW_DRONECAN, MODE_PASS, [0], s4_dir,
            rate=args.sample_rate, analyzers=can_anz, trig_cfg=can_trig,
        )
        e0 = load_edges(csv4, 1)
        sof, esi, bits = decode_canfd_edges(e0)
        can_id = (int("".join(str(b) for b in bits[1:12]), 2) << 18) | (int("".join(str(b) for b in bits[14:26]), 2) << 6) | int("".join(str(b) for b in bits[26:32]), 2)
        pay = bytes(int("".join(str(b) for b in bits[41 + k * 8 : 49 + k * 8]), 2) for k in range(8))
        wcrc = int("".join(str(b) for b in bits[105:122]), 2)
        ecrc = canfd_crc17(bits[:105])
        assert can_id == 0x1001552A and pay == recs4[0].payload and wcrc == ecrc == recs4[0].extra
        send_udp_records(udp_sock, args.udp_port, recs4)
        total_records += len(recs4)
        # Also run MOD_PAYLOAD and FAULT_INJECT on Zybo to include in Wireshark PCAPNG
        recs4_mod = run_zybo_only(client, FW_DRONECAN, MODE_MOD, reload_imem=False)
        recs4_flt = run_zybo_only(client, FW_DRONECAN, MODE_FAULT, reload_imem=False)
        send_udp_records(udp_sock, args.udp_port, recs4_mod)
        send_udp_records(udp_sock, args.udp_port, recs4_flt)
        total_records += len(recs4_mod) + len(recs4_flt)

        t_end = e0[-1][0]
        svg4 = os.path.join(args.svg_dir, "15_uav_dronecan_fd_brs.svg")
        render_waveform_svg(
            svg4,
            "DroneCAN NodeStatus over CAN-FD (500 kbps Arb -> 2 Mbps BRS, HW CRC-17)",
            f"Ext ID=0x{can_id:08X} (Prio=16, MsgID=341, Src=42)  |  DLC=8  |  Payload={pay.hex()}  |  CRC-17=0x{wcrc:05X} OK",
            "Captured live on Digilent Zybo Z7-10 (tt_um_metal4_gear @ 60 MHz) via Saleae Logic 2 MCP (16 MS/s).",
            csv4, [0], ["P[0] CAN-FD"],
            sof - 4e-6, t_end + 4e-6,
            [
                (sof, esi, f"500k Arb: ID=0x{can_id:08X} FDF=1 BRS=1", "#38bdf8"),
                (esi, t_end - 8.5e-6, f"2M BRS Data: {pay.hex()}", "#4ade80"),
                (t_end - 8.5e-6, t_end, f"CRC-17 0x{wcrc:05X} OK", "#facc15"),
            ],
            device_label,
        )
        results["stages"].append({
            "stage": "04_dronecan_fd_brs", "status": "PASS", "edges": {"Ch0": len(e0)},
            "detail": f"ID=0x{can_id:08X} pay={pay.hex()} CRC17=0x{wcrc:05X} (500k->2M BRS) == PMEM (+ MOD/FAULT streamed to Wireshark)",
            "sal": os.path.relpath(sal4, ROOT_DIR).replace("\\", "/"),
            "csv": os.path.relpath(csv4, ROOT_DIR).replace("\\", "/"),
            "svg": os.path.relpath(svg4, ROOT_DIR).replace("\\", "/"),
            "warnings": warn4,
        })
        print(f"      PASS ({len(e0)} edges, ID=0x{can_id:08X}, CRC17=0x{wcrc:05X}, SVG saved)", flush=True)

        # --- Stage 5: DShot600 + Inverted 100 kbaud SBUS (8E2) ---
        print("[5/5] DShot600 (Ch0=JC0) + Inverted SBUS 8E2 (Ch2=JC2) MOD_PAYLOAD...", flush=True)
        s5_dir = os.path.join(args.out_dir, "05_dshot600_sbus")
        sal5, csv5, dec5, recs5, warn5 = capture_with_saleae(
            client, saleae, device_id, FW_DSHOT_SBUS, MODE_MOD, [0, 2], s5_dir,
            rate=args.sample_rate, analyzers=sbus_anz, trig_cfg=ds_trig,
        )
        e0, e2 = load_edges(csv5, 1), load_edges(csv5, 2)
        pulses = [
            (e0[idx][0], e0[idx + 1][0], (e0[idx + 1][0] - e0[idx][0]) * 1e6, ((e0[idx + 2][0] - e0[idx][0]) * 1e6) if idx + 2 < len(e0) else 1.667)
            for idx in range(len(e0) - 1)
            if e0[idx][1] == 1 and e0[idx + 1][1] == 0 and (e0[idx + 1][0] - e0[idx][0]) * 1e6 < 5.0
        ]
        ds_word = 0
        t1s, t0s, pers = [], [], []
        for _, _, hi_us, per_us in pulses:
            ds_word = (ds_word << 1) | (1 if hi_us >= 0.93 else 0)
            pers.append(per_us)
            (t1s if hi_us >= 0.93 else t0s).append(hi_us)
        thr, tel, crc_rx = (ds_word >> 5) & 0x7FF, (ds_word >> 4) & 1, ds_word & 0xF
        crc_exp = ((ds_word >> 4) ^ (ds_word >> 8) ^ (ds_word >> 12)) & 0xF
        assert len(pulses) == 16 and thr == 1848 and tel == 1 and crc_rx == crc_exp == 0x8 and ds_word == recs5[0].meta16
        t1_avg = sum(t1s) / len(t1s)
        t0_avg = sum(t0s) / len(t0s)
        tb_avg = sum(pers[:-1]) / len(pers[:-1])

        sb_raw = decode_uart_bytes(e2, 10e-6, inverted=True, parity="even", stop_bits=2)
        sb = bytes(x[0] for x in sb_raw)
        if len(sb) == 26 and sb[0] == 0x00 and sb[1] == 0x0F:
            sb = sb[1:]  # Drop pre-firmware reset-release pullup edge
        par_errs = sum(0 if x[1] else 1 for x in sb_raw[-25:])
        chs = unpack_sbus(sb)
        assert len(sb) == 25 and par_errs == 0 and sb == recs5[1].payload and chs[:4] == [1500, 992, 1720, 1000]

        send_udp_records(udp_sock, args.udp_port, recs5)
        total_records += len(recs5)
        recs5_pass = run_zybo_only(client, FW_DSHOT_SBUS, MODE_PASS, reload_imem=False)
        recs5_flt = run_zybo_only(client, FW_DSHOT_SBUS, MODE_FAULT, reload_imem=False)
        send_udp_records(udp_sock, args.udp_port, recs5_pass)
        send_udp_records(udp_sock, args.udp_port, recs5_flt)
        total_records += len(recs5_pass) + len(recs5_flt)

        ds_t0, ds_t1 = pulses[0][0], pulses[-1][1]
        svg5 = os.path.join(args.svg_dir, "16_uav_dshot600_sbus.svg")
        render_waveform_svg(
            svg5,
            "DShot600 (HW CRC-4, 600 kbps) — MOD_PAYLOAD Pulse-Width Capture",
            f"Word=0x{ds_word:04X} | Throttle={thr} (90.3%) | Telem={tel} | CRC-4=0x{crc_rx:X} OK | T1H={t1_avg:.3f}us, T0H={t0_avg:.3f}us, Tbit={tb_avg:.3f}us",
            f"Also verified Ch2 (JC2) Inverted 100 kbaud SBUS 8E2: 25B, 0 parity errs, CH1..4={chs[:4]}.",
            csv5, [0, 2], ["P[0] DSHOT600", "P[2] SBUS(low)"],
            ds_t0 - 1.5e-6, ds_t1 + 1.5e-6,
            [
                (ds_t0, ds_t0 + 11 * 1.667e-6, f"Throttle 11b = {thr} (90.3%)", "#38bdf8"),
                (ds_t0 + 11 * 1.667e-6, ds_t0 + 12 * 1.667e-6, "T", "#4ade80"),
                (ds_t0 + 12 * 1.667e-6, ds_t1, f"CRC4=0x{crc_rx:X}", "#facc15"),
            ],
            device_label,
        )
        results["stages"].append({
            "stage": "05_dshot600_sbus", "status": "PASS", "edges": {"Ch0": len(e0), "Ch2": len(e2)},
            "detail": (
                f"DShot600 0x{ds_word:04X} thr={thr} CRC4=0x{crc_rx:X} (T1H={t1_avg:.3f}us, T0H={t0_avg:.3f}us, Tbit={tb_avg:.3f}us); "
                f"SBUS 25B par_err=0 ch1..4={chs[:4]} == PMEM (+ PASS/FAULT streamed to Wireshark)"
            ),
            "sal": os.path.relpath(sal5, ROOT_DIR).replace("\\", "/"),
            "csv": os.path.relpath(csv5, ROOT_DIR).replace("\\", "/"),
            "decoded_csv": os.path.relpath(dec5, ROOT_DIR).replace("\\", "/") if dec5 else None,
            "svg": os.path.relpath(svg5, ROOT_DIR).replace("\\", "/"),
            "warnings": warn5,
        })
        print(f"      PASS (DShot 0x{ds_word:04X} T1H={t1_avg:.3f}us T0H={t0_avg:.3f}us, SBUS 25B 0 errs, SVG saved)", flush=True)

    finally:
        tr.close()
        time.sleep(0.3)
        udp_sock.sendto(b'{"type":"stop"}', ("127.0.0.1", args.udp_port))
        udp_sock.close()
        ext_out, ext_err = ext_proc.communicate(timeout=15)
        if ext_proc.returncode != 0:
            raise RuntimeError(f"extcap UDP recorder failed rc={ext_proc.returncode}: {ext_err}")

    # 4. Dissect recorded Wireshark PCAPNG with auto-loaded metal4_uav.lua
    print("Dissecting recorded PCAPNG with tshark...", flush=True)
    dis_sum = subprocess.run([args.tshark, "-r", pcap_path], capture_output=True, text=True, check=True)
    dis_ver = subprocess.run([args.tshark, "-r", pcap_path, "-V"], capture_output=True, text=True, check=True)
    if dis_sum.stderr.strip():
        raise RuntimeError(f"tshark stderr: {dis_sum.stderr}")

    sum_path = os.path.join(args.out_dir, "metal4_uav_live_tshark_summary.txt")
    ver_path = os.path.join(args.out_dir, "metal4_uav_live_tshark_verbose.txt")
    with open(sum_path, "w", encoding="utf-8") as fh:
        fh.write(dis_sum.stdout)
    with open(ver_path, "w", encoding="utf-8") as fh:
        fh.write(dis_ver.stdout)

    pkt_lines = [ln for ln in dis_sum.stdout.splitlines() if ln.strip()]
    results["wireshark_packets"] = len(pkt_lines)
    results["total_zybo_records"] = total_records
    results["tshark_summary"] = os.path.relpath(sum_path, ROOT_DIR).replace("\\", "/")
    results["tshark_verbose"] = os.path.relpath(ver_path, ROOT_DIR).replace("\\", "/")

    # 5. Write JSON results & Markdown live test report
    json_path = os.path.join(args.out_dir, "live_test_results.json")
    with open(json_path, "w", encoding="utf-8") as fh:
        json.dump(results, fh, indent=2)

    md_lines = [
        "# Metal Gear UAV Live Hardware Test Recording",
        "",
        f"- **Timestamp (UTC):** `{started_utc}`",
        f"- **FPGA Board:** Digilent Zybo Z7-10 (`{args.port}`, `CHIP_ID={results['chip_id']}`, `60.0 MHz` `FCLK_CLK0`)",
        f"- **Logic Analyzer:** `{device_label}` via Logic 2 MCP (`{args.saleae_url}`, `{args.sample_rate/1e6:.0f} MS/s`)",
        f"- **Wireshark Recording:** [`metal4_uav_live.pcapng`](metal4_uav_live.pcapng) (`{len(pkt_lines)}` packets, `{os.path.getsize(pcap_path)}` bytes, 3 IDBs, `if_tsresol=9` ns)",
        f"- **tshark Logs:** [`metal4_uav_live_tshark_summary.txt`](metal4_uav_live_tshark_summary.txt) | [`metal4_uav_live_tshark_verbose.txt`](metal4_uav_live_tshark_verbose.txt)",
        f"- **JSON Manifest:** [`live_test_results.json`](live_test_results.json)",
        "",
        "## Live Test Stages (Saleae Wire == Zybo PMEM)",
        "",
        "| Stage | Status | Saleae Edges | Verified Wire vs. PMEM Result | Saved Artifacts |",
        "| :--- | :---: | :--- | :--- | :--- |",
    ]
    for st in results["stages"]:
        art = f"[`.sal`]({os.path.basename(st['stage'])}/capture.sal) / [`digital.csv`]({os.path.basename(st['stage'])}/digital.csv)"
        if st.get("decoded_csv"):
            art += f" / [`decoded.csv`]({os.path.basename(st['stage'])}/decoded.csv)"
        if st.get("svg"):
            art += f" / [`svg`](../{os.path.basename(st['svg'])})"
        md_lines.append(f"| `{st['stage']}` | **{st['status']}** | `{st['edges']}` | {st['detail']} | {art} |")

    md_lines.extend([
        "",
        "## Recorded Vector Waveforms",
        "",
        "### MAVLink v2 Inline MITM (`MOD_PAYLOAD`, 3.000 Mbps)",
        "![MAVLink v2 MITM](../13_uav_mavlink_mitm.svg)",
        "",
        "### MAVLink v2 Fault Injection (`FAULT_INJECT`, CRC-16 Low Byte Inverted)",
        "![MAVLink v2 Fault](../14_uav_mavlink_fault.svg)",
        "",
        "### DroneCAN `NodeStatus` over CAN-FD BRS (500 kbps → 2 Mbps, HW CRC-17)",
        "![DroneCAN CAN-FD BRS](../15_uav_dronecan_fd_brs.svg)",
        "",
        "### DShot600 (`MOD_PAYLOAD`, HW CRC-4) + Inverted SBUS `8E2`",
        "![DShot600 and SBUS](../16_uav_dshot600_sbus.svg)",
        "",
        "## Unified Wireshark Capture Summary (`tshark -r metal4_uav_live.pcapng`)",
        "",
        "```text",
        dis_sum.stdout.strip(),
        "```",
        "",
    ])

    report_path = os.path.join(args.out_dir, "LIVE_TEST_REPORT.md")
    with open(report_path, "w", encoding="utf-8") as fh:
        fh.write("\n".join(md_lines))

    print(f"\nALL 5/5 STAGES RECORDED & VERIFIED!", flush=True)
    print(f"  PCAPNG : {pcap_path} ({len(pkt_lines)} packets, {os.path.getsize(pcap_path)} bytes)", flush=True)
    print(f"  Report : {report_path}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
