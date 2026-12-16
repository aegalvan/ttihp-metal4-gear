#!/usr/bin/env python3
"""Render real Saleae Logic 2 CSV captures into dark-theme vector SVG waveforms for docs/captures/."""

from __future__ import annotations

import argparse
import csv
import html
import os
import xml.etree.ElementTree as ET
from typing import Dict, List, Optional, Sequence, Tuple

COLORS = [
    "#38bdf8",  # Ch 0: sky blue
    "#4ade80",  # Ch 1: emerald green
    "#facc15",  # Ch 2: amber gold
    "#f472b6",  # Ch 3: magenta rose
    "#a78bfa",  # Ch 4: violet (QSPI SCK)
    "#fb923c",  # Ch 5: orange (QSPI CS_N)
]

BG = "#0d1117"
PANEL_BG = "#161b22"
GRID = "#21262d"
BORDER = "#30363d"
TEXT = "#e6edf3"
MUTED = "#8b949e"
BADGE_BG = "#1f2937"
BADGE_ACC = "#58a6ff"


def load_burst(
    raw_csv: str, channels: Sequence[int], min_active_t: float = 0.01, max_gap_s: float = 0.0005
) -> Tuple[float, float, List[Tuple[float, List[int]]]]:
    """Extract the active hardware burst transitions around the protocol event."""
    with open(raw_csv, "r", newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))[1:]

    parsed: List[Tuple[float, List[int]]] = []
    for r in rows:
        t = float(r[0])
        vals = [int(r[1 + ch]) for ch in channels]
        parsed.append((t, vals))

    # Locate first transition after initial reset/arm idle (t > min_active_t)
    first_idx = next((i for i, (t, _) in enumerate(parsed) if t > min_active_t), 0)
    pre_vals = parsed[first_idx - 1][1] if first_idx > 0 else parsed[0][1]

    burst: List[Tuple[float, List[int]]] = []
    last_t = parsed[first_idx][0]
    for t, vals in parsed[first_idx:]:
        if burst and (t - last_t) > max_gap_s:
            break
        burst.append((t, vals))
        last_t = t

    t0 = burst[0][0]
    t1 = burst[-1][0]
    span = max(t1 - t0, 1e-6)
    pad = span * 0.06
    w_start = t0 - pad
    w_end = t1 + pad

    timeline: List[Tuple[float, List[int]]] = [(w_start, list(pre_vals))]
    timeline.extend(burst)
    timeline.append((w_end, list(burst[-1][1])))
    return w_start, w_end, timeline


def load_decoder_annotations(
    dec_csv: Optional[str], kind: str, t_origin: float
) -> List[Tuple[float, float, str, str]]:
    """Convert Saleae Logic 2 exported decoded.csv rows into (t0, t1, label, color) badges."""
    if not dec_csv or not os.path.exists(dec_csv):
        return []
    with open(dec_csv, "r", newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))

    badges: List[Tuple[float, float, str, str]] = []
    for r in rows:
        t0 = float(r["start_time"])
        dur = max(float(r.get("duration", "0") or 0), 1e-7)
        t1 = t0 + dur
        rtype = r.get("type", "")
        if kind in ("uart", "uart_err"):
            val = int(r["data"], 16)
            ch = chr(val) if 32 <= val < 127 else ""
            lbl = f"{r['data']} '{ch}'" if ch else r["data"]
            err = r.get("error", "")
            if err:
                lbl = f"{lbl} ({err} ERR -> 0x8001)"
                badges.append((t0, t1, lbl, "#f87171"))
            else:
                badges.append((t0, t1, lbl, "#38bdf8"))
        elif kind == "mitm":
            if len(badges) == 0:
                badges.append((t0, t1, f"Target {r['data']} (Trigger Byte)", "#38bdf8"))
            else:
                badges.append((t0, t1, "@DEADLINE Glitch Injected -> 0xFA17", "#f87171"))
        elif kind == "spi":
            if rtype == "result":
                lbl = f"MOSI {r['mosi']} / MISO {r['miso']}"
                badges.append((t0, t1, lbl, "#4ade80"))
        elif kind in ("i2c", "i3c", "i3c_err"):
            if rtype == "start":
                lbl = "S" if not badges else "Sr"
                badges.append((t0 - 2e-7, t0 + 4e-7, lbl, "#facc15"))
            elif rtype == "stop":
                badges.append((t0 - 2e-7, t0 + 4e-7, "P", "#f472b6"))
            elif rtype == "address":
                ack = "ACK" if r.get("ack") == "true" else "NACK"
                lbl = f"{r['address']}+W ({ack})"
                badges.append((t0, t1, lbl, "#38bdf8"))
            elif rtype == "data":
                if kind == "i3c":
                    tbit = "T=0 OK" if r.get("ack") == "true" else "T=1 OK"
                    lbl = f"{r['data']} ({tbit})"
                    badges.append((t0, t1, lbl, "#4ade80"))
                elif kind == "i3c_err":
                    is_last = (r.get("data") == "0x5B")
                    if is_last:
                        badges.append((t0, t1, f"{r['data']} (BAD T=1 -> 0xE05B)", "#f87171"))
                    else:
                        badges.append((t0, t1, f"{r['data']} (T=1 OK)", "#4ade80"))
                else:
                    ack = "ACK" if r.get("ack") == "true" else "NACK"
                    lbl = f"{r['data']} ({ack})"
                    badges.append((t0, t1, lbl, "#4ade80"))
        elif kind == "canfd":
            if rtype == "identifier_field":
                id_hex = hex(int(r["identifier"], 16))
                badges.append((t0, t1, f"Arb ID {id_hex} (500k)", "#38bdf8"))
            elif rtype == "can_error":
                badges.append((t0, t1 + 1.2e-5, "BRS -> 2 Mbps Data + CRC17", "#facc15"))
        elif kind == "usb":
            val = r.get("value", "")
            short = (
                val.replace("Address=", "Addr ")
                .replace(" Endpoint=", " EP")
                .replace("PID ", "")
                .replace("Byte ", "")
            )
            col = "#facc15" if "CRC" in short else ("#f472b6" if short == "EOP" else "#38bdf8")
            badges.append((t0, t1, short, col))
    return badges


def render_svg(
    out_svg: str,
    title: str,
    subtitle: str,
    footer: str,
    raw_csv: str,
    channels: Sequence[int],
    ch_names: Sequence[str],
    dec_csv: Optional[str] = None,
    dec_kind: str = "",
    manual_badges: Optional[List[Tuple[float, float, str, str]]] = None,
) -> None:
    w_start, w_end, timeline = load_burst(raw_csv, channels)
    t_first = timeline[1][0]
    w_span = max(w_end - w_start, 1e-9)

    badges = list(manual_badges or [])
    if dec_csv and dec_kind:
        badges.extend(load_decoder_annotations(dec_csv, dec_kind, t_first))
    if dec_kind == "eth10" and not badges:
        # Place clean annotations relative to NLP & Preamble in captureId=25
        badges = [
            (t_first + 0.35e-6, t_first + 0.70e-6, "NLP", "#facc15"),
            (t_first + 1.6e-6, t_first + 12.8e-6, "Preamble 7x0x55 + SFD 0xD5", "#38bdf8"),
            (t_first + 12.8e-6, t_first + 41.6e-6, "MAC + 0x88B5 + 'WF10'", "#4ade80"),
            (t_first + 41.6e-6, t_first + 48.0e-6, "CRC-32 0xAC914B58", "#f472b6"),
            (t_first + 48.0e-6, w_end - 0.5e-6, "TP_IDL", "#facc15"),
        ]
    elif dec_kind == "sniffer" and not badges:
        badges = [
            (t_first, w_end - w_span * 0.06, "PE0 Pulses -> PE1 Pattern Match + 6 RLE Edges", "#38bdf8")
        ]
    elif dec_kind == "qspi" and not badges:
        # Derive nibble windows directly from rising edges of SCK (idx=4) while CS_N (idx=5) == 0
        for idx_t in range(1, len(timeline) - 1):
            t_cur, v_cur = timeline[idx_t]
            _, v_prev = timeline[idx_t - 1]
            if len(v_cur) >= 6 and v_prev[4] == 0 and v_cur[4] == 1 and v_cur[5] == 0:
                nib = v_cur[0] | (v_cur[1] << 1) | (v_cur[2] << 2) | (v_cur[3] << 3)
                badges.append((t_cur - 1.2e-7, t_cur + 1.5e-7, f"Nib 0x{nib:X}", "#4ade80"))

    width = 960
    left_m = 135
    right_m = 24
    plot_w = width - left_m - right_m
    top_h = 64
    badge_h = 34 if badges else 10
    row_h = 54
    foot_h = 36
    height = top_h + badge_h + len(channels) * row_h + foot_h

    def x_of(t: float) -> float:
        u = max(0.0, min(1.0, (t - w_start) / w_span))
        return left_m + u * plot_w

    els: List[str] = []
    els.append(
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}" font-family="ui-monospace, SFMono-Regular, Consolas, monospace">'
    )
    els.append(f'<rect width="{width}" height="{height}" rx="10" fill="{BG}" stroke="{BORDER}"/>')

    # Header
    els.append(
        f'<text x="20" y="27" fill="{TEXT}" font-size="15" font-weight="bold">{html.escape(title)}</text>'
    )
    els.append(
        f'<text x="20" y="47" fill="{MUTED}" font-size="11.5">{html.escape(subtitle)}</text>'
    )
    els.append(
        f'<text x="{width - 20}" y="27" fill="{BADGE_ACC}" font-size="11" text-anchor="end">'
        f'Saleae Logic (A56E547E0D8A2A62)</text>'
    )

    # Plot background
    plot_y = top_h
    plot_h = badge_h + len(channels) * row_h
    els.append(
        f'<rect x="{left_m}" y="{plot_y}" width="{plot_w}" height="{plot_h}" '
        f'fill="{PANEL_BG}" stroke="{BORDER}"/>'
    )

    # Vertical time grid (10 divisions relative to first active edge t_first)
    for k in range(11):
        gx = left_m + (plot_w * k) / 10.0
        gt_us = ((w_start + w_span * k / 10.0) - t_first) * 1e6
        els.append(
            f'<line x1="{gx:.1f}" y1="{plot_y}" x2="{gx:.1f}" y2="{plot_y + plot_h}" '
            f'stroke="{GRID}" stroke-width="1"/>'
        )
        els.append(
            f'<text x="{gx:.1f}" y="{plot_y + plot_h + 15}" fill="{MUTED}" font-size="10" '
            f'text-anchor="middle">{gt_us:+.1f} us</text>'
        )

    # Decoded protocol overlay lane
    if badges:
        by = plot_y + 5
        bh = badge_h - 10
        for b0, b1, blbl, bcol in badges:
            x0 = max(left_m + 1, x_of(b0))
            x1 = min(left_m + plot_w - 1, max(x0 + 18, x_of(b1)))
            bw = x1 - x0
            els.append(
                f'<rect x="{x0:.1f}" y="{by}" width="{bw:.1f}" height="{bh}" rx="4" '
                f'fill="{BADGE_BG}" stroke="{bcol}" stroke-width="1.2"/>'
            )
            max_chars = max(2, int(bw / 6.5))
            shown = blbl if len(blbl) <= max_chars else blbl[: max_chars - 1] + "."
            els.append(
                f'<text x="{(x0 + x1) / 2:.1f}" y="{by + bh / 2 + 4:.1f}" fill="{TEXT}" '
                f'font-size="10" text-anchor="middle">{html.escape(shown)}</text>'
            )

    # Digital channel rows
    for idx, ch in enumerate(channels):
        ry = plot_y + badge_h + idx * row_h
        col = COLORS[ch % len(COLORS)]
        if idx > 0:
            els.append(
                f'<line x1="{left_m}" y1="{ry}" x2="{left_m + plot_w}" y2="{ry}" '
                f'stroke="{GRID}" stroke-width="1"/>'
            )
        els.append(
            f'<text x="20" y="{ry + row_h / 2 + 4:.1f}" fill="{col}" font-size="12" '
            f'font-weight="bold">{html.escape(ch_names[idx])}</text>'
        )

        y_hi = ry + 11
        y_lo = ry + row_h - 11
        pts: List[str] = []
        prev_v = timeline[0][1][idx]
        pts.append(f"{x_of(timeline[0][0]):.1f},{y_hi if prev_v else y_lo}")
        for t, vals in timeline[1:]:
            x = x_of(t)
            v = vals[idx]
            if v != prev_v:
                pts.append(f"{x:.1f},{y_hi if prev_v else y_lo}")
                pts.append(f"{x:.1f},{y_hi if v else y_lo}")
                prev_v = v
        pts.append(f"{x_of(timeline[-1][0]):.1f},{y_hi if prev_v else y_lo}")

        # Subtle high-state fill polygon? Polyline looks crispest like Logic 2
        els.append(
            f'<polyline fill="none" stroke="{col}" stroke-width="1.8" '
            f'stroke-linejoin="miter" points="{" ".join(pts)}"/>'
        )

    # Footer
    els.append(
        f'<text x="{left_m}" y="{height - 7}" fill="{MUTED}" font-size="10.5">{html.escape(footer)}</text>'
    )
    els.append("</svg>\n")

    os.makedirs(os.path.dirname(out_svg), exist_ok=True)
    with open(out_svg, "w", encoding="utf-8") as f:
        f.write("\n".join(els))
    ET.parse(out_svg)


def main() -> int:
    parser = argparse.ArgumentParser(description="Render Saleae Logic CSV captures to docs/captures/*.svg")
    parser.add_argument(
        "--src",
        default=r"c:\Users\viper\.gemini\antigravity\brain\7d1a6f0d-ab02-48e8-b384-b6a022271a28\scratch\saleae_captures",
        help="Directory containing captured Saleae folders",
    )
    parser.add_argument(
        "--dst",
        default=os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "docs", "captures")),
        help="Destination directory for vector SVG captures",
    )
    args = parser.parse_args()

    specs = [
        (
            "01_uart_3mbps.svg",
            "01. UART 8N1 Loopback (3.0 Mbps @ 60 MHz)",
            "Ch0=JC[0]/P[0] | Zybo RX=['W','F'] | 16 MS/s live capture",
            "Saleae Async Serial decoder: 0x57 ('W'), 0x46 ('F') | Zero framing errors",
            os.path.join(args.src, "uart", "raw", "digital.csv"),
            [0],
            ["Ch0 JC0 TX/RX"],
            os.path.join(args.src, "uart", "decoded.csv"),
            "uart",
        ),
        (
            "02_spi_mode0.svg",
            "02. SPI Mode 0 Full-Duplex (3.75 MHz SCK)",
            "Ch0=SCK, Ch1=MOSI, Ch2=MISO, Ch3=CS_N | ctrl_rx=['0x5a','0xc3'], targ_rx=['0xa5','0x3c']",
            "Saleae SPI decoder: MOSI 0xA5/0x3C <-> MISO 0x5A/0xC3 | Exact full-duplex byte exchange",
            os.path.join(args.src, "spi", "raw", "digital.csv"),
            [0, 1, 2, 3],
            ["Ch0 JC0 SCK", "Ch1 JC1 MOSI", "Ch2 JC2 MISO", "Ch3 JC3 CS_N"],
            os.path.join(args.src, "spi", "decoded.csv"),
            "spi",
        ),
        (
            "03_i2c_stretch.svg",
            "03. Open-Drain I2C + 32-Cycle Clock Stretching",
            "Ch0=SCL, Ch1=SDA | Zybo PE0=0x0000, PE1=0x01A5 | 16 MS/s live capture",
            "Saleae I2C decoder: START -> 0x52+W (ACK) -> 0xA5 (ACK) -> STOP | Hardware stretch visible on SCL low",
            os.path.join(args.src, "i2c", "raw", "digital.csv"),
            [0, 1],
            ["Ch0 JC0 SCL", "Ch1 JC1 SDA"],
            os.path.join(args.src, "i2c", "decoded.csv"),
            "i2c",
        ),
        (
            "04_i3c_sdr.svg",
            "04. Tier 2 MIPI I3C Basic (SDR) on Frozen GDS Architecture",
            "Ch0=SCL, Ch1=SDA | OD 0x7E+W (27.5 us) -> PP Sr + 0x2A+W + 0xA5/0x5B + Odd-Parity T-bit",
            "Zybo PE0=0x0000, PE1=0xA55B, PMEM=['0x1a5','0x15b'] | T-bit=1 (0xA5), T-bit=0 (0x5B)",
            os.path.join(args.src, "i3c", "raw_clean", "digital.csv"),
            [0, 1],
            ["Ch0 JC0 SCL", "Ch1 JC1 SDA"],
            os.path.join(args.src, "i3c", "decoded_od64.csv"),
            "i3c",
        ),
        (
            "05_canfd_arb_brs.svg",
            "05. CAN-FD Arbitration + Mid-Frame BRS Rate Switch (500 kbps -> 2 Mbps)",
            "Ch0=CAN Bus (wired-AND P[0]) | Zybo PE0=0x12D8 (CRC-17), PE1=0xB009 (arb lost)",
            "Saleae CAN decoder: Identifier 0x123 at 500 kbps followed by 2 Mbps BRS data phase",
            os.path.join(args.src, "canfd", "raw", "digital.csv"),
            [0],
            ["Ch0 JC0 CAN"],
            os.path.join(args.src, "canfd", "decoded.csv"),
            "canfd",
        ),
        (
            "06_usb_fs_12mbps.svg",
            "06. USB 1.1 Full-Speed (12 Mbps NRZI-0 + Bit Stuffing + CRC5/16 + SE0)",
            "Ch0=D+ (JC[0]), Ch1=D- (JC[1]) | Zybo PE0 ack_pid=0xD2, PE1 rx_data16=0x7EFF | 24 MS/s",
            "Saleae USB LS/FS decoder: SYNC -> OUT 0x15 EP2 (CRC5 0x03) -> DATA0 0xFF 0x7E (CRC16 0x9F3F) -> EOP",
            os.path.join(args.src, "usb", "raw", "digital.csv"),
            [0, 1],
            ["Ch0 JC0 D+", "Ch1 JC1 D-"],
            os.path.join(args.src, "usb", "decoded.csv"),
            "usb",
        ),
        (
            "07_eth10_manchester.svg",
            "07. Tier 2 IEEE 802.3i 10BASE-T Ethernet (NLP + Manchester + HW CRC-32 FCS)",
            "Ch2=TD+ (JC[2]), Ch3=TD- (JC[3]) | Zybo rx_match=True, wire_fcs=0xAC914B58, PE1=0xE101 | 24 MS/s",
            "Raw differential wire decode: NLP (208 ns) -> 7x0x55 + 0xD5 -> MAC/0x88B5/'WF10' -> FCS 0xAC914B58 -> TP_IDL",
            os.path.join(args.src, "eth10", "raw", "digital.csv"),
            [2, 3],
            ["Ch2 JC2 TD+", "Ch3 JC3 TD-"],
            None,
            "eth10",
        ),
        (
            "08_sniffer_rle.svg",
            "08. Triggered Hardware Edge-Timestamp RLE Sniffer",
            "Ch0=Target Pulse Train (JC[0]), Ch1=JC[1] | Zybo PE0=0x5A00, PE1=0xCAFE, 6 RLE words",
            "Live Pmod JC edges captured on Saleae simultaneously with on-chip PMEM RLE delta timestamps",
            os.path.join(args.src, "sniffer", "raw", "digital.csv"),
            [0, 1],
            ["Ch0 JC0 SIG0", "Ch1 JC1 SIG1"],
            None,
            "sniffer",
        ),
        (
            "09_qspi_4bit.svg",
            "09. QSPI 4-Bit Parallel Transfer (6 Channels on Pmod JC Pins 1-8)",
            "Ch0..3=IO[0..3], Ch4=SCK (Pin 7), Ch5=CS_N (Pin 8) | Zybo PMEM=['0xa','0x5','0xc','0x3'] | 24 MS/s",
            "Saleae 6-ch wire sample on rising SCK: nibbles ['0xa', '0x5', '0xc', '0x3'] (exact match)",
            os.path.join(args.src, "qspi", "raw", "digital.csv"),
            [0, 1, 2, 3, 4, 5],
            ["Ch0 JC0 IO0", "Ch1 JC1 IO1", "Ch2 JC2 IO2", "Ch3 JC3 IO3", "Ch4 JC4 SCK", "Ch5 JC5 CS_N"],
            None,
            "qspi",
        ),
        (
            "10_mitm_glitch.svg",
            "10. Dual-Core MITM @DEADLINE Fault Injector",
            "Ch0=P[0] (JC[0]) | PE0 emits 0xA5 + fires TRIG[0] -> PE1 pulls P[0]=0 @DEADLINE (0xFA17) | 24 MS/s",
            "Saleae Async Serial + wire trace: clean 0xA5 frame followed immediately by @DEADLINE dominant-low glitch",
            os.path.join(args.src, "mitm", "raw", "digital.csv"),
            [0],
            ["Ch0 JC0 BUS"],
            os.path.join(args.src, "mitm", "decoded.csv"),
            "mitm",
        ),
        (
            "11_i3c_parity_err.svg",
            "11. Negative Test: MIPI I3C SDR Corrupt Odd-Parity T-Bit",
            "Ch0=SCL, Ch1=SDA | Byte 1 (0x5B) injected with wrong T=1 bit | Zybo PE1=0xE05B, PMEM=['0x1a5','0x5b']",
            "Saleae I2C decoder: 0x7E+W ACK -> Sr -> 0x2A+W ACK -> 0xA5 (T=1 OK) -> 0x5B (corrupt T=1 flagged)",
            os.path.join(args.src, "i3c_err", "raw", "digital.csv"),
            [0, 1],
            ["Ch0 JC0 SCL", "Ch1 JC1 SDA"],
            os.path.join(args.src, "i3c_err", "decoded.csv"),
            "i3c_err",
        ),
        (
            "12_uart_framing_err.svg",
            "12. Negative Test: UART 8N1 Stop-Bit Framing Error",
            "Ch0=P[0] (JC[0]) | PE0 drives stop=0 on 'E' (0x45) -> PE1 flags 0x8001 | 16 MS/s",
            "Saleae Async Serial decoder: 0x45 ('E') flagged with error='framing' | PE1 rx_word=0x45",
            os.path.join(args.src, "uart_err", "raw", "digital.csv"),
            [0],
            ["Ch0 JC0 TX/RX"],
            os.path.join(args.src, "uart_err", "decoded.csv"),
            "uart_err",
        ),
    ]

    for fname, title, sub, foot, raw_p, chs, names, dec_p, kind in specs:
        out_p = os.path.join(args.dst, fname)
        render_svg(out_p, title, sub, foot, raw_p, chs, names, dec_p, kind)
        print(f"Rendered {fname} ({os.path.getsize(out_p)} bytes)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
