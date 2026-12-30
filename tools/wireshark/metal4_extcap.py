#!/usr/bin/env python3
"""Cross-platform Wireshark extcap plugin for Metal Gear (tt_um_metal4_gear).

Streams live PCAPNG with 3 Interface Description Blocks (all if_tsresol = 9 ns):
  - IDB 0 (LINKTYPE_ETHERNET = 1):
      Raw 10BASE-T Ethernet frames OR UART MAVLink v2 wrapped in synthetic
      Ethernet/IPv4/UDP (dst port 14550) for instant mavlink_2_common.lua dissection.
  - IDB 1 (LINKTYPE_CAN_SOCKETCAN = 227):
      Big-endian SocketCAN CAN-FD frames (72 bytes, EFF/FDF/BRS) for native
      Wireshark `canfd` / `uavcan_can` dissection.
  - IDB 2 (LINKTYPE_USER0 = 147):
      Custom Metal Gear `MG4U` metadata + TLV payload carrying 1PPS lock,
      60 MHz hardware cycle timestamp, active firmware ID, MITM mode, CRC status,
      and raw DShot600 / SBUS / CRSF / telemetry bytes.

Sources:
  --source sim            : Offline replay executing real firmware/uav/*.asm on WireForgeSim
  --source serial:<COMx>  : Live Digilent Zybo Z7-10 USB-UART (via tools/zybo_hil.py)
  --source udp:<port>     : Live UDP datagrams from Zynq ARM Ethernet or run_demo.py
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import struct
import sys
import threading
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
TOOLS_DIR = os.path.abspath(os.path.join(SCRIPT_DIR, ".."))
ROOT_DIR = os.path.abspath(os.path.join(TOOLS_DIR, ".."))
FW_UAV_DIR = os.path.join(ROOT_DIR, "firmware", "uav")

for _p in (TOOLS_DIR, ROOT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from asm import AssembledImage, assemble_asm_file  # noqa: E402
from wf_sim import WireForgeSim  # noqa: E402

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------

CLK_HZ = 60_000_000
NS_PER_CYC = 1_000_000_000.0 / CLK_HZ  # 16.666666... ns per 60 MHz clock cycle

LINKTYPE_ETHERNET = 1
LINKTYPE_USER0 = 147
LINKTYPE_CAN_SOCKETCAN = 227

IDB_ETHERNET = 0
IDB_CANFD = 1
IDB_USER0 = 2

# Shared PMEM ABI
PMEM_CTRL_MODE = 0x000
PMEM_CTRL_FW_ID = 0x001
PMEM_CTRL_SEQ = 0x002
PMEM_PPS_STATUS = 0x003
PMEM_CAP_RING = 0x080

MODE_PASS = 0
MODE_MOD = 1
MODE_FAULT = 2
MODE_NAMES = {MODE_PASS: "PASS_THROUGH", MODE_MOD: "MOD_PAYLOAD", MODE_FAULT: "FAULT_INJECT"}

FW_MAVLINK = 1
FW_DRONECAN = 2
FW_DSHOT_SBUS = 3
FW_NAMES = {
    FW_MAVLINK: "mavlink_v2",
    FW_DRONECAN: "dronecan",
    FW_DSHOT_SBUS: "dshot_sbus",
}
FW_FILES = {
    FW_MAVLINK: os.path.join(FW_UAV_DIR, "mavlink_v2_demo.asm"),
    FW_DRONECAN: os.path.join(FW_UAV_DIR, "dronecan_demo.asm"),
    FW_DSHOT_SBUS: os.path.join(FW_UAV_DIR, "dshot_sbus_demo.asm"),
}

PROTO_MAVLINK = 1
PROTO_DRONECAN = 2
PROTO_DSHOT = 3
PROTO_SBUS = 4
PROTO_ETH10 = 5

FLAG_MOD = 0x10
FLAG_FAULT = 0x20
FLAG_CRC_OK = 0x40
FLAG_PPS_LOCK = 0x80

# MG4U USER0 header magic & TLV types
MG4U_MAGIC = b"MG4U"
MG4U_VERSION = 1
TLV_MODE_TEXT = 0x01
TLV_RAW_PAYLOAD = 0x02

# Wireshark extcap control toolbar IDs
CTRL_FW = 0
CTRL_MODE = 1
CTRL_RELOAD = 2
CTRL_STATUS = 3

# Default UDP bridge port (used between run_demo.py and extcap --source udp:19450)
DEFAULT_UDP_PORT = 19450

# CAN-FD SocketCAN flags
CAN_EFF_FLAG = 0x80000000
CANFD_BRS = 0x01
CANFD_ESI = 0x02
CANFD_FDF = 0x04

# Extcap control message constants (Wireshark extcap protocol)
EXTCAP_CTRL_SYNC = 0x54
CTRL_CMD_INITIALIZED = 0
CTRL_CMD_SET = 1
CTRL_CMD_ADD = 2
CTRL_CMD_REMOVE = 3
CTRL_CMD_ENABLE = 4
CTRL_CMD_DISABLE = 5
CTRL_CMD_STATUSBAR = 6
CTRL_CMD_INFORMATION = 7
CTRL_CMD_WARNING = 8
CTRL_CMD_ERROR = 9


@dataclass
class CaptureRecord:
    """One self-describing protocol capture extracted from Metal Gear PMEM."""

    proto: int
    flags: int
    fw_id: int
    mode: int
    timer_cyc24: int
    meta16: int
    payload: bytes
    can_id: int = 0
    extra: int = 0

    def to_json_dict(self) -> Dict[str, object]:
        return {
            "proto": self.proto,
            "flags": self.flags,
            "fw_id": self.fw_id,
            "mode": self.mode,
            "timer_cyc24": self.timer_cyc24,
            "meta16": self.meta16,
            "can_id": self.can_id,
            "extra": self.extra,
            "payload_hex": self.payload.hex(),
        }

    @classmethod
    def from_json_dict(cls, d: Dict[str, object]) -> "CaptureRecord":
        return cls(
            proto=int(d["proto"]),
            flags=int(d.get("flags", 0)),
            fw_id=int(d.get("fw_id", FW_MAVLINK)),
            mode=int(d.get("mode", MODE_PASS)),
            timer_cyc24=int(d.get("timer_cyc24", 0)),
            meta16=int(d.get("meta16", 0)),
            can_id=int(d.get("can_id", 0)),
            extra=int(d.get("extra", 0)),
            payload=bytes.fromhex(str(d.get("payload_hex", ""))),
        )


# ---------------------------------------------------------------------------
# Pure-Python PCAPNG Writer (SHB + 3 IDBs + EPBs, nanosecond resolution)
# ---------------------------------------------------------------------------

def _pad4(data: bytes) -> bytes:
    rem = len(data) & 3
    return data if rem == 0 else data + b"\x00" * (4 - rem)


def _pcapng_opt(code: int, value: bytes) -> bytes:
    return struct.pack("<HH", code, len(value)) + _pad4(value)


def _pcapng_block(block_type: int, body: bytes) -> bytes:
    total_len = 12 + len(body)
    return struct.pack("<II", block_type, total_len) + body + struct.pack("<I", total_len)


def build_shb(user_appl: str = "Metal Gear (tt_um_metal4_gear) extcap") -> bytes:
    opts = (
        _pcapng_opt(4, user_appl.encode("utf-8"))
        + struct.pack("<HH", 0, 0)
    )
    body = struct.pack("<IHHq", 0x1A2B3C4D, 1, 0, -1) + opts
    return _pcapng_block(0x0A0D0D0A, body)


def build_idb(linktype: int, name: str, description: str, snaplen: int = 65535) -> bytes:
    opts = (
        _pcapng_opt(2, name.encode("utf-8"))
        + _pcapng_opt(3, description.encode("utf-8"))
        + _pcapng_opt(9, struct.pack("<B", 9))  # if_tsresol = 10^-9 s (nanoseconds)
        + struct.pack("<HH", 0, 0)
    )
    body = struct.pack("<HHI", linktype, 0, snaplen) + opts
    return _pcapng_block(0x00000001, body)


def build_epb(interface_id: int, ts_ns: int, packet: bytes) -> bytes:
    ts_hi = (ts_ns >> 32) & 0xFFFFFFFF
    ts_lo = ts_ns & 0xFFFFFFFF
    cap_len = len(packet)
    body = struct.pack("<IIIII", interface_id, ts_hi, ts_lo, cap_len, cap_len) + _pad4(packet)
    return _pcapng_block(0x00000006, body)


def build_pcapng_header() -> bytes:
    return (
        build_shb()
        + build_idb(
            LINKTYPE_ETHERNET,
            "metal4_eth_mavlink",
            "Metal Gear 10BASE-T / Synthetic UDP:14550 MAVLink v2",
        )
        + build_idb(
            LINKTYPE_CAN_SOCKETCAN,
            "metal4_canfd",
            "Metal Gear CAN-FD / DroneCAN (SocketCAN)",
        )
        + build_idb(
            LINKTYPE_USER0,
            "metal4_uav_meta",
            "Metal Gear USER0 Telemetry + DShot600/SBUS",
        )
    )


# ---------------------------------------------------------------------------
# Packet Encoders for IDB 0 (ETH/UDP MAVLink), IDB 1 (CAN-FD), IDB 2 (USER0)
# ---------------------------------------------------------------------------

def _ipv4_checksum(hdr: bytes) -> int:
    if len(hdr) & 1:
        hdr += b"\x00"
    total = sum(struct.unpack(f"!{len(hdr) // 2}H", hdr))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return (~total) & 0xFFFF


def wrap_mavlink_udp_eth(mav_bytes: bytes, seq: int = 0) -> bytes:
    """Wrap raw MAVLink v2 bytes in Ethernet + IPv4 + UDP (dst port 14550)."""
    dst_mac = b"\x02\x57\x46\x00\x00\x02"
    src_mac = b"\x02\x57\x46\x00\x00\x01"
    eth_hdr = dst_mac + src_mac + struct.pack("!H", 0x0800)

    src_ip = b"\x0a\x2a\x00\x01"  # 10.42.0.1
    dst_ip = b"\x0a\x2a\x00\x02"  # 10.42.0.2
    udp_len = 8 + len(mav_bytes)
    ip_total = 20 + udp_len

    ip_no_ck = struct.pack(
        "!BBHHHBBH4s4s",
        0x45, 0, ip_total, seq & 0xFFFF, 0x4000, 64, 17, 0, src_ip, dst_ip,
    )
    ip_ck = _ipv4_checksum(ip_no_ck)
    ip_hdr = ip_no_ck[:10] + struct.pack("!H", ip_ck) + ip_no_ck[12:]

    udp_no_ck = struct.pack("!HHHH", 14551, 14550, udp_len, 0)
    # UDP checksum over pseudo-header + UDP header + payload
    pseudo = src_ip + dst_ip + struct.pack("!BBH", 0, 17, udp_len)
    udp_ck = _ipv4_checksum(pseudo + udp_no_ck + mav_bytes)
    if udp_ck == 0:
        udp_ck = 0xFFFF
    udp_hdr = struct.pack("!HHHH", 14551, 14550, udp_len, udp_ck)
    return eth_hdr + ip_hdr + udp_hdr + mav_bytes


def encode_socketcan_fd(can_id: int, data: bytes, brs: bool = True, esi: bool = False) -> bytes:
    """Build a 72-byte SocketCAN CAN-FD frame (big-endian can_id + EFF flag)."""
    assert len(data) <= 64
    flags = CANFD_FDF | (CANFD_BRS if brs else 0) | (CANFD_ESI if esi else 0)
    padded = data + bytes(64 - len(data))
    return struct.pack(">IBBBB", (can_id & 0x1FFFFFFF) | CAN_EFF_FLAG, len(data), flags, 0, 0) + padded


def encode_metal4_user0(rec: CaptureRecord, ts_ns: int) -> bytes:
    """Encode custom MG4U USER0 header + TLVs for metal4_uav.lua.

    Header layout (24 bytes, big-endian):
      0..3  : Magic "MG4U"
      4     : Version (1)
      5     : Active firmware ID (1=MAVLink, 2=DroneCAN, 3=DShot/SBUS)
      6     : MITM mode (0=Pass-Through, 1=MOD Payload, 2=Fault Inject)
      7     : Flags (0x10=MOD, 0x20=FAULT, 0x40=CRC_OK, 0x80=PPS_LOCK)
      8     : Proto ID (1=MAVLink, 2=DroneCAN, 3=DShot600, 4=SBUS, 5=ETH10)
      9     : Reserved (0)
      10..11: Meta16 (msgid / CAN_ID_LO / raw DShot / SBUS parity errors)
      12..15: 24-bit 60 MHz hardware timer value (stored in uint32)
      16..23: Unwrapped nanosecond timestamp (uint64)
    TLVs:
      [type: u8][len: u16 BE][value: bytes]
      0x01: ASCII mode/annotation string
      0x02: Raw wire payload bytes (DShot 2B BE, SBUS 25B, MAVLink, DroneCAN, etc.)
    """
    hdr = struct.pack(
        ">4sBBBBBBHIQ",
        MG4U_MAGIC,
        MG4U_VERSION,
        rec.fw_id & 0xFF,
        rec.mode & 0xFF,
        rec.flags & 0xFF,
        rec.proto & 0xFF,
        0,
        rec.meta16 & 0xFFFF,
        rec.timer_cyc24 & 0xFFFFFF,
        ts_ns & 0xFFFFFFFFFFFFFFFF,
    )
    mode_lbl = MODE_NAMES.get(rec.mode, f"MODE_{rec.mode}").encode("ascii")
    tlv1 = struct.pack(">BH", TLV_MODE_TEXT, len(mode_lbl)) + mode_lbl
    tlv2 = struct.pack(">BH", TLV_RAW_PAYLOAD, len(rec.payload)) + rec.payload
    return hdr + tlv1 + tlv2


# ---------------------------------------------------------------------------
# Timestamp Unwrapper (24-bit 60 MHz hardware counter -> monotonic uint64 ns)
# ---------------------------------------------------------------------------

class TimestampUnwrapper:
    """Converts wrapping 24-bit 60 MHz hardware cycles into monotonic ns timestamps."""

    WRAP = 1 << 24

    def __init__(self, base_epoch_ns: Optional[int] = None) -> None:
        self._base_ns = time.time_ns() if base_epoch_ns is None else base_epoch_ns
        self._prev_cyc: Optional[int] = None
        self._high_cyc = 0

    def to_ns(self, cyc24: int, advance_epoch_cyc: int = 0) -> int:
        cyc24 &= 0xFFFFFF
        if self._prev_cyc is not None and cyc24 < self._prev_cyc:
            self._high_cyc += self.WRAP
        self._prev_cyc = cyc24
        total_cyc = self._high_cyc + cyc24 + advance_epoch_cyc
        return self._base_ns + int(round(total_cyc * NS_PER_CYC))


# ---------------------------------------------------------------------------
# PMEM Capture Ring Decoder (Shared between Zybo Serial & WireForgeSim)
# ---------------------------------------------------------------------------

def decode_pmem_records(pmem: List[int], fw_id: int, mode: int) -> List[CaptureRecord]:
    """Decode sequential self-describing capture records from PMEM[0x080..0x1FF]."""
    seq = pmem[PMEM_CTRL_SEQ] & 0xFFFF
    records: List[CaptureRecord] = []
    ptr = PMEM_CAP_RING

    for _ in range(seq):
        if ptr + 4 > len(pmem):
            break
        w0 = pmem[ptr] & 0xFFFF
        t_lo = pmem[ptr + 1] & 0xFFFF
        t_hi = pmem[ptr + 2] & 0xFF
        meta16 = pmem[ptr + 3] & 0xFFFF

        byte_len = (w0 >> 8) & 0xFF
        flags = w0 & 0xF0
        proto = w0 & 0x0F
        timer24 = t_lo | (t_hi << 16)

        if proto == PROTO_DRONECAN:
            # Layout: +4..+7 CAN ID BE bytes, +8..+15 8B payload, +16..+17 wire CRC-17
            if ptr + 18 > len(pmem):
                break
            id_bytes = bytes(pmem[ptr + 4 + i] & 0xFF for i in range(4))
            can_id = int.from_bytes(id_bytes, "big") & 0x1FFFFFFF
            payload = bytes(pmem[ptr + 8 + i] & 0xFF for i in range(8))
            crc_wire = (pmem[ptr + 16] & 0xFFFF) | ((pmem[ptr + 17] & 0x1) << 16)
            records.append(CaptureRecord(
                proto=proto,
                flags=flags,
                fw_id=fw_id,
                mode=mode,
                timer_cyc24=timer24,
                meta16=meta16,
                can_id=can_id,
                extra=crc_wire,
                payload=payload,
            ))
            ptr += 18
        else:
            if ptr + 4 + byte_len > len(pmem):
                break
            payload = bytes(pmem[ptr + 4 + i] & 0xFF for i in range(byte_len))
            records.append(CaptureRecord(
                proto=proto,
                flags=flags,
                fw_id=fw_id,
                mode=mode,
                timer_cyc24=timer24,
                meta16=meta16,
                payload=payload,
            ))
            ptr += 4 + byte_len
            # dshot_sbus_demo aligns SBUS at fixed PMEM 0x088
            if fw_id == FW_DSHOT_SBUS and proto == PROTO_DSHOT and ptr < 0x088:
                ptr = 0x088

    return records


# ---------------------------------------------------------------------------
# Offline Firmware Execution Engine (runs real .asm on WireForgeSim)
# ---------------------------------------------------------------------------

_IMG_CACHE: Dict[int, AssembledImage] = {}
_BURST_CACHE: Dict[Tuple[int, int], List[CaptureRecord]] = {}


def load_fw_image(fw_id: int) -> AssembledImage:
    if fw_id not in _IMG_CACHE:
        path = FW_FILES[fw_id]
        _IMG_CACHE[fw_id] = assemble_asm_file(path)
    return _IMG_CACHE[fw_id]


def run_fw_sim_burst(fw_id: int, mode: int, pps_lock: bool = True) -> List[CaptureRecord]:
    """Execute real assembled UAV .asm firmware on WireForgeSim and return CaptureRecords."""
    key = (fw_id, mode)
    if key in _BURST_CACHE:
        return _BURST_CACHE[key]

    img = load_fw_image(fw_id)
    sim = WireForgeSim()
    for addr, val in img.pmem_init.items():
        sim.pmem[addr] = val & 0xFFFF
    sim.pmem[PMEM_CTRL_MODE] = mode & 0xFFFF
    sim.pmem[PMEM_CTRL_FW_ID] = fw_id & 0xFFFF
    sim.pmem[PMEM_CTRL_SEQ] = 0

    sim.load_program(0, img.pe0_words, start_halted=False)
    sim.load_program(1, img.pe1_words, start_halted=False)

    # DShot600 + 25-byte 100kbaud SBUS takes ~210k cycles; MAVLink/DroneCAN take <30k cycles
    max_cyc = 300_000 if fw_id == FW_DSHOT_SBUS else 80_000
    ext_i = 0x01 if pps_lock else 0x00
    sim.run(max_cyc, stim_fn=lambda _t, _s: (0xFF, ext_i), stop_on_halt=True, record=False)

    recs = decode_pmem_records(sim.pmem, fw_id=fw_id, mode=mode)
    _BURST_CACHE[key] = recs
    return recs


# ---------------------------------------------------------------------------
# Record -> PCAPNG EPB(s) emitter
# ---------------------------------------------------------------------------

def emit_record_epbs(
    out_stream,
    rec: CaptureRecord,
    ts_ns: int,
    eth_seq: int,
) -> int:
    """Write one or more PCAPNG EPB blocks for `rec` across IDBs 0/1/2. Returns packets written."""
    written = 0
    if rec.proto == PROTO_MAVLINK:
        eth_pkt = wrap_mavlink_udp_eth(rec.payload, seq=eth_seq)
        out_stream.write(build_epb(IDB_ETHERNET, ts_ns, eth_pkt))
        written += 1
        # Companion USER0 metadata packet (1PPS, hardware timer, MITM mode)
        out_stream.write(build_epb(IDB_USER0, ts_ns + 1, encode_metal4_user0(rec, ts_ns)))
        written += 1
    elif rec.proto == PROTO_ETH10:
        out_stream.write(build_epb(IDB_ETHERNET, ts_ns, rec.payload))
        written += 1
    elif rec.proto == PROTO_DRONECAN:
        can_pkt = encode_socketcan_fd(rec.can_id, rec.payload, brs=True, esi=False)
        out_stream.write(build_epb(IDB_CANFD, ts_ns, can_pkt))
        written += 1
        # Companion USER0 metadata packet (CRC-17, 1PPS, MITM mode)
        out_stream.write(build_epb(IDB_USER0, ts_ns + 1, encode_metal4_user0(rec, ts_ns)))
        written += 1
    else:
        # DShot600 (proto=3), SBUS (proto=4), or unknown raw wire layer -> USER0
        out_stream.write(build_epb(IDB_USER0, ts_ns, encode_metal4_user0(rec, ts_ns)))
        written += 1
    out_stream.flush()
    return written


# ---------------------------------------------------------------------------
# Extcap Control Pipe (Toolbar Hot-Swap / MITM Toggle)
# ---------------------------------------------------------------------------

class ControlState:
    def __init__(self, fw_id: int, mode: int) -> None:
        self.lock = threading.Lock()
        self.fw_id = fw_id
        self.mode = mode
        self.reload_requested = False
        self.stop_event = threading.Event()


def _control_write_msg(fd, control_num: int, cmd: int, payload: bytes = b"") -> None:
    if fd is None:
        return
    pkt = struct.pack(">BHBB", EXTCAP_CTRL_SYNC, len(payload) + 2, control_num & 0xFF, cmd & 0xFF) + payload
    try:
        fd.write(pkt)
        fd.flush()
    except OSError:
        pass


def _start_control_reader(ctrl_in_path: Optional[str], ctrl_out_path: Optional[str], state: ControlState) -> None:
    if not ctrl_in_path:
        return

    def _reader() -> None:
        out_fh = None
        try:
            if ctrl_out_path:
                out_fh = open(ctrl_out_path, "wb", buffering=0)
            with open(ctrl_in_path, "rb", buffering=0) as in_fh:
                while not state.stop_event.is_set():
                    hdr = in_fh.read(5)
                    if not hdr or len(hdr) < 5:
                        break
                    sync, msg_len, ctrl_num, cmd = struct.unpack(">BHBB", hdr)
                    if sync != EXTCAP_CTRL_SYNC:
                        continue
                    plen = max(0, msg_len - 2)
                    payload = in_fh.read(plen) if plen else b""
                    if cmd == CTRL_CMD_INITIALIZED:
                        _control_write_msg(out_fh, CTRL_STATUS, CTRL_CMD_STATUSBAR, b"Metal Gear ready")
                    elif cmd == CTRL_CMD_SET:
                        txt = payload.decode("ascii", errors="ignore").strip()
                        with state.lock:
                            if ctrl_num == CTRL_FW and txt in ("1", "2", "3"):
                                state.fw_id = int(txt)
                                state.reload_requested = True
                                msg = f"Switched FW -> {FW_NAMES[state.fw_id]}".encode("ascii")
                                _control_write_msg(out_fh, CTRL_STATUS, CTRL_CMD_STATUSBAR, msg)
                            elif ctrl_num == CTRL_MODE and txt in ("0", "1", "2"):
                                state.mode = int(txt)
                                state.reload_requested = True
                                msg = f"Mode -> {MODE_NAMES[state.mode]}".encode("ascii")
                                _control_write_msg(out_fh, CTRL_STATUS, CTRL_CMD_STATUSBAR, msg)
                            elif ctrl_num == CTRL_RELOAD:
                                state.reload_requested = True
        except OSError:
            pass
        finally:
            if out_fh is not None:
                try:
                    out_fh.close()
                except OSError:
                    pass

    t = threading.Thread(target=_reader, daemon=True)
    t.start()


# ---------------------------------------------------------------------------
# Capture Loops: sim / serial / udp
# ---------------------------------------------------------------------------

def _parse_fw_arg(val: Optional[str]) -> int:
    if not val:
        return FW_MAVLINK
    v = val.strip().lower()
    if v in ("1", "mavlink", "mavlink_v2", "mav"):
        return FW_MAVLINK
    if v in ("2", "dronecan", "uavcan", "canfd", "can"):
        return FW_DRONECAN
    if v in ("3", "dshot", "sbus", "dshot_sbus"):
        return FW_DSHOT_SBUS
    if v in ("all", "cycle"):
        return 0
    return FW_MAVLINK


def _parse_mode_arg(val: Optional[str]) -> int:
    if not val:
        return MODE_PASS
    v = val.strip().lower()
    if v in ("0", "pass", "pass_through", "passthrough"):
        return MODE_PASS
    if v in ("1", "mod", "mod_payload", "spoof"):
        return MODE_MOD
    if v in ("2", "fault", "fault_inject", "corrupt"):
        return MODE_FAULT
    return MODE_PASS


def run_capture_sim(
    fifo_path: str,
    state: ControlState,
    cycle_all: bool,
    rate_hz: float,
    max_packets: int,
) -> int:
    unwrapper = TimestampUnwrapper()
    interval_s = 1.0 / max(0.5, rate_hz)
    epoch_cyc_step = int(CLK_HZ * interval_s)
    epoch_cyc = 0
    total_pkts = 0
    seq = 0

    # Demo sequence when --firmware all: showcases all 3 protocols + all 3 MITM modes
    demo_schedule = [
        (FW_MAVLINK, MODE_PASS),
        (FW_MAVLINK, MODE_MOD),
        (FW_MAVLINK, MODE_FAULT),
        (FW_DRONECAN, MODE_PASS),
        (FW_DRONECAN, MODE_FAULT),
        (FW_DSHOT_SBUS, MODE_PASS),
        (FW_DSHOT_SBUS, MODE_MOD),
        (FW_DSHOT_SBUS, MODE_FAULT),
    ]
    sched_idx = 0

    with open(fifo_path, "wb") as fifo:
        fifo.write(build_pcapng_header())
        fifo.flush()

        while not state.stop_event.is_set():
            if cycle_all:
                fw_id, mode = demo_schedule[sched_idx % len(demo_schedule)]
                sched_idx += 1
            else:
                with state.lock:
                    fw_id, mode = state.fw_id, state.mode
                    state.reload_requested = False

            recs = run_fw_sim_burst(fw_id, mode, pps_lock=True)
            for rec in recs:
                ts_ns = unwrapper.to_ns(rec.timer_cyc24, advance_epoch_cyc=epoch_cyc)
                total_pkts += emit_record_epbs(fifo, rec, ts_ns, eth_seq=seq)
                seq += 1
                if max_packets > 0 and total_pkts >= max_packets:
                    return 0

            epoch_cyc += epoch_cyc_step
            if max_packets == 0:
                time.sleep(interval_s)
    return 0


def run_capture_serial(
    fifo_path: str,
    port: str,
    baud: int,
    state: ControlState,
    rate_hz: float,
    max_packets: int,
) -> int:
    from zybo_hil import SerialZyboTransport, ZyboHilClient

    tr = SerialZyboTransport(port, baud=baud)
    client = ZyboHilClient(tr)
    unwrapper = TimestampUnwrapper()
    interval_s = 1.0 / max(0.2, rate_hz)
    total_pkts = 0
    seq = 0
    loaded_fw = -1
    epoch_cyc = 0

    try:
        client.ping()
        with open(fifo_path, "wb") as fifo:
            fifo.write(build_pcapng_header())
            fifo.flush()

            while not state.stop_event.is_set():
                with state.lock:
                    fw_id, mode = state.fw_id, state.mode
                    need_reload = state.reload_requested or (fw_id != loaded_fw)
                    state.reload_requested = False

                img = load_fw_image(fw_id)
                client.reset_pulse()
                if need_reload or True:
                    client.load_program(0, img.pe0_words, verify=True)
                    client.load_program(1, img.pe1_words, verify=True)
                    loaded_fw = fw_id
                for addr, val in img.pmem_init.items():
                    client.write_pmem_word(addr, val)
                client.write_pmem_word(PMEM_CTRL_MODE, mode)
                client.write_pmem_word(PMEM_CTRL_FW_ID, fw_id)
                client.write_pmem_word(PMEM_CTRL_SEQ, 0)
                client.start_pes(pe0=True, pe1=True, trace_arm=False)

                # Wait briefly for both PEs to halt (or timeout cleanly)
                deadline = time.monotonic() + 1.5
                while time.monotonic() < deadline:
                    if (client.debug_read(0x00) & 0x3) == 0x3:
                        break
                    time.sleep(0.01)

                nrecs = client.read_pmem_word(PMEM_CTRL_SEQ)
                if nrecs > 0:
                    pmem = [0] * 256
                    pmem[PMEM_CTRL_SEQ] = nrecs
                    read_end = min(256, PMEM_CAP_RING + 128)
                    for a in range(PMEM_CAP_RING, read_end):
                        pmem[a] = client.read_pmem_word(a)
                    recs = decode_pmem_records(pmem, fw_id=fw_id, mode=mode)
                    for rec in recs:
                        ts_ns = unwrapper.to_ns(rec.timer_cyc24, advance_epoch_cyc=epoch_cyc)
                        total_pkts += emit_record_epbs(fifo, rec, ts_ns, eth_seq=seq)
                        seq += 1
                        if max_packets > 0 and total_pkts >= max_packets:
                            return 0
                epoch_cyc += int(CLK_HZ * interval_s)
                if max_packets == 0:
                    time.sleep(interval_s)
    finally:
        tr.close()
    return 0


def run_capture_udp(
    fifo_path: str,
    port: int,
    state: ControlState,
    max_packets: int,
) -> int:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", port))
    sock.settimeout(0.5)
    unwrapper = TimestampUnwrapper()
    total_pkts = 0
    seq = 0

    try:
        with open(fifo_path, "wb") as fifo:
            fifo.write(build_pcapng_header())
            fifo.flush()
            while not state.stop_event.is_set():
                try:
                    data, _ = sock.recvfrom(65535)
                except socket.timeout:
                    continue
                if not data:
                    continue
                try:
                    obj = json.loads(data.decode("utf-8"))
                except (UnicodeDecodeError, json.JSONDecodeError):
                    continue
                if obj.get("type") == "stop":
                    break
                items = obj.get("records", [obj]) if isinstance(obj, dict) else []
                for item in items:
                    rec = CaptureRecord.from_json_dict(item)
                    ts_ns = unwrapper.to_ns(rec.timer_cyc24)
                    total_pkts += emit_record_epbs(fifo, rec, ts_ns, eth_seq=seq)
                    seq += 1
                    if max_packets > 0 and total_pkts >= max_packets:
                        return 0
    finally:
        sock.close()
    return 0


# ---------------------------------------------------------------------------
# Wireshark extcap CLI Interface
# ---------------------------------------------------------------------------

def extcap_interfaces() -> None:
    print("extcap {version=1.0.0}{help=https://github.com/Metal-Four/Protocol_Emulator}")
    print("interface {value=metal4_gear}{display=Metal Gear UAV Live Tap (Zybo Z7-10 / Sim)}")
    print(f"control {{number={CTRL_FW}}}{{type=selector}}{{display=Firmware}}")
    print(f"control {{number={CTRL_MODE}}}{{type=selector}}{{display=MITM Mode}}")
    print(f"control {{number={CTRL_RELOAD}}}{{type=button}}{{role=control}}{{display=Reload}}")
    print(f"control {{number={CTRL_STATUS}}}{{type=string}}{{display=Status}}")
    print(f"value {{control={CTRL_FW}}}{{value=1}}{{display=MAVLink v2 (UART)}}{{default=true}}")
    print(f"value {{control={CTRL_FW}}}{{value=2}}{{display=DroneCAN (CAN-FD)}}")
    print(f"value {{control={CTRL_FW}}}{{value=3}}{{display=DShot600 + SBUS}}")
    print(f"value {{control={CTRL_MODE}}}{{value=0}}{{display=Pass-Through}}{{default=true}}")
    print(f"value {{control={CTRL_MODE}}}{{value=1}}{{display=MOD Payload}}")
    print(f"value {{control={CTRL_MODE}}}{{value=2}}{{display=Fault Inject}}")


def extcap_dlts() -> None:
    print(f"dlt {{number={LINKTYPE_ETHERNET}}}{{name=EN10MB}}{{display=Ethernet / UDP:14550 MAVLink v2}}")
    print(f"dlt {{number={LINKTYPE_CAN_SOCKETCAN}}}{{name=CAN_SOCKETCAN}}{{display=SocketCAN / DroneCAN CAN-FD}}")
    print(f"dlt {{number={LINKTYPE_USER0}}}{{name=USER0}}{{display=Metal Gear UAV Meta + DShot600/SBUS}}")


def extcap_config() -> None:
    default_src = os.environ.get("METAL4_EXTCAP_SOURCE", "sim")
    print(
        "arg {number=0}{call=--source}{display=Capture Source}"
        f"{{tooltip=sim, serial:COMx, or udp:19450}}{{type=string}}{{default={default_src}}}"
    )
    print(
        "arg {number=1}{call=--firmware}{display=Active UAV Firmware}"
        "{type=selector}{default=all}"
    )
    print("value {arg=1}{value=all}{display=Cycle All (MAVLink + DroneCAN + DShot/SBUS)}{default=true}")
    print("value {arg=1}{value=mavlink_v2}{display=MAVLink v2 (UART 3 Mbps)}")
    print("value {arg=1}{value=dronecan}{display=DroneCAN NodeStatus (CAN-FD)}")
    print("value {arg=1}{value=dshot_sbus}{display=DShot600 + SBUS (8E2)}")
    print(
        "arg {number=2}{call=--mode}{display=MITM Mode}"
        "{type=selector}{default=pass}"
    )
    print("value {arg=2}{value=pass}{display=Pass-Through}{default=true}")
    print("value {arg=2}{value=mod}{display=MOD Payload}")
    print("value {arg=2}{value=fault}{display=Fault Inject}")
    print(
        "arg {number=3}{call=--rate}{display=Burst Rate (Hz)}"
        "{type=string}{default=2.0}"
    )


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="Metal Gear Wireshark extcap plugin")
    parser.add_argument("--extcap-interfaces", action="store_true")
    parser.add_argument("--extcap-dlts", action="store_true")
    parser.add_argument("--extcap-config", action="store_true")
    parser.add_argument("--extcap-interface", default="metal4_gear")
    parser.add_argument("--extcap-version", default="")
    parser.add_argument("--extcap-control-in", default=None)
    parser.add_argument("--extcap-control-out", default=None)
    parser.add_argument("--capture", action="store_true")
    parser.add_argument("--fifo", default=None)
    parser.add_argument("--source", default=os.environ.get("METAL4_EXTCAP_SOURCE", "sim"))
    parser.add_argument("--firmware", default="all")
    parser.add_argument("--mode", default="pass")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--rate", type=float, default=2.0)
    parser.add_argument("--max-packets", type=int, default=0)
    args = parser.parse_args(argv)

    if args.extcap_interfaces:
        extcap_interfaces()
        return 0
    if args.extcap_dlts:
        extcap_dlts()
        return 0
    if args.extcap_config:
        extcap_config()
        return 0

    if not args.capture:
        parser.print_help()
        return 0
    if not args.fifo:
        parser.error("--capture requires --fifo <path>")

    fw_arg = _parse_fw_arg(args.firmware)
    cycle_all = (fw_arg == 0)
    state = ControlState(fw_id=FW_MAVLINK if cycle_all else fw_arg, mode=_parse_mode_arg(args.mode))
    _start_control_reader(args.extcap_control_in, args.extcap_control_out, state)

    src = args.source.strip()
    try:
        if src == "sim":
            return run_capture_sim(
                args.fifo, state, cycle_all=cycle_all, rate_hz=args.rate, max_packets=args.max_packets
            )
        if src.startswith("serial:"):
            com_port = src.split(":", 1)[1].strip()
            return run_capture_serial(
                args.fifo, com_port, args.baud, state, rate_hz=args.rate, max_packets=args.max_packets
            )
        if src.startswith("udp:"):
            udp_port = int(src.split(":", 1)[1].strip())
            return run_capture_udp(args.fifo, udp_port, state, max_packets=args.max_packets)
        raise ValueError(f"Unsupported --source '{src}' (use sim, serial:COMx, or udp:<port>)")
    except (BrokenPipeError, KeyboardInterrupt):
        return 0
    finally:
        state.stop_event.set()


if __name__ == "__main__":
    raise SystemExit(main())
