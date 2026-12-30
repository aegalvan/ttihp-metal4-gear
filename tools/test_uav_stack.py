"""Host-side unit tests for Metal Gear UAV demo stack (asm.py, extcap, Lua, run_demo.py)."""

from __future__ import annotations

import os
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import unittest

TOOLS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.abspath(os.path.join(TOOLS_DIR, ".."))
WS_DIR = os.path.join(TOOLS_DIR, "wireshark")
FW_UAV_DIR = os.path.join(ROOT_DIR, "firmware", "uav")

for _p in (TOOLS_DIR, WS_DIR, ROOT_DIR):
    if _p not in sys.path:
        sys.path.insert(0, _p)

from asm import assemble_asm_file  # noqa: E402
from metal4_extcap import (  # noqa: E402
    FLAG_CRC_OK,
    FLAG_FAULT,
    FLAG_MOD,
    FLAG_PPS_LOCK,
    FW_DRONECAN,
    FW_DSHOT_SBUS,
    FW_MAVLINK,
    LINKTYPE_CAN_SOCKETCAN,
    LINKTYPE_ETHERNET,
    LINKTYPE_USER0,
    MODE_FAULT,
    MODE_MOD,
    MODE_PASS,
    run_fw_sim_burst,
)


def parse_pcapng(path: str) -> tuple[list[dict], list[dict]]:
    """Minimal strict PCAPNG validator returning (idbs, epbs)."""
    with open(path, "rb") as fh:
        data = fh.read()
    off = 0
    shb_seen = False
    idbs: list[dict] = []
    epbs: list[dict] = []
    while off + 12 <= len(data):
        btype, blen = struct.unpack_from("<II", data, off)
        assert blen >= 12 and (blen & 3) == 0, f"Invalid block len {blen} at {off}"
        assert off + blen <= len(data), f"Truncated block at {off}"
        trailer = struct.unpack_from("<I", data, off + blen - 4)[0]
        assert trailer == blen, f"Block trailer mismatch {trailer} != {blen}"
        body = data[off + 8 : off + blen - 4]

        if btype == 0x0A0D0D0A:
            magic, maj, min_v, _ = struct.unpack_from("<IHHq", body, 0)
            assert magic == 0x1A2B3C4D and maj == 1 and min_v == 0
            shb_seen = True
        elif btype == 0x00000001:
            linktype, _res, snaplen = struct.unpack_from("<HHI", body, 0)
            tsresol = None
            op = 8
            while op + 4 <= len(body):
                ocode, olen = struct.unpack_from("<HH", body, op)
                op += 4
                if ocode == 0:
                    break
                if ocode == 9 and olen == 1:
                    tsresol = body[op]
                op += (olen + 3) & ~3
            idbs.append({"linktype": linktype, "snaplen": snaplen, "tsresol": tsresol})
        elif btype == 0x00000006:
            iface_id, ts_hi, ts_lo, cap_len, orig_len = struct.unpack_from("<IIIII", body, 0)
            assert cap_len == orig_len
            epbs.append({
                "iface_id": iface_id,
                "ts_ns": (ts_hi << 32) | ts_lo,
                "len": cap_len,
            })
        off += blen
    assert off == len(data), "Trailing unparsed bytes"
    assert shb_seen, "Missing SHB"
    return idbs, epbs


class TestUavDemoStack(unittest.TestCase):
    def test_all_uav_asm_assemble_under_256(self) -> None:
        for fname in ("mavlink_v2_demo.asm", "dronecan_demo.asm", "dshot_sbus_demo.asm"):
            path = os.path.join(FW_UAV_DIR, fname)
            img = assemble_asm_file(path)
            self.assertLessEqual(len(img.pe0_words), 256, f"{fname} PE0 > 256")
            self.assertLessEqual(len(img.pe1_words), 256, f"{fname} PE1 > 256")
            self.assertGreater(len(img.pe0_words), 10)
            self.assertGreater(len(img.pe1_words), 10)

    def test_wireforge_sim_all_uav_modes(self) -> None:
        for mode in (MODE_PASS, MODE_MOD, MODE_FAULT):
            mav = run_fw_sim_burst(FW_MAVLINK, mode)
            self.assertEqual(len(mav), 2, f"MAVLink mode={mode} got {len(mav)} records")
            dc = run_fw_sim_burst(FW_DRONECAN, mode)
            self.assertEqual(len(dc), 1, f"DroneCAN mode={mode} got {len(dc)} records")
            self.assertEqual(dc[0].can_id, 0x1001552A)
            ds = run_fw_sim_burst(FW_DSHOT_SBUS, mode)
            self.assertEqual(len(ds), 2, f"DShot/SBUS mode={mode} got {len(ds)} records")
            if mode == MODE_FAULT:
                self.assertTrue(mav[1].flags & FLAG_FAULT)
                self.assertTrue(dc[0].flags & FLAG_FAULT)
                self.assertTrue(ds[0].flags & FLAG_FAULT)
            else:
                self.assertTrue(mav[1].flags & FLAG_CRC_OK)
                self.assertTrue(dc[0].flags & FLAG_CRC_OK)
                self.assertTrue(ds[0].flags & FLAG_CRC_OK)
            if mode == MODE_MOD:
                self.assertTrue(mav[1].flags & FLAG_MOD)
                self.assertTrue(dc[0].flags & FLAG_MOD)
            self.assertTrue(mav[0].flags & FLAG_PPS_LOCK)
            self.assertTrue(mav[1].flags & FLAG_PPS_LOCK)
            self.assertTrue(dc[0].flags & FLAG_PPS_LOCK)
            self.assertTrue(ds[0].flags & FLAG_PPS_LOCK)
            self.assertTrue(ds[1].flags & FLAG_PPS_LOCK)

    def test_extcap_cli_metadata(self) -> None:
        extcap = os.path.join(WS_DIR, "metal4_extcap.py")
        r_if = subprocess.run([sys.executable, extcap, "--extcap-interfaces"], capture_output=True, text=True, check=True)
        self.assertIn("interface {value=metal4_gear}", r_if.stdout)
        self.assertIn("control {number=0}", r_if.stdout)

        r_dlt = subprocess.run([sys.executable, extcap, "--extcap-dlts", "--extcap-interface", "metal4_gear"], capture_output=True, text=True, check=True)
        self.assertIn("dlt {number=1}", r_dlt.stdout)
        self.assertIn("dlt {number=227}", r_dlt.stdout)
        self.assertIn("dlt {number=147}", r_dlt.stdout)

        r_cfg = subprocess.run([sys.executable, extcap, "--extcap-config", "--extcap-interface", "metal4_gear"], capture_output=True, text=True, check=True)
        self.assertIn("--source", r_cfg.stdout)
        self.assertIn("--firmware", r_cfg.stdout)

    def test_extcap_sim_pcapng_and_tshark_lua(self) -> None:
        extcap = os.path.join(WS_DIR, "metal4_extcap.py")
        lua_path = os.path.join(WS_DIR, "metal4_uav.lua")
        with tempfile.TemporaryDirectory() as td:
            pcapng = os.path.join(td, "uav_demo.pcapng")
            subprocess.run(
                [
                    sys.executable, extcap,
                    "--capture", "--source", "sim",
                    "--firmware", "all", "--rate", "100",
                    "--max-packets", "24", "--fifo", pcapng,
                ],
                check=True,
            )
            idbs, epbs = parse_pcapng(pcapng)
            self.assertEqual(len(idbs), 3)
            self.assertEqual([i["linktype"] for i in idbs], [LINKTYPE_ETHERNET, LINKTYPE_CAN_SOCKETCAN, LINKTYPE_USER0])
            self.assertEqual([i["tsresol"] for i in idbs], [9, 9, 9])
            self.assertGreaterEqual(len(epbs), 20)
            seen_ifaces = {e["iface_id"] for e in epbs}
            self.assertEqual(seen_ifaces, {0, 1, 2}, f"Expected packets on all 3 IDBs, got {seen_ifaces}")
            # Timestamps must be strictly non-decreasing
            ts_list = [e["ts_ns"] for e in epbs]
            self.assertEqual(ts_list, sorted(ts_list))

            tshark = r"C:\Program Files\Wireshark\tshark.exe"
            if os.path.exists(tshark):
                installed_lua = os.path.join(
                    os.environ.get("APPDATA", ""), "Wireshark", "plugins", "metal4_uav.lua"
                )
                cmd = [tshark]
                if not (installed_lua and os.path.exists(installed_lua)):
                    cmd += ["-X", f"lua_script:{lua_path}"]
                cmd += ["-r", pcapng, "-V"]
                res = subprocess.run(cmd, capture_output=True, text=True, check=True)
                self.assertEqual(res.stderr.strip(), "", f"tshark stderr: {res.stderr}")
                self.assertIn("14550", res.stdout)
                self.assertIn("Controller Area Network FD", res.stdout)
                self.assertIn("0x1001552a", res.stdout)
                self.assertIn("Metal Gear UAV Metadata", res.stdout)
                self.assertIn("1PPS Lock: True", res.stdout)
                self.assertIn("DShot600 Frame", res.stdout)
                self.assertIn("SBUS Frame", res.stdout)

    def test_run_demo_script_udp_and_installer_dry_run(self) -> None:
        run_demo = os.path.join(WS_DIR, "run_demo.py")
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.bind(("127.0.0.1", 0))
        udp_port = sock.getsockname()[1]
        sock.settimeout(2.0)
        try:
            res = subprocess.run(
                [sys.executable, run_demo, "--sim", "--udp-port", str(udp_port), "--script", "1,m,f,2,3,q"],
                capture_output=True, text=True, check=True,
            )
            self.assertIn("5 bursts", res.stdout)
            received = 0
            for _ in range(5):
                pkt, _ = sock.recvfrom(65535)
                if pkt:
                    received += 1
            self.assertEqual(received, 5)
        finally:
            sock.close()

        if shutil.which("powershell"):
            installer = os.path.join(WS_DIR, "install_windows.ps1")
            r_inst = subprocess.run(
                ["powershell", "-ExecutionPolicy", "Bypass", "-File", installer, "-DryRun"],
                capture_output=True, text=True, check=True,
            )
            self.assertIn("metal4_extcap.bat", r_inst.stdout)
            self.assertIn("metal4_uav.lua", r_inst.stdout)


if __name__ == "__main__":
    unittest.main()
