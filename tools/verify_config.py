"""Validate info.yaml, src/config.json, and top-level Verilog SRAM macro alignment."""

from __future__ import annotations

import json
import math
import os
import re
import sys

import yaml

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DIE_W = 1724.16
DIE_H = 710.64
MACRO_W = 236.80
MACRO_H = 118.78
GRID_X0 = 3.36
GRID_PITCH = 11.24
VPITCH = 44.96


def main() -> int:
    with open(os.path.join(ROOT, "info.yaml"), encoding="utf-8") as f:
        info = yaml.safe_load(f)
    with open(os.path.join(ROOT, "src", "config.json"), encoding="utf-8") as f:
        cfg = json.load(f)
    with open(os.path.join(ROOT, "src", "tt_um_wireforge.v"), encoding="utf-8") as f:
        rtl = f.read()

    proj = info["project"]
    assert proj["tiles"] == "8x4", f"Expected tiles 8x4, got {proj['tiles']}"
    assert proj["top_module"] == "tt_um_wireforge", f"Unexpected top_module {proj['top_module']}"
    assert proj["clock_hz"] == 60000000, f"Unexpected clock_hz {proj['clock_hz']}"
    assert cfg["CLOCK_PERIOD"] == 16.67, f"Unexpected CLOCK_PERIOD {cfg['CLOCK_PERIOD']}"

    for req_file in ("librelane_plugin_sram_pdn.py", "odb_stripes.py", "src/pdn_cfg.tcl", "src/sram_bb.v"):
        assert os.path.exists(os.path.join(ROOT, req_file)), f"Missing required file: {req_file}"

    macros = cfg["MACROS"]["RM_IHPSG13_1P_256x16_c2_bm_bist"]["instances"]
    assert len(macros) == 4, f"Expected 4 SRAM macro instances, got {len(macros)}"

    placed = []
    for name, spec in macros.items():
        x, y = spec["location"]
        orient = spec["orientation"]
        assert orient in ("N", "FS"), f"{name}: orientation must be N or FS, got {orient}"
        assert 0 <= x and x + MACRO_W <= DIE_W, f"{name}: X={x} out of die bounds"
        assert 0 <= y and y + MACRO_H <= DIE_H, f"{name}: Y={y} out of die bounds"
        # Check exact alignment to 11.24 um SRAM column pitch and 44.96 um PDN VPITCH
        n_col = round((x - GRID_X0) / GRID_PITCH)
        err_col = abs(x - (GRID_X0 + n_col * GRID_PITCH))
        assert err_col < 1e-3, f"{name}: X={x} off 11.24 um grid by {err_col:.4f} um"
        k_vp = round((x - GRID_X0) / VPITCH)
        err_vp = abs(x - (GRID_X0 + k_vp * VPITCH))
        assert err_vp < 1e-3, f"{name}: X={x} off 44.96 um VPITCH grid by {err_vp:.4f} um"
        # Verify exact instance name appears unflattened in tt_um_wireforge.v
        pat = re.compile(rf"RM_IHPSG13_1P_256x16_c2_bm_bist\s+{re.escape(name)}\s*\(")
        assert pat.search(rtl), f"{name}: instance not found in src/tt_um_wireforge.v"
        placed.append((name, x, y, x + MACRO_W, y + MACRO_H, orient))

    # Check zero macro-to-macro overlap
    for i in range(len(placed)):
        for j in range(i + 1, len(placed)):
            n1, x1a, y1a, x1b, y1b, _ = placed[i]
            n2, x2a, y2a, x2b, y2b, _ = placed[j]
            overlap_x = min(x1b, x2b) - max(x1a, x2a)
            overlap_y = min(y1b, y2b) - max(y1a, y2a)
            assert not (overlap_x > 0 and overlap_y > 0), f"Overlap between {n1} and {n2}"

    # Verify all 8 PDN_MACRO_CONNECTIONS (VDD! + VDDARRAY! per macro)
    conns = set(cfg["PDN_MACRO_CONNECTIONS"])
    for name in macros:
        assert f"{name} VPWR VGND VDD! VSS!" in conns, f"Missing VDD! PDN connection for {name}"
        assert f"{name} VPWR VGND VDDARRAY! VSS!" in conns, f"Missing VDDARRAY! PDN connection for {name}"

    print(f"[PASS] Verified 8x4 die ({DIE_W}x{DIE_H} um), 4 aligned SRAM macros, 8 PDN connections, and top-level RTL bindings.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
