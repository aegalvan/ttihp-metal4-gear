# Metal Gear Live UAV + Wireshark Demo Guide (Digilent Zybo Z7-10, Windows)

Zero ASIC RTL changes in `src/` — every protocol, CRC, timing lock, and inline MITM mode executes strictly as `WireForge-16 v2` firmware on `tt_um_metal4_gear`.

---

## 1. Windows Setup (One-Time)

1. Install the Wireshark `extcap` launcher and Lua dissector:
   ```powershell
   powershell -ExecutionPolicy Bypass -File tools\wireshark\install_windows.ps1
   ```
   This installs:
   - `%APPDATA%\Wireshark\extcap\metal4_extcap.bat`
   - `%APPDATA%\Wireshark\plugins\metal4_uav.lua` (registers directly on `USER0` / `DLT 147`)
2. *(Optional for rich MAVLink field names)* Generate/copy `mavlink_2_common.lua` (via `pymavlink`/`mavgen`) into `%APPDATA%\Wireshark\plugins\`. Without it, MAVLink v2 still appears cleanly on UDP port `14550`.
3. Restart Wireshark (or press `Ctrl+Shift+L` to reload Lua plugins and refresh interfaces).

---

## 2. Wiring (Digilent Zybo Z7-10)

| Signal | Pmod Pin | Purpose |
| :--- | :--- | :--- |
| `P[0]` | `JC0` | MAVLink v2 UART TX (`PE0->PE1`) / CAN-FD bus / DShot600 wire |
| `P[1]` | `JC1` | MAVLink v2 inline MITM forwarded UART TX (`PE1` out) |
| `P[2]` | `JC2` | Inverted 100 kbaud SBUS (`8E2`) TX/RX |
| `I[0]` | `JE0` | Optional 1PPS lock pulse input sampled at frame start |
| USB-UART | Zybo `PROG/UART` | 115200-baud Zynq PS7 Host SPI bridge (`COMx`) |

> **No hardware?** Set `--source sim` in the extcap options (or run `run_demo.py --sim`) to stream real `firmware/uav/*.asm` executions from `WireForgeSim` live into Wireshark.

---

## 3. Running the Live Demo

### Option A — Single-Window Extcap Replay (Zero Hardware)
1. Open Wireshark → click the gear icon next to **Metal Gear UAV Live Tap (Zybo Z7-10 / Sim)**.
2. Keep **Capture Source** = `sim`, **Active UAV Firmware** = `Cycle All`, click **Start**.
3. Use display filters:
   - `udp.port == 14550` — MAVLink v2 (`HEARTBEAT` + `ATTITUDE`)
   - `canfd` — DroneCAN `NodeStatus` (`0x1001552a`, BRS=1, FDF=1; right-click → *Decode As* → `CAN next level` = `UAVCAN/CAN` for Cyphal/UAVCAN fields)
   - `metal4_uav` — Hardware 1PPS lock, 60 MHz timestamp, MITM mode, DShot600 throttle/CRC-4, SBUS 16×11-bit RC channels

### Option B — Live Zybo Z7-10 + 1-Key Hot-Swap Controller
Because Windows allows one process per COM port, launch Wireshark with **Capture Source** = `udp:19450`, then start the controller:
```powershell
# With Zybo Z7-10 attached on COM9:
py -3 tools\wireshark\run_demo.py --port COM9 --udp-port 19450

# Or offline simulation:
py -3 tools\wireshark\run_demo.py --sim --udp-port 19450
```

| Key | Action |
| :---: | :--- |
| `1` | Hot-load **MAVLink v2** (`HEARTBEAT` + `ATTITUDE`, HW X.25 CRC-16) |
| `2` | Hot-load **DroneCAN `NodeStatus`** (CAN-FD 29-bit ext, BRS, HW CRC-17) |
| `3` | Hot-load **DShot600** (HW CRC-4) + **Inverted SBUS** (100 kbaud `8E2`) |
| `m` | Toggle **MOD Payload** (spoofs roll/pitch, DroneCAN health, DShot throttle) |
| `f` | Toggle **Fault Inject** (corrupts HW CRC / sets SBUS failsafe) |
| `p` | Reset to **Pass-Through** |
| `q` | Quit |

---

## 4. 2-Minute Live Demo Checklist

- **0:00–0:20 — Intro & MAVLink v2 Pass-Through:** Press `1`. Show `HEARTBEAT` (`msgid=0`) + `ATTITUDE` (`msgid=30`) on UDP `14550` with valid hardware X.25 CRC-16 and `1PPS=LOCK` in the companion `metal4_uav` frame.
- **0:20–0:50 — Live Inline MITM (`MOD Payload`):** Press `m`. Show `ATTITUDE` `roll`/`pitch` jump to `+0.7854 rad / -0.5236 rad` while the hardware-recomputed X.25 CRC-16 stays **VALID** (`CRC=OK`).
- **0:50–1:10 — Hardware Fault Injection:** Press `f`. Show `ATTITUDE` CRC low byte inverted (`CRC=BAD`, `Fault Injected: True`) flagged immediately. Press `p` to restore Pass-Through.
- **1:10–1:35 — DroneCAN CAN-FD (`BRS` + CRC-17):** Press `2`. Show 29-bit extended CAN-FD ID `0x1001552a` (`FD Frame=True`, `BRS=True`), 8-byte `NodeStatus` + tail `0xC1`, and live CRC-17 pass/fault toggle with `f`.
- **1:35–2:00 — Non-Standard Wire Layers (`DShot600` + `SBUS`):** Press `3`. Expand `metal4_uav` to show DShot600 pulse-width throttle jumping `1048 → 1848` (`m`) with hardware CRC-4 check (`f`), plus inverted 100 kbaud `8E2` SBUS with all 16 × 11-bit RC channels and 0 parity errors.

---

## 5. Verification Commands

```powershell
# Assemble all UAV firmware & verify <= 256 words/PE
py -3 tools\asm.py firmware\uav\mavlink_v2_demo.asm --check
py -3 tools\asm.py firmware\uav\dronecan_demo.asm --check
py -3 tools\asm.py firmware\uav\dshot_sbus_demo.asm --check

# Host unit tests (asm, WireForgeSim, extcap PCAPNG, tshark + Lua, run_demo.py)
py -3 -m unittest discover -s tools -p "test_*.py" -v

# Verilator + cocotb RTL tests (WSL)
wsl bash -lc "cd /mnt/c/Users/viper/Documents/Antigravity/Protocol_Emulator && PATH=/opt/oss-cad-suite/bin:/opt/ttsetup/venv/bin:\$PATH make -C test SIM=verilator COCOTB_TEST_MODULES=test_uav_demo"
```
