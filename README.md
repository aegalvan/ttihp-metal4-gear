# Metal Gear — Reprogrammable Protocol Emulator

[![GDS](https://github.com/aegalvan/ttihp-metal4-gear/actions/workflows/gds.yaml/badge.svg)](https://github.com/aegalvan/ttihp-metal4-gear/actions/workflows/gds.yaml)
[![Test](https://github.com/aegalvan/ttihp-metal4-gear/actions/workflows/test.yaml/badge.svg)](https://github.com/aegalvan/ttihp-metal4-gear/actions/workflows/test.yaml)
[![Docs](https://github.com/aegalvan/ttihp-metal4-gear/actions/workflows/docs.yaml/badge.svg)](https://github.com/aegalvan/ttihp-metal4-gear/actions/workflows/docs.yaml)

**Author:** Adolfo Galvan (**Team Metal Four**) · **Top Module:** `tt_um_metal4_gear` · **Repo:** https://github.com/aegalvan/ttihp-metal4-gear

**Metal Gear** is an open-source, general-purpose **Reprogrammable Protocol Emulator ASIC** built for the **Jane Street × Tiny Tapeout Protocol Emulator Competition** (deadline: January 18, 2027), targeting the **Tiny Tapeout IHP 130nm CMOS5L (`ihp-sg13cmos5l`) March 2027 `8x4` shuttle** (`1724.16 × 710.64 µm`) with full **Digilent Zybo Z7-10 FPGA + Saleae Logic 2** hardware-in-the-loop (HIL) validation.

```bash
git clone https://github.com/aegalvan/ttihp-metal4-gear.git
```

**Zero Hardcoded Protocols:** All **14 verified protocols** — from legacy UART/SPI/QSPI/I2C up through **12 Mbps USB 1.1 Full-Speed**, **CAN-FD with BRS**, **Triggered RLE Sniffer / MITM Fault Injector**, post-freeze **MIPI I3C Basic (SDR)** & **IEEE 802.3i 10BASE-T Ethernet**, and the live [**UAV + Wireshark suite**](docs/uav_wireshark_demo.md) (**MAVLink v2 inline MITM**, **DroneCAN CAN-FD BRS**, **DShot600**, and **Inverted 100 kbaud `8E2` SBUS**) — execute purely as reprogrammable `WireForge-16 v2` firmware on top of frozen ASIC silicon.

---

## Frozen Silicon & Physical Signoff Summary (`runs/wokwi/final/`)

| Metric | Value | Source |
| :--- | :--- | :--- |
| **Process & Tile Footprint** | `ihp-sg13cmos5l`, `8x4` (`1724.16 × 710.64 µm`, `1,225,260 µm²`) | `info.yaml`, `metrics.json` |
| **Hard SRAM Macros** | `4× RM_IHPSG13_1P_256x16_c2_bm_bist` (`512 B × 2 IMEM` + `1 KB PMEM`, `A_DLY=1`) | `src/tt_um_metal4_gear.v` |
| **Standard Cells & Utilization** | `45,974` stdcells (`49.81%` stdcell, `54.49%` total incl. SRAMs) | `runs/wokwi/final/metrics.json` |
| **Signoff Clock Frequency** | **50 MHz** (`20.0 ns`, `WNS = 0`, `TNS = 0` setup & hold across `nom_slow`, `nom_typ`, `nom_fast`) | `metrics.json` + LibreLane STA |
| **Physical Signoff** | `0` DRC errors, `0` LVS errors, `0` Antenna violations (`352` antenna cells) | `metrics.json` |
| **Target Clock / Gate-Level Sim** | RTL + FPGA HIL verified at **60 MHz** (`16.67 ns`); Frozen-GDS GLS `14/14` tests green | `test/` |

---

## What We Did Differently from RP2040 PIO

RP2040 PIO is an extraordinary synchronous shift-register engine, but modern wire protocols (USB Full-Speed, CAN-FD, 10BASE-T Ethernet, MIPI I3C) force PIO firmware to burn tight instruction loops on bit-stuffing, differential signaling, CRC polynomials, or bus contention detection. **Metal Gear** eliminates those bottlenecks natively:

| Capability | RP2040 PIO | Metal Gear (`WireForge-16 v2` ISA) |
| :--- | :--- | :--- |
| **Timing Model** | Cycle-counting delay slots (`[0..31]`) per instruction | **PRET 24-bit Cycle-Deadline Timer** (`PIN_SET @DEADLINE`, `WAIT_EV` w/ timeout) + **`Q16.8` NCO** & **Edge-Sync DPLL** |
| **Physical Line Coding** | CPU / lookup tables for NRZI or Manchester | **Orthogonal Hardware `PRL-Codec`**: `NRZ`, `NRZI-0`, `NRZI-1`, `Manchester`/`BMC` (`1/2/4-bit` lanes) |
| **Bit Stuffing** | Manual bit-by-bit software branches | **Inline Programmable Stuffer**: `OFF`, USB `ONES(6)`, `ZEROS`, CAN `SAME(5)`, fixed-stuff, `1..7` run lengths |
| **Protocol CRCs** | External DMA sniffer (`CRC32`/`CCITT` fixed) | **Inline `1–32b` Programmable `GF(2)` CRC/LFSR** (`USB CRC5/16`, `CAN CRC15/17/21`, `IEEE CRC-32`) fed automatically per unstuffed TX/RX bit |
| **Bus Ownership & Arb** | Raw `SIDESET` / `OUT` pins | **Atomic `val + uio_oe`** per PE with hardware `PIN_OWN_MASK` enforcement & **live TX-vs-RX comparator** (I2C/CAN arbitration) |
| **Dual-Core Instrumentation** | CPU IRQ polling (`4×4` FIFO) | **4-line 1-cycle Cross-Core Trigger Bus**, 13-bit Pattern Matcher, and **Autonomous Hardware RLE Timestamp Sniffer** → shared `1 KB PMEM` |
| **Timing Assurance** | Manual cycle audits | **`verify_wcet()` Static CFG Verifier** proves loop cycle budgets before simulation or tapeout |

---

## Live Hardware Validation (Zybo Z7-10 + Saleae Logic 2)

All **12 hardware HIL demos** (covering all **10 protocol suites** plus 2 fault-injection tests) were executed live on a **Digilent Zybo Z7-10 (`xc7z010clg400-1`, 60 MHz)** over `COM9` (`tools/zybo_hil.py`), with live digital outputs probed off **Pmod JC Pins 1–8 (`Ch 0..5`)** using a physical **Saleae Logic** analyzer (`A56E547E0D8A2A62`). See [`docs/hardware_captures.md`](docs/hardware_captures.md) for full decoded tables and wiring.

| Demo | Zybo On-Chip Verification | Live Saleae Logic 2 Hardware Capture |
| :--- | :--- | :--- |
| **`uart`** (`3 Mbps`) | `status=0x0007`, `rx_bytes=['W','F']` | `Async Serial` decoded **`0x57 ('W')`, `0x46 ('F')`** (`14` edges) |
| **`spi`** (`Mode 0`) | `ctrl_rx=['0x5a','0xc3']`, `targ_rx=['0xa5','0x3c']` | `SPI` decoded **`MOSI 0xA5/0x3C` ↔ `MISO 0x5A/0xC3`** |
| **`i2c`** (`Stretch`) | `pe0=0x0000`, `pe1=0x01A5`, `targ_pmem=0x1a5` | `I2C` decoded **`START → 0x52+W (ACK) → 0xA5 (ACK) → STOP`** |
| **`i3c`** (`Tier 2`) | `pe0=0x0000`, `pe1=0xA55B`, `pmem=['0x1a5','0x15b']` | `I2C` decoded **`0x7E+W (OD) → Sr → 0x2A+W → 0xA5 (T=1) → 0x5B (T=0)`** |
| **`canfd`** (`BRS`) | `pe0_mbx=0x12D8` (CRC-17), `pe1_mbx=0xB009` | `CAN` (`500 kbps`) decoded **`ID 0x123`** → `2 Mbps` BRS data phase |
| **`usb`** (`12 Mbps`) | `ack_pid=0xd2`, `rx_data16=0x7eff` | `USB LS/FS` decoded **`OUT 0x15 EP2 (CRC5 0x03)` → `DATA0 0xFF 0x7E (CRC16 0x9F3F)`** |
| **`eth10`** (`Tier 2`) | `rx_match=True`, `wire_fcs=0xAC914B58`, `nlp=3` | Differential `TD+/TD-`: **`NLP → 7×0x55 → 0xD5 → Frame ('WF10') → 0xAC914B58`** |
| **`sniffer`** (`RLE`) | `pe0=0x5A00`, `pe1=0xCAFE`, `trace_words=6` | `7` live edges on `JC[0..1]` synced with RLE `PMEM` deltas |
| **`qspi`** (`4-bit`) | `pe0=0x0004`, `pe1=0x0004`, `nibbles=['0xa','0x5','0xc','0x3']` | 6-ch wire sample (`IO[3:0]`, `SCK`, `CS_N`): **`['0xa', '0x5', '0xc', '0x3']`** |
| **`mitm`** (`Glitch`) | `status=0x0007`, `pe0=0x00A5`, `pe1=0xFA17` | `Async Serial` **`0xA5`** followed by `@DEADLINE` dominant-low glitch |
| **`i3c_err`** (`Parity`) | `pe0=0x0000`, `pe1=0xE05B`, `pmem=['0x1a5','0x5b']` | `I2C` flagged corrupt `T=1` on `0x5B` after valid `0xA5` (`T=1`) |
| **`uart_err`** (`Framing`) | `pe0=0x0001`, `pe1=0x8001`, `rx_word=0x45` | `Async Serial` **`0x45 ('E')`** with **`error: framing`** |

### Captured Hardware Waveforms (Rendered from Real Saleae CSV Exports)

<details open>
<summary>Expand/Collapse all 12 Saleae Hardware Waveform Captures</summary>

| | |
| :---: | :---: |
| ![UART 3 Mbps](docs/captures/01_uart_3mbps.svg) | ![SPI Mode 0](docs/captures/02_spi_mode0.svg) |
| ![I2C Stretch](docs/captures/03_i2c_stretch.svg) | ![MIPI I3C SDR](docs/captures/04_i3c_sdr.svg) |
| ![CAN-FD BRS](docs/captures/05_canfd_arb_brs.svg) | ![USB 1.1 FS 12 Mbps](docs/captures/06_usb_fs_12mbps.svg) |
| ![10BASE-T Ethernet](docs/captures/07_eth10_manchester.svg) | ![Triggered RLE Sniffer](docs/captures/08_sniffer_rle.svg) |
| ![QSPI 4-Bit 6-Ch](docs/captures/09_qspi_4bit.svg) | ![MITM Fault Injector](docs/captures/10_mitm_glitch.svg) |
| ![I3C Parity Error](docs/captures/11_i3c_parity_err.svg) | ![UART Framing Error](docs/captures/12_uart_framing_err.svg) |

</details>

---

## Live UAV + Wireshark Demo (Zero RTL Edits)

Full guide: [`docs/uav_wireshark_demo.md`](docs/uav_wireshark_demo.md) · Live hardware proof: [`docs/captures/uav_live/LIVE_TEST_REPORT.md`](docs/captures/uav_live/LIVE_TEST_REPORT.md) · Recording: [`metal4_uav_live.pcapng`](docs/captures/uav_live/metal4_uav_live.pcapng) (`24` packets, `3` IDBs, ns timestamps).

All **5 live Zybo Z7-10 hardware stages** were triple-verified (**Saleae Logic 2 wire decode == on-chip PMEM == Wireshark/`tshark` PCAPNG**) with zero edits in `src/`:

- **MAVLink v2 Pass-Through (`01_mavlink_pass`):** `HEARTBEAT` (`21 B`) + `ATTITUDE` (`40 B`, `roll=0.1000`, `pitch=-0.0500`), HW X.25 CRC-16 OK.
- **MAVLink v2 Inline MITM (`02_mavlink_mod`):** `PE1` spoofs `ATTITUDE` to `roll=0.7854`, `pitch=-0.5236` on the fly with **recomputed valid HW X.25 CRC-16**.
- **MAVLink v2 Fault Injection (`03_mavlink_fault`):** Inverts CRC-16 low byte (`XOR=0x00FF`) while `HEARTBEAT` remains valid.
- **DroneCAN `NodeStatus` (`04_dronecan_fd_brs`):** 29-bit ext CAN-FD (`0x1001552A`), `500 kbps → 2 Mbps` BRS, HW CRC-17 (`0x15181`).
- **DShot600 + Inverted `8E2` SBUS (`05_dshot600_sbus`):** DShot600 (`0xE718`, throttle `1848`, HW CRC-4 `0x8`) + 25 B inverted `8E2` SBUS (`16×11-bit` channels, `0` parity errors).

| | |
| :---: | :---: |
| ![MAVLink v2 MITM](docs/captures/13_uav_mavlink_mitm.svg) | ![MAVLink v2 Fault](docs/captures/14_uav_mavlink_fault.svg) |
| ![DroneCAN CAN-FD BRS](docs/captures/15_uav_dronecan_fd_brs.svg) | ![DShot600 and SBUS](docs/captures/16_uav_dshot600_sbus.svg) |

Try a `.asm` protocol offline (no hardware required):

```powershell
py -3 tools\asm.py firmware\uav\mavlink_v2_demo.asm --check
py -3 tools\wireshark\run_demo.py --sim --udp-port 19450
```

---

## Verification Matrix & Frozen-GDS Reprogrammability

Every assertion in `test/test.py`, `test/test_protocols.py`, and `test/test_tier2_protocols.py` uses **pure black-box Host SPI stimuli and pin observations**, allowing the exact same testbenches to pass identically on behavioral RTL and post-layout IHP 130nm gate-level silicon (`runs/wokwi/final/nl/tt_um_metal4_gear.nl.v`):

| Layer | Command | Coverage & Result |
| :--- | :--- | :--- |
| **Static Lint & Config** | `make lint verify-config` | `0` Verilator `-Werror-LATCH` warnings; `8x4` die & PDN SRAM macro check |
| **Golden Toolchain** | `make test-toolchain` | ISA roundtrip, PRET deadline, USB/Manchester/CRC, WCET + UAV `.asm`/extcap/Lua (`11/11`) |
| **Differential Fuzzer** | `make test-fuzz` | **1,010** randomized programs + pin stimuli: 100% cycle-exact RTL ≡ `wf_sim.py` (`PASS=1/1`) |
| **Formal Proofs (SBY)** | `make formal` | **4/4** SymbiYosys proofs: pin ownership, FIFO safety, reset completeness, PMEM liveness |
| **Base SoC Tests** | `make test-rtl test-verilator` | Host SPI, 4× SRAM byte masks, PRET deadline, PRL-Codec (`4/4` Icarus, `4/4` Verilator) |
| **Tier 1 Protocols (RTL)** | `make test-protocols` | UART, SPI 0–3, QSPI, I2C, USB FS 12M, CAN-FD, Sniffer, MITM Injector (`8/8`) |
| **Tier 2 on Frozen GDS Architecture** | `make test-tier2` | MIPI I3C SDR (+ negative parity-error test) & 10BASE-T Ethernet (`2/2`, **0 RTL edits**) |
| **UAV Stack (Frozen RTL)** | `make -C test SIM=verilator COCOTB_TEST_MODULES=test_uav_demo` | MAVLink v2 MITM, DroneCAN CAN-FD, DShot600 + SBUS across Pass/MOD/Fault modes (`3/3`, **0 RTL edits**) |
| **Post-Layout Gate-Level Sim** | `make test-gl test-gl-protocols test-gl-tier2` | Full IHP SG13CMOS5L stdcell + SRAM netlist GLS (`4/4` + `8/8` + `2/2` = **`14/14` PASS**) |
| **Host Loaders (Offline)** | `py tools/rp2350_loader.py --selftest`<br>`py tools/zybo_hil.py --dry-run` | RP2350 48-bit Host SPI selftest & 12-demo Zybo HIL assembly/framing check (`PASS`) |

---

## Write & Simulate a Brand-New Protocol in < 10 Minutes

No Verilog rebuild required — define a protocol in Python using `tools/wf_asm.py` and run it cycle-accurately on `tools/wf_sim.py` (with automatic ASCII waveforms and `.vcd` export):

```python
import sys
sys.path.insert(0, "tools")
from wf_asm import Program, R0, R1
from wf_isa import CSR, LineCode
from wf_sim import WireForgeSim

# Custom Manchester Telemetry Link (PE0 TX -> PE1 DPLL RX on bidirectional pin P[0])
tx = Program("custom_tx")
(tx.cfg_pins(tx0=0, own_p=0x01)
   .cfg_baud(60_000_000, 6_000_000)
   .cfg_codec(LineCode.MANCHESTER, msb_first=True)
   .movi(R0, 0xCAFE).shift_tx(R0, 16, blk=True).wait_tx_empty().halt())

rx = Program("custom_rx")
(rx.cfg_pins(rx0=0, own_p=0x00)
   .cfg_baud(60_000_000, 6_000_000)
   .cfg_codec(LineCode.MANCHESTER, msb_first=True)
   .movi(R1, 0x0001).csr_wr(R1, CSR.DPLL_CFG)  # enable edge-sync DPLL
   .shift_rx(R0, 16, blk=True, edge_start=True)
   .csr_wr(R0, CSR.HOST_MAILBOX).halt())

sim = WireForgeSim()
sim.load_program(0, tx.assemble())
sim.load_program(1, rx.assemble())
sim.run(300, stop_on_halt=True)

print("Decoded RX mailbox:", hex(sim.pes[1].csrs[CSR.HOST_MAILBOX]))
print(sim.render_ascii([("TX_RX_P0", "p0"), ("OE0", "oe0")], start_cyc=0, end_cyc=80, stride=2))
sim.write_vcd("custom_protocol.vcd")
```

Run it in one command (tested output: `Decoded RX mailbox: 0xcafe`):

```text
Decoded RX mailbox: 0xcafe
Cycle 0..78 (stride=2, 40 cols):
TX_RX_P0   |¯¯¯¯¯¯¯¯¯¯\__/¯\__/¯¯¯¯\_/¯¯\____/¯¯¯¯\_|
OE0        |__________/¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯¯|
```

Next steps for custom protocols:
1. Run `verify_wcet(prog, "loop_start", "loop_end", max_cycles=...)` (`tools/wf_asm.py`) to statically bound deterministic pulse windows.
2. Drop a `cocotb` test into `test/` using `load_program_spi()` to verify on Verilator RTL and `gate_level_netlist.v`.
3. Upload the `.assemble()` list directly to silicon via [`tools/rp2350_loader.py`](tools/rp2350_loader.py) or [`tools/zybo_hil.py`](tools/zybo_hil.py).

---

## Pinout, Transceiver Guide & Documentation Index

| Pin Group | Signal | Dir | Role |
| :--- | :--- | :---: | :--- |
| `ui_in[2:0]` | `HOST_SCK`, `HOST_CS_N`, `HOST_MOSI` | In | 2-FF synced Host SPI Mode-0 Slave (`<= f_clk / 6`) |
| `uo_out[1:0]` | `HOST_MISO`, `HOST_IRQ` | Out | Host SPI MISO & Interrupt Request |
| `uio[7:0]` | `P[7:0]` | In/Out | Bidirectional protocol bus (`uio_oe=8'h00` on reset) — mapped to Pmod `JC[7:0]` on Zybo |
| `uo_out[7:2]` | `O[5:0]` | Out | Dedicated protocol outputs — mapped to Pmod `JD[5:0]` on Zybo |
| `ui_in[7:3]` | `I[4:0]` | In | Dedicated protocol inputs — mapped to Pmod `JE[4:0]` on Zybo |

- **Documentation:** [`docs/isa_manual.md`](docs/isa_manual.md) (bit-exact opcodes, CSRs, Host SPI commands, WCET API) · [`docs/hardware_captures.md`](docs/hardware_captures.md) (Saleae Logic captures & Pmod wiring) · [`docs/uav_wireshark_demo.md`](docs/uav_wireshark_demo.md) (live UAV + Wireshark demo guide) · [`docs/captures/uav_live/LIVE_TEST_REPORT.md`](docs/captures/uav_live/LIVE_TEST_REPORT.md) (5-stage live UAV report & PCAPNG) · [`docs/info.md`](docs/info.md) (Tiny Tapeout datasheet)
- **Host Drivers:** [`tools/rp2350_loader.py`](tools/rp2350_loader.py) (MicroPython RP2350 loader) · [`tools/zybo_hil.py`](tools/zybo_hil.py) (Zybo Z7-10 bare-metal USB-UART HIL CLI) · [`tools/asm.py`](tools/asm.py) (`WireForge-16 v2` `.asm` assembler) · [`tools/wireshark/run_demo.py`](tools/wireshark/run_demo.py) (1-key hot-swap Wireshark controller)

---

## AI Tools Disclosure

AI coding assistants (Google Antigravity / Claude / Gemini models) were used interactively during architecture exploration, Verilog-2005 RTL implementation, Python assembler/simulator tooling, firmware authoring, and testbench/documentation generation. Every architectural invariant, hardware timer/codec behavior, physical signoff metric, and protocol claim was independently verified against deterministic tools: Verilator `-Wall -Werror-LATCH`, a 1,010-case cycle-by-cycle differential fuzzer, 4 SymbiYosys formal proofs, LibreLane/IHP 130nm DRC/LVS/STA, 14 black-box post-layout gate-level simulations, and physical Zybo Z7-10 FPGA + Saleae Logic 2 hardware captures.
