<!---

This file is used to generate your project datasheet on Tiny Tapeout.

-->

## How it works

**Metal Gear — Reprogrammable Protocol Emulator** (`tt_um_metal4_gear`, by **Adolfo Galvan**, Team **Metal Four**, https://github.com/aegalvan/ttihp-metal4-gear) is a dual-core, general-purpose **Protocol Emulator ASIC** built for the IHP 130nm CMOS5L (`ihp-sg13cmos5l`) `8x4` tile footprint (`1724.16 × 710.64 µm`), signed off cleanly at **50 MHz** across all PVT corners with **4× `RM_IHPSG13_1P_256x16_c2_bm_bist` hard SRAM macros** (2 KB total: two `256×16` private IMEMs and a `1 KB` shared PMEM).

Unlike hardcoded protocol peripherals or raw shift-register PIO blocks, **Metal Gear** executes reprogrammable **WireForge-16 v2** firmware loaded over a 2-FF synchronized Host SPI slave (`ui_in[2:0]`, `uo_out[1:0]`). Each of the two Protocol Engines (`PE0`, `PE1`) integrates:

1. **PRET Deadline Engine & Fractional `Q16.8` NCO / Edge-Sync DPLL:** Cycle-exact `PIN_SET @DEADLINE` zero-jitter commits, 24-bit global timer, and `WAIT_EV` timeout branching.
2. **Orthogonal `PRL-Codec` & Double-Buffered Shifters:** Hardware transition coding (`NRZ`, `NRZI-0`, `NRZI-1`, IEEE 802.3 `Manchester` / `BMC`), programmable bit stuffing (`OFF`, `ONES`, `ZEROS`, `SAME`, length `1..7`), and `1/2/4-bit` lane transfers (`1..16` bits).
3. **Inline Programmable `1–32b` GF(2) CRC/LFSR Engine:** Computes USB CRC5/CRC16, CAN CRC15/17/21, and IEEE 802.3 Ethernet CRC-32 directly inline as bits shift.
4. **Atomic Pin Matrix, Cross-Trigger Bus & Hardware RLE Trace Unit:** Hardware-enforced per-PE pin ownership (`PIN_OWN_MASK`), live TX-vs-RX arbitration comparator, 13-bit pattern matcher, 4-line 1-cycle cross-core trigger bus, and autonomous RLE edge-timestamp capture into shared `PMEM`.

Ten verified firmware suites run on the **frozen GDS netlist** without RTL edits: **UART (8N1)**, **SPI (Modes 0–3)**, **QSPI (4-bit)**, **I2C (clock stretching & arbitration)**, **USB 1.1 Full-Speed (12 Mbps)**, **CAN-FD (arbitration + mid-frame BRS)**, **Triggered RLE Sniffer**, **Dual-Core MITM Fault Injector**, plus post-freeze **MIPI I3C Basic (SDR)** and **IEEE 802.3i 10BASE-T Ethernet**.

## How to test

1. **Host SPI Connection:** Connect a host controller (Tiny Tapeout RP2350 demo board using `tools/rp2350_loader.py` or a Zybo Z7-10 HIL harness using `tools/zybo_hil.py`) to `HOST_SCK` (`ui_in[0]`), `HOST_CS_N` (`ui_in[1]`), `HOST_MOSI` (`ui_in[2]`), and `HOST_MISO` (`uo_out[0]`), keeping `SCK <= f_clk / 6` in SPI Mode 0 (`CPOL=0, CPHA=0`).
2. **Verify Silicon & Bootload:** Issue 48-bit `CMD_READ_ID` (`0x01`) and confirm `0x5746` (`"WF"`). Assemble firmware with `tools/wf_asm.py` (including static WCET cycle verification) and load `imem0`/`imem1` via `CMD_WRITE_16` (`0x02`).
3. **Run Suites Locally:** Execute `make verify` (config, strict `-Werror-LATCH` lint, toolchain unit tests, Icarus + Verilator cocotb), `make test-protocols` (Tier 1), and `make test-tier2` (Tier 2).

## External hardware

- **Logic Analyzer / Standard 3.3V Buses:** Connect directly to `uio[7:0]` (`P[7:0]`), `uo_out[7:2]` (`O[5:0]`), and `ui_in[7:3]` (`I[4:0]`). Use external `2.2 kΩ–4.7 kΩ` pull-ups to `3.3V` for high-speed open-drain I2C/I3C.
- **Optional Transceiver Breakouts:** USB 1.1 Full-Speed `1.5 kΩ` `D+` pull-up + `22 Ω` series resistors; 3.3 V CAN-FD transceiver (`TCAN1044` / `MCP2562FD`); or 1:1 RJ45 Ethernet transformer/MagJack with series protection resistors on `TD+`/`TD-`.
