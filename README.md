# WireForge

**WireForge** is an open-source, general-purpose **Protocol Emulator ASIC** designed for the **Jane Street × Tiny Tapeout Protocol Emulator Competition** (submission deadline: **January 18, 2027**, targeting the **March 2027 IHP 130nm CMOS5L** `8x4` shuttle), with continuous hardware-in-the-loop (HIL) validation on the **Digilent Zybo Z7-10 (Zynq-7000 SoC)**.

## Architectural Highlights

- **PRET Deadline-Scheduled Execution (`WireForge-16 v2`):** Time is a first-class operand (`24-bit` cycle timer, `Q16.8` fractional phase NCO + Edge-Sync DPLL, `PIN_SET @DEADLINE` zero-jitter commits, `WAIT_EV` event-or-timeout stall).
- **Orthogonal `PRL-Codec` (Zero Hardcoded Protocols):** Parameterized transition encoder (`NRZ`, `NRZI-0`, `NRZI-1`, `Manchester` / `BMC`) + programmable bit-stuffer (`OFF`, `ONES`, `ZEROS`, `SAME`, length `1..7`) + inline `1..32-bit` programmable `GF(2)` CRC/LFSR engine.
- **Dual Protocol Engines + 4× IHP Hard SRAM Macros (2 KB Total):**
  - `imem0`, `imem1`: Dedicated `256×16` instruction SRAMs (`RM_IHPSG13_1P_256x16_c2_bm_bist`).
  - `pmem_lo`, `pmem_hi`: Shared `1 KB` packet & RLE edge-timestamp trace memory behind a deterministic round-robin arbiter.
- **Static WCET Timing Verifier (`tools/wf_asm.py`):** Statically proves cycle budgets across protocol firmware loops prior to simulation or tapeout.

## Quick Verification (Phase 1)

```bash
# Run config/PDN validation, Verilator strict lint, golden toolchain tests, Icarus & Verilator cocotb
make verify
```

## Pinout

| Tiny Tapeout Pin | Signal | Direction | Function |
| :--- | :--- | :---: | :--- |
| `ui_in[2:0]` | `HOST_MOSI`, `HOST_CS_N`, `HOST_SCK` | In | 2-FF synced Host SPI Slave (`<= f_clk/6`) |
| `ui_in[7:3]` | `I[4:0]` | In | Dedicated protocol inputs |
| `uo_out[0]` | `HOST_MISO` | Out | Host SPI MISO |
| `uo_out[1]` | `HOST_IRQ` | Out | Host interrupt output |
| `uo_out[7:2]` | `O[5:0]` | Out | Dedicated protocol outputs |
| `uio[7:0]` | `P[7:0]` | In/Out | Bidirectional protocol pins (`uio_oe=0` on reset) |
