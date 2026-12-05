<!---

This file is used to generate your project datasheet on Tiny Tapeout.

-->

## How it works

**WireForge** is a dual-core programmable protocol emulator ASIC built for the IHP 130nm CMOS5L (`ihp-sg13cmos5l`) `8x4` tile footprint (`1724.16 × 710.64 µm`) at a target system clock of **60 MHz** (with 50/48 MHz fallback).

Unlike fixed-function peripherals, WireForge executes reprogrammable **WireForge-16 v2** firmware loaded over a 2-FF synchronized Host SPI interface (`ui_in[2:0]`, `uo_out[1:0]`) into two dedicated `256×16` instruction SRAM macros (`imem0`, `imem1`), paired with a `1 KB` shared packet and edge-timestamp trace SRAM (`pmem_lo`, `pmem_hi`).

Key hardware primitives shared across arbitrary protocols:
1. **PRET Deadline Engine & `Q16.8` Fractional NCO / Edge-Sync DPLL** for exact bit-rate generation and zero-jitter `PIN_SET @DEADLINE` edge placement.
2. **Orthogonal `PRL-Codec` + Double-Buffered `1–16b` Shifters (`1/2/4-bit` lanes)** supporting `NRZ`, `NRZI-0`, `NRZI-1`, `Manchester`/`BMC`, and programmable bit-stuffing (`1..7` bits).
3. **Inline Programmable `1–32b` GF(2) CRC/LFSR Engine** and **Atomic Pin Matrix** with 2-FF synchronizers, 3-tap glitch filtering, live TX-vs-RX arbitration comparator, pattern matcher, and 4-line cross-core trigger bus.

## How to test

1. Connect a host controller (Tiny Tapeout RP2350 demo board or Zybo Z7-10 HIL harness) to `HOST_SCK` (`ui_in[0]`), `HOST_CS_N` (`ui_in[1]`), `HOST_MOSI` (`ui_in[2]`), and `HOST_MISO` (`uo_out[0]`).
2. Verify Chip ID (`0x5746`) via Host SPI command `0x01`, assemble protocol firmware with `tools/wf_asm.py` (including static WCET verification), and load `imem0`/`imem1`.
3. Run the automated cocotb + Verilator + toolchain suite via `make verify`.

## External hardware

- Standard 3.3V digital UART/SPI/I2C/I3C targets
- Optional physical transceivers on Pmods (`JC`/`JD`/`JE`): 22 Ω + 1.5 kΩ USB 1.1 breakout, 3.3V CAN-FD transceiver (`TCAN1044` / `MCP2562FD`), or 10BASE-T Ethernet magnetics/RJ45 breakout.
