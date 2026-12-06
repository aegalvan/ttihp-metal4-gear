# Host SPI (`host_spi`) — Hardware Development Plan

## 1. Architecture & Block Diagram

`host_spi` provides the external microcontroller/FPGA host control plane over 4 tiny pins (`ui_in[2:0]` = `HOST_SCK`, `HOST_CS_N`, `HOST_MOSI`; `uo_out[1:0]` = `HOST_MISO`, `HOST_IRQ`).

```mermaid
flowchart LR
    PADS["ui_in[2:0]\nSCK, CS_N, MOSI"] --> SYNC["2-FF Sync +\nEdge Detect\n(host_spi_reg)"]
    SYNC --> CTRL["48-Bit Frame FSM &\nCmd Router (host_spi_ctrl)"]
    CTRL -->|"0x01 ID / 0x06 Debug"| MISO["tx_shift_q[15]\n-> uo_out[0] MISO"]
    CTRL -->|"0x02/03/04 Bank 0..1"| IMEM["IMEM0 / IMEM1\nHost Wr/Rd"]
    CTRL -->|"0x02/03/04 Bank 2..3"| PMEM["PMEM Arbiter\nPort 3"]
    CTRL -->|"0x05 Ctrl Reg"| SYS["pe_run_en, step,\nsoft_rst, trace_arm, IRQ"]
```

## 2. Module Decomposition
- [host_spi_top_level.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/host_spi/host_spi_top_level.v): Top-level integration of register bank and protocol FSM.
- [host_spi_reg.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/host_spi/host_spi_reg.v): 2-FF synchronizers (`sck_sync_q`, `csn_sync_q`, `mosi_sync_q`), 48-bit counters, `tx_shift_q`, and system control registers (`pe_run_en_q`, `trace_arm_q`, `host_irq_q`).
- [host_spi_ctrl.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/host_spi/host_spi_ctrl.v): SPI Mode-0 command decoder and registered SRAM/arbiter request generator.

## 3. Timing & Clock Crossing
- External `HOST_SCK` must satisfy `f_SCK <= f_clk / 6` (e.g., `<= 10 MHz` at `60 MHz` system clock) so 2-FF synchronization captures every `SCK` edge cleanly.
- All `0x03` SRAM reads include a deterministic 1-byte (8 `SCK` cycles) turnaround window (Byte 3) prior to shifting 16-bit read data out MSB-first on Bytes 4–5.
