# Metal Gear Zybo Z7-10 Hardware Development Plan

## 1. Purpose & Target Platform

This document specifies the **Hardware-in-the-Loop (HIL)** FPGA integration of the **Metal Gear** (`tt_um_metal4_gear`) protocol emulator ASIC onto the **Digilent Zybo Z7-10** (`xc7z010clg400-1`).

- **ASIC Parity:** The exact Verilog-2005 core RTL in `src/` runs unchanged on the FPGA at `60.000 MHz` (`FCLK_CLK0` from Zynq PS7), swapping only the four `RM_IHPSG13_1P_256x16_c2_bm_bist` ASIC SRAM hard macros for synchronous Block RAM wrappers (`src/wf_bram_256x16.v`) under `` `define SYNTH_FPGA ``.
- **Modular Structure:**
  - `fpga/zybo_z7/zybo_z7_board_top.v` — Zynq-7000 board top connecting `wf_ps7_bd`, Xilinx `IOBUF`/`IBUF`/`OBUF` pad primitives, and `zybo_z7_top_level`.
  - `fpga/zybo_z7/zybo_z7_top_level.v` — Lint-clean Verilog-2005 HIL subsystem top level wrapping `zybo_z7_reg`, `zybo_z7_ctrl`, and `tt_um_metal4_gear`.
  - `fpga/zybo_z7/zybo_z7_reg.v` — 2-FF pushbutton synchronizer (`btn[3:0]`), 60 MHz clock heartbeat counter (`hb_cnt_q`), and ~17.5 ms SPI `CS_N` activity stretcher (`spi_act_cnt_q`).
  - `fpga/zybo_z7/zybo_z7_ctrl.v` — Combinational signal mapping between Zynq EMIO GPIO[15:0], Pmods `JC`/`JD`/`JE`, LEDs, and `tt_um_metal4_gear`.

## 2. System Block Architecture

```mermaid
flowchart LR
    HOST["Host PC<br/>tools/zybo_hil.py"] <-->|"USB-UART<br/>115200 8N1 (MIO 48..49)"| PS7["Zynq-7000 PS7<br/>ARM Cortex-A9 (main.c)"]
    PS7 -->|"FCLK_CLK0 (60 MHz)<br/>FCLK_RESET0_N"| ZTOP["zybo_z7_top_level"]
    PS7 -->|"EMIO GPIO[4:0]<br/>SCK, CS_N, MOSI, RST_N, ENA_N"| ZCTRL["zybo_z7_ctrl"]
    ZCTRL -->|"EMIO GPIO[15:8]<br/>MISO, IRQ, O[5:0]"| PS7
    ZCTRL <--> ASIC["tt_um_metal4_gear<br/>(PE0, PE1, Trace, PMEM, 4x BRAM)"]
    ZREG["zybo_z7_reg<br/>2-FF btn sync, LED hb, SPI stretch"] --> ZCTRL
    ASIC <-->|"IOBUF JC[7:0]"| JC["High-Speed Pmod JC<br/>P[7:0] Protocol Pins"]
    ASIC -->|"JD[7:0]"| JD["High-Speed Pmod JD<br/>O[5:0], MISO, IRQ"]
    JE["Standard Pmod JE<br/>JE[4:0]=I[4:0], JE[7:5]=SPI Probe"] <--> ZCTRL
```

## 3. Verified Zybo Z7-10 Pinout (`Digilent Zybo-Z7-Master.xdc`)

| Signal Group | FPGA Pins (`LVCMOS33`) | Direction | Metal Gear Function |
| :--- | :--- | :--- | :--- |
| `FCLK_CLK0` / (`sysclk` ref) | Zynq PS7 PLL (`K17` optional) | Input (60 MHz) | Single ASIC system clock domain |
| `btn[3:0]` | `K18, P16, K19, Y16` | Input (2-FF synced) | `btn[0]` = manual ASIC reset; `btn[3:1]` = reserved |
| `led[3:0]` | `M14, M15, G14, D18` | Output | `led[0]`=60 MHz HB, `led[1]`=RST/ENA OK, `led[2]`=SPI CS activity, `led[3]`=`HOST_IRQ` |
| `jc[7:0]` (High-Speed 0-ohm) | `V15, W15, T11, T10, W14, Y14, T12, U12` | Bidirectional (`IOBUF` + `PULLUP`) | `P[7:0]` (`uio_in/out/oe`) for USB/CAN/I2C/I3C/SPI/UART wires |
| `jd[7:0]` (High-Speed 0-ohm) | `T14, T15, P14, R14, U14, U15, V17, V18` | Output | `JD[5:0]=O[5:0]`, `JD[6]=HOST_MISO`, `JD[7]=HOST_IRQ` |
| `je[7:0]` (Standard 200-ohm) | `V12, W16, J15, H15, V13, U17, T17, Y17` | Split (`[4:0]` In / `[7:5]` Out) | `JE[4:0]=I[4:0]` dedicated inputs; `JE[7:5]={MOSI, CS_N, SCK}` probe |

## 4. Reset, Clocking & BRAM Parity

```mermaid
flowchart TD
    FRST["PS7 FCLK_RESET0_N"] --> AND_RST["asic_rst_n = FCLK_RESET0_N & EMIO[3] & ~btn_sync2[0]"]
    EMIO3["PS7 EMIO[3] (SOFT_RST_N)"] --> AND_RST
    BTN0["btn[0] -> 2-FF Synchronizer"] --> AND_RST
    AND_RST --> WF["tt_um_metal4_gear.rst_n"]
    FCLK["PS7 FCLK_CLK0 (60.0 MHz / 16.667 ns)"] --> WF
    FCLK --> ZREG["zybo_z7_reg"]
```

- Because Zynq EMIO GPIO registers initialize to `0` at power-on, `tt_um_metal4_gear` stays cleanly held in synchronous reset (`uio_oe == 8'h00`) until Vitis `main.c` sets `HOST_CS_N = 1` and releases `SOFT_RST_N = 1`.
- All four `256x16` SRAM instances (`imem0`, `imem1`, `pmem_lo`, `pmem_hi`) preserve exact 1-cycle synchronous read/write and bit-mask semantics using `src/wf_bram_256x16.v`.

## 5. Local Vivado 2022.1 Build Flow

Run locally on a workstation with Vivado 2022.1 installed:

1. `& 'C:\Xilinx\Vivado\2022.1\bin\vivado.bat' -mode batch -source fpga/zybo_z7/build_vivado.tcl`
2. Inspect `fpga/zybo_z7/vivado_proj/timing_summary.rpt` (confirm zero WNS/TNS violations at 60 MHz) and `utilization.rpt`.
3. Outputs generated in `fpga/zybo_z7/`: `zybo_z7_board_top.bit` and `wf_zybo_z7_10.xsa`.
