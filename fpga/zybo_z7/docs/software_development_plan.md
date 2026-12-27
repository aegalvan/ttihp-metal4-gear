# Metal Gear Zybo Z7-10 Software Development Plan

## 1. Software Architecture Overview

The Zybo Z7-10 software stack provides a zero-driver-overhead **Hardware-in-the-Loop (HIL)** testbed split cleanly between a Python host runner (`tools/zybo_hil.py`) on the PC and a bare-metal Vitis C bridge (`fpga/zybo_z7/ps_app/main.c`) on the Zynq-7000 Cortex-A9 PS7:

1. **Python Host (`tools/zybo_hil.py`):** Assembles WireForge-16 firmware using `tools/wf_asm.py`, packs 48-bit Mode-0 Host SPI frames (`CMD`, `CTRL`, `ADDR`, `0x00`, `DATA16`), transmits ASCII control lines over USB-UART (`115200 8N1`), and verifies `CHIP_ID = 0x5746`, IMEM readbacks, and PE execution state.
2. **PS7 Bare-Metal Bridge (`fpga/zybo_z7/ps_app/main.c`):** Initializes PS7 `UART1` (`MIO 48..49`) and `XGpioPs` Bank 2 (`EMIO[4:0]` outputs, `EMIO[15:8]` inputs), performs a clean synchronous reset pulse (`HOST_CS_N=1`, `SOFT_RST_N: 0 -> 1`), and executes 48-bit bit-banged Mode-0 SPI transactions safely below `f_clk / 6` (`<= 2.5 MHz` vs `60 MHz`).

## 2. End-to-End Bootload & Control Sequence

```mermaid
sequenceDiagram
    participant Py as tools/zybo_hil.py (PC)
    participant UART as USB-UART (115200 8N1)
    participant PS7 as Zynq PS7 C App (main.c)
    participant SPI as EMIO GPIO (Bank 2)
    participant ASIC as tt_um_metal4_gear @ 60 MHz

    Py->>UART: "PING\n"
    UART->>PS7: "PING"
    PS7-->>Py: "PONG WF-ZYBO\n"

    Py->>UART: "RST 0\n" / "RST 1\n"
    PS7->>SPI: EMIO[3]=0 -> EMIO[3]=1 (CS_N=1)
    SPI->>ASIC: Synchronous rst_n pulse

    Py->>UART: "SPI 010000000000\n" (CMD_READ_ID)
    PS7->>SPI: 48-bit Mode-0 shift
    SPI-->>PS7: MISO[15:0] = 0x5746
    PS7-->>Py: "OK 000000005746\n"

    loop For each assembled instruction word
        Py->>UART: "SPI 0200<addr>00<word16>\n"
        PS7->>ASIC: CMD_WRITE_16 -> IMEM0/IMEM1
    end

    Py->>UART: "SPI 050000000001\n" (CMD_CTRL_WR: start PE0)
    ASIC->>ASIC: Execute WireForge-16 firmware on Pmod JC/JD/JE
```

## 3. UART Command Protocol (`main.c`)

| Command | Arguments | Action | Response |
| :--- | :--- | :--- | :--- |
| `PING` | None | Connectivity check | `PONG WF-ZYBO` |
| `RST` | `<0 \| 1>` | Drive `EMIO[3]` (`SOFT_RST_N`) | `OK RST <val>` |
| `SPI` | `<12 hex>` | 48-bit Mode-0 SPI exchange (`MSB` first) | `OK <12 hex MISO>` |
| `STAT` | None | Sample `EMIO[9]` (`HOST_IRQ`) and `EMIO[15:10]` (`O[5:0]`) | `OK IRQ=<0\|1> O=0x<xx>` |

## 4. EMIO Bank 2 Bit-Bang Timing & Dataflow

```mermaid
flowchart TD
    RX["UART RX Line Parser"] -->|SPI hex48| PRE["Drive CS_N=1, SCK=0, set MOSI[47], drop CS_N=0"]
    PRE --> LOOP["Loop bit 47 down to 0"]
    LOOP -->|"Set MOSI, delay ~200ns"| RISE["SCK=1, sample EMIO[8] (MISO)"]
    RISE -->|"Shift into 64-bit MISO, delay ~200ns"| FALL["SCK=0, next bit"]
    FALL -->|"bit > 0"| LOOP
    FALL -->|"bit == 0"| DONE["Raise CS_N=1, print OK <12hex>"]
```

## 5. Vitis 2022.1 Bare-Metal Bring-Up Steps

1. Launch **Vitis 2022.1** (workspace inside `fpga/zybo_z7/vitis_ws/`).
2. Create a Platform Project from `fpga/zybo_z7/wf_zybo_z7_10.xsa` (`standalone` BSP on `ps7_cortexa9_0`).
3. Create an Application Project (`Empty Application (C)`) and import `fpga/zybo_z7/ps_app/main.c`.
4. Build the ELF, connect Zybo Z7-10 over PROG/UART micro-USB, program bitstream + launch `main.c`.
5. Verify locally:
   - Offline dry-run: `python tools/zybo_hil.py --dry-run`
   - Live board check: `python tools/zybo_hil.py --port COMx` (Windows) or `/dev/ttyUSB1` (Linux)
