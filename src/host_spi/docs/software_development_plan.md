# Host SPI (`host_spi`) — Software Development Plan

## 1. 48-Bit Command Frame Format (SPI Mode 0, MSB-First)

```mermaid
sequenceDiagram
    participant Host as RP2350 / Zynq PS
    participant SPI as host_spi
    participant Mem as IMEM / PMEM / Debug
    Host->>SPI: Byte 0 (CMD) + Byte 1 (CTRL) + Byte 2 (ADDR)
    SPI->>Mem: Trigger Read (0x03/0x06) or Prepare Write
    Host->>SPI: Byte 3 (Turnaround 0x00)
    Mem-->>SPI: Latch 16-bit rdata into tx_shift_q
    Host->>SPI: Byte 4 (DATA_HI) + Byte 5 (DATA_LO)
    SPI-->>Host: MISO shifts out rdata[15:0]
    SPI->>Mem: Commit Write (0x02/0x04/0x05) at bit 47
```

## 2. Command Map

| `CMD` | Name | `CTRL` | `ADDR` | `DATA[15:0]` |
| :---: | :--- | :--- | :--- | :--- |
| `0x01` | `READ_ID` | `0x00` | `0x00` | Returns `0x5746` (`"WF"`) |
| `0x02` | `WRITE_16` | `[7:6]=bank (0..3)` | Word addr `0..255` | 16-bit write word |
| `0x03` | `READ_16` | `[7:6]=bank (0..3)` | Word addr `0..255` | Returns 16-bit read word |
| `0x04` | `WRITE_BM` | `[7:6]=bank, [1]=hi, [0]=lo` | Word addr `0..255` | Masked 16-bit write |
| `0x05` | `CTRL_WR` | `0x00` | `0x00` | `[1:0]=run_en, [3:2]=step, [5:4]=soft_rst, [6]=irq_set, [7]=irq_clr, [8]=trace_arm` |
| `0x06` | `DBG_RD` | `0x00` | Debug reg ID | Returns live status, `PC`, `R0..R7`, `CRC`, `STATUS` |
