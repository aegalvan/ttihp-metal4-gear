# Metal Gear Real Hardware Captures (Zybo Z7-10 + Saleae Logic 2)

Every protocol below ran live on the **Digilent Zybo Z7-10 (`xc7z010clg400-1`, `60.0 MHz` `FCLK_CLK0`)** via [zybo_hil.py](../tools/zybo_hil.py) (`COM9`), with physical digital signals probed directly off **Pmod JC Pins 1–8** using a **Saleae Logic** analyzer (`deviceId=A56E547E0D8A2A62`).

All vector waveforms below were rendered directly from the exported Saleae Logic 2 raw CSV transition logs (`digital.csv`) and Saleae analyzer tables (`decoded.csv`) using [render_saleae_svg.py](../tools/render_saleae_svg.py).

---

## Physical Setup: Zybo Z7-10 Pmod `JC` → Saleae Logic

| Pmod `JC` Pin | FPGA Pin ([zybo_z7_10.xdc](../fpga/zybo_z7/zybo_z7_10.xdc)) | Metal Gear Signal | Saleae Probe | Protocols Exercised |
| :---: | :---: | :---: | :---: | :--- |
| **Pin 1** | `V15` (`jc[0]`, `PULLUP`) | `P[0]` | **Ch 0** | UART TX/RX, SPI SCK, QSPI IO0, I2C/I3C SCL, USB D+, CAN-FD, Sniffer, MITM |
| **Pin 2** | `W15` (`jc[1]`, `PULLUP`) | `P[1]` | **Ch 1** | SPI MOSI, QSPI IO1, I2C/I3C SDA, USB D-, Sniffer |
| **Pin 3** | `T11` (`jc[2]`, `PULLUP`) | `P[2]` | **Ch 2** | SPI MISO, QSPI IO2, 10BASE-T `TD+` |
| **Pin 4** | `T10` (`jc[3]`, `PULLUP`) | `P[3]` | **Ch 3** | SPI CS_N, QSPI IO3, 10BASE-T `TD-` |
| **Pin 5** | `GND` | Ground | **GND (Black)** | Common reference |
| **Pin 7** | `W14` (`jc[4]`, `PULLUP`) | `P[4]` | **Ch 4** | QSPI `SCK` |
| **Pin 8** | `Y14` (`jc[5]`, `PULLUP`) | `P[5]` | **Ch 5** | QSPI `CS_N` |

---

## Live Capture Results & Waveforms

### 1. UART 8N1 Loopback (`--demo uart`, 3.0 Mbps @ 60 MHz)
- **Saleae `Async Serial` Decoder (16 MS/s):** `0x57` (`'W'`), `0x46` (`'F'`), zero framing errors (`14` edges on `JC[0]`).
- **Zybo HIL Verification:** `status=0x0007`, `rx_bytes=['W', 'F']`.

![UART 3 Mbps Saleae Capture](captures/01_uart_3mbps.svg)

---

### 2. SPI Mode 0 Full-Duplex (`--demo spi`, 3.75 MHz SCK)
- **Saleae `SPI` Decoder (16 MS/s):** Frame 1 `MOSI=0xA5, MISO=0x5A`; Frame 2 `MOSI=0x3C, MISO=0xC3` (`33` SCK edges, `2` CS_N edges).
- **Zybo HIL Verification:** `ctrl_rx=['0x5a', '0xc3']`, `targ_rx=['0xa5', '0x3c']`.

![SPI Mode 0 Saleae Capture](captures/02_spi_mode0.svg)

---

### 3. Open-Drain I2C + 32-Cycle Clock Stretching (`--demo i2c`)
- **Saleae `I2C` Decoder (16 MS/s):** `START` → Address `0x52+W (ACK)` → Data `0xA5 (ACK)` → `STOP` (`39` SCL edges, `17` SDA edges).
- **Zybo HIL Verification:** `pe0_mailbox=0x0000`, `pe1_mailbox=0x01A5`, `targ_pmem=0x1a5`.

![I2C Clock Stretch Saleae Capture](captures/03_i2c_stretch.svg)

---

### 4. Tier 2: MIPI I3C Basic SDR (`--demo i3c`, `half_cyc_od=64`, `half_cyc_pp=8`)
- **Saleae `I2C` Decoder (16 MS/s):** Open-drain `START` → `0x7E+W (ACK)` (`27.5 µs` OD header) → Repeated `START` (`Sr`) → Push-pull speed-up (`4.8 µs`/byte) `0x2A+W (ACK)` → `0xA5` (9th clock T-bit=`1`) → `0x5B` (9th clock T-bit=`0`) → `STOP`.
- **Zybo HIL Verification:** `pe0_mailbox=0x0000`, `pe1_mailbox=0xA55B`, `targ_pmem=['0x1a5', '0x15b']`.
- **Signal-Integrity Observation:** With only the FPGA's internal weak ~50 kΩ pull-up and Saleae cable capacitance (~20 pF) on `JC[0..1]`, increasing only the open-drain half-period from `half_cyc_od=40` (`667 ns`) to `half_cyc_od=64` (`1.07 µs`) cleared RC rise-time marginality while preserving fast push-pull data transfers (`half_cyc_pp=8`).

![MIPI I3C SDR Saleae Capture](captures/04_i3c_sdr.svg)

---

### 5. CAN-FD Arbitration + Mid-Frame BRS (`--demo canfd`, 500 kbps → 2 Mbps)
- **Saleae `CAN` Decoder (16 MS/s):** Decoded arbitration identifier **`0x123`** at `500 kbps` before the mid-frame BRS rate switch to `2 Mbps` (`20` edges on `JC[0]`).
- **Zybo HIL Verification:** Winning TX (`PE0`) computed hardware CRC-17 **`0x12D8`**; losing contender (`PE1`) yielded cleanly (`pe1_mailbox=0xB009`).

![CAN-FD Arb + BRS Saleae Capture](captures/05_canfd_arb_brs.svg)

---

### 6. USB 1.1 Full-Speed (`--demo usb`, 12 Mbps NRZI-0 + Bit Stuffing + SE0)
- **Saleae `USB LS and FS` Decoder (24 MS/s):** `SYNC` → `PID OUT` → `Address=0x15 Endpoint=0x02` → `CRC OK 0x03` → `EOP` → `SYNC` → `PID DATA0` → `Byte 0xFF` → `Byte 0x7E` → `CRC OK 0x9F3F` → `EOP` (`56` edges on `D+`, `55` on `D-`).
- **Zybo HIL Verification:** `pe0_mailbox=0x00D2` (`ACK`), `pe1_mailbox=0x4FFE`, `ack_pid=0xd2`, `rx_data16=0x7eff`.

![USB 1.1 FS 12 Mbps Saleae Capture](captures/06_usb_fs_12mbps.svg)

---

### 7. Tier 2: IEEE 802.3i 10BASE-T Ethernet (`--demo eth10`, NLP + Manchester + CRC-32)
- **Saleae Capture (24 MS/s):** `360+` differential edges captured on `JC[2]` (`TD+`) / `JC[3]` (`TD-`); independent raw transition decode recovered the Normal Link Pulse (`208 ns`), 7×`0x55` Preamble, `0xD5` SFD, full frame ending with `b"WF10"`, and hardware CRC-32 FCS **`0xAC914B58`** (`diff_ok=True`).
- **Zybo HIL Verification:** `rx_match=True`, `wire_fcs=0xAC914B58`, `calc_crc=0xAC914B58`, `nlp_count=3`, `pe1_mailbox=0xE101`.

![10BASE-T Ethernet Manchester Saleae Capture](captures/07_eth10_manchester.svg)

---

### 8. Triggered Hardware Edge-Timestamp RLE Sniffer (`--demo sniffer`)
- **Saleae Capture (16 MS/s):** `7` live edges captured simultaneously on `JC[0]` and `JC[1]` while `PE1`'s hardware pattern matcher armed the RLE trace unit.
- **Zybo HIL Verification:** `pe0_mailbox=0x5A00`, `pe1_mailbox=0xCAFE`, `trace_words=6` (`[('+'0, P=0xFF), ('+'8, P=0xFD), ('+'10, P=0xFE), ('+'16, P=0xFC), ('+'20, P=0xFF), ('+'14, P=0xFC)]`).

![Triggered Edge-Timestamp Sniffer Saleae Capture](captures/08_sniffer_rle.svg)

---

### 9. QSPI 4-Bit Parallel Transfer (`--demo qspi`, 6 Channels)
- **Saleae 6-Channel Capture (24 MS/s, `Ch 0..5`):** Edge counts `{0: 4, 1: 4, 2: 3, 3: 5, 4: 9, 5: 2}` on `IO[3:0]`, `SCK`, `CS_N`; rising-edge wire sampling recovered exact nibbles **`['0xa', '0x5', '0xc', '0x3']`**.
- **Zybo HIL Verification:** `pe0_mailbox=0x0004`, `pe1_mailbox=0x0004`, `qspi_nibbles=['0xa', '0x5', '0xc', '0x3']`.

![QSPI 4-Bit 6-Channel Saleae Capture](captures/09_qspi_4bit.svg)

---

### 10. Dual-Core MITM `@DEADLINE` Fault Injector (`--demo mitm`)
- **Saleae `Async Serial` + Wire Trace (24 MS/s):** Decoded target frame **`0xA5`** cleanly, followed immediately by `PE1`'s `TRIG[0]`-armed `@DEADLINE` dominant-low glitch pulse on `JC[0]` (corrupting the post-target slot as `0xFC`).
- **Zybo HIL Verification:** `status=0x0007` (`HOST_IRQ=1`), `pe0_mailbox=0x00A5`, `pe1_mailbox=0xFA17`.

![MITM Fault Injector Saleae Capture](captures/10_mitm_glitch.svg)

---

### 11. Negative Test: MIPI I3C Corrupt Odd-Parity T-Bit (`--demo i3c_err`)
- **Saleae `I2C` Decoder (16 MS/s):** `START` → `0x7E+W (ACK)` → `Sr` → `0x2A+W (ACK)` → `0xA5 (T=1 valid)` → `0x5B (corrupt T=1 / NACK)` → `STOP`.
- **Zybo HIL Verification:** `pe0_mailbox=0x0000`, `pe1_mailbox=0xE05B` (Target flagged byte 1 parity fault), `targ_pmem=['0x1a5', '0x5b']`.

![I3C Corrupt Parity Error Saleae Capture](captures/11_i3c_parity_err.svg)

---

### 12. Negative Test: UART 8N1 Stop-Bit Framing Error (`--demo uart_err`)
- **Saleae `Async Serial` Decoder (16 MS/s):** Decoded **`0x45` (`'E'`)** flagged with **`error: framing`** from forced stop bit `0`.
- **Zybo HIL Verification:** `status=0x0007`, `pe0_mailbox=0x0001`, `pe1_mailbox=0x8001` (framing error flag), `rx_word=0x45`.

![UART Framing Error Saleae Capture](captures/12_uart_framing_err.svg)

---

## Captures 13–16: Live UAV + Wireshark Suite

For the 5-stage live Zybo Z7-10 + Saleae Logic 2 + Wireshark PCAPNG recording (MAVLink v2 inline MITM & CRC fault injection, DroneCAN `NodeStatus` over CAN-FD BRS, and DShot600 + inverted `8E2` SBUS), see:

- **Live Test Report & Waveforms (`13..16_*.svg` + `metal4_uav_live.pcapng`):** [`captures/uav_live/LIVE_TEST_REPORT.md`](captures/uav_live/LIVE_TEST_REPORT.md)
- **Setup, Wiring & Hot-Swap Guide:** [`uav_wireshark_demo.md`](uav_wireshark_demo.md)
