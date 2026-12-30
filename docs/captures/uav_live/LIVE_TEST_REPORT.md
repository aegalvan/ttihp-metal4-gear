# Metal Gear UAV Live Hardware Test Recording

- **Timestamp (UTC):** `2026-12-28T02:31:44.628293+00:00`
- **FPGA Board:** Digilent Zybo Z7-10 (`COM9`, `CHIP_ID=0x5746`, `60.0 MHz` `FCLK_CLK0`)
- **Logic Analyzer:** `Saleae Logic (A56E547E0D8A2A62)` via Logic 2 MCP (`http://127.0.0.1:10530/mcp`, `24 MS/s`)
- **Wireshark Recording:** [`metal4_uav_live.pcapng`](metal4_uav_live.pcapng) (`24` packets, `2744` bytes, 3 IDBs, `if_tsresol=9` ns)
- **tshark Logs:** [`metal4_uav_live_tshark_summary.txt`](metal4_uav_live_tshark_summary.txt) | [`metal4_uav_live_tshark_verbose.txt`](metal4_uav_live_tshark_verbose.txt)
- **JSON Manifest:** [`live_test_results.json`](live_test_results.json)

## Live Test Stages (Saleae Wire == Zybo PMEM)

| Stage | Status | Saleae Edges | Verified Wire vs. PMEM Result | Saved Artifacts |
| :--- | :---: | :--- | :--- | :--- |
| `01_mavlink_pass` | **PASS** | `{'Ch0': 217, 'Ch1': 217}` | HB(21B CRC OK) + ATT(40B roll=0.1000, pitch=-0.0500, CRC OK) == PMEM | [`.sal`](01_mavlink_pass/capture.sal) / [`digital.csv`](01_mavlink_pass/digital.csv) |
| `02_mavlink_mod` | **PASS** | `{'Ch0': 217, 'Ch1': 219}` | Ch0 ATT roll=0.1000/pitch=-0.0500 -> Ch1 MITM roll=0.7854/pitch=-0.5236 (recomputed CRC OK) == PMEM | [`.sal`](02_mavlink_mod/capture.sal) / [`digital.csv`](02_mavlink_mod/digital.csv) / [`svg`](../13_uav_mavlink_mitm.svg) |
| `03_mavlink_fault` | **PASS** | `{'Ch0': 217, 'Ch1': 217}` | Ch0 CRC=0x7CE3 (OK) vs Ch1 CRC=0x7C1C/exp=0x7CE3 (XOR=0x00FF) == PMEM | [`.sal`](03_mavlink_fault/capture.sal) / [`digital.csv`](03_mavlink_fault/digital.csv) / [`svg`](../14_uav_mavlink_fault.svg) |
| `04_dronecan_fd_brs` | **PASS** | `{'Ch0': 69}` | ID=0x1001552A pay=78000000005746c1 CRC17=0x15181 (500k->2M BRS) == PMEM (+ MOD/FAULT streamed to Wireshark) | [`.sal`](04_dronecan_fd_brs/capture.sal) / [`digital.csv`](04_dronecan_fd_brs/digital.csv) / [`svg`](../15_uav_dronecan_fd_brs.svg) |
| `05_dshot600_sbus` | **PASS** | `{'Ch0': 34, 'Ch2': 106}` | DShot600 0xE718 thr=1848 CRC4=0x8 (T1H=1.250us, T0H=0.583us, Tbit=1.667us); SBUS 25B par_err=0 ch1..4=[1500, 992, 1720, 1000] == PMEM (+ PASS/FAULT streamed to Wireshark) | [`.sal`](05_dshot600_sbus/capture.sal) / [`digital.csv`](05_dshot600_sbus/digital.csv) / [`svg`](../16_uav_dshot600_sbus.svg) |

## Recorded Vector Waveforms

### MAVLink v2 Inline MITM (`MOD_PAYLOAD`, 3.000 Mbps)
![MAVLink v2 MITM](../13_uav_mavlink_mitm.svg)

### MAVLink v2 Fault Injection (`FAULT_INJECT`, CRC-16 Low Byte Inverted)
![MAVLink v2 Fault](../14_uav_mavlink_fault.svg)

### DroneCAN `NodeStatus` over CAN-FD BRS (500 kbps → 2 Mbps, HW CRC-17)
![DroneCAN CAN-FD BRS](../15_uav_dronecan_fd_brs.svg)

### DShot600 (`MOD_PAYLOAD`, HW CRC-4) + Inverted SBUS `8E2`
![DShot600 and SBUS](../16_uav_dshot600_sbus.svg)

## Unified Wireshark Capture Summary (`tshark -r metal4_uav_live.pcapng`)

```text
1 0.000000000     10.42.0.1 → 10.42.0.2    UDP 63 14551 → 14550 Len=21
    2 0.000000001 0.000000001              →              METAL4-UAV 63 MAVLink v2 Meta msgid=0 CRC=OK 1PPS=FREE [Pass-Through]
    3 0.000156467 0.000156466    10.42.0.1 → 10.42.0.2    UDP 82 14551 → 14550 Len=40
    4 0.000156468 0.000000001              →              METAL4-UAV 82 MAVLink v2 Meta msgid=30 CRC=OK 1PPS=FREE [Pass-Through]
    5 0.249233867 0.249077399    10.42.0.1 → 10.42.0.2    UDP 63 14551 → 14550 Len=21
    6 0.249233868 0.000000001              →              METAL4-UAV 62 MAVLink v2 Meta msgid=0 CRC=OK 1PPS=FREE [MOD Payload]
    7 0.249390333 0.000156465    10.42.0.1 → 10.42.0.2    UDP 82 14551 → 14550 Len=40
    8 0.249390334 0.000000001              →              METAL4-UAV 81 MAVLink v2 Meta msgid=30 CRC=OK 1PPS=FREE [MOD Payload]
    9 0.252579600 0.003189266    10.42.0.1 → 10.42.0.2    UDP 63 14551 → 14550 Len=21
   10 0.252579601 0.000000001              →              METAL4-UAV 63 MAVLink v2 Meta msgid=0 CRC=OK 1PPS=FREE [Fault Inject]
   11 0.252736067 0.000156466    10.42.0.1 → 10.42.0.2    UDP 82 14551 → 14550 Len=40
   12 0.252736068 0.000000001              →              METAL4-UAV 82 MAVLink v2 Meta msgid=30 CRC=BAD 1PPS=FREE [Fault Inject]
   13 0.311454167 0.058718099              →              CANFD 72 Ext. ID: 268522794 (0x1001552a), Length: 8
   14 0.311454168 0.000000001              →              METAL4-UAV 50 DroneCAN Meta ID_LO=0x552A CRC17=OK 1PPS=FREE [Pass-Through]
   15 0.580811233 0.269357065              →              CANFD 72 Ext. ID: 268522794 (0x1001552a), Length: 8
   16 0.580811234 0.000000001              →              METAL4-UAV 49 DroneCAN Meta ID_LO=0x552A CRC17=OK 1PPS=FREE [MOD Payload]
   17 0.860378017 0.279566783              →              CANFD 72 Ext. ID: 268522794 (0x1001552a), Length: 8
   18 0.860378018 0.000000001              →              METAL4-UAV 50 DroneCAN Meta ID_LO=0x552A CRC17=BAD 1PPS=FREE [Fault Inject]
   19 1.125120883 0.264742865              →              METAL4-UAV 43 DShot600 Throttle=1848 (90.3%) Telem=1 CRC=OK [MOD Payload]
   20 1.128394050 0.003273167              →              METAL4-UAV 66 SBUS CH1=1500 CH2=992 CH3=1720 CH4=1000 [MOD Payload]
   21 1.132146467 0.003752417              →              METAL4-UAV 44 DShot600 Throttle=1048 (51.2%) Telem=1 CRC=OK [Pass-Through]
   22 1.135419633 0.003273166              →              METAL4-UAV 67 SBUS CH1=1500 CH2=992 CH3=1720 CH4=1000 [Pass-Through]
   23 1.411393450 0.275973817              →              METAL4-UAV 44 DShot600 Throttle=1048 (51.2%) Telem=1 CRC=ERR [Fault Inject]
   24 1.414666617 0.003273167              →              METAL4-UAV 67 SBUS CH1=1500 CH2=992 CH3=1720 CH4=1000 FAILSAFE [Fault Inject]
```
