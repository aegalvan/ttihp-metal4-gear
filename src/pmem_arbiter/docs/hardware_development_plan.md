# PMEM Arbiter (`pmem_arbiter`) — Hardware Development Plan

## 1. Architecture & Block Diagram

`pmem_arbiter` provides deterministic, starvation-free round-robin access for 4 clients sharing the 1 KB (`512 × 16`) packet and trace SRAM (`pmem_lo` + `pmem_hi`).

```mermaid
flowchart LR
    P0["Port 0: PE0"] --> CTRL["4-Port RR Selector\n(pmem_arbiter_ctrl)"]
    P1["Port 1: PE1"] --> CTRL
    P2["Port 2: Trace Unit"] --> CTRL
    P3["Port 3: Host SPI"] --> CTRL
    CTRL -->|"gnt_o[3:0] + next_ptr"| REG["Registered SRAM Driver\n+ 2-Cycle Read Pipe\n(pmem_arbiter_reg)"]
    REG -->|"addr[8]==0"| LO["pmem_lo (256x16)"]
    REG -->|"addr[8]==1"| HI["pmem_hi (256x16)"]
    LO -->|"A_DOUT"| REG
    HI -->|"A_DOUT"| REG
    REG -->|"rvalid_o + rdata_o"| P0
```

## 2. Module Decomposition
- [pmem_arbiter_top_level.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pmem_arbiter/pmem_arbiter_top_level.v)
- [pmem_arbiter_ctrl.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pmem_arbiter/pmem_arbiter_ctrl.v)
- [pmem_arbiter_reg.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pmem_arbiter/pmem_arbiter_reg.v)
