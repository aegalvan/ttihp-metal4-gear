# Protocol Engine Core (`pe_core`) — Hardware Development Plan

## 1. Architecture & Block Diagram

```mermaid
flowchart LR
    IMEM["IMEM SRAM\n(256x16)"] -->|"A_DOUT"| SKID["2-Entry Skid +\nIR Register\n(pe_core_reg)"]
    SKID --> DEC["16-Op ISA Decoder +\nALU + PRET Deadline\n(pe_core_ctrl)"]
    DEC --> RF["R0-R7 + 4-Stack +\nCSR Bank"]
    DEC --> CODEC["prl_codec_shifter"]
    DEC --> CRC["crc32_prog"]
    DEC --> PM["pin_matrix"]
    DEC --> ARB["pmem_arbiter"]
```

## 2. Module Decomposition
- [pe_core_top_level.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pe_core/pe_core_top_level.v)
- [pe_core_reg.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pe_core/pe_core_reg.v)
- [pe_core_ctrl.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pe_core/pe_core_ctrl.v)
