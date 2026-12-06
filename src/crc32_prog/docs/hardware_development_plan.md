# Programmable CRC (`crc32_prog`) — Hardware Development Plan

## 1. Architecture & Block Diagram

`crc32_prog` implements a single-cycle GF(2) CRC/LFSR engine supporting arbitrary widths `1..32`, LSB-first reflected (`USB`, `10BASE-T`) and MSB-first unreflected (`CAN-FD`, `I2C PEC`) polynomials.

```mermaid
flowchart LR
    CSR["PE CSR Writes\n(CFG, POLY, VAL, XOR)"] --> REG["crc32_prog_reg"]
    STEP["PRL-Codec step_en + step_bit"] --> CTRL["GF(2) Step + Bitrev +\nFinal XOR (crc32_prog_ctrl)"]
    REG --> CTRL
    CTRL --> REG
    CTRL --> OUT["crc_final_o[31:0], crc_ok_o"]
```

## 2. Module Decomposition
- [crc32_prog_top_level.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/crc32_prog/crc32_prog_top_level.v)
- [crc32_prog_ctrl.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/crc32_prog/crc32_prog_ctrl.v)
- [crc32_prog_reg.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/crc32_prog/crc32_prog_reg.v)
