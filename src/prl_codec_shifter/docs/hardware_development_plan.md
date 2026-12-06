# PRL-Codec & Double-Buffered Shifter (`prl_codec_shifter`) — Hardware Development Plan

## 1. Architecture & Block Diagram

```mermaid
flowchart LR
    NCO["Q16.8 Fractional NCO\n+ Edge-Sync DPLL"] --> TX["TX PRL-Codec\n(NRZ/NRZI/Manch/BMC\n+ Bit Stuffer)"]
    NCO --> RX["RX PRL-Codec\n(Edge-Start + Unstuffer)"]
    TXF["2-Entry TX FIFO"] --> TX --> PM["pin_matrix TX Drive\n+ Arb Compare"]
    RX --> RXF["2-Entry RX FIFO"]
    TX --> CRC["Inline crc32_prog"]
    RX --> CRC
```

## 2. Module Decomposition
- [prl_codec_shifter_top_level.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/prl_codec_shifter/prl_codec_shifter_top_level.v)
- [prl_codec_shifter_ctrl.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/prl_codec_shifter/prl_codec_shifter_ctrl.v)
- [prl_codec_shifter_reg.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/prl_codec_shifter/prl_codec_shifter_reg.v)
