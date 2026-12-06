# Pin Matrix (`pin_matrix`) — Hardware Development Plan

## 1. Architecture & Block Diagram

`pin_matrix` arbitrates atomic pin writes between `PE0` and `PE1`, enforces per-PE hardware ownership masks (`PIN_OWN_MASK`), synchronizes external protocol pins, and provides pattern matching plus the 1-cycle 4-line cross-core trigger bus.

```mermaid
flowchart LR
    PE0["PE0 PIN_SET + Codec TX"] --> CTRL["Ownership Mask +\nWired-AND Resolver\n(pin_matrix_ctrl)"]
    PE1["PE1 PIN_SET + Codec TX"] --> CTRL
    CTRL --> REG["Output Registers\n(rst_n -> uio_oe=0)\n(pin_matrix_reg)"]
    REG --> PADS["uio_out, uio_oe, uo_out[7:2]"]
    EXT["uio_in, ui_in[7:3]"] --> SYNC["2-FF Sync +\n3-Tap Glitch Filter"] --> PE0
    SYNC --> PAT["Pattern Matcher"] --> PE1
```

## 2. Module Decomposition
- [pin_matrix_top_level.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pin_matrix/pin_matrix_top_level.v)
- [pin_matrix_ctrl.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pin_matrix/pin_matrix_ctrl.v)
- [pin_matrix_reg.v](file:///c:/Users/viper/Documents/Antigravity/Protocol_Emulator/src/pin_matrix/pin_matrix_reg.v)
