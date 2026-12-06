# PRL-Codec & Shifter (`prl_codec_shifter`) — Software Development Plan

## 1. Configuration & Framing Flow

```mermaid
flowchart TD
    A["CSR BIT_DIV_INT / FRAC"] --> B["CSR CODEC_CFG\n(line_code, stuff_mode, stuff_len)"]
    B --> C["CSR DPLL_CFG\n(enable, edge_mode, gain_shift)"]
    C --> D["SHIFT_TX / SHIFT_RX\n(1..16b, optional CRC & edge_start)"]
```
