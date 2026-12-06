# Programmable CRC (`crc32_prog`) — Software Development Plan

## 1. CSR Programming Sequence

```mermaid
flowchart TD
    A["Write CRC_CFG (width-1, ref_in, ref_out, inv_out)"] --> B["Write CRC_POLY_LO / HI"]
    B --> C["Write CRC_XOR_LO / HI"]
    C --> D["Write Seed to CRC_VAL_LO / HI (or SYS.CRC_RST)"]
    D --> E["SHIFT_TX/RX with crc=1"]
    E --> F["Read CRC_VAL_LO/HI or BR.CRC_OK"]
```
