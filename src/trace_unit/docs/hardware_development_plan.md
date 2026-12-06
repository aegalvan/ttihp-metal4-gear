# Hardware Trace Unit (`trace_unit`) — Hardware & Software Plans

## 1. Block Diagram

```mermaid
flowchart LR
    PINS["Synced P[7:0]"] --> EDGE["Edge / Saturation\nDetector (trace_unit_ctrl)"]
    EDGE -->|"{delta8, pins8}"| FIFO["4-Entry Trace FIFO\n(trace_unit_reg)"]
    FIFO -->|"Port 2 Req"| ARB["pmem_arbiter -> PMEM"]
```
