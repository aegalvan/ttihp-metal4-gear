# Hardware Trace Unit (`trace_unit`) — Software Development Plan

## 1. Record Format & Capture Sequence

```mermaid
flowchart TD
    A["Arm via Host CMD 0x05 (trace_arm=1) or CSR TRACE_CFG"] --> B["Hardware logs {delta[7:0], P[7:0]} on every pin change"]
    B --> C["Host reads captured records from PMEM via CMD 0x03"]
```
