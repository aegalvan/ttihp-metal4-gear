# PMEM Arbiter (`pmem_arbiter`) — Software Development Plan

## 1. Address Map & Latency Contract

```mermaid
flowchart TD
    A["9-bit Word Address (0x000..0x1FF)"] -->|"0x000..0x0FF"| B["pmem_lo (256x16)"]
    A -->|"0x100..0x1FF"| C["pmem_hi (256x16)"]
```

- **Write (`PMEM_ST`):** Completes on the grant cycle (`1..4` cycles worst-case).
- **Read (`PMEM_LD`):** Returns `rvalid_o` 2 cycles after grant (`3..6` cycles worst-case), matching `tools/wf_asm.py` static WCET bounds.
