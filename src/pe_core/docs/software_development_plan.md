# Protocol Engine Core (`pe_core`) — Software Development Plan

## 1. Pipeline & Timing Contract

```mermaid
flowchart TD
    A["Host loads IMEM via SPI CMD 0x02"] --> B["Host asserts run_en via CMD 0x05"]
    B --> C["2-Cycle Startup Refill -> PC=0 executes"]
    C --> D["Sequential: 1 cyc | Taken Branch: 3 cyc | PMEM_ST: 2-5 cyc | PMEM_LD: 4-7 cyc"]
```
