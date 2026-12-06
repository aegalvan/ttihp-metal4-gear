# Pin Matrix (`pin_matrix`) — Software Development Plan

## 1. Pin Ownership & Trigger Flow

```mermaid
sequenceDiagram
    participant PE0
    participant PM as pin_matrix
    participant PE1
    PE0->>PM: CSR_WR PIN_OWN_MASK = 0x000F
    PE0->>PM: PIN_SET P[3:0] @DEADLINE
    PM-->>PE0: Atomic {val, oe} commit (masked)
    PE0->>PM: SYS.TRIG_SET 0x2
    PM-->>PE1: TRIG_BUS[1] visible next cycle -> wakes WAIT_TRIG
```

- Reset sets `uio_oe = 8'h00` and `uo_out[7:2] = 6'h00`.
- Unowned pins remain strictly untouched regardless of `PIN_SET` or `PRL-Codec` activity.
