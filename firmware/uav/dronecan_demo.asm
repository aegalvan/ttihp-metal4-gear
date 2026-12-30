; =============================================================================
; dronecan_demo.asm — Dual-PE DroneCAN/UAVCAN NodeStatus over CAN-FD (BRS + CRC-17)
; Target: Metal Gear (tt_um_metal4_gear) @ 60 MHz, zero RTL changes.
;
; Wiring (Pmod JC / JE):
;   P[0] (JC0) : CAN-FD TXD bus (PE0 push-pull TX -> PE1 RX)
;   I[0] (JE0) : Optional 1PPS lock input sampled at SOF
;
; Frame: uavcan.protocol.NodeStatus (single-frame transfer)
;   29-bit Extended ID : 0x1001552A (Prio=16, MsgID=341, Service=0, SrcNode=42)
;   DLC                : 8 bytes (7B NodeStatus + tail byte 0xC1)
;   Arbitration phase  : BIT_DIV_INT=120 (500 kbps @ 60 MHz)
;   Data phase (BRS=1) : BIT_DIV_INT=30  (2 Mbps @ 60 MHz)
;   CRC                : Hardware CAN-FD CRC-17 (poly=0x1685B, init=0x10000)
;
; Shared PMEM ABI:
;   PMEM[0x000] : CTRL_MODE  (0=PASS_THROUGH, 1=MOD_PAYLOAD/CRITICAL, 2=FAULT_INJECT)
;   PMEM[0x001] : CTRL_FW_ID (2=DroneCAN CAN-FD)
;   PMEM[0x002] : CTRL_SEQ   (capture records written by PE1)
;   PMEM[0x003] : PPS_STATUS
;   PMEM[0x010] : 8-byte NodeStatus template payload
;   PMEM[0x080] : CAP_RING record (proto=2):
;                 +0: (14 << 8) | flags | 0x02
;                 +1: TIMER[15:0], +2: TIMER[23:16], +3: CAN_ID[15:0]
;                 +4..+7 : CAN_ID BE bytes (0x10, 0x01, 0x55, 0x2A)
;                 +8..+15: 8 payload bytes (0x00BB each)
;                 +16,+17: wire CRC-17 [15:0], [16]
; =============================================================================

.equ ARB_DIV         120
.equ DATA_DIV        30
.equ CTRL_MODE       0x000
.equ CTRL_FW_ID      0x001
.equ CTRL_SEQ        0x002
.equ PPS_STATUS      0x003
.equ PAYLOAD_BASE    0x010
.equ CAP_BASE        0x080

; 29-bit Extended CAN ID = 0x1001552A split into MSB-first TX chunks:
;   Chunk 1 (12b): [SOF=0, ID[28:18]=0x400]            = 0x0400
;   Chunk 2 (14b): [SRR=1, IDE=1, ID[17:6]=0x1554]     = 0x3554
;   Chunk 3 (10b): [ID[5:0]=0x2A, RRS=0, FDF=1, 0, BRS=1] = 0x02A5
.equ CAN_W1_12B      0x0400
.equ CAN_W2_14B      0x3554
.equ CAN_W3_10B      0x02A5
.equ CAN_ID_HI       0x1001
.equ CAN_ID_LO       0x552A
.equ FD_CTRL_5B      0x08        ; ESI=0, DLC=8

.equ FLAG_MOD        0x10
.equ FLAG_FAULT      0x20
.equ FLAG_CRC_OK     0x40
.equ FLAG_PPS_LOCK   0x80
.equ PROTO_DRONECAN  0x02

.pmem 0x000
    .word 0x0000                 ; CTRL_MODE default: PASS_THROUGH
    .word 0x0002                 ; CTRL_FW_ID: 2 (DroneCAN CAN-FD)
    .word 0x0000                 ; CTRL_SEQ
    .word 0x0000                 ; PPS_STATUS

; uavcan.protocol.NodeStatus payload: uptime=120s, health=OK(0), vendor=0x4657, tail=0xC1
.pmem 0x010
    .bytes_u16 0x78, 0x00, 0x00, 0x00, 0x00, 0x57, 0x46, 0xC1

; -----------------------------------------------------------------------------
; PE0: DroneCAN CAN-FD Extended Frame Transmitter
; -----------------------------------------------------------------------------
.pe0
    CFG_PINS tx0=0, rx0=0, arb_pin=0, own_p=0x01, own_o=0x00
    MOVI R6, 0x0100              ; sync_bypass=1
    CSR_WR DPLL_CFG, R6
    CFG_CRC width=17, poly=0x1685B, init=0x10000, xor_out=0x00000, ref_in=0, ref_out=0
    MOVI R6, ARB_DIV
    CSR_WR BIT_DIV_INT, R6
    MOVI R6, 0
    CSR_WR BIT_DIV_FRAC, R6
    CFG_CODEC line_code=NRZ, stuff_mode=SAME, stuff_len=5, msb_first=1, open_drain=0

    PIN_SET P_LO, 0x1, 0x1, oe=1 ; Push-pull recessive bus idle (HIGH)
    WAIT_CYC 60                  ; Give PE1 time to arm SOF RX
    TRIG_SET 0x1                 ; Start marker (optional external alignment)
    NCO_RST

    ; Arbitration + Control (36 bits @ 500 kbps, hardware CRC-17 active)
    MOVI R0, CAN_W1_12B
    SHIFT_TX R0, 12, blk=1, crc=1
    MOVI R0, CAN_W2_14B
    SHIFT_TX R0, 14, blk=1, crc=1
    MOVI R0, CAN_W3_10B
    SHIFT_TX R0, 10, blk=1, crc=1
    WAIT_TX_EMPTY

    ; Hold BRS=1 recessive bit for remainder of arb_div before BRS rate switch
    WAIT_CYC 86                  ; ARB_DIV - DATA_DIV - 4 = 86 (auto-split by asm.py)
    MOVI R6, DATA_DIV
    CSR_WR BIT_DIV_INT, R6
    NCO_RST

    ; Data phase (2 Mbps): [ESI=0, DLC=8]
    MOVI R0, FD_CTRL_5B
    SHIFT_TX R0, 5, blk=1, crc=1

    ; Stream 8-byte NodeStatus payload (byte 4 overridden to 0xD0 in MOD mode)
    MOVI R3, PAYLOAD_BASE
    MOVI R5, CTRL_MODE
    PMEM_LD R5, [R5]             ; R5 = CTRL_MODE
    MOVI R4, 0                   ; byte index 0..7
tx_can_pay:
    PMEM_LD R0, [R3]++
    MOV R6, R4
    ADDI R6, -4                  ; Is this health/mode byte (index 4)?
    BR.NE tx_can_send
    MOV R6, R5
    ADDI R6, -1                  ; CTRL_MODE == 1 (MOD_PAYLOAD)?
    BR.NE tx_can_send
    MOVI R0, 0xD0                ; HEALTH_CRITICAL(3) | MODE_MAINTENANCE(2)
tx_can_send:
    SHIFT_TX R0, 8, blk=1, crc=1
    ADDI R4, 1
    MOV R6, R4
    ADDI R6, -8
    BR.NE tx_can_pay
    WAIT_TX_EMPTY

    ; Read hardware CAN-FD CRC-17 (R2=[16], R1=[15:0]) and queue TX immediately
    ; before saving to PMEM so the 6 Mbps data phase has zero inter-bit gap!
    CSR_RD R1, CRC_VAL_LO
    CSR_RD R2, CRC_VAL_HI
    MOV R6, R5
    ADDI R6, -2                  ; CTRL_MODE == 2 (FAULT_INJECT)?
    BR.NE tx_crc_ok
    MOVI R6, 0x0001
    XOR R1, R6                   ; Flip LSB of CRC-17 to force Wireshark CRC error
tx_crc_ok:
    ; Transmit 17-bit CRC MSB-first (without stepping CRC) + 6b recessive EOF
    SHIFT_TX R2, 1, blk=0, crc=0
    SHIFT_TX R1, 16, blk=0, crc=0
    WAIT_TX_EMPTY
    MOVI R0, 0x3F
    SHIFT_TX R0, 6, blk=1, crc=0, raw=1
    WAIT_TX_EMPTY
    PIN_SET P_LO, 0x1, 0x1, oe=1

    MOVI R3, 0x0040              ; Save TX CRC-17 at PMEM[0x040..0x041]
    PMEM_ST [R3+0], R1
    PMEM_ST [R3+1], R2

    CSR_WR HOST_MAILBOX, R1
    HALT

; -----------------------------------------------------------------------------
; PE1: DroneCAN CAN-FD Capture Engine (SOF -> BRS Switch -> HW CRC-17 Verify)
; -----------------------------------------------------------------------------
.pe1
    CFG_PINS rx0=0, own_p=0x00, own_o=0x00
    MOVI R6, 0x0100              ; sync_bypass=1
    CSR_WR DPLL_CFG, R6
    CFG_CRC width=17, poly=0x1685B, init=0x10000, xor_out=0x00000, ref_in=0, ref_out=0
    MOVI R6, ARB_DIV
    CSR_WR BIT_DIV_INT, R6
    MOVI R6, 0
    CSR_WR BIT_DIV_FRAC, R6
    CFG_CODEC line_code=NRZ, stuff_mode=SAME, stuff_len=5, msb_first=1, open_drain=0

    ; Capture 36-bit extended arbitration + control @ 500 kbps
    WAIT_HIGH 0
    SHIFT_RX R0, 12, blk=1, crc=1, raw=0, edge_start=1  ; SOF + ID[28:18]
    RD_TMR_LO R1
    MOVI R3, CAP_BASE
    PMEM_ST [R3+1], R1
    RD_TMR_HI R1
    PMEM_ST [R3+2], R1
    PIN_RD R5, I_IN, 0x01        ; Sample 1PPS lock (I[0])

    SHIFT_RX R0, 14, blk=1, crc=1, raw=0, edge_start=0  ; SRR+IDE+ID[17:6]
    SHIFT_RX R0, 10, blk=1, crc=1, raw=0, edge_start=0  ; ID[5:0]+RRS+FDF+res+BRS

    ; Immediately switch to 2 Mbps data phase & edge-lock onto BRS(1)->ESI(0)
    MOVI R6, DATA_DIV
    CSR_WR BIT_DIV_INT, R6
    SHIFT_RX R0, 5, blk=1, crc=1, raw=0, edge_start=1   ; [ESI=0, DLC=8]

    ; Capture 8 payload bytes directly into CAP_RING (CAP_BASE + 8..15)
    MOVI R3, CAP_BASE + 8
    LOOP_SET 8
rx_can_pay:
    SHIFT_RX R0, 8, blk=1, crc=1, raw=0, edge_start=0
    PMEM_ST [R3]++, R0
    LOOP_END rx_can_pay

    ; Snapshot PE1 computed hardware CRC-17 into R4 (lo), R7 (hi)
    CSR_RD R4, CRC_VAL_LO
    CSR_RD R7, CRC_VAL_HI

    ; Capture 17-bit wire CRC (crc=0) into R2 (hi1), R1 (lo16)
    SHIFT_RX R2, 1, blk=1, crc=0, raw=0, edge_start=0
    SHIFT_RX R1, 16, blk=1, crc=0, raw=0, edge_start=0

    ; Save wire CRC at CAP_BASE + 16..17
    MOVI R3, CAP_BASE + 16
    PMEM_ST [R3+0], R1
    PMEM_ST [R3+1], R2

    ; Save BE 29-bit CAN ID bytes (0x10, 0x01, 0x55, 0x2A) at CAP_BASE + 4..7
    MOVI R3, CAP_BASE + 4
    MOVI R0, 0x10
    PMEM_ST [R3]++, R0
    MOVI R0, 0x01
    PMEM_ST [R3]++, R0
    MOVI R0, 0x55
    PMEM_ST [R3]++, R0
    MOVI R0, 0x2A
    PMEM_ST [R3]++, R0

    ; Build flags = PROTO_DRONECAN | PPS_LOCK? | MOD? | (CRC_OK or FAULT)
    MOVI R6, PROTO_DRONECAN
    MOV R5, R5
    BR.EQ dc_no_pps
    ADDI R6, FLAG_PPS_LOCK
dc_no_pps:
    MOVI R3, CTRL_MODE
    PMEM_LD R0, [R3]
    ADDI R0, -1
    BR.NE dc_chk_crc
    ADDI R6, FLAG_MOD
dc_chk_crc:
    CMP R1, R4
    BR.NE dc_bad_crc
    CMP R2, R7
    BR.NE dc_bad_crc
    ADDI R6, FLAG_CRC_OK
    JMP dc_hdr
dc_bad_crc:
    ADDI R6, FLAG_FAULT

dc_hdr:
    MOVI R3, CAP_BASE
    MOVI R0, 0x0E00              ; 14 bytes (4B ID + 8B payload + 2w CRC meta)
    OR R0, R6
    PMEM_ST [R3+0], R0
    MOVI R0, CAN_ID_LO
    PMEM_ST [R3+3], R0

    MOVI R3, PPS_STATUS
    MOV R0, R6
    SHL R0, R0, 4
    SHL R0, R0, 4
    MOVI R5, FLAG_PPS_LOCK
    TST R6, R5
    BR.EQ dc_pps_st
    ADDI R0, 1
dc_pps_st:
    PMEM_ST [R3], R0

    MOVI R3, CTRL_SEQ
    MOVI R0, 1
    PMEM_ST [R3], R0

    MOVI R0, 0xDC00
    OR R0, R6
    CSR_WR HOST_MAILBOX, R0
    IRQ_HOST 0x02
    HALT
