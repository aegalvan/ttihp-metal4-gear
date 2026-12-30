; =============================================================================
; mavlink_v2_demo.asm — Dual-PE MAVLink v2 UART + Inline MITM & HW X.25 CRC-16
; Target: Metal Gear (tt_um_metal4_gear) @ 60 MHz, zero RTL changes.
;
; Wiring (Pmod JC / JE):
;   P[0] (JC0) : PE0 TX -> PE1 RX (3 Mbps 8N1/8N2 UART, MAVLink v2 frames)
;   P[1] (JC1) : PE1 inline MITM forwarded UART TX (Pass-Through / MOD / Fault)
;   I[0] (JE0) : Optional 1PPS lock input sampled at frame STX
;
; Shared PMEM ABI:
;   PMEM[0x000] : CTRL_MODE  (0=PASS_THROUGH, 1=MOD_PAYLOAD, 2=FAULT_INJECT)
;   PMEM[0x001] : CTRL_FW_ID (1=MAVLink v2)
;   PMEM[0x002] : CTRL_SEQ   (capture records written by PE1)
;   PMEM[0x003] : PPS_STATUS (bit0=1PPS_LOCK, bits[15:8]=last flags)
;   PMEM[0x010] : HEARTBEAT template (19 bytes, no CRC; msgid=0,  CRC_EXTRA=50)
;   PMEM[0x030] : ATTITUDE  template (38 bytes, no CRC; msgid=30, CRC_EXTRA=39)
;   PMEM[0x060] : Spoofed roll (+0.7854f) + pitch (-0.5236f) (8 bytes LE)
;   PMEM[0x080] : CAP_RING records:
;                 +0: (total_len << 8) | flags_hi4 | proto_lo4 (proto=1)
;                 +1: TIMER[15:0], +2: TIMER[23:16], +3: msgid
;                 +4..: captured MAVLink v2 wire bytes (1 byte per 16-bit word)
; =============================================================================

.equ CLK_HZ          60000000
.equ UART_BAUD       3000000
.equ BIT_DIV_UART    20
.equ CTRL_MODE       0x000
.equ CTRL_FW_ID      0x001
.equ CTRL_SEQ        0x002
.equ PPS_STATUS      0x003
.equ HB_BASE         0x010
.equ HB_LEN          19          ; STX + 9 hdr + 9 payload (excl. 2B CRC)
.equ HB_EXTRA        50          ; MAVLink HEARTBEAT CRC_EXTRA
.equ ATT_BASE        0x030
.equ ATT_LEN         38          ; STX + 9 hdr + 28 payload (excl. 2B CRC)
.equ ATT_EXTRA       39          ; MAVLink ATTITUDE CRC_EXTRA
.equ SPOOF_BASE      0x060
.equ CAP_RING        0x080
.equ MSGID_ATTITUDE  30

.equ FLAG_MOD        0x10
.equ FLAG_FAULT      0x20
.equ FLAG_CRC_OK     0x40
.equ FLAG_PPS_LOCK   0x80
.equ PROTO_MAVLINK   0x01

; -----------------------------------------------------------------------------
; Pre-initialized PMEM Control Words & MAVLink v2 Frame Templates
; -----------------------------------------------------------------------------
.pmem 0x000
    .word 0x0000                 ; CTRL_MODE default: PASS_THROUGH
    .word 0x0001                 ; CTRL_FW_ID: 1 (MAVLink v2)
    .word 0x0000                 ; CTRL_SEQ
    .word 0x0000                 ; PPS_STATUS

; HEARTBEAT (msgid=0, LEN=9, sysid=1, compid=1, QUADROTOR, ARDUPILOT, ARMED)
.pmem 0x010
    .bytes_u16 0xFD, 0x09, 0x00, 0x00, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00
    .bytes_u16 0x00, 0x00, 0x00, 0x00, 0x02, 0x03, 0x81, 0x04, 0x03

; ATTITUDE (msgid=30, LEN=28, time=1000ms, roll=0.10, pitch=-0.05, yaw=1.57,
;           rollspeed=0, pitchspeed=0, yawspeed=0.01)
.pmem 0x030
    .bytes_u16 0xFD, 0x1C, 0x00, 0x00, 0x01, 0x01, 0x01, 0x1E, 0x00, 0x00
    .bytes_u16 0xE8, 0x03, 0x00, 0x00                  ; time_boot_ms = 1000
    .bytes_u16 0xCD, 0xCC, 0xCC, 0x3D                  ; roll  = +0.10f
    .bytes_u16 0xCD, 0xCC, 0x4C, 0xBD                  ; pitch = -0.05f
    .bytes_u16 0xC3, 0xF5, 0xC8, 0x3F                  ; yaw   = +1.57f
    .bytes_u16 0x00, 0x00, 0x00, 0x00                  ; rollspeed  = 0.0f
    .bytes_u16 0x00, 0x00, 0x00, 0x00                  ; pitchspeed = 0.0f
    .bytes_u16 0x0A, 0xD7, 0x23, 0x3C                  ; yawspeed   = +0.01f

; Spoofed roll (+0.7854f ~ +45 deg) and pitch (-0.5236f ~ -30 deg)
.pmem 0x060
    .bytes_u16 0xF9, 0x0F, 0x49, 0x3F                  ; spoof roll
    .bytes_u16 0xA6, 0x0A, 0x06, 0xBF                  ; spoof pitch

; -----------------------------------------------------------------------------
; PE0: MAVLink v2 Transmitter (HEARTBEAT + ATTITUDE with HW X.25 CRC-16)
; -----------------------------------------------------------------------------
.pe0
    CFG_BAUD CLK_HZ, UART_BAUD
    CFG_CODEC line_code=NRZ, msb_first=0
    CFG_PINS tx0=0, own_p=0x01, own_o=0x00
    CFG_CRC width=16, poly=0x1021, init=0xFFFF, xor_out=0x0000, ref_in=1, ref_out=1

    PIN_SET P_LO, 0x1, 0x1, oe=1 ; Idle HIGH on P[0]
    WAIT_CYC 60                  ; Give PE1 time to configure & arm RX
    NCO_RST

    ; Frame 1: HEARTBEAT (19 bytes + CRC_EXTRA=50 + 2B HW CRC)
    MOVI R3, HB_BASE
    MOVI R4, HB_LEN
    MOVI R5, HB_EXTRA
    CALL tx_mav_frame

    ; Synchronize with PE1 after store-and-forward finishes Frame 1
    WAIT_TRIG 0x1
    TRIG_CLR 0x1
    WAIT_CYC 30

    ; Frame 2: ATTITUDE (38 bytes + CRC_EXTRA=39 + 2B HW CRC)
    MOVI R3, ATT_BASE
    MOVI R4, ATT_LEN
    MOVI R5, ATT_EXTRA
    CALL tx_mav_frame

    MOVI R6, 0xA002
    CSR_WR HOST_MAILBOX, R6
    HALT

; Subroutine: transmit MAVLink v2 frame at R3 (len=R4, crc_extra=R5) on P[0]
; Uses 2 stop bits (R2=3) so PE1 has ample margin for store-and-forward RX.
tx_mav_frame:
    MOVI R0, 0xFFFF
    CSR_WR CRC_VAL_LO, R0        ; MAVLink X.25 init=0xFFFF (not CRC_RST!)
    MOVI R1, 0                   ; Start bit = 0
    MOVI R2, 3                   ; 2 stop bits = 11b
    MOVI R6, BIT_DIV_UART
    CSR_WR BIT_DIV_INT, R6
    MOVI R6, 0x0000
    CSR_WR PIN_MAP_TX, R6        ; TX0 = P[0]
    NCO_RST

    ; Send STX (0xFD) without stepping CRC
    PMEM_LD R0, [R3]++
    SHIFT_TX R1, 1, blk=1, crc=0
    SHIFT_TX R0, 8, blk=1, crc=0
    SHIFT_TX R2, 2, blk=1, crc=0
    ADDI R4, -1                  ; Remaining bytes (hdr + payload) feed HW CRC

tx_body_loop:
    PMEM_LD R0, [R3]++
    SHIFT_TX R1, 1, blk=1, crc=0
    SHIFT_TX R0, 8, blk=1, crc=1
    SHIFT_TX R2, 2, blk=1, crc=0
    ADDI R4, -1
    BR.NE tx_body_loop
    WAIT_TX_EMPTY

    ; Feed virtual CRC_EXTRA byte into HW CRC with TX pin unmapped (no wire glitch)
    MOVI R6, 0x000F              ; tx0 = 15 (unmapped)
    CSR_WR PIN_MAP_TX, R6
    MOVI R6, 1
    CSR_WR BIT_DIV_INT, R6
    NCO_RST
    SHIFT_TX R5, 8, blk=1, crc=1
    WAIT_TX_EMPTY

    ; Restore P[0] TX map & 3 Mbps divider, then emit 2-byte HW CRC (LE)
    MOVI R6, 0x0000
    CSR_WR PIN_MAP_TX, R6
    MOVI R6, BIT_DIV_UART
    CSR_WR BIT_DIV_INT, R6
    NCO_RST

    CSR_RD R0, CRC_VAL_LO        ; [7:0] = crc_lo, [15:8] = crc_hi
    SHIFT_TX R1, 1, blk=1, crc=0
    SHIFT_TX R0, 8, blk=1, crc=0
    SHIFT_TX R2, 2, blk=1, crc=0
    SWAPB R0, R0
    SHIFT_TX R1, 1, blk=1, crc=0
    SHIFT_TX R0, 8, blk=1, crc=0
    SHIFT_TX R2, 2, blk=1, crc=0
    WAIT_TX_EMPTY
    PIN_SET P_LO, 0x1, 0x1, oe=1
    RET

; -----------------------------------------------------------------------------
; PE1: MAVLink v2 Capture + Inline MITM Engine (P[0] RX -> P[1] TX)
; -----------------------------------------------------------------------------
.pe1
    CFG_BAUD CLK_HZ, UART_BAUD
    CFG_CODEC line_code=NRZ, msb_first=0
    CFG_PINS tx0=1, rx0=0, own_p=0x02, own_o=0x00
    CFG_CRC width=16, poly=0x1021, init=0xFFFF, xor_out=0x0000, ref_in=1, ref_out=1

    MOVI R6, 0x0100              ; sync_bypass=1 for crisp center sampling
    CSR_WR DPLL_CFG, R6
    PIN_SET P_LO, 0x2, 0x2, oe=1 ; Idle HIGH on forwarded output P[1]

    MOVI R6, CAP_RING            ; Current CAP_RING record base pointer

frame_loop:
    WAIT_HIGH 0                  ; Ensure idle HIGH before arming start-bit edge
    MOV R3, R6
    ADDI R3, 4                   ; R3 = data write pointer (CAP_BASE + 4)

    ; Receive STX (byte 0) & latch 24-bit 60 MHz timestamp + 1PPS lock (I[0])
    SHIFT_RX R0, 10, blk=1, raw=1, edge_start=1
    RD_TMR_LO R1
    PMEM_ST [R6+1], R1
    RD_TMR_HI R1
    PMEM_ST [R6+2], R1
    SHR R0, R0, 1
    MOVI R1, 0x00FF
    AND R0, R1
    PMEM_ST [R3]++, R0           ; Store STX at CAP_BASE+4

    ; Receive LEN (byte 1) -> R4
    SHIFT_RX R0, 10, blk=1, raw=1, edge_start=1
    SHR R0, R0, 1
    AND R0, R1
    PMEM_ST [R3]++, R0           ; Store LEN at CAP_BASE+5
    MOV R4, R0                   ; R4 = payload length (9 or 28)
    ADDI R4, 10                  ; Remaining bytes: 8 hdr + payload + 2 wire CRC

rx_rest:
    SHIFT_RX R0, 10, blk=1, raw=1, edge_start=1
    SHR R0, R0, 1
    AND R0, R1
    PMEM_ST [R3]++, R0
    ADDI R4, -1
    BR.NE rx_rest

    ; Inspect LEN, msgid (CAP_BASE+11), and CTRL_MODE (PMEM[0x000])
    PMEM_LD R4, [R6+5]           ; R4 = payload LEN
    PMEM_LD R5, [R6+11]          ; R5 = msgid LSB
    PMEM_ST [R6+3], R5           ; Record header +3 = msgid

    ; Base flags = PROTO_MAVLINK | (PPS_LOCK if I[0]==1)
    MOVI R2, PROTO_MAVLINK
    PIN_RD R0, I_IN, 0x01
    BR.EQ no_pps
    ADDI R2, FLAG_PPS_LOCK
no_pps:

    ; Check if ATTITUDE (msgid=30) and MOD_PAYLOAD mode (CTRL_MODE==1)
    MOVI R0, MSGID_ATTITUDE
    CMP R5, R0
    BR.NE crc_extra_hb
    MOVI R0, CTRL_MODE
    PMEM_LD R1, [R0]
    ADDI R1, -1
    BR.NE crc_extra_att          ; Mode != 1 -> leave payload unmodified

    ; MOD_PAYLOAD: overwrite roll + pitch (frame bytes 14..21 = CAP_BASE+18..25)
    ADDI R2, FLAG_MOD
    MOVI R0, SPOOF_BASE
    MOV R3, R6
    ADDI R3, 18
    LOOP_SET 8
mod_copy:
    PMEM_LD R1, [R0]++
    PMEM_ST [R3]++, R1
    LOOP_END mod_copy

crc_extra_att:
    MOVI R5, ATT_EXTRA           ; R5 = 39
    JMP fwd_start
crc_extra_hb:
    MOVI R5, HB_EXTRA            ; R5 = 50

fwd_start:
    ; Store flags/proto temporarily in R2; R4 = payload LEN
    ; Forward STX + (LEN + 9) bytes on P[1] while computing HW X.25 CRC-16
    MOVI R0, 0xFFFF
    CSR_WR CRC_VAL_LO, R0        ; Init X.25 CRC-16 = 0xFFFF
    MOVI R0, 0x0001              ; TX0 = P[1]
    CSR_WR PIN_MAP_TX, R0
    MOVI R0, BIT_DIV_UART
    CSR_WR BIT_DIV_INT, R0
    NCO_RST

    MOV R3, R6
    ADDI R3, 4                   ; R3 -> frame[0] (STX)
    MOVI R1, 0                   ; start bit = 0

    ; Forward STX without CRC stepping
    PMEM_LD R0, [R3]++
    SHIFT_TX R1, 1, blk=1, crc=0
    SHIFT_TX R0, 8, blk=1, crc=0
    MOVI R0, 3                   ; 2 stop bits
    SHIFT_TX R0, 2, blk=1, crc=0

    MOV R1, R4                   ; R1 = payload LEN
    ADDI R1, 9                   ; Forward 9 hdr bytes + payload bytes w/ HW CRC
fwd_loop:
    PMEM_LD R0, [R3]++
    MOVI R7, 0                   ; Start bit = 0
    SHIFT_TX R7, 1, blk=1, crc=0
    SHIFT_TX R0, 8, blk=1, crc=1
    MOVI R0, 3
    SHIFT_TX R0, 2, blk=1, crc=0
    ADDI R1, -1
    BR.NE fwd_loop
    WAIT_TX_EMPTY

    ; Feed virtual CRC_EXTRA byte with TX pin unmapped
    MOVI R0, 0x000F
    CSR_WR PIN_MAP_TX, R0
    MOVI R0, 1
    CSR_WR BIT_DIV_INT, R0
    NCO_RST
    SHIFT_TX R5, 8, blk=1, crc=1
    WAIT_TX_EMPTY

    ; Restore P[1] TX map & divider
    MOVI R0, 0x0001
    CSR_WR PIN_MAP_TX, R0
    MOVI R0, BIT_DIV_UART
    CSR_WR BIT_DIV_INT, R0
    NCO_RST

    ; Read HW CRC-16 -> R5; check FAULT_INJECT (CTRL_MODE==2) on ATTITUDE
    CSR_RD R5, CRC_VAL_LO
    PMEM_LD R0, [R6+3]           ; msgid
    ADDI R0, -MSGID_ATTITUDE
    BR.NE crc_good
    MOVI R0, CTRL_MODE
    PMEM_LD R1, [R0]
    ADDI R1, -2
    BR.NE crc_good
    MOVI R0, 0x00FF
    XOR R5, R0                   ; Corrupt CRC low byte for Wireshark checksum error
    ADDI R2, FLAG_FAULT
    JMP crc_emit
crc_good:
    ADDI R2, FLAG_CRC_OK

crc_emit:
    ; Store final CRC bytes into CAP_RING (R3 already points to CRC offset!)
    MOVI R1, 0x00FF
    AND R1, R5
    PMEM_ST [R3]++, R1           ; crc_lo
    MOVI R0, 0
    SHIFT_TX R0, 1, blk=1, crc=0
    SHIFT_TX R1, 8, blk=1, crc=0
    MOVI R0, 3
    SHIFT_TX R0, 2, blk=1, crc=0

    SWAPB R5, R5
    MOVI R1, 0x00FF
    AND R1, R5
    PMEM_ST [R3]++, R1           ; crc_hi
    MOVI R0, 0
    SHIFT_TX R0, 1, blk=1, crc=0
    SHIFT_TX R1, 8, blk=1, crc=0
    MOVI R0, 3
    SHIFT_TX R0, 2, blk=1, crc=0
    WAIT_TX_EMPTY
    PIN_SET P_LO, 0x2, 0x2, oe=1

    ; Write record header word +0: ((LEN + 12) << 8) | flags | proto
    MOV R1, R4
    ADDI R1, 12                  ; Total wire bytes = 10 hdr + LEN + 2 CRC
    SHL R1, R1, 4
    SHL R1, R1, 4
    OR R1, R2
    PMEM_ST [R6+0], R1

    ; Update PPS_STATUS (PMEM[0x003]) & increment CTRL_SEQ (PMEM[0x002])
    MOVI R0, PPS_STATUS
    MOV R1, R2
    SHL R1, R1, 4
    SHL R1, R1, 4
    MOVI R5, FLAG_PPS_LOCK
    TST R2, R5
    BR.EQ store_pps
    ADDI R1, 1
store_pps:
    PMEM_ST [R0], R1

    MOVI R0, CTRL_SEQ
    PMEM_LD R1, [R0]
    ADDI R1, 1
    PMEM_ST [R0], R1

    ; Advance CAP_RING pointer past header (4) + frame (LEN + 12)
    MOV R6, R3
    ADDI R1, -2                  ; Check if we captured 2 frames (SEQ==2)
    BR.EQ pe1_done
    TRIG_SET 0x1                 ; Signal PE0 to emit ATTITUDE frame
    JMP frame_loop

pe1_done:
    MOVI R0, CTRL_MODE
    PMEM_LD R1, [R0]
    MOVI R0, 0xA100
    OR R0, R1
    CSR_WR HOST_MAILBOX, R0
    IRQ_HOST 0x01
    HALT
