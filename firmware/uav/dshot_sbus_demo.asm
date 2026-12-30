; =============================================================================
; dshot_sbus_demo.asm — Dual-PE DShot600 (HW CRC-4) + Inverted 100kbaud SBUS (8E2)
; Target: Metal Gear (tt_um_metal4_gear) @ 60 MHz, zero RTL changes.
;
; Wiring (Pmod JC / JE):
;   P[0] (JC0) : DShot600 pulse-width wire (600 kbps, 100 cyc/bit: 1=75H/25L, 0=37H/63L)
;   P[2] (JC2) : Inverted 100 kbaud SBUS (8E2, 25 bytes, idle LOW, start=1, stop=00)
;   I[0] (JE0) : Optional 1PPS lock input
;
; Shared PMEM ABI:
;   PMEM[0x000] : CTRL_MODE  (0=PASS_THROUGH, 1=MOD_PAYLOAD, 2=FAULT_INJECT)
;   PMEM[0x001] : CTRL_FW_ID (3=DShot600 + SBUS)
;   PMEM[0x002] : CTRL_SEQ   (2 records written: DShot600 then SBUS)
;   PMEM[0x003] : PPS_STATUS
;   PMEM[0x010] : 25-byte SBUS template (0x0F, 22B packed 16x11b ch, flags, 0x00)
;   PMEM[0x080] : Record 0 = DShot600 (proto=3, +3=raw 16b word, +4..5=hi,lo bytes)
;   PMEM[0x088] : Record 1 = SBUS     (proto=4, +3=parity_err_cnt, +4..28=25 bytes)
; =============================================================================

.equ CLK_HZ          60000000
.equ SBUS_BAUD       100000
.equ SBUS_DIV        600
.equ CTRL_MODE       0x000
.equ CTRL_FW_ID      0x001
.equ CTRL_SEQ        0x002
.equ PPS_STATUS      0x003
.equ SBUS_BASE       0x010
.equ CAP_DSHOT       0x080
.equ CAP_SBUS        0x088

.equ THROTTLE_NORM   1048        ; ~50% throttle (0x418) -> 12b w/ telem=1: 0x831
.equ THROTTLE_MOD    1848        ; ~90% throttle (0x738) -> 12b w/ telem=1: 0xE71
.equ DSHOT_T1H       75
.equ DSHOT_T1L       25
.equ DSHOT_T0H       37
.equ DSHOT_T0L       63
.equ DSHOT_THRESH    56

.equ FLAG_MOD        0x10
.equ FLAG_FAULT      0x20
.equ FLAG_CRC_OK     0x40
.equ FLAG_PPS_LOCK   0x80
.equ PROTO_DSHOT     0x03
.equ PROTO_SBUS      0x04

.pmem 0x000
    .word 0x0000                 ; CTRL_MODE default: PASS_THROUGH
    .word 0x0003                 ; CTRL_FW_ID: 3 (DShot600 + SBUS)
    .word 0x0000                 ; CTRL_SEQ
    .word 0x0000                 ; PPS_STATUS

; SBUS 25-byte frame: header=0x0F, 16x11-bit RC channels (ch1..4 active: ~1500/1000/1720/992)
; Packed by bit-exact LSB-first 11-bit fields:
;   ch0=1500(0x5DC), ch1=992(0x3E0), ch2=1720(0x6B8), ch3=1000(0x3E8), ch4..15=992(0x3E0)
.pmem 0x010
    .bytes_u16 0x0F
    .bytes_u16 0xDC, 0x05, 0x1F, 0xAE, 0xD1, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C
    .bytes_u16 0xE0, 0x03, 0x1F, 0xF8, 0xC0, 0x07, 0x3E, 0xF0, 0x81, 0x0F, 0x7C
    .bytes_u16 0x00, 0x00        ; flags=0x00, footer=0x00

; -----------------------------------------------------------------------------
; PE0: DShot600 (P[0]) + Inverted 100kbaud SBUS 8E2 (P[2]) Transmitter
; -----------------------------------------------------------------------------
.pe0
    CFG_PINS tx0=0, own_p=0x05, own_o=0x00
    MOVI R6, 0x0100
    CSR_WR DPLL_CFG, R6
    PIN_SET P_LO, 0x5, 0x0, oe=1 ; Both P[0] (DShot) and P[2] (SBUS) idle LOW
    WAIT_CYC 60

    ; --- Part A: Compute DShot600 16-bit frame with HW 4-bit CRC (poly=0x01) ---
    MOVI R3, CTRL_MODE
    PMEM_LD R5, [R3]             ; R5 = CTRL_MODE
    MOVI R1, THROTTLE_NORM
    MOV R6, R5
    ADDI R6, -1                  ; CTRL_MODE == 1 (MOD_PAYLOAD)?
    BR.NE ds_make12
    MOVI R1, THROTTLE_MOD
ds_make12:
    SHL R1, R1, 1
    ADDI R1, 1                   ; telemetry bit = 1 -> R1 = 12-bit {throttle, telem}

    ; Configure crc32_prog as width=4, poly=0x01 (exact nibble-XOR DShot CRC-4)
    CFG_CRC width=4, poly=0x01, init=0, xor_out=0, ref_in=0, ref_out=0
    CFG_CODEC line_code=NRZ, msb_first=1
    MOVI R6, 0x000F              ; unmap TX pin during internal CRC computation
    CSR_WR PIN_MAP_TX, R6
    MOVI R6, 1
    CSR_WR BIT_DIV_INT, R6
    NCO_RST
    SHIFT_TX R1, 12, blk=1, crc=1
    WAIT_TX_EMPTY
    CSR_RD R2, CRC_VAL_LO        ; R2 = hardware 4-bit CRC

    MOV R6, R5
    ADDI R6, -2                  ; CTRL_MODE == 2 (FAULT_INJECT)?
    BR.NE ds_pack
    MOVI R6, 0x0001
    XOR R2, R6                   ; Corrupt DShot CRC-4 LSB
ds_pack:
    SHL R1, R1, 4
    OR R1, R2                    ; R1 = final 16-bit DShot600 word

    ; Transmit 16 DShot600 pulse-width bits on P[0] via PRET @DEADLINE
    MOVI R4, 16
    MOVI R6, 0x8000
    DL_NOW 20
ds_bit_loop:
    PIN_SET P_LO, 0x1, 0x1, oe=1, @DL
    WAIT_DEADLINE
    TST R1, R6
    BR.EQ ds_bit_zero
    MOVI R7, DSHOT_T1H
    DL_ADD_R R7
    PIN_SET P_LO, 0x1, 0x0, oe=1, @DL
    WAIT_DEADLINE
    MOVI R7, DSHOT_T1L
    JMP ds_next
ds_bit_zero:
    MOVI R7, DSHOT_T0H
    DL_ADD_R R7
    PIN_SET P_LO, 0x1, 0x0, oe=1, @DL
    WAIT_DEADLINE
    MOVI R7, DSHOT_T0L
ds_next:
    DL_ADD_R R7
    SHL R1, R1, 1
    ADDI R4, -1
    BR.NE ds_bit_loop
    WAIT_DEADLINE                ; Ensure last low tail completes

    ; --- Part B: Transmit 25-byte Inverted 100kbaud SBUS (8E2) on P[2] ---
    MOVI R6, 0x0002              ; TX0 = P[2]
    CSR_WR PIN_MAP_TX, R6
    CFG_CODEC line_code=NRZ, msb_first=0
    CFG_BAUD CLK_HZ, SBUS_BAUD
    PIN_SET P_LO, 0x4, 0x0, oe=1 ; SBUS inverted idle LOW
    WAIT_CYC 60
    NCO_RST

    MOVI R3, SBUS_BASE
    MOVI R4, 0                   ; byte index 0..24
sbus_tx_loop:
    PMEM_LD R0, [R3]++
    ; In FAULT_INJECT mode (R5==2), set SBUS frame_lost | failsafe (0x0C) in byte 23
    MOV R6, R4
    ADDI R6, -23
    BR.NE sbus_tx_enc
    MOV R6, R5
    ADDI R6, -2
    BR.NE sbus_tx_enc
    MOVI R0, 0x0C
sbus_tx_enc:
    ; Compute even parity over 8 data bits via hardware POPCNT
    POPCNT R2, R0
    MOVI R6, 1
    AND R2, R6                   ; R2 = even parity bit (1 if odd number of 1s)
    ; Invert data & parity for inverted SBUS wire polarity
    NOT R0, R0
    MOVI R6, 0x00FF
    AND R0, R6                   ; R0 = ~data[7:0]
    MOVI R6, 1
    XOR R2, R6                   ; R2 = (~parity) & 1
    ; Pack 13-bit LSB-first inverted frame:
    ;   bit 0 = Start(1), bits 1..8 = ~data, bit 9 = ~parity, bits 10..11 = Stop(00), bit 12 = idle(0)
    SHL R0, R0, 1
    ADDI R0, 1                   ; bit 0 = 1 (inverted start bit)
    SHL R2, R2, 4
    SHL R2, R2, 4
    SHL R2, R2, 1                ; bit 9 = ~parity
    OR R0, R2
    SHIFT_TX R0, 13, blk=1, crc=0
    WAIT_TX_EMPTY
    ADDI R4, 1
    MOV R6, R4
    ADDI R6, -25
    BR.NE sbus_tx_loop

    MOVI R0, 0xD500
    CSR_WR HOST_MAILBOX, R0
    HALT

; -----------------------------------------------------------------------------
; PE1: DShot600 Pulse-Width Decoder (P[0]) + Inverted SBUS Receiver (P[2])
; -----------------------------------------------------------------------------
.pe1
    CFG_PINS rx0=2, own_p=0x00, own_o=0x00
    MOVI R6, 0x0100
    CSR_WR DPLL_CFG, R6

    ; --- Part A: Capture 16 DShot600 pulse widths on P[0] ---
    MOVI R1, 0                   ; reconstructed 16-bit DShot word
    MOVI R4, 16
    MOVI R5, DSHOT_THRESH
    WAIT_RISE 0
    RD_TMR_LO R2
    MOVI R3, CAP_DSHOT
    PMEM_ST [R3+1], R2
    RD_TMR_HI R2
    PMEM_ST [R3+2], R2
    JMP ds_rx_fall

ds_rx_loop:
    WAIT_RISE 0
    RD_TMR_LO R2
ds_rx_fall:
    WAIT_FALL 0
    RD_TMR_LO R0
    SUB R0, R2                   ; high pulse width in 60 MHz cycles
    SHL R1, R1, 1
    CMP R0, R5                   ; width >= 56 -> bit '1'
    BR.CC ds_rx_zero
    ADDI R1, 1
ds_rx_zero:
    ADDI R4, -1
    BR.NE ds_rx_loop

    ; Verify DShot 4-bit CRC: ((w>>12) ^ (w>>8) ^ (w>>4)) & 0xF == (w & 0xF)
    SHR R0, R1, 4
    SHR R2, R0, 4
    SHR R4, R2, 4
    XOR R2, R4
    XOR R0, R2
    XOR R0, R1                   ; XOR of all 4 nibbles == 0 when CRC is valid!
    MOVI R6, 0x000F
    AND R0, R6

    MOVI R2, PROTO_DSHOT
    PIN_RD R5, I_IN, 0x01
    BR.EQ ds_no_pps
    ADDI R2, FLAG_PPS_LOCK
ds_no_pps:
    MOV R0, R0
    BR.NE ds_bad_crc
    ADDI R2, FLAG_CRC_OK
    JMP ds_check_mod
ds_bad_crc:
    ADDI R2, FLAG_FAULT
ds_check_mod:
    MOVI R3, CTRL_MODE
    PMEM_LD R0, [R3]
    ADDI R0, -1
    BR.NE ds_store
    ADDI R2, FLAG_MOD
ds_store:
    MOVI R3, CAP_DSHOT
    MOVI R0, 0x0200              ; 2 bytes (big-endian 16-bit DShot word)
    OR R0, R2
    PMEM_ST [R3+0], R0
    PMEM_ST [R3+3], R1
    SWAPB R0, R1
    MOVI R6, 0x00FF
    AND R0, R6
    PMEM_ST [R3+4], R0           ; DShot HI byte
    AND R6, R1
    PMEM_ST [R3+5], R6           ; DShot LO byte

    MOVI R3, CTRL_SEQ
    MOVI R0, 1
    PMEM_ST [R3], R0

    ; --- Part B: Receive 25 Inverted 100kbaud SBUS (8E2) bytes on P[2] ---
    CFG_BAUD CLK_HZ, SBUS_BAUD
    CFG_CODEC line_code=NRZ, msb_first=0
    MOVI R3, CAP_SBUS + 4
    MOVI R5, 0                   ; parity error count
    MOVI R4, 25
    WAIT_LOW 2                   ; Ensure inverted idle LOW before arming

sbus_rx_loop:
    SHIFT_RX R0, 12, blk=1, raw=1, edge_start=1
    ; Invert all bits back to logical polarity: bit0=0(start), [8:1]=data, [9]=parity
    NOT R0, R0
    SHR R1, R0, 1
    MOVI R6, 0x00FF
    AND R1, R6                   ; R1 = un-inverted SBUS byte
    PMEM_ST [R3]++, R1

    ; Check even parity: (POPCNT(data) ^ parity_bit) & 1 == 0
    POPCNT R2, R1
    SHR R0, R0, 4
    SHR R0, R0, 4
    SHR R0, R0, 1                ; R0[0] = un-inverted parity bit
    XOR R2, R0
    MOVI R6, 1
    AND R2, R6
    BR.EQ sbus_par_ok
    ADDI R5, 1
sbus_par_ok:
    ADDI R4, -1
    BR.NE sbus_rx_loop

    ; Write SBUS record header at CAP_SBUS
    MOVI R3, CAP_SBUS
    RD_TMR_LO R1
    PMEM_ST [R3+1], R1
    RD_TMR_HI R1
    PMEM_ST [R3+2], R1
    PMEM_ST [R3+3], R5           ; parity error count
    MOVI R2, PROTO_SBUS
    PIN_RD R1, I_IN, 0x01
    BR.EQ sb_no_pps
    ADDI R2, FLAG_PPS_LOCK
sb_no_pps:
    MOV R5, R5
    BR.NE sb_bad
    ADDI R2, FLAG_CRC_OK
    JMP sb_hdr
sb_bad:
    ADDI R2, FLAG_FAULT
sb_hdr:
    MOVI R0, 0x1900              ; 25 bytes
    OR R0, R2
    PMEM_ST [R3+0], R0

    MOVI R3, PPS_STATUS
    MOV R0, R2
    SHL R0, R0, 4
    SHL R0, R0, 4
    MOVI R6, FLAG_PPS_LOCK
    TST R2, R6
    BR.EQ sb_pps_st
    ADDI R0, 1
sb_pps_st:
    PMEM_ST [R3], R0

    MOVI R3, CTRL_SEQ
    MOVI R0, 2
    PMEM_ST [R3], R0

    MOVI R0, 0xD502
    CSR_WR HOST_MAILBOX, R0
    IRQ_HOST 0x03
    HALT
