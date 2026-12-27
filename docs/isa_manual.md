# Metal Gear (WireForge-16 v2) Instruction Set & Host Interface Manual

Every instruction in `WireForge-16 v2` is **16 bits wide** (`[15:12]` = 4-bit primary opcode `Op`), stored in dedicated `256×16` instruction SRAMs (`imem0`, `imem1`).

---

## 1. Execution Model & Register File

- **2-Stage Fetch/Execute Pipeline:** Normal instructions take `1` clock cycle; taken branches (`JMP`, `CALL`, `BR_COND`, `LOOP_END`) flush the fetch stage (`3` cycles total when taken, `1` cycle fall-through); `PMEM_LD`/`PMEM_ST` wait for the 4-port deterministic round-robin `PMEM` arbiter.
- **General-Purpose Registers (`R0–R7`):** Eight 16-bit registers per Protocol Engine (`PE0`, `PE1`).
  - `R7` doubles as the implicit hardware down-counter for `BR.DJNZ_R7`.
- **Flags:** `Z` (zero) and `C` (carry / borrow-free `GEU`), updated by arithmetic/logic instructions, `ADDI`, `CMP`, `TST`, `PIN_RD`, and `SHIFT_RX` pops.
- **24-Bit Global Cycle Timer (`TIMER`):** Shared free-running 24-bit counter incremented every clock cycle; paired with each PE's 24-bit `DEADLINE` register.
- **Hardware Call Stack:** 4-deep call stack (`CALL` / `RET`) plus zero-overhead hardware loop counters (`LOOP_SET` + `LOOP_END`).

---

## 2. Bit-Exact Instruction Encoding Table

| `Op[15:12]` | Mnemonic | Bit Encoding `[15:0]` | Semantics |
| :---: | :--- | :--- | :--- |
| `0x0` | `SYS` | `0000 \| sub[3:0] \| imm8[7:0]` | `0=NOP`, `1=HALT`, `2=IRQ_HOST(mbox[7:0])`, `3=TRIG_SET`, `4=TRIG_CLR`, `5=CRC_RST`, `6=CODEC_FLUSH`, `7=DPLL_SYNC`, `8=LOOP_SET(cnt)`, `9=RET` |
| `0x1` | `ALU_RR` | `0001 \| rd[2:0] \| rs[2:0] \| alu4[3:0] \| sh2[1:0]` | `alu4`: `0=MOV`, `1=ADD`, `2=SUB`, `3=AND`, `4=OR`, `5=XOR`, `6=NOT`, `7=SHL(sh2+1)`, `8=SHR(sh2+1)`, `9=SHL_R`, `A=SHR_R`, `B=BITREV`, `C=SWAPB`, `D=CMP`, `E=TST`, `F=POPCNT` |
| `0x2` | `ADDI` | `0010 \| rd[2:0] \| simm9[8:0]` | `rd <= rd + sext(simm9)` (updates `C`, `Z`) |
| `0x3` | `MOVI_LO` | `0011 \| rd[2:0] \| uimm9[8:0]` | `rd <= {7'b0, uimm9}` |
| `0x4` | `MOVI_HI` | `0100 \| rd[2:0] \| uimm8[7:0]` | `rd[15:8] <= uimm8` (`rd[7:0]` preserved) |
| `0x5` | `CSR` | `0101 \| reg[2:0] \| wr[0] \| addr8[7:0]` | `wr=1`: `CSR[addr8] <= reg`; `wr=0`: `reg <= CSR[addr8]` |
| `0x6` | `PMEM_LD` | `0110 \| rd[2:0] \| ra[2:0] \| pi[0] \| off5[4:0]` | `rd <= PMEM[(ra + off5)[8:0]]`; if `pi=1`, `ra <= ra + 1` |
| `0x7` | `PMEM_ST` | `0111 \| rs[2:0] \| ra[2:0] \| pi[0] \| off5[4:0]` | `PMEM[(ra + off5)[8:0]] <= rs`; if `pi=1`, `ra <= ra + 1` |
| `0x8` | `PIN_SET` | `1000 \| at_dl[0] \| oe[0] \| mask4[3:0] \| val4[3:0] \| grp2[1:0]` | Atomic masked pin & `uio_oe` update (`grp2`: `0=P_LO`, `1=P_HI`, `2=O_LO`, `3=O_HI`); if `at_dl=1`, arm commit at `TIMER == DEADLINE` |
| `0x9` | `PIN_RD` | `1001 \| rd[2:0] \| src3[2:0] \| mask6[5:0]` | Read `0=P_IN`, `1=I_IN`, `2=P_OE`, `3=ARB_DIFF`, `4=PAT_STATE`, `5=TRIG_BUS` masked by `mask6` (`0x3F` returns full 8 bits) |
| `0xA` | `SHIFT_TX` | `1010 \| rs[2:0] \| blk[0] \| crc[0] \| (nbits-1)[3:0] \| mode3[2:0]` | Enqueue `nbits` (`1..16`) from `rs` into TX FIFO (`mode3[0]=raw`, `mode3[1]=arb_check`, `mode3[2]=eop_flush`) |
| `0xB` | `SHIFT_RX` | `1011 \| rd[2:0] \| blk[0] \| crc[0] \| (nbits-1)[3:0] \| mode3[2:0]` | Arm/pop `nbits` (`1..16`) into `rd` (`mode3[0]=raw`, `mode3[1]=edge_start`, `mode3[2]=abort_to`) |
| `0xC` | `WAIT_EV` | `1100 \| ev3[2:0] \| use_to[0] \| arg8[7:0]` | Stall until `0=RISE`, `1=FALL`, `2=HIGH`, `3=LOW`, `4=PAT`, `5=TRIG`, `6=BIT_TICK`, `7=DEADLINE/TX_EMPTY` (`arg8[0]=1`) or `DEADLINE` timeout (`use_to=1`) |
| `0xD` | `TIME_OP` | `1101 \| reg[2:0] \| sub3[2:0] \| imm6[5:0]` | `0=DL_NOW`, `1=DL_ADD_R`, `2=DL_ADD_TICK`, `3=RD_TMR_LO`, `4=RD_TMR_HI`, `5=WAIT_CYC(imm6+1)`, `6=NCO_RST`, `7=DL_SET_R` |
| `0xE` | `CTRL_J` | `1110 \| sub2[1:0] \| tgt8[7:0]` | `0=JMP`, `1=CALL`, `2=JMP_IND(R[tgt8[2:0]])`, `3=LOOP_END` |
| `0xF` | `BR_COND` | `1111 \| cond4[3:0] \| tgt8[7:0]` | Branch to `tgt8` if `cond4` holds |

### `BR_COND` Condition Codes (`cond4[3:0]`)

| Code | Name | Meaning | Code | Name | Meaning |
| :---: | :--- | :--- | :---: | :--- | :--- |
| `0x0` | `EQ` | `flag_z == 1` | `0x8` | `RX_RDY` | RX FIFO non-empty |
| `0x1` | `NE` | `flag_z == 0` | `0x9` | `TX_RDY` | TX FIFO not full |
| `0x2` | `CS` | `flag_c == 1` (`GEU`) | `0xA` | `PAT_HIT` | Pattern matcher hit |
| `0x3` | `CC` | `flag_c == 0` (`LTU`) | `0xB` | `TRIG_HIT` | Trigger bus non-zero |
| `0x4` | `TIMEOUT` | `STATUS[0]` set | `0xC` | `PIN_HI` | `PIN_MAP_RX[15:12]` pin == `1` |
| `0x5` | `ARB_LOST` | `STATUS[1]` set | `0xD` | `PIN_LO` | `PIN_MAP_RX[15:12]` pin == `0` |
| `0x6` | `CRC_OK` | `STATUS[2]` / CRC match | `0xE` | `DJNZ_R7` | `R7 <= R7 - 1`; branch if `R7 != 0` |
| `0x7` | `STUFF_ERR` | `STATUS[3]` set | `0xF` | `N_TIMEOUT` | `STATUS[0] == 0` |

---

## 3. Control & Status Registers (`CSR[0x00..0x18]`)

| Addr | Name | Fields |
| :---: | :--- | :--- |
| `0x00` | `BIT_DIV_INT` | Integer system cycles per bit (`div >= 2` for Manchester/bi-phase) |
| `0x01` | `BIT_DIV_FRAC` | `[7:0]` Q0.8 fractional phase step |
| `0x02` | `DPLL_CFG` | `[0]` enable, `[2:1]` edge mode (`0=both, 1=rise, 2=fall`), `[7:4]` gain shift, `[8]` sync bypass, `[9]` 3-tap glitch filter |
| `0x03` | `STATUS` | Read sticky flags (`[0]=TIMEOUT`, `[1]=ARB_LOST`, `[2]=CRC_OK`, `[3]=STUFF_ERR`, `[4]=PAT_HIT`); write `1` to clear |
| `0x04` | `CODEC_CFG` | `[1:0]` line code (`0=NRZ, 1=NRZI_0, 2=NRZI_1, 3=MANCHESTER`), `[3:2]` stuff mode (`0=OFF, 1=ONES, 2=ZEROS, 3=SAME`), `[6:4]` stuff len (`1..7`), `[7]` fixed stuff, `[8]` `msb_first`, `[10:9]` lane width (`0=1b, 1=2b, 2=4b`), `[11]` `diff_pair`, `[12]` `bmc`, `[13]` `open_drain` |
| `0x05` | `PIN_MAP_TX` | `[3:0]` TX0 pin (`0..7=P`, `8..13=O`), `[7:4]` TX1/diff-N, `[11:8]` CLK out, `[15:12]` aux |
| `0x06` | `PIN_MAP_RX` | `[3:0]` RX0 pin (`0..7=P`, `8..12=I`), `[7:4]` RX1, `[11:8]` arb pin, `[15:12]` `cond_pin` |
| `0x07` | `PIN_OWN_MASK` | `[7:0]` `P[7:0]` (`uio`) ownership mask; `[13:8]` `O[5:0]` ownership mask |
| `0x08` | `CRC_CFG` | `[4:0]` `width - 1` (`0..31`), `[5]` `ref_in`, `[6]` `ref_out`, `[7]` `inv_out`, `[8]` `msb_feed` |
| `0x09..0x0A` | `CRC_POLY_{LO,HI}` | Programmable 32-bit GF(2) CRC generator polynomial |
| `0x0B..0x0C` | `CRC_VAL_{LO,HI}` | Write initial seed; read current finalized CRC (`CRC_VAL` xor `CRC_XOR`, reflected if `ref_out`) |
| `0x0D..0x0E` | `CRC_XOR_{LO,HI}` | Final output XOR mask |
| `0x10..0x12` | `PAT_{MASK,VAL,CFG}` | 13-bit `{I[4:0], P[7:0]}` matcher (`[0]=arm, [1]=se0_mode, [2]=sticky_clear`) |
| `0x13` | `TRACE_CFG` | `[0]=arm`, `[1]=reset_ptr`, `[7:4]=pin_mask_group`, `[15:8]=base_word_addr` |
| `0x14..0x16` | `LOOP_{START,END,CNT}` | Hardware loop state |
| `0x17` | `HOST_MAILBOX` | 16-bit register readable over Host SPI (`CMD_DBG_RD` `0x02`/`0x03`) |
| `0x18` | `DL_HI` | Upper 8 bits of 24-bit `DEADLINE` (`[23:16]`) |

---

## 4. Host SPI Interface (`Mode-0`, `<= f_clk / 6`)

Every host transaction is a 48-bit SPI Mode-0 (`CPOL=0, CPHA=0`, MSB-first) frame while `HOST_CS_N=0`:

```
MOSI: [ CMD[7:0] | CTRL[7:0] | ADDR[7:0] | 0x00 | DATA_IN[15:0] ]
MISO: [   0x00   |   0x00    |   0x00    | 0x00 | DATA_OUT[15:0] ]
```

| `CMD` | Operation | `CTRL` / `ADDR` Usage |
| :---: | :--- | :--- |
| `0x01` | Read Chip ID | Returns `0x5746` (`"WF"`) |
| `0x02` | Write 16-bit SRAM | `CTRL[7:6]` bank (`0=IMEM0, 1=IMEM1, 2=PMEM_LO, 3=PMEM_HI`), `ADDR[7:0]` word offset |
| `0x03` | Read 16-bit SRAM | Same bank/address addressing; returns 16-bit word in `DATA_OUT` |
| `0x04` | Byte-masked SRAM Write | `CTRL[7:6]` bank, `CTRL[1:0]` byte enables (`bm_hi`, `bm_lo`) |
| `0x05` | Control Write | `DATA_IN`: `[0]=PE0_run`, `[1]=PE1_run`, `[2]=PE0_step`, `[3]=PE1_step`, `[4]=PE0_soft_rst`, `[5]=PE1_soft_rst`, `[6]=irq_clr`, `[8]=host_trace_arm` |
| `0x06` | Debug Mux Read (`ADDR`) | `0x00`: `{9'd0, trig_bus[3:0], host_irq, pe1_halted, pe0_halted}`<br>`0x01`: `{pe1_pc, pe0_pc}`<br>`0x02`: `pe0_mailbox`<br>`0x03`: `pe1_mailbox`<br>`0x04`: `{8'd0, trace_wr_offset}`<br>`0x10..0x17`: `PE0 R0..R7`<br>`0x18..0x1F`: `PE1 R0..R7`<br>`0x20..0x21`: `PE0 CRC[15:0], [31:16]`<br>`0x22..0x23`: `PE1 CRC[15:0], [31:16]`<br>`0x24..0x25`: `{11'd0, pe{0,1}_status}` |

---

## 5. Static WCET Timing Verifier (`tools/wf_asm.py`)

`verify_wcet(prog, start_label, end_labels, max_cycles, pmem_worst_cyc=4, allow_blocking=False)` builds a static control-flow graph over assembled `WireForge-16 v2` machine code, rejects unbounded dynamic jumps/blocking waits in deterministic blocks, accounts for 4-port `PMEM` arbitration bounds and branch-flush penalties (`3` cycles taken / `1` cycle fall-through), and proves `wcet <= max_cycles` before simulation or deployment.
