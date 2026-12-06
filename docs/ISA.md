# Protocol Emulator ISA & Programmer's Reference

## 1. Architecture Overview
The chip implements **4 independent, deterministic, 1-cycle PIO-style protocol lanes** (`Lane 0..3`) sharing `uio[7:0]` and `ui_in[7:4]`.

Each lane contains:
- **Instruction Memory**: `32 x 16-bit` registers (`PC` 0..31, auto-wrapping between `WRAP_BOTTOM` and `WRAP_TOP`)
- **Clock Divider**: 16-bit integer divider (`CLKDIV`, ticks every `CLKDIV + 1` system clocks)
- **Scratch Counters**: Two 8-bit general-purpose registers (`X`, `Y`)
- **Shift Registers**: 8-bit Output Shift Register (`OSR`) + 8-bit Input Shift Register (`ISR`) with bit counters
- **FIFOs**: 4-entry x 8-bit `TX FIFO` and 4-entry x 8-bit `RX FIFO`

---

## 2. 16-Bit Instruction Encoding

Every instruction executes in **1 lane tick + `DELAY` ticks** (with zero branch-flush penalty):

```
 15  14  13 |  12  | 11  10   9   8 |  7   6   5   4   3   2   1   0
+-----------+------+----------------+---------------------------------+
|  OPCODE   | SIDE |     DELAY      |            PAYLOAD              |
|  (3-bit)  |(1-bit|    (4-bit)     |            (8-bit)              |
+-----------+------+----------------+---------------------------------+
```

- **`OPCODE [15:13]`**: 3-bit operation code (8 instructions).
- **`SIDE [12]`**: If `SIDE_EN == 1` in `PIN_CFG`, drives `uio_out[SIDE_BASE]` and `uio_oe[SIDE_BASE] = 1` on the instruction's execution cycle.
- **`DELAY [11:8]`**: Number of extra lane ticks (`0..15`) to stall *after* executing the instruction.

### Instruction Set

| Opcode | Mnemonic | Payload `[7:0]` | Description |
| :--- | :--- | :--- | :--- |
| `000` | `JMP cond, addr` | `[7:5]` cond, `[4:0]` addr | Jump to `addr` if `cond` is true (`0`: always, `1`: `!X`, `2`: `X-- != 0`, `3`: `!Y`, `4`: `Y-- != 0`, `5`: `JMP_PIN == 1`, `6`: `JMP_PIN == 0`, `7`: `!OSR_EMPTY`). |
| `001` | `WAIT pol, src, idx` | `[7]` pol, `[6:5]` src, `[4:0]` idx | Stall until source equals `pol` (`0`/`1`). `src`: `0`=`uio_in[idx]`, `1`=`ui_in[idx]`, `2`=`IRQ[idx[1:0]]`. |
| `010` | `IN src, cnt` | `[7:5]` src, `[4:0]` cnt | Shift `cnt` (`0` = 8) bits from `src` (`0`: `PINS`, `1`: `X`, `2`: `Y`, `3`: `NULL`, `4`: `ISR`, `5`: `OSR`) into `ISR`. Auto-pushes if `AUTOPUSH=1`. |
| `011` | `OUT dst, cnt` | `[7:5]` dst, `[4:0]` cnt | Shift `cnt` (`0` = 8) bits from `OSR` to `dst` (`0`: `PINS`, `1`: `X`, `2`: `Y`, `3`: `NULL`, `4`: `PINDIRS`, `5`: `PC`, `6`: `ISR`). Auto-pulls if `AUTOPULL=1`. |
| `100` | `PUSH / PULL` | `[7]` dir, `[6]` if_cond, `[5]` block | `dir=0`: Push `ISR` to RX FIFO. `dir=1`: Pull TX FIFO to `OSR`. Optional `if_full`/`if_empty` and `block`. |
| `101` | `MOV dst, op, src` | `[7:5]` dst, `[4:3]` op, `[2:0]` src | Move `src` to `dst` (`op`: `0`=none, `1`=invert `~`, `2`=bit-reverse). |
| `110` | `IRQ clr, wait, idx` | `[7]` clr, `[6]` wait, `[2:0]` idx | Set (`clr=0`) or clear (`clr=1`) shared IRQ flag `idx[1:0]`; optionally wait until cleared. |
| `111` | `SET dst, imm` | `[7:5]` dst, `[4:0]` imm | Write 5-bit immediate `imm` to `dst` (`0`: `PINS`, `1`: `X`, `2`: `Y`, `4`: `PINDIRS`). |

---

## 3. Host SPI Interface (24-Bit Frames)

All host communication uses 24-bit MSB-first SPI frames (`[23:16] CMD | [15:0] DATA`) on `HOST_SCK` (`ui[1]`), `HOST_MOSI` (`ui[2]`), `HOST_CS_N` (`ui[3]`), and `HOST_MISO` (`uo[0]`).

### Configuration Mode (`PROG_EN` = `ui[0]` = `1`)
- **Write Instruction Memory**: `CMD = {1'b0, lane[1:0], addr[4:0]}`, `DATA = instr[15:0]`
- **Write Lane Config Register**: `CMD = {1'b1, lane[1:0], reg_addr[4:0]}`, `DATA = val[15:0]`
  - `reg_addr = 0`: `CLKDIV[15:0]`
  - `reg_addr = 1`: `PIN_CFG` (`[2:0]=OUT_BASE`, `[5:3]=SET_BASE`, `[8:6]=IN_BASE`, `[11:9]=SIDE_BASE`, `[14:12]=JMP_PIN`, `[15]=SIDE_EN`)
  - `reg_addr = 2`: `SHIFT_CFG` (`[0]=OUT_RIGHT`, `[1]=IN_RIGHT`, `[2]=AUTOPULL`, `[3]=AUTOPUSH`, `[7:4]=PULL_THRESH`, `[11:8]=PUSH_THRESH`, `[14:12]=OUT_CNT`)
  - `reg_addr = 3`: `WRAP_CFG` (`[4:0]=WRAP_BOTTOM`, `[9:5]=WRAP_TOP`)
  - `reg_addr = 4`: `LANE_CTRL` (global: `DATA[3:0]=LANE_EN`, `DATA[7:4]=LANE_CLR`)

### Run Mode (`PROG_EN` = `ui[0]` = `0`)
- **Write TX FIFO**: `CMD = {1'b1, lane[1:0], 5'b0}`, `DATA[7:0]` = byte to push to lane TX FIFO.
- **Read RX FIFO**: `CMD = {1'b0, lane[1:0], 5'b0}`, `HOST_MISO` returns `{rx_valid, tx_full, 6'b0, rx_byte[7:0]}` during the 16-bit `DATA` phase.
