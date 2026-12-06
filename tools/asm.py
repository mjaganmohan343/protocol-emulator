#!/usr/bin/env python3
"""
Assembler for the 16-bit PIO-style Protocol Emulator ISA.
Supports labels, side-set (.side N), and cycle delays ([N]).
"""

import re
import sys

JMP_CONDS = {
    "": 0, "ALWAYS": 0,
    "!X": 1, "X--": 2,
    "!Y": 3, "Y--": 4,
    "PIN": 5, "!PIN": 6,
    "!OSRE": 7, "OSR": 7,
}

IN_SRCS = {"PINS": 0, "X": 1, "Y": 2, "NULL": 3, "ISR": 4, "OSR": 5}
OUT_DSTS = {"PINS": 0, "X": 1, "Y": 2, "NULL": 3, "PINDIRS": 4, "PC": 5, "ISR": 6}
SET_DSTS = {"PINS": 0, "X": 1, "Y": 2, "PINDIRS": 4}
MOV_DSTS = {"PINS": 0, "X": 1, "Y": 2, "PINDIRS": 3, "EXEC": 4, "PC": 4, "ISR": 5, "OSR": 6}
MOV_SRCS = {"PINS": 0, "X": 1, "Y": 2, "NULL": 3, "STATUS": 4, "ISR": 5, "OSR": 6}


def parse_int(s: str) -> int:
    s = s.strip()
    if s.startswith("0x") or s.startswith("0X"):
        return int(s, 16)
    if s.startswith("0b") or s.startswith("0B"):
        return int(s, 2)
    return int(s, 10)


def assemble(source: str) -> list[int]:
    lines = []
    labels = {}
    pc = 0

    for raw in source.splitlines():
        line = raw.split(";")[0].split("#")[0].strip()
        if not line:
            continue
        if line.endswith(":"):
            labels[line[:-1].strip()] = pc
            continue
        if ":" in line:
            lbl, rest = line.split(":", 1)
            labels[lbl.strip()] = pc
            line = rest.strip()
            if not line:
                continue
        lines.append((pc, line))
        pc += 1

    machine_code = []
    for cur_pc, line in lines:
        side = 0
        delay = 0

        # Extract [delay]
        m_delay = re.search(r"\[(\d+)\]", line)
        if m_delay:
            delay = int(m_delay.group(1))
            if not (0 <= delay <= 15):
                raise ValueError(f"PC {cur_pc}: delay {delay} out of range 0..15")
            line = (line[:m_delay.start()] + line[m_delay.end():]).strip()

        # Extract .side N or side N
        m_side = re.search(r"(?:\.side|side)\s+([01])", line, re.IGNORECASE)
        if m_side:
            side = int(m_side.group(1))
            line = (line[:m_side.start()] + line[m_side.end():]).strip()

        parts = [p.strip() for p in re.split(r"[\s,]+", line) if p.strip()]
        op = parts[0].upper()
        args = [a.upper() for a in parts[1:]]

        if op == "NOP":
            # MOV Y, Y (safe no-op)
            opcode, payload = 0b101, (2 << 5) | (0 << 3) | 2
        elif op == "JMP":
            opcode = 0b000
            if len(args) == 1:
                cond_str, target_str = "", parts[1]
            elif len(args) == 2:
                cond_str, target_str = args[0], parts[2]
            else:
                raise ValueError(f"PC {cur_pc}: invalid JMP syntax: {line}")
            cond = JMP_CONDS[cond_str]
            target = labels[target_str] if target_str in labels else parse_int(target_str)
            payload = ((cond & 0x7) << 5) | (target & 0x1F)
        elif op == "WAIT":
            opcode = 0b001
            # WAIT pol, src, idx  (src: GPIO/UIO, UI, IRQ)
            pol = parse_int(args[0]) & 1
            src_map = {"UIO": 0, "GPIO": 0, "PIN": 0, "UI": 1, "IRQ": 2}
            src = src_map[args[1]]
            idx = parse_int(args[2]) & 0x1F
            payload = (pol << 7) | (src << 5) | idx
        elif op == "IN":
            opcode = 0b010
            src = IN_SRCS[args[0]]
            cnt = parse_int(args[1])
            cnt_enc = 0 if cnt == 8 else (cnt & 0x7)
            payload = (src << 5) | cnt_enc
        elif op == "OUT":
            opcode = 0b011
            dst = OUT_DSTS[args[0]]
            cnt = parse_int(args[1])
            cnt_enc = 0 if cnt == 8 else (cnt & 0x7)
            payload = (dst << 5) | cnt_enc
        elif op in ("PUSH", "PULL"):
            opcode = 0b100
            direction = 1 if op == "PULL" else 0
            if_cond = 1 if ("IFFULL" in args or "IFEMPTY" in args) else 0
            block = 0 if "NOBLOCK" in args else 1
            payload = (direction << 7) | (if_cond << 6) | (block << 5)
        elif op == "MOV":
            opcode = 0b101
            dst = MOV_DSTS[args[0]]
            src_raw = args[1]
            mop = 0
            if src_raw.startswith("~") or src_raw.startswith("!"):
                mop = 1
                src_raw = src_raw[1:]
            elif src_raw.startswith("::"):
                mop = 2
                src_raw = src_raw[2:]
            src = MOV_SRCS[src_raw]
            payload = (dst << 5) | (mop << 3) | src
        elif op == "IRQ":
            opcode = 0b110
            clr = 1 if "CLEAR" in args else 0
            wait = 1 if "WAIT" in args else 0
            idx = parse_int(args[-1]) & 0x3
            payload = (clr << 7) | (wait << 6) | idx
        elif op == "SET":
            opcode = 0b111
            dst = SET_DSTS[args[0]]
            imm = parse_int(args[1]) & 0x1F
            payload = (dst << 5) | imm
        else:
            raise ValueError(f"PC {cur_pc}: unknown opcode '{op}'")

        instr = (opcode << 13) | (side << 12) | (delay << 8) | payload
        machine_code.append(instr)

    return machine_code


if __name__ == "__main__":
    if len(sys.argv) < 2:
        print("Usage: asm.py <input.asm>")
        sys.exit(1)
    with open(sys.argv[1], "r", encoding="utf-8") as f:
        code = assemble(f.read())
    for i, word in enumerate(code):
        print(f"{i:02d}: 0x{word:04X}")
