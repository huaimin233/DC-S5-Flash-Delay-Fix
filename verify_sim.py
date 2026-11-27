"""Offline Capstone + Unicorn verification for s5_ttl_fast.py (DC-S5 FW 2.9)."""
from pathlib import Path
import struct

from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import (
    UC_ARM_REG_PC,
    UC_ARM_REG_R4,
    UC_ARM_REG_R5,
    UC_ARM_REG_R7,
    UC_ARM_REG_R9,
    UC_ARM_REG_R10,
    UC_ARM_REG_R11,
    UC_ARM_REG_SP,
)

import s5_ttl_fast as tool

BASE = 0x864C9000
REF_BIN = Path(__file__).resolve().parent / "ref_864C9000.bin"
raw = REF_BIN.read_bytes()
assert len(raw) == 0x1000, f"Expected 4096B ref slice, got {len(raw)}"

md = Cs(CS_ARCH_ARM, CS_MODE_THUMB)

print("=== 1. VERIFY ORIGINAL BYTES AGAINST STOCK 0x864C9000 SLICE ===")
for addr, orig, s1, s2, desc in tool.PATCHES:
    off = addr - BASE
    got = raw[off : off + len(orig)]
    assert got == orig, f"Firmware mismatch @{addr:#010x}: got {got.hex()}, expected {orig.hex()}"
    print(f"  OK {addr:#010x}: orig={orig.hex():8s} -> stage2={s2.hex():8s}  ({desc})")

print("\n=== 2. DISASSEMBLE 16B CAVE STUB @ 0x86378000 ===")
for ins in md.disasm(tool.STUB[:12], tool.CAVE):
    print(f"  {ins.address:#010x}: {ins.bytes.hex():8s} {ins.mnemonic:8s} {ins.op_str}")
print(f"  {tool.CAVE + 12:#010x}: {tool.STUB[12:16].hex():8s} .word    {struct.unpack('<I', tool.STUB[12:16])[0]:#010x}")

print("\n=== 3. UNICORN EMULATION (STAGE 2 ENTRY & SUB=3 -> OUT=3 STUB) ===")
base = BASE
code = bytearray(raw)
for addr, _, _, s2, _ in tool.PATCHES:
    off = addr - base
    code[off : off + len(s2)] = s2

# Test A: 0x864C90C6..0x864C90FA sets pf1=150, single_preflash=1
mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
mu.mem_map(base, 0x1000)
mu.mem_map(tool.CAVE, 0x1000)
mu.mem_map(0x20000000, 0x10000)
mu.mem_map(0x06302000, 0x2000)
mu.mem_write(base, bytes(code))
mu.mem_write(tool.CAVE, tool.STUB)
mu.mem_write(0x06302A3C, struct.pack("<HH", 0x0096, 0x01B8))

SP, R4, EXT = 0x20001000, 0x20002000, 0x20003000
mu.mem_write(R4 + 0x40, struct.pack("<I", EXT))
mu.mem_write(EXT + 0x15, bytes([0x01]))
mu.mem_write(SP + 0x7C, struct.pack("<I", 0))
mu.reg_write(UC_ARM_REG_SP, SP)
mu.reg_write(UC_ARM_REG_R4, R4)
mu.emu_start(0x864C90C6 | 1, 0x864C90FA)
pf1 = struct.unpack("<I", mu.mem_read(SP + 0x84, 4))[0]
single = struct.unpack("<I", mu.mem_read(SP + 0x78, 4))[0]
assert (pf1, single) == (0x0096, 1), f"Unexpected Stage 2 init: pf1={pf1:#x}, single={single}"
print(f"  PASS Entry (0x864C90C6..90FA): pf1={pf1} (0x{pf1:x}), single_preflash={single}")

# Test B: 0x864C9600 -> 0x86378000 -> 0x864C984E register restoration
mu.reg_write(UC_ARM_REG_SP, SP)
mu.reg_write(UC_ARM_REG_R4, 0x12345678)
mu.reg_write(UC_ARM_REG_R5, 0x08AB1078)
mu.reg_write(UC_ARM_REG_R7, 0x090C2ADC)
mu.reg_write(UC_ARM_REG_R9, 0)
mu.reg_write(UC_ARM_REG_R10, 0xDEADBEEF)
mu.reg_write(UC_ARM_REG_R11, 0x08B441EC)
mu.emu_start(0x864C9600 | 1, 0x864C984E)
assert mu.reg_read(UC_ARM_REG_PC) == 0x864C984E
assert mu.reg_read(UC_ARM_REG_R4) == 0x12345678
assert mu.reg_read(UC_ARM_REG_R5) == 0x090C2F88
assert mu.reg_read(UC_ARM_REG_R7) == 1
assert mu.reg_read(UC_ARM_REG_R9) == 0
assert mu.reg_read(UC_ARM_REG_R10) == 0x08AB1078
assert mu.reg_read(UC_ARM_REG_R11) == 0x08B441EC
print("  PASS Stub  (0x864C9600->0x86378000->0x864C984E): all registers restored cleanly!")
print("\nALL OFFLINE VERIFICATIONS PASSED.")
