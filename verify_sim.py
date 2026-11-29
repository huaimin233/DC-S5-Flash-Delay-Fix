"""Offline Capstone + Unicorn verification for s5_ttl_fast.py (DC-S5 FW 2.9)."""
from pathlib import Path
import struct

from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB
from unicorn.arm_const import (
    UC_ARM_REG_LR,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_R4,
    UC_ARM_REG_R5,
    UC_ARM_REG_R6,
    UC_ARM_REG_R7,
    UC_ARM_REG_R8,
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
for addr, orig, _, desc in tool.PATCH_SPECS:
    off = addr - BASE
    got = raw[off : off + len(orig)]
    assert got == orig, f"Firmware mismatch @{addr:#010x}: got {got.hex()}, expected {orig.hex()}"
    print(f"  OK {addr:#010x}: orig={orig.hex():8s}  ({desc})")

print("\n=== 2. VERIFY BL / BW / MOVW ENCODERS ===")
assert tool.bl(0x864C923E, 0x8671F7D6) == bytes.fromhex("56f2cafa"), "bl encoder mismatch on 0x864C923E"
assert tool.bl(0x864C9254, 0x866F6B0E) == bytes.fromhex("2df25bfc"), "bl encoder mismatch on 0x864C9254"
assert tool.bl(0x864C9346, 0x866F6B0E) == bytes.fromhex("2df2e2fb"), "bl encoder mismatch on 0x864C9346"
assert tool.bl(0x864C93B6, 0x866F6A4E) == bytes.fromhex("2df24afb"), "bl encoder mismatch on 0x864C93B6"
for pwr in (1, 60, 124, 135, 192, 271, 280, 440, 4095):
    enc = tool.movw_r0(pwr)
    dec = tool.decode_movw_r0(enc)
    ins = list(md.disasm(enc, 0x864C90CA))
    assert dec == pwr and len(ins) == 1 and ins[0].mnemonic == "movw", f"movw fail for {pwr}: {enc.hex()}"
print("  OK bl() matches stock FW bit-for-bit; movw_r0() roundtrips cleanly.")

print("\n=== 3. DISASSEMBLE FULL ADAPTIVE v4.5 CAVE @ 0x86378500 ===")
adapt_cave = tool.build_adaptive_cave(amb_thresh=38000, bright_min=6)
for name, s, e in [
    ("adaptive_get_pf_pwr", 0x000, 0x008),
    ("adaptive_ae_ready_v44", 0x008, 0x054),
    ("adaptive_out6_commit", 0x054, 0x060),
    ("adaptive_out6_entry", 0x060, 0x07C),
    ("adaptive_decide", 0x07C, 0x094),
    ("adaptive_decide_core", 0x094, 0x1B4),
]:
    print(f"  --- {name} ({tool.ADAPTIVE_CAVE+s:#010x}..{tool.ADAPTIVE_CAVE+e:#010x}) ---")
    for ins in md.disasm(adapt_cave[s:e], tool.ADAPTIVE_CAVE + s):
        if ins.address > tool.ADAPTIVE_CAVE + 0x1AA and ins.bytes == b"\x00\x00":
            break
        print(f"    {ins.address:#010x}: {ins.bytes.hex():8s} {ins.mnemonic:8s} {ins.op_str}")

print("\n=== 4. UNICORN EMULATION: NON-ADAPTIVE MODES ===")


def run_entry_case(mode, pf_power, exp_pf1, exp_single, exp_buf120, exp_skip_ae, exp_cave_kind):
    pmap, cave_kind = tool.build_mode_patches(mode, pf_power=pf_power)
    assert cave_kind == exp_cave_kind, f"{mode}: cave_kind={cave_kind} != {exp_cave_kind}"
    code = bytearray(raw)
    for addr, patch_bytes in pmap.items():
        code[addr - BASE : addr - BASE + len(patch_bytes)] = patch_bytes

    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(BASE, 0x1000)
    mu.mem_map(tool.CAVE, 0x1000)
    mu.mem_map(0x20000000, 0x10000)
    mu.mem_map(0x06302000, 0x2000)
    mu.mem_write(BASE, bytes(code))
    if cave_kind == "STUB":
        mu.mem_write(tool.CAVE, tool.STUB)
    mu.mem_write(0x06302A3C, struct.pack("<HH", 0x0096, 0x01B8))

    SP, R4, EXT = 0x20001000, 0x20002000, 0x20003000
    mu.mem_write(R4 + 0x24, struct.pack("<H", 120))
    mu.mem_write(R4 + 0x40, struct.pack("<I", EXT))
    mu.mem_write(EXT + 0x15, bytes([0x01]))
    mu.mem_write(SP + 0x7C, struct.pack("<I", 0))

    mu.reg_write(UC_ARM_REG_SP, SP)
    mu.reg_write(UC_ARM_REG_R4, R4)
    mu.reg_write(UC_ARM_REG_R0, 120)
    mu.emu_start(0x864C907C | 1, 0x864C9088)
    buf120 = struct.unpack("<I", mu.mem_read(SP + 0x74, 4))[0]
    assert buf120 == exp_buf120

    mu.reg_write(UC_ARM_REG_SP, SP)
    mu.reg_write(UC_ARM_REG_R4, R4)
    mu.emu_start(0x864C90C6 | 1, 0x864C90FA)
    pf1 = struct.unpack("<I", mu.mem_read(SP + 0x84, 4))[0]
    single = struct.unpack("<I", mu.mem_read(SP + 0x78, 4))[0]
    assert (pf1, single) == (exp_pf1, exp_single)

    ae_skipped = (pmap[0x864C9254] == bytes.fromhex("00bf00bf") and pmap[0x864C93C0] == bytes.fromhex("00bf"))
    assert ae_skipped == exp_skip_ae

    if cave_kind == "STUB":
        mu.reg_write(UC_ARM_REG_SP, SP)
        mu.reg_write(UC_ARM_REG_R4, 0x12345678)
        mu.reg_write(UC_ARM_REG_R5, 0x08AB1078)
        mu.reg_write(UC_ARM_REG_R7, 0x090C2ADC)
        mu.reg_write(UC_ARM_REG_R9, 0)
        mu.reg_write(UC_ARM_REG_R10, 0xDEADBEEF)
        mu.reg_write(UC_ARM_REG_R11, 0x08B441EC)
        mu.emu_start(0x864C9600 | 1, 0x864C984E)
        assert mu.reg_read(UC_ARM_REG_PC) == 0x864C984E
        assert mu.reg_read(UC_ARM_REG_R5) == 0x090C2F88
        assert mu.reg_read(UC_ARM_REG_R7) == 1
        assert mu.reg_read(UC_ARM_REG_R10) == 0x08AB1078

    label = f"{mode}" + (f" --pf-power {pf_power}" if pf_power is not None else "")
    print(f"  PASS {label:28s}: buf120={buf120}, pf1={pf1:3d}, single={single}, skip_ae={int(ae_skipped)}, cave={cave_kind}")


run_entry_case("stock-opt",   None, 150, 0, 1, False, "NONE")
run_entry_case("safe-single", None, 280, 1, 1, False, "STUB")
run_entry_case("safe-single", 135,  135, 1, 1, False, "STUB")
pmap_stock, cave_stock = tool.build_mode_patches("stock")
assert cave_stock == "NONE" and all(pmap_stock[a] == o for a, o, _, _ in tool.PATCH_SPECS)
print("  PASS stock                       : pure stock bytes verified, cave=NONE")
ins_merge = list(md.disasm(bytes.fromhex("07e0"), 0x864C98F6))
assert len(ins_merge) == 1 and ins_merge[0].mnemonic == "b" and ins_merge[0].op_str == "#0x864c9908"
print(f"  PASS out3->out4 merge (0x864C98F6): {ins_merge[0].mnemonic} {ins_merge[0].op_str}")

print("\n=== 5. UNICORN FULL-BRANCH EMULATION: ADAPTIVE MODE ===")


def run_adaptive_case(
    name, amb_vals, live_sv, exp_tier, exp_pf, exp_skip_ae, exp_bright,
    act_av=768, dist_mm=1024, bounce=False, via_out6=False,
    null_mode=None, mode_pair=(2, 2), ae_valid=1, ae_pending=0, sl_sv_override=None, sl_tv_override=None,
    cave_kwargs=None, bounce_report=True, ext_b24_override=None, exp_dist_mm=None, exp_bounce_state=None, exp_dv=None,
):
    pmap, cave_kind = tool.build_mode_patches("adaptive")
    assert cave_kind == "ADAPTIVE"
    code = bytearray(raw)
    for addr, patch_bytes in pmap.items():
        code[addr - BASE : addr - BASE + len(patch_bytes)] = patch_bytes

    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(BASE, 0x1000)
    mu.mem_map(tool.CAVE, 0x1000)    # covers STUB @0x86378000 and ADAPTIVE v4.5 @0x86378500
    mu.mem_map(0x866F6000, 0x2000)   # mock 0x866F6A4E & 0x866F6B0E
    mu.mem_map(0x8671F000, 0x1000)   # mock 0x8671F7D6 (slow-shutter LV exit)
    mu.mem_map(0x08AAC000, 0x1000)   # SENSOR_MODE_ADDR (0x08AAC218)
    mu.mem_map(0x08B44000, 0x4000)   # SL/ACT AE structs + [r4+0x0c] + FOCUS_DIST_ADDR (0x08B46B54)
    mu.mem_map(0x08C37000, 0x2000)   # live 144-zone array
    mu.mem_map(0x090C5000, 0x1000)   # EXT_FLASH_STRUCT_ADDR (0x090C51E8)
    mu.mem_map(0x20000000, 0x10000)  # stack + r4 + AE_OBJ

    mu.mem_write(BASE, bytes(code))
    mu.mem_write(tool.CAVE, tool.STUB)
    cave_bytes = tool.build_adaptive_cave(
        **({"amb_thresh": 38000, "bright_min": 6, "bounce_report": bounce_report} | (cave_kwargs or {}))
    )
    assert tool.classify_adaptive_cave(cave_bytes) == "ADAPTIVE_V45", f"{name}: classify_adaptive_cave failed!"
    mu.mem_write(tool.ADAPTIVE_CAVE, cave_bytes)
    mu.mem_write(0x866F6B0E, bytes.fromhex("42207047"))
    mu.mem_write(0x866F6A4E, bytes.fromhex("77207047"))
    mu.mem_write(0x8671F7D6, bytes.fromhex("a52001490870704700bf") + struct.pack("<I", 0x20008000))
    mu.mem_write(0x20008000, b"\x00")

    SP, R4, AE_OBJ = 0x20001000, 0x20002000, 0x20005000
    AE_PTR_PTR = 0x08B44718
    AE_ARR = 0x08C37BBC
    mu.mem_write(R4 + 0x00, struct.pack("<I", AE_OBJ))
    mu.mem_write(R4 + 0x40, struct.pack("<I", tool.EXT_FLASH_STRUCT_ADDR))
    b24 = (0x2E if bounce else 0x2F) if ext_b24_override is None else ext_b24_override
    mu.mem_write(tool.EXT_FLASH_STRUCT_ADDR + 0x24, bytes([b24]))
    mu.mem_write(tool.FOCUS_DIST_ADDR, struct.pack("<I", dist_mm))
    if null_mode == "outer":
        mu.mem_write(R4 + 0x0C, struct.pack("<I", 0))
    elif null_mode == "inner":
        mu.mem_write(R4 + 0x0C, struct.pack("<I", AE_PTR_PTR))
        mu.mem_write(AE_PTR_PTR, struct.pack("<I", 0))
    else:
        mu.mem_write(R4 + 0x0C, struct.pack("<I", AE_PTR_PTR))
        mu.mem_write(AE_PTR_PTR, struct.pack("<I", AE_ARR))
        mu.mem_write(AE_ARR, struct.pack("<144I", *amb_vals))

    mu.mem_write(tool.SENSOR_MODE_ADDR, struct.pack("<II", *mode_pair))
    mu.mem_write(AE_OBJ + 0xB7C, struct.pack("<BBH", ae_valid, 0xAB, ae_pending))
    mu.mem_write(tool.LIVE_ACT_SV_ADDR, struct.pack("<h", live_sv))
    mu.mem_write(tool.SL_AE_BASE_ADDR + 0x00, struct.pack("<h", 1769 if sl_tv_override is None else sl_tv_override))
    mu.mem_write(tool.SL_AE_BASE_ADDR + 0x08, struct.pack("<h", act_av))
    mu.mem_write(tool.SL_AE_BASE_ADDR + 0x36, struct.pack("<h", live_sv if sl_sv_override is None else sl_sv_override))
    mu.mem_write(tool.ACT_AE_BASE_ADDR + 0x00, struct.pack("<h", act_av))
    mu.mem_write(tool.ACT_AE_BASE_ADDR + 0x04, struct.pack("<h", 1764))
    mu.mem_write(tool.ACT_AE_BASE_ADDR + 0x06, struct.pack("<h", live_sv))

    mu.mem_write(SP + 0x84, struct.pack("<I", 999))  # stale pf_pwr from previous shot
    if via_out6:
        mu.reg_write(UC_ARM_REG_SP, SP)
        mu.reg_write(UC_ARM_REG_R0, 3)
        mu.reg_write(UC_ARM_REG_R1, 1)
        mu.reg_write(UC_ARM_REG_R4, R4)
        mu.reg_write(UC_ARM_REG_R5, 0x55556666)
        mu.reg_write(UC_ARM_REG_R6, 0x77778888)
        mu.reg_write(UC_ARM_REG_R7, 0x9999AAAA)
        mu.emu_start(0x864C923E | 1, 0x864C9242)
        assert mu.mem_read(0x20008000, 1) == b"\xa5", f"{name}: stock 0x8671F7D6 was NOT called!"
        assert mu.reg_read(UC_ARM_REG_SP) == SP, f"{name}: SP corrupted in out6_entry!"
        assert mu.reg_read(UC_ARM_REG_R4) == R4, f"{name}: R4 corrupted in out6_entry!"
        assert mu.reg_read(UC_ARM_REG_R5) == 0x55556666, f"{name}: R5 corrupted in out6_entry!"
        assert mu.reg_read(UC_ARM_REG_R6) == 0x77778888, f"{name}: R6 corrupted in out6_entry!"
        assert mu.reg_read(UC_ARM_REG_R7) == 0x9999AAAA, f"{name}: R7 corrupted in out6_entry!"
        pf_same_frame = struct.unpack("<I", mu.mem_read(SP + 0x84, 4))[0]
        assert pf_same_frame == exp_pf, f"{name}: out6 Frame0 [sp,#0x84]={pf_same_frame} != {exp_pf}!"

        mu.reg_write(UC_ARM_REG_SP, SP)
        mu.reg_write(UC_ARM_REG_R0, AE_OBJ)
        mu.reg_write(UC_ARM_REG_R1, 0x33334444)
        mu.reg_write(UC_ARM_REG_R4, R4)
        mu.emu_start(0x864C9346 | 1, 0x864C934A)
        called_ae_drop = (mu.reg_read(UC_ARM_REG_R0) == 0x42)
        assert called_ae_drop == (exp_skip_ae == 0), f"{name}: out6_commit called_ae_drop={called_ae_drop}, exp_skip_ae={exp_skip_ae}"
        if called_ae_drop:
            assert mu.reg_read(UC_ARM_REG_R1) == 0x33334444, f"{name}: R1 corrupted in out6_commit!"
    else:
        mu.reg_write(UC_ARM_REG_SP, SP)
        mu.reg_write(UC_ARM_REG_R0, AE_OBJ)
        mu.reg_write(UC_ARM_REG_R1, 0x33334444)
        mu.reg_write(UC_ARM_REG_R4, R4)
        mu.reg_write(UC_ARM_REG_R5, 0x55556666)
        mu.reg_write(UC_ARM_REG_R6, 0x77778888)
        mu.reg_write(UC_ARM_REG_R7, 0x9999AAAA)
        mu.emu_start(0x864C9254 | 1, 0x864C9258)
        assert mu.reg_read(UC_ARM_REG_SP) == SP, f"{name}: SP corrupted!"
        assert mu.reg_read(UC_ARM_REG_R4) == R4, f"{name}: R4 corrupted!"
        assert mu.reg_read(UC_ARM_REG_R5) == 0x55556666, f"{name}: R5 corrupted!"
        assert mu.reg_read(UC_ARM_REG_R6) == 0x77778888, f"{name}: R6 corrupted!"
        assert mu.reg_read(UC_ARM_REG_R7) == 0x9999AAAA, f"{name}: R7 corrupted!"
        pf_same_frame = struct.unpack("<I", mu.mem_read(SP + 0x84, 4))[0]
        assert pf_same_frame == exp_pf, f"{name}: [sp,#0x84]={pf_same_frame} != {exp_pf}!"
        called_ae_drop = (mu.reg_read(UC_ARM_REG_R0) == 0x42)
        assert called_ae_drop == (exp_skip_ae == 0), f"{name}: called_ae_drop={called_ae_drop}, exp_skip_ae={exp_skip_ae}"
        if called_ae_drop:
            assert mu.reg_read(UC_ARM_REG_R1) == 0x33334444, f"{name}: R1 corrupted before tail-call!"

    st = struct.unpack("<HBBHBBhHIhhIHhBB", mu.mem_read(tool.ADAPTIVE_STATE, 30))
    (st_pf, st_skip, st_tier, st_amb, st_br, st_bmin, st_sv, st_th, st_hits,
     st_av, st_R, st_o6, st_dmm, st_dv, st_bnc, st_brpt) = st
    want_bnc = (2 if not bounce_report else int(bounce)) if exp_bounce_state is None else exp_bounce_state
    assert (st_pf, st_skip, st_tier, st_br, st_bmin, st_sv, st_hits, st_av, st_o6, st_bnc, st_brpt) == (
        exp_pf, exp_skip_ae, exp_tier, exp_bright, 6, live_sv, 1, act_av, int(via_out6), want_bnc, int(bounce_report)
    ), f"{name}: bad state {st}"
    if exp_dist_mm is not None:
        assert st_dmm == exp_dist_mm, f"{name}: dist_mm={st_dmm} != {exp_dist_mm}"
    if exp_dv is not None:
        assert st_dv == exp_dv, f"{name}: Dv={st_dv} != {exp_dv}"
    assert st_R == live_sv - act_av - st_dv, f"{name}: R={st_R} != sv-av-dv={live_sv-act_av-st_dv}"

    # Step B: Emulate Frame 1 entry 0x864C90C6..0x864C90DA
    mu.mem_write(SP + 0x7C, struct.pack("<I", 0))
    mu.reg_write(UC_ARM_REG_SP, SP)
    mu.emu_start(0x864C90C6 | 1, 0x864C90DA)
    pf_stack = struct.unpack("<I", mu.mem_read(SP + 0x84, 4))[0]
    assert pf_stack == exp_pf

    # Step C: Emulate Frame 1 sub=0 AE sync 0x864C93B6..0x864C93BA
    FLASH_ST = 0x20004000
    mu.mem_write(FLASH_ST, bytes(0x20))
    mu.reg_write(UC_ARM_REG_SP, SP)
    mu.reg_write(UC_ARM_REG_R0, AE_OBJ)
    mu.reg_write(UC_ARM_REG_R1, 0xBBBB0002)
    mu.reg_write(UC_ARM_REG_R5, FLASH_ST)
    mu.emu_start(0x864C93B6 | 1, 0x864C93BA)
    r0_ae = mu.reg_read(UC_ARM_REG_R0)
    if exp_skip_ae == 1:
        assert r0_ae == 1, f"{name}: valid+settled sensor should return 1, got {r0_ae}"
        mu.mem_write(tool.SENSOR_MODE_ADDR, struct.pack("<II", 2, 0))
        mu.reg_write(UC_ARM_REG_SP, SP); mu.reg_write(UC_ARM_REG_R0, AE_OBJ); mu.reg_write(UC_ARM_REG_R5, FLASH_ST)
        mu.emu_start(0x864C93B6 | 1, 0x864C93BA)
        assert mu.reg_read(UC_ARM_REG_R0) == 0, f"{name}: mode_req!=mode_act MUST return 0!"
        mu.mem_write(tool.SENSOR_MODE_ADDR, struct.pack("<II", 2, 2))
        mu.mem_write(AE_OBJ + 0xB7C, struct.pack("<BBH", 0, 0, 0))
        mu.reg_write(UC_ARM_REG_SP, SP); mu.reg_write(UC_ARM_REG_R0, AE_OBJ); mu.reg_write(UC_ARM_REG_R5, FLASH_ST)
        mu.emu_start(0x864C93B6 | 1, 0x864C93BA)
        assert mu.reg_read(UC_ARM_REG_R0) == 0, f"{name}: AE_VALID==0 MUST return 0!"
        mu.mem_write(AE_OBJ + 0xB7C, struct.pack("<BBH", 1, 0, 2))
        mu.reg_write(UC_ARM_REG_SP, SP); mu.reg_write(UC_ARM_REG_R0, AE_OBJ); mu.reg_write(UC_ARM_REG_R5, FLASH_ST)
        mu.emu_start(0x864C93B6 | 1, 0x864C93BA)
        assert mu.reg_read(UC_ARM_REG_R0) == 0, f"{name}: AE_PENDING>0 MUST return 0!"
        mu.mem_write(AE_OBJ + 0xB7C, struct.pack("<BBH", 1, 0, 0))
        mu.mem_write(tool.ACT_AE_BASE_ADDR + 0x04, struct.pack("<h", 1008))
        mu.reg_write(UC_ARM_REG_SP, SP); mu.reg_write(UC_ARM_REG_R0, AE_OBJ); mu.reg_write(UC_ARM_REG_R5, FLASH_ST)
        mu.emu_start(0x864C93B6 | 1, 0x864C93BA)
        assert mu.reg_read(UC_ARM_REG_R0) == 0, f"{name}: Tv transient MUST return 0!"
        mu.mem_write(tool.ACT_AE_BASE_ADDR + 0x04, struct.pack("<h", 1764))
        mu.mem_write(FLASH_ST + 3, bytes([12]))
        mu.mem_write(tool.SL_AE_BASE_ADDR + 0x36, struct.pack("<h", live_sv - 255))
        mu.reg_write(UC_ARM_REG_SP, SP); mu.reg_write(UC_ARM_REG_R0, AE_OBJ); mu.reg_write(UC_ARM_REG_R5, FLASH_ST)
        mu.emu_start(0x864C93B6 | 1, 0x864C93BA)
        assert mu.reg_read(UC_ARM_REG_R0) == 0, f"{name}: Sv transient MUST NOT bail out at wait_cnt==12!"
    else:
        assert r0_ae == 0x77
        assert mu.reg_read(UC_ARM_REG_R1) == 0xBBBB0002

    print(
        f"  PASS {name:28s}: D={st_dmm:5d}mm bnc={st_bnc} Dv={st_dv:+5d} R={st_R:+5d} o6={st_o6} -> "
        f"T{st_tier} pf={pf_stack:3d} skip={st_skip} drop={int(called_ae_drop)}"
    )


base_arr = [5000] * 144
arr_1bulb = base_arr[:];  arr_1bulb[10] = 55000
arr_1hot  = base_arr[:];  arr_1hot[10]  = 41000  # like Shot #4 (amb_max=41k, 1 zone)
arr_5zone = base_arr[:]
for idx in (0, 1, 2, 3, 4):
    arr_5zone[idx] = 42000
arr_6zone = base_arr[:]
for idx in (0, 1, 2, 3, 4, 5):
    arr_6zone[idx] = 38000
arr_day = [45000] * 144
arr_dim = base_arr[:]; arr_dim[50] = 18242

# 1. Standard 1m F2.8 (av=768, Dv=0) equivalence tests
run_adaptive_case("indoor_high_sv_1m_f28",       arr_dim,   1000, 3, 135, 1, 0)                  # R=+232 -> T3(135)
run_adaptive_case("indoor_mid_sv_1m_f28",        arr_dim,    512, 2, 192, 1, 0)                  # R=-256 -> T2(192)
run_adaptive_case("indoor_low_sv_1m_f28",        arr_dim,    256, 1, 271, 1, 0)                  # R=-512 -> T1(271)
run_adaptive_case("five_bright_mid_sv_fast",     arr_5zone,  512, 2, 192, 1, 5)                  # R=-256, +256=0 <384 -> T2(192)
run_adaptive_case("daylight_iso100_fb_280",      arr_day,    200, 0, 280, 0, 144)                # R_fb=200 <384 -> FB-BRIGHT(280)
run_adaptive_case("bright_mid_iso_fb_192",       arr_6zone,  512, 0, 192, 0, 6)                  # R_fb=512 -> FB-BRIGHT(-2EV/192)
run_adaptive_case("bright_high_iso_fb_135",      arr_6zone, 1000, 0, 135, 0, 6)                  # R_fb=1000 -> FB-BRIGHT(-2EV/135!)
# 2. Focus distance D + Aperture Av + Bounce tests (R = Sv - Av - Dv)
run_adaptive_case("macro_0.15m_close_fb_135",    arr_dim,    256, 5, 135, 0, 0, dist_mm=150)     # Dv=-1448, R=+936 -> T5 FB-CLOSE(-2EV/135)!
run_adaptive_case("closeup_0.35m_iso400_fb",     arr_dim,    512, 5, 135, 0, 0, dist_mm=350)     # Dv~-792, R~+536 -> T5 FB-CLOSE(-2EV/135)!
run_adaptive_case("far_4m_iso1600_f4_t1_271",    arr_dim,   1024, 1, 271, 1, 0, act_av=1024, dist_mm=4000)   # Dv=+1000, R=-1000 -> T1(271)!
run_adaptive_case("inf_iso4000_f36_t1_271",      arr_dim,   1365, 1, 271, 1, 0, act_av=946,  dist_mm=0x7fffffff) # Dv=+1024, R=-605 -> T1(271)!
run_adaptive_case("manual_lens_d0_neutral",      arr_dim,    800, 3, 135, 1, 0, dist_mm=0, exp_dist_mm=0, exp_dv=0)
# 2b. Invalid focus distance filter + unpopulated ext+0x24 + bounce_report=False compatibility mode (v4.5!)
run_adaptive_case("invalid_dist_0xffffffff",     arr_dim,    800, 3, 135, 1, 0, dist_mm=0xFFFFFFFF, exp_dist_mm=0, exp_dv=0)
run_adaptive_case("invalid_dist_0x800000ff",     arr_dim,    800, 3, 135, 1, 0, dist_mm=0x800000FF, exp_dist_mm=0, exp_dv=0)
run_adaptive_case("invalid_dist_tiny_10mm",      arr_dim,    800, 3, 135, 1, 0, dist_mm=10,         exp_dist_mm=0, exp_dv=0)
run_adaptive_case("ext_b24_zero_no_false_bnc",   arr_dim,    256, 5, 135, 0, 0, dist_mm=150, ext_b24_override=0x00, exp_bounce_state=0)
run_adaptive_case("no_bounce_rpt_0.2m_compat",   arr_dim,    512, 2, 192, 1, 0, dist_mm=200, bounce_report=False, exp_bounce_state=2, exp_dv=0)
run_adaptive_case("no_bounce_rpt_3m_bnc_compat", arr_dim,    800, 3, 135, 1, 0, dist_mm=3000, bounce=True, bounce_report=False, exp_bounce_state=2, exp_dv=0)
run_adaptive_case("no_bounce_rpt_hot_fb135",     arr_dim,   1365, 5, 135, 0, 0, act_av=946, dist_mm=3000, bounce_report=False, exp_bounce_state=2, exp_dv=0)
run_adaptive_case("bounce_90deg_0.2m_no_choke",  arr_dim,    768, 1, 271, 1, 0, dist_mm=200, bounce=True)  # bounce ignores 0.2m -> Dv=+512, R=-512 -> T1(271)!
run_adaptive_case("bounce_90deg_iso4000_f36",    arr_dim,   1365, 2, 192, 1, 0, act_av=946, dist_mm=200, bounce=True) # Dv=+512, R=-93 -> T2(192)!
run_adaptive_case("high_iso_small_ap_f8_t1",     arr_dim,   1024, 1, 271, 1, 0, act_av=1536)     # R=-512 -> T1(271)
run_adaptive_case("low_iso_wide_ap_f14_t3",      arr_dim,    256, 3, 135, 1, 0, act_av=256)      # R=0 -> T3(135)
# 3. Ambient headroom guard (reproduces Shot #4 overexposure fix!)
run_adaptive_case("shot4_amb41k_iso4000_fb135",  arr_1hot,  1352, 5, 135, 0, 1, act_av=946, dist_mm=1400)    # R~+180, +256=436>=384 -> T5 FB-CLOSE(-2EV/135)!
run_adaptive_case("shot1_dim_iso4000_1.4m_fast", arr_dim,   1303, 3, 135, 1, 0, act_av=946, dist_mm=1400)    # R~+130, amb<30k -> T3 FAST-HIGH(135)!
# 4. Slow-shutter LiveView out=6 + dynamic -2EV fallback power (reproduces Shots #2/#3/#5/#6/#7 fix!)
run_adaptive_case("out6_shot5_iso4000_fb135",    arr_dim,   1365, 4, 135, 0, 0, act_av=946, dist_mm=1400, via_out6=True, sl_sv_override=1000) # R_fb~+1140 -> FB-UNSTABLE(-2EV/135)!
run_adaptive_case("out6_dim_iso100_fb280",       arr_dim,    100, 4, 280, 0, 0, act_av=946, dist_mm=1400, via_out6=True, sl_sv_override=0)    # R_fb<384 -> FB-UNSTABLE(-2EV/280)!
run_adaptive_case("out6_indoor_fast_f53_t2",     arr_dim,   1024, 2, 192, 1, 0, act_av=1227, dist_mm=1024, via_out6=True)
# 5. Hardware stability & null pointer guards
run_adaptive_case("eco120_modeswitch_fb135",     arr_dim,   1000, 4, 135, 0, 0, mode_pair=(2, 0))
run_adaptive_case("ae_blanked_frame0_fb192",     arr_dim,    512, 4, 192, 0, 0, ae_valid=0)
run_adaptive_case("null_outer_ptr_guard",        base_arr,   200, 0, 280, 0, 144, null_mode="outer")
run_adaptive_case("null_inner_ptr_guard",        base_arr,  1000, 0, 135, 0, 144, null_mode="inner")

custom_pwrs = {"pf_low": 260, "pf_mid": 180, "pf_high": 124, "pf_fallback": 290}
assert tool.parse_adaptive_cave_powers(tool.build_adaptive_cave(**custom_pwrs)) == (260, 180, 124, 290)
run_adaptive_case("custom_tiers_low_R",          arr_dim,    200, 1, 260, 1, 0, cave_kwargs=custom_pwrs)
run_adaptive_case("custom_tiers_mid_R",          arr_dim,    512, 2, 180, 1, 0, cave_kwargs=custom_pwrs)
run_adaptive_case("custom_tiers_high_R",         arr_dim,   1000, 3, 124, 1, 0, cave_kwargs=custom_pwrs)
run_adaptive_case("custom_tiers_fb_low_sv",      arr_6zone,  200, 0, 290, 0, 6, cave_kwargs=custom_pwrs)
run_adaptive_case("custom_tiers_fb_high_sv",     arr_6zone, 1000, 0, 124, 0, 6, cave_kwargs=custom_pwrs)

print("\n=== 6. CAPSTONE + UNICORN VERIFICATION: STANDALONE FLASH120 HOOK ===")
f120_cave = tool.build_flash120_cave(dfd120=False)
assert tool.classify_flash120_cave(f120_cave) == "FLASH120_EVF"
assert tool.classify_flash120_cave(tool.build_flash120_cave(dfd120=True)) == "FLASH120_DFD"
ins_stage = list(md.disasm(tool.FLASH120_HOOK_STAGE, tool.FLASH120_HOOK_ADDR))
assert len(ins_stage) == 1 and ins_stage[0].mnemonic == "b" and ins_stage[0].op_str == f"#{tool.FLASH120_HOOK_ADDR + 4:#x}"
print(f"  OK staged 16-bit branch: {ins_stage[0].mnemonic} {ins_stage[0].op_str}")
for ins in md.disasm(f120_cave[:0xC0], tool.FLASH120_CAVE):
    if ins.address >= tool.FLASH120_CAVE + 0x84 and ins.bytes == b"\x00\x00":
        break
    print(f"    {ins.address:#010x}: {ins.bytes.hex():8s} {ins.mnemonic:8s} {ins.op_str}")


def run_flash120_case(
    name, init_tbl_name, init_live_fps, ui_cmd_val, req0_in, exp_tbl_name, exp_req0, exp_switches,
    req15_in=0, req18_in=0, other_slot=None, arb_state_in=0, init_pending=0, exp_pending=None, dfd120=False,
):
    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    mu.mem_map(0x86378000, 0x1000)
    mu.mem_map(0x86805000, 0x1000)
    mu.mem_map(0x86FAF000, 0x1000)
    mu.mem_map(0x08AAB000, 0x1000)
    mu.mem_map(0x08B44000, 0x1000)
    mu.mem_map(0x08CC1000, 0x1000)
    mu.mem_map(0x20000000, 0x4000)

    cave = bytearray(tool.build_flash120_cave(dfd120=dfd120))
    cave[0xFE] = init_pending
    mu.mem_write(tool.FLASH120_CAVE, bytes(cave))
    mu.mem_write(tool.FLASH120_HOOK_ADDR, tool.BL_FLASH120)
    t0 = tool.TBL0_PROFILES[init_tbl_name]
    t18 = tool.TBL18_PROFILES[init_tbl_name]
    mu.mem_write(tool.TBL0_ADDR, struct.pack("<5I", 0x00, *t0))
    mu.mem_write(tool.TBL18_ADDR, struct.pack("<5I", 0x12, *t18))
    mu.mem_write(tool.REQ_SLOTS_ADDR - 0x14, struct.pack("<I", arb_state_in))
    mu.mem_write(tool.REQ_SLOTS_ADDR, struct.pack("<I", req0_in))
    mu.mem_write(tool.REQ_SLOTS_ADDR + 15 * 4, struct.pack("<I", req15_in))
    mu.mem_write(tool.REQ_SLOTS_ADDR + 18 * 4, struct.pack("<I", req18_in))
    if other_slot is not None:
        mu.mem_write(tool.REQ_SLOTS_ADDR + other_slot * 4, struct.pack("<I", 1))
    mu.mem_write(tool.LIVE_FPS_ADDR, struct.pack("<I", init_live_fps))
    mu.mem_write(tool.EXT_FLASH_DET_ADDR, struct.pack("<H", ui_cmd_val))

    SP, PKT = 0x20002000, 0x20003000
    mu.reg_write(UC_ARM_REG_SP, SP)
    mu.reg_write(UC_ARM_REG_R0, 1)
    mu.reg_write(UC_ARM_REG_R4, PKT)
    mu.reg_write(UC_ARM_REG_R5, 0x55667788)
    mu.emu_start(tool.FLASH120_HOOK_ADDR | 1, tool.FLASH120_HOOK_ADDR + 4)

    assert mu.reg_read(UC_ARM_REG_SP) == SP
    assert mu.reg_read(UC_ARM_REG_R0) == 1
    assert mu.reg_read(UC_ARM_REG_R4) == PKT
    assert mu.reg_read(UC_ARM_REG_R5) == 0x55667788
    assert mu.mem_read(PKT + 0x1A2, 1) == b"\x01", f"{name}: displaced strb.w [r4, #0x1a2] not executed!"

    got_t0 = struct.unpack("<5I", mu.mem_read(tool.TBL0_ADDR, 20))
    got_t18 = struct.unpack("<5I", mu.mem_read(tool.TBL18_ADDR, 20))
    got_req0 = struct.unpack("<I", mu.mem_read(tool.REQ_SLOTS_ADDR, 4))[0]
    hits, last_cmd, switches, active, _, pend, _ = struct.unpack("<IIIBBBB", mu.mem_read(tool.FLASH120_STATE, 16))
    assert got_t0 == (0x00, *tool.TBL0_PROFILES[exp_tbl_name]), f"{name}: bad TBL0 {got_t0}"
    assert got_t18 == (0x12, *tool.TBL18_PROFILES[exp_tbl_name]), f"{name}: bad TBL18 {got_t18}"
    assert got_req0 == exp_req0, f"{name}: req0={got_req0} != {exp_req0}"
    assert hits == 1 and last_cmd == ui_cmd_val and switches == exp_switches, f"{name}: bad state {(hits, last_cmd, switches, active, pend)}"
    if exp_pending is not None:
        assert pend == exp_pending, f"{name}: pending={pend} != {exp_pending}"
    print(f"  PASS {name:28s}: ui_cmd={ui_cmd_val:#06x} fps={init_live_fps:3d} pend={init_pending}->{pend} -> tbl={exp_tbl_name:6s} req0={got_req0} sw={switches}")


run_flash120_case("flash_on_60_to_120",       "STOCK",   60, 0x0106, 1, "EVF120", 2, 1, exp_pending=1)
run_flash120_case("flash_attach_0x0006",      "STOCK",   60, 0x0006, 1, "EVF120", 2, 1, exp_pending=1)
run_flash120_case("flash_on_pending_retry",   "EVF120",  60, 0x0106, 1, "EVF120", 2, 1, init_pending=1, exp_pending=1)
run_flash120_case("flash_on_pending_cleared", "EVF120", 120, 0x0106, 1, "EVF120", 1, 0, init_pending=1, exp_pending=0)
run_flash120_case("shutter_blackout_no_nudge","EVF120",  60, 0x0106, 1, "EVF120", 1, 0, init_pending=0, exp_pending=0)
run_flash120_case("flash_off_120_to_60",      "EVF120", 120, 0x0004, 1, "STOCK",  2, 1, exp_pending=1)
run_flash120_case("flash_off_pending_clear",  "STOCK",   60, 0x0004, 1, "STOCK",  1, 0, init_pending=1, exp_pending=0)
run_flash120_case("arb_busy_no_nudge",        "STOCK",   60, 0x0106, 1, "EVF120", 1, 0, arb_state_in=2, exp_pending=1)
run_flash120_case("af_slot18_no_nudge",       "STOCK",   60, 0x0106, 1, "EVF120", 1, 0, req18_in=1, exp_pending=1)
run_flash120_case("evf_active_no_nudge",      "EVF120", 120, 0x0004, 1, "STOCK",  1, 0, req15_in=1, exp_pending=1)
run_flash120_case("other_slot7_no_nudge",     "STOCK",   60, 0x0106, 1, "EVF120", 1, 0, other_slot=7, exp_pending=1)
run_flash120_case("playback_req0_0_guard",    "STOCK",   60, 0x0106, 0, "EVF120", 0, 0, exp_pending=1)
run_flash120_case("flash_on_dfd120_mode",     "STOCK",   60, 0x0106, 1, "DFD120", 2, 1, dfd120=True, exp_pending=1)

print("\n=== 7. CAPSTONE + UNICORN VERIFICATION: MBURST v1.4 (修复闪光灯m档连拍降速) ===")
# 7a. Verify zero address overlap across all caves and forbidden stock regions
caves = [
    ("LIVE_PREVIEW", 0x86370000, 0x86378000),
    ("STUB",         tool.CAVE, tool.CAVE + tool.CAVE_SIZE),
    ("STOCK_NONZERO",0x86378100, 0x86378400),
    ("FLASH120",     tool.FLASH120_CAVE, tool.FLASH120_CAVE + tool.FLASH120_CAVE_SIZE),
    ("ADAPTIVE",     tool.ADAPTIVE_CAVE, tool.ADAPTIVE_CAVE + tool.ADAPTIVE_CAVE_SIZE),
    ("MBURST",       tool.MBURST_CAVE, tool.MBURST_CAVE + tool.MBURST_CAVE_SIZE),
]
for i in range(len(caves)):
    for j in range(i + 1, len(caves)):
        n1, s1, e1 = caves[i]
        n2, s2, e2 = caves[j]
        assert e1 <= s2 or e2 <= s1, f"Cave overlap: {n1}({s1:#x}..{e1:#x}) vs {n2}({s2:#x}..{e2:#x})"
print("  OK all code caves strictly disjoint (zero conflict with live-preview / stock / TTL / FLASH120).")

# 7b. Verify cave size, classification, and all 8 hook BL encodings (stock & patched)
mb_cave, mb_syms = tool.build_mburst_cave(enabled=1)
mb_patches = tool.build_mburst_hook_patches(mb_syms)
assert len(mb_cave) == tool.MBURST_CAVE_SIZE
assert tool.classify_mburst_cave(mb_cave) == "MBURST_V14"
assert tool.classify_mburst_cave(bytes(tool.MBURST_CAVE_SIZE)) == "ZERO"
assert tool.classify_mburst_cave(b"\xAA" * tool.MBURST_CAVE_SIZE) == "OTHER"
exp_stock_targets = {
    0x86819028: tool.MBURST_FN_GET_UIFLASH,
    0x866A29B4: tool.MBURST_FN_GET_UIFLASH,
    0x866A28F0: tool.MBURST_FN_EN_A_GATE,
    0x867207F4: tool.MBURST_FN_FLASH_LV_CHK,
    0x86720C46: tool.MBURST_FN_IS_FLASH_NEED,
    0x867363DE: tool.MBURST_FN_IS_FLASH_NEED,
    0x866D1B92: tool.MBURST_FN_IS_FLASH_NEED,
    0x86710F66: tool.MBURST_FN_PRE_ARM_HOOKED,
}
print(f"  OK MBURST v1.4 code+lits = {tool.MBURST_CODE_LEN}B / {tool.MBURST_STATE_ADDR - tool.MBURST_CAVE}B")
for addr, stock, sym, _desc in tool.MBURST_HOOK_SPECS:
    assert tool.decode_thumb_bl_target(addr, stock) == exp_stock_targets[addr], f"Stock BL mismatch @{addr:#x}"
    pb = mb_patches[addr]
    assert tool.decode_thumb_bl_target(addr, pb) == mb_syms[sym], f"Patch BL mismatch @{addr:#x}"
    assert tool.is_valid_mburst_hook_bytes(addr, stock, stock)
    assert tool.is_valid_mburst_hook_bytes(addr, pb, stock)
    assert not tool.is_valid_mburst_hook_bytes(addr, bytes.fromhex("deadbeef"), stock)
    ins = list(md.disasm(pb, addr))
    assert len(ins) == 1 and ins[0].mnemonic == "bl"
    print(f"  OK {addr:#010x}: {stock.hex()} -> {pb.hex()} ({ins[0].mnemonic} {ins[0].op_str} ; {sym})")


def run_mburst_case(
    name, entry, *, enabled=1, rdy=1, mode=3, diag_h=0x000C, pulse=0x4E20,
    who_mask=0, arm_before=0, ring_idx=0, timer_val=0x12345678, stock_ret=6,
    in_r0=0x12, in_r1=0x08CC0DA0,
):
    mu = Uc(UC_ARCH_ARM, UC_MODE_THUMB)
    for base in (
        0x86378000, 0x86514000, 0x866B1000, 0x866C1000, 0x86734000, 0x86770000, 0x86844000,
        0x08B44000, 0x08C9A000, 0x090C4000, 0x20000000,
    ):
        mu.mem_map(base, 0x2000)

    c, _ = tool.build_mburst_cave(enabled=enabled)
    mu.mem_write(tool.MBURST_CAVE, c)
    mu.mem_write(tool.MBURST_STATE_ADDR + 0x18, bytes([who_mask]))
    mu.mem_write(tool.MBURST_STATE_ADDR + 0x1C, struct.pack("<I", ring_idx))

    # Mock stock target functions (FN_GET_UIFLASH also records received r0, r1 @ 0x20000200)
    uiflash_stub = (
        tool._ldr_pc16(tool.MBURST_FN_GET_UIFLASH, 2, tool.MBURST_FN_GET_UIFLASH + 10)
        + struct.pack("<HH", 0x6010, 0x6051)
        + struct.pack("<HH", 0x2000 | (stock_ret & 0xFF), 0x4770)
        + struct.pack("<I", 0x20000200)
    )
    mu.mem_write(tool.MBURST_FN_GET_UIFLASH, uiflash_stub)
    stub_ret = struct.pack("<HH", 0x2000 | (stock_ret & 0xFF), 0x4770)
    mu.mem_write(tool.MBURST_FN_EN_A_GATE, stub_ret)
    mu.mem_write(tool.MBURST_FN_FLASH_LV_CHK, stub_ret)
    mu.mem_write(tool.MBURST_FN_IS_FLASH_NEED, stub_ret)
    mu.mem_write(tool.MBURST_FN_PRE_ARM_HOOKED, stub_ret)

    lo, hi = timer_val & 0xFFFF, (timer_val >> 16) & 0xFFFF
    def _movt_r0(imm16):
        i = (imm16 >> 11) & 1
        imm4 = (imm16 >> 12) & 0xF
        imm3 = (imm16 >> 8) & 7
        imm8 = imm16 & 0xFF
        return struct.pack("<HH", 0xF2C0 | (i << 10) | imm4, (imm3 << 12) | imm8)
    mu.mem_write(tool.MBURST_FN_HW_TIMER, tool.movw_r0(lo) + _movt_r0(hi) + struct.pack("<H", 0x4770))

    mu.mem_write(tool.MBURST_FL_BASE + 0x233, bytes([rdy]))
    mu.mem_write(tool.MBURST_FL_BASE + 0x22B, bytes([mode]))
    mu.mem_write(tool.MBURST_FL_BASE + 0x232, bytes([arm_before]))
    mu.mem_write(tool.MBURST_FL_BASE + 0x231, bytes([0]))
    mu.mem_write(tool.MBURST_FL_BASE + 0x597, bytes([0]))
    mu.mem_write(tool.MBURST_DIAG_HNDL, struct.pack("<H", diag_h))
    mu.mem_write(tool.MBURST_FIRE_CFG + 0x18, struct.pack("<I", pulse))

    sentinels = {
        UC_ARM_REG_R4: 0x44444444, UC_ARM_REG_R5: 0x55555555,
        UC_ARM_REG_R6: 0x66666666, UC_ARM_REG_R7: 0x77777777,
        UC_ARM_REG_R8: 0x88888888, UC_ARM_REG_R9: 0x99999999,
        UC_ARM_REG_R10: 0xAAAAAAAA, UC_ARM_REG_R11: 0xBBBBBBBB,
    }
    for reg, val in sentinels.items():
        mu.reg_write(reg, val)
    mu.reg_write(UC_ARM_REG_R0, in_r0)
    mu.reg_write(UC_ARM_REG_R1, in_r1)
    mu.reg_write(UC_ARM_REG_R2, 0x22222222)
    mu.reg_write(UC_ARM_REG_R3, 0x33333333)
    mu.reg_write(UC_ARM_REG_SP, 0x20001800)
    STOP = 0x20000100
    mu.reg_write(UC_ARM_REG_LR, STOP | 1)
    mu.emu_start(entry | 1, STOP)

    for reg, val in sentinels.items():
        assert mu.reg_read(reg) == val, f"{name}: callee-saved reg clobbered!"
    assert mu.reg_read(UC_ARM_REG_SP) == 0x20001800, f"{name}: SP unbalanced!"

    st = mu.mem_read(tool.MBURST_STATE_ADDR, 0x80)
    return {
        "r0": mu.reg_read(UC_ARM_REG_R0),
        "arg_chk": struct.unpack("<II", mu.mem_read(0x20000200, 8)),
        "upper_hits": struct.unpack_from("<H", st, 4)[0],
        "blv_hits": struct.unpack_from("<H", st, 6)[0],
        "lv_hits": struct.unpack_from("<H", st, 8)[0],
        "cap_hits": struct.unpack_from("<H", st, 0x0A)[0],
        "skip_hits": struct.unpack_from("<H", st, 0x0C)[0],
        "seq_hits": struct.unpack_from("<H", st, 0x0E)[0],
        "arm_hits": struct.unpack_from("<I", st, 0x10)[0],
        "shot_count": struct.unpack_from("<I", st, 0x14)[0],
        "who_mask": st[0x18],
        "ring_idx": struct.unpack_from("<I", st, 0x1C)[0],
        "ts_arm": struct.unpack_from("<8I", st, 0x20),
        "ts_upper": struct.unpack_from("<8I", st, 0x40),
        "ts_skip": struct.unpack_from("<8I", st, 0x60),
        "arm_after": mu.mem_read(tool.MBURST_FL_BASE + 0x232, 1)[0],
        "done_after": mu.mem_read(tool.MBURST_FL_BASE + 0x231, 1)[0],
        "exif_after": mu.mem_read(tool.MBURST_FL_BASE + 0x597, 1)[0],
    }


r = run_mburst_case("cap_ready", mb_syms["m_capmode_uiflash"], in_r0=0x12, in_r1=0x08CC0DA0)
assert r["r0"] == 5 and r["cap_hits"] == 1
r = run_mburst_case("cap_ttl_passthrough", mb_syms["m_capmode_uiflash"], mode=0, stock_ret=6, in_r0=0x12, in_r1=0x08CC0DA0)
assert r["r0"] == 6 and r["cap_hits"] == 0 and r["arg_chk"] == (0x12, 0x08CC0DA0)
r = run_mburst_case("cap_off_passthrough", mb_syms["m_capmode_uiflash"], rdy=0, stock_ret=5, in_r0=0x12, in_r1=0x08CC0DA0)
assert r["r0"] == 5 and r["cap_hits"] == 0 and r["arg_chk"] == (0x12, 0x08CC0DA0)
r = run_mburst_case("cap_disabled_guard", mb_syms["m_capmode_uiflash"], enabled=0, stock_ret=6)
assert r["r0"] == 6 and r["cap_hits"] == 0
r = run_mburst_case("cap_bad_diag_guard", mb_syms["m_capmode_uiflash"], diag_h=0x0000, stock_ret=6)
assert r["r0"] == 6 and r["cap_hits"] == 0
r = run_mburst_case("cap_zero_pulse_guard", mb_syms["m_capmode_uiflash"], pulse=0, stock_ret=6)
assert r["r0"] == 6 and r["cap_hits"] == 0

r = run_mburst_case("blv_ready_unlock_mode2", mb_syms["m_burst_lv_gate"], stock_ret=1)
assert r["r0"] == 0 and r["blv_hits"] == 1
r = run_mburst_case("blv_ttl_passthrough", mb_syms["m_burst_lv_gate"], mode=0, stock_ret=1)
assert r["r0"] == 1 and r["blv_hits"] == 0
r = run_mburst_case("blv_off_passthrough", mb_syms["m_burst_lv_gate"], rdy=0, stock_ret=0)
assert r["r0"] == 0 and r["blv_hits"] == 0

r = run_mburst_case("upper_ready", mb_syms["m_upper_gate"], ring_idx=3, timer_val=0xAAAABBBB)
assert r["r0"] == 0 and r["upper_hits"] == 1 and r["ts_upper"][3] == 0xAAAABBBB
r = run_mburst_case("upper_off_passthrough", mb_syms["m_upper_gate"], rdy=0, stock_ret=0, ring_idx=4, timer_val=0x11223344)
assert r["r0"] == 0 and r["upper_hits"] == 0 and r["ts_upper"][4] == 0x11223344

r = run_mburst_case("lv_ready", mb_syms["m_lv_gate"], stock_ret=1)
assert r["r0"] == 0 and r["lv_hits"] == 1
r = run_mburst_case("lv_ttl_passthrough", mb_syms["m_lv_gate"], mode=0, stock_ret=1)
assert r["r0"] == 1 and r["lv_hits"] == 0

r = run_mburst_case("seq_ready", mb_syms["m_seq_skip"], ring_idx=2, timer_val=0x11112222)
assert r["r0"] == 0 and r["seq_hits"] == 1 and r["ts_skip"][2] == 0x11112222
r = run_mburst_case("seq_ttl_passthrough", mb_syms["m_seq_skip"], mode=0, stock_ret=1)
assert r["r0"] == 1 and r["seq_hits"] == 0

r = run_mburst_case("skip_ready_actorB", mb_syms["m_overlap_skip"], ring_idx=3, in_r0=1, timer_val=0xCCCCDDDD)
assert r["r0"] == 0 and r["skip_hits"] == 1 and r["ts_skip"][3] == 0xCCCCDDDD and r["who_mask"] == (1 << 3)
r = run_mburst_case("skip_off_actorA", mb_syms["m_overlap_skip"], rdy=0, stock_ret=0, ring_idx=3, who_mask=0xFF, in_r0=0, timer_val=0x55667788)
assert r["r0"] == 0 and r["skip_hits"] == 0 and r["ts_skip"][3] == 0x55667788 and r["who_mask"] == (0xFF & ~(1 << 3))

r = run_mburst_case("arm_ready_rearm", mb_syms["m_arm_hook"], ring_idx=3, arm_before=0, timer_val=0xEEEEFFFF)
assert (
    r["arm_hits"] == 1 and r["shot_count"] == 1
    and r["arm_after"] == 1 and r["done_after"] == 1 and r["exif_after"] == 1
    and r["ring_idx"] == 4 and r["ts_arm"][3] == 0xEEEEFFFF
)
r = run_mburst_case("arm_ttl_no_override", mb_syms["m_arm_hook"], mode=0, arm_before=0, ring_idx=3)
assert r["arm_hits"] == 0 and r["shot_count"] == 1 and r["arm_after"] == 0 and r["done_after"] == 0 and r["exif_after"] == 0 and r["ring_idx"] == 4
r = run_mburst_case("arm_off_no_override", mb_syms["m_arm_hook"], rdy=0, arm_before=0, ring_idx=3)
assert r["arm_hits"] == 0 and r["arm_after"] == 0 and r["exif_after"] == 0
print("  PASS all 20 MBURST v1.4 Unicorn cases (8 hooks, 5-guard pass-through, register/SP safety).")

print("\nALL OFFLINE VERIFICATIONS PASSED.")
