"""Panasonic Lumix DC-S5 (FW 2.9) TTL Flash Shutter-Lag Optimizer (Volatile RAM Patch).

Removes redundant TTL pre-flash latency on DC-S5 (MC801, FW 2.9):
  - Stock dual pre-flash (60 fps LCD):                                  ~165-185 ms (10-11 frames)
  - --mode stock-opt   (dual pre-flash + 120fps + no split):            ~80-95 ms   (100% stock AE)
  - --mode safe-single (single + -2EV drop + 120fps + no out=3 wait):   ~45-59 ms   (keeps -2EV headroom)
  - --mode adaptive    (ADAPTIVE v4.5: APEX R=Sv-Av-Dv dynamic micro-
                        preflash ~19-35 ms + bounce/distance guard +
                        out=6 intercept + auto dynamic -2EV ~40-67 ms)
  - --fps-mode MODE    (flash120 | always120 | eco120 | stock60;
                        flash120 = auto 120fps with flash ON / 60fps OFF)
  - --pf-power N       (override non-adaptive pf1 power via movw r0, #N)
  - --no-min-clamp     (bypass camera-side flash min_pwr clamp @ 0x864C9034)
  - --amb-thresh N     (adaptive mode bright-zone threshold, default 38000)
  - --bright-min N     (adaptive mode bright-zone count threshold, default 6)
  - --no-bounce-report (adaptive compat mode: ignore bounce bit & D, Dv=0)
  - --m-burst          (修复闪光灯M档连拍降速: MBURST v1.4, AF-S 3.55->~6.66fps,
                        AF-C stock-like speed; TTL/OFF 100% pass-through)

Coexists safely with the Live-View Preview patch (uses code caves 0x86378000..0x8637800F,
0x86378400..0x863784FF, 0x86378500..0x863786FF, and 0x86378700..0x863788FF, leaving
0x86370000..0x86377FFF and 0x86378100..0x863783FF completely untouched).

LCD + AF-C pre-shutter 120 fps uses pure 16-bit atomic data-table edits at
0x86FAF7F8 (table[0][0], slot 0x00) and 0x86FAF8E8 (table[0][12], slot 0x12):
zero hot-path code hooks, no torn instructions, and no slot-0x0F deadlock.

RAM-only (never touches Flash/EEPROM). Battery pull or `rollback` restores stock 100%.

Usage:
    python s5_ttl_fast.py status
    python s5_ttl_fast.py apply --mode adaptive --fps-mode flash120 [--m-burst] [--amb-thresh 38000 --bright-min 6]
    python s5_ttl_fast.py apply --mode adaptive --fps-mode always120 [--no-bounce-report]
    python s5_ttl_fast.py apply --mode safe-single --fps-mode flash120
    python s5_ttl_fast.py apply --mode stock-opt --fps-mode flash120
    python s5_ttl_fast.py apply --mode stock --fps-mode stock60 --m-burst
    python s5_ttl_fast.py mburst-on
    python s5_ttl_fast.py mburst-off
    python s5_ttl_fast.py rollback
    python s5_ttl_fast.py capture [timeout]
"""
import struct
import sys
import time
import s5svc

CAVE = 0x86378000
CAVE_SIZE = 0x100

# ADAPTIVE v4.3 dedicated 512B cave in verified zero region 0x86378500..0x863786FF
# (leaves 0x86370000..0x86377FFF for live preview, 0x86378000..0F for 16B STUB,
#  0x86378100..3FF untouched, 0x86378400..FF for FLASH120).
ADAPTIVE_CAVE = 0x86378500
ADAPTIVE_CAVE_SIZE = 0x200
ADAPTIVE_GET_PF = ADAPTIVE_CAVE + 0x000
ADAPTIVE_AE_READY = ADAPTIVE_CAVE + 0x008
ADAPTIVE_CHECK_STABLE = ADAPTIVE_CAVE + 0x00E
ADAPTIVE_OUT6_COMMIT = ADAPTIVE_CAVE + 0x054
ADAPTIVE_OUT6_ENTRY = ADAPTIVE_CAVE + 0x060
ADAPTIVE_DECIDE = ADAPTIVE_CAVE + 0x07C
ADAPTIVE_STATE = ADAPTIVE_CAVE + 0x1E0
FOCUS_DIST_ADDR = 0x08B46B54     # u32 live lens focus distance in mm (150=0.15m, 1005=1m, 0x7fffffff=inf; <50 or >=0x80000000 invalid)
EXT_FLASH_STRUCT_ADDR = 0x090C51E8  # [r4+0x40]; +0x24 bit0: 1=direct, 0=bounce (90deg tilt verified on iT32; 0x00=unsupported)
ADAPTIVE_OFF_PF_LOW = 0x18C
ADAPTIVE_OFF_PF_MID = 0x194
ADAPTIVE_OFF_PF_HIGH = 0x19C
ADAPTIVE_OFF_PF_FALLBACK = 0x1AE

# Standalone flash-detect auto-120fps cave (strictly inside verified zero region 0x86378400..0x863784FF)
FLASH120_CAVE = 0x86378400
FLASH120_CAVE_SIZE = 0x100
FLASH120_STATE = FLASH120_CAVE + 0xF0
# Cold-path (0 Hz when idle) settings packet builder @ 0x86805A04 (18B after 0x86805A4C used by live-preview,
# zero collision!). Replaced with 3-step staged 16-bit writes via 00e0 (b +4) so torn instructions are impossible!
FLASH120_HOOK_ADDR = 0x86805A5E       # orig: strb.w r0, [r4, #0x1a2] (84f8a201)
FLASH120_HOOK_ORIG = bytes.fromhex("84f8a201")
FLASH120_HOOK_STAGE = bytes.fromhex("00e0")  # b #0x86805a62 (atomically skips 2nd halfword while updating)
EXT_FLASH_DET_ADDR = 0x08CC1824       # ui_cmd (u16): 0x0106/0x010F/0x0105 (hi=1) when flash mounted & ON, 0x0004 (hi=0) when removed/OFF; updated BEFORE 0x86805A5E & immune to Fn2 preview!
REQ_SLOTS_ADDR = 0x08AABA48           # req[20]; req[0]=2 lets native 60Hz arbitrator (0x866648C6) re-apply TBL0!
LIVE_FPS_ADDR = 0x08B44240            # live_fps (u32): 60 or 120

# MBURST v1.4 dedicated 512B cave in verified zero region 0x86378700..0x863788FF
# (修复闪光灯M档连拍降速: AF-S mechanical H-burst 3.55fps -> ~6.66fps, AF-C stock-like speed;
#  5-condition is_m_ready() guard ensures TTL/flash-OFF 100% pass-through to stock).
MBURST_CAVE = 0x86378700
MBURST_CAVE_SIZE = 0x200
MBURST_STATE_ADDR = 0x86378880
MBURST_MAGIC_EN = 0x4D420401          # 'MB' v1.4, bit0 = enabled
MBURST_FL_BASE = 0x08B441EC           # +0x22B=FLASH_MODE (3=M), +0x231=done, +0x232=ARM_MAIN_FLASH, +0x233=RDY, +0x597=EXIF
MBURST_DIAG_HNDL = 0x08C9AA98         # u16 == 0x000C when external flash handle valid
MBURST_FIRE_CFG = 0x090C4B54          # +0x18 (0x090C4B6C) u32 != 0 when M-mode fire pulse configured
MBURST_CAP_MODE_ADDR = 0x08CD0940     # u32 CAP_MODE (0x0200 mechanical H-burst, 0x0100 single)
MBURST_LV_MODE_ADDR = 0x08AB1860      # [0x08AB1834 + 0x2C]: 2 = No-LV H-burst (~7fps), 1 = LV 5fps burst
MBURST_FN_GET_UIFLASH = 0x86844256
MBURST_FN_EN_A_GATE = 0x866B1816
MBURST_FN_FLASH_LV_CHK = 0x86514008
MBURST_FN_IS_FLASH_NEED = 0x86734A10
MBURST_FN_PRE_ARM_HOOKED = 0x867708C6
MBURST_FN_HW_TIMER = 0x866C19E2

MBURST_HOOK_SPECS = [
    (0x86819028, bytes.fromhex("2bf015f9"), "m_capmode_uiflash", "M档连拍: 保持 AF-C 连拍模式不降级为单拍"),
    (0x866A29B4, bytes.fromhex("a1f14ffc"), "m_capmode_uiflash", "M档连拍: 跳过连拍启动闪光限速设置"),
    (0x866A28F0, bytes.fromhex("0ef091ff"), "m_upper_gate",      "M档连拍: 放行上层 cmd 0x39 重叠派发"),
    (0x867207F4, bytes.fromhex("f3f508fc"), "m_burst_lv_gate",   "M档连拍: 解锁 AF-S 无LV高速连拍 (mode=2)"),
    (0x86720C46, bytes.fromhex("13f0e3fe"), "m_lv_gate",         "M档连拍: 跳过 ARB_STATE==0 LV重建死等"),
    (0x867363DE, bytes.fromhex("fef717fb"), "m_overlap_skip",    "M档连拍: 跳过重叠帧 State 8 TTL 预闪"),
    (0x866D1B92, bytes.fromhex("62f03dff"), "m_seq_skip",        "M档连拍: 跳过首张/AF-C State 8 TTL 预闪"),
    (0x86710F66, bytes.fromhex("5ff0aefc"), "m_arm_hook",        "M档连拍: 帧帧重臂 X-sync 主闪与 EXIF"),
]
MBURST_LEGACY_HOOKS_STOCK = {
    0x86721658: bytes.fromhex("13f0daf9"),  # legacy v1.2 site (must remain stock)
}

PF1_BUF_ADDR = 0x090C2ADC
PF2_BUF_ADDR = 0x090C2D32
SENSOR_MODE_ADDR = 0x08AAC218    # +0=mode_req (u32), +4=mode_act (u32)
SL_AE_BASE_ADDR = 0x08B44272     # +0=sl_tv, +8=sl_av, +0x36=sl_sv
ACT_AE_BASE_ADDR = 0x08B44746    # SL + 0x4d4: +0=act_av, +4=act_tv, +6=act_sv
LIVE_ACT_SV_ADDR = 0x08B4474C    # SL + 0x4da = ACT + 6

DEFAULT_AMB_THRESH = 38000
DEFAULT_BRIGHT_MIN = 6
DEFAULT_ADAPTIVE_PF_LOW = 271
DEFAULT_ADAPTIVE_PF_MID = 192
DEFAULT_ADAPTIVE_PF_HIGH = 135
DEFAULT_ADAPTIVE_PF_FALLBACK = 280
VALID_FPS_MODES = ("flash120", "always120", "eco120", "stock60")

# table[0][0] @ 0x86FAF7F8 (slot 0x00: LCD LiveView) & table[0][12] @ 0x86FAF8E8 (slot 0x12: AF/pre-shutter readout)
TBL0_ADDR = 0x86FAF7F8
TBL18_ADDR = 0x86FAF8E8
TBL0_PROFILES = {
    "STOCK":  (0, 0,  60, 0x08AAC02B),  # mode[0], 60 fps
    "EVF120": (0, 2, 120, 0x08AAC04C),  # mode[2], 120 fps full LiveView quality (verified on LCD!)
    "DFD120": (1, 5, 120, 0x08AAC0D0),  # mode[5], 120 fps DFD AF mode
}
TBL18_PROFILES = {
    "STOCK":  (0, 0,  60, 0x08AAC1D8),  # mode[0], 60 fps (stock AF/pre-shutter readout)
    "EVF120": (0, 2, 120, 0x08AAC04C),  # mode[2], 120 fps full LiveView quality (keeps 120fps during AF->TTL!)
    "DFD120": (1, 5, 120, 0x08AAC0D0),  # mode[5], 120 fps DFD AF mode
}


def _thumb_branch(src, dst, link=False):
    delta = dst - (src + 4)
    if not (-0x1000000 <= delta <= 0xFFFFFE) or (delta & 1):
        raise ValueError(f"Branch out of range/unaligned: {src:#x} -> {dst:#x} (delta={delta:#x})")
    sign = (delta >> 24) & 1
    i1 = (delta >> 23) & 1
    i2 = (delta >> 22) & 1
    imm10 = (delta >> 12) & 0x3FF
    imm11 = (delta >> 1) & 0x7FF
    j1 = ((i1 ^ 1) & 1) ^ sign
    j2 = ((i2 ^ 1) & 1) ^ sign
    base2 = 0xD000 if link else 0x9000
    return struct.pack(
        "<HH",
        0xF000 | (sign << 10) | imm10,
        base2 | (j1 << 13) | (j2 << 11) | imm11,
    )


def bw(src, dst):
    return _thumb_branch(src, dst, link=False)


def bl(src, dst):
    return _thumb_branch(src, dst, link=True)


def movw(rd, imm):
    if not (0 <= rd <= 12) or not (0 <= imm <= 0xFFFF):
        raise ValueError(f"movw out of range: r{rd}, #{imm}")
    imm4 = (imm >> 12) & 0xF
    i = (imm >> 11) & 1
    imm3 = (imm >> 8) & 0x7
    imm8 = imm & 0xFF
    hw1 = 0xF240 | (i << 10) | imm4
    hw2 = (imm3 << 12) | (rd << 8) | imm8
    return struct.pack("<HH", hw1, hw2)


def movw_r0(imm):
    return movw(0, imm)


def decode_movw_r0(raw4):
    if len(raw4) != 4:
        return None
    hw1, hw2 = struct.unpack("<HH", raw4)
    if (hw1 & 0xFBF0) != 0xF240 or (hw2 & 0x8F00) != 0x0000:
        return None
    imm4 = hw1 & 0xF
    i = (hw1 >> 10) & 1
    imm3 = (hw2 >> 12) & 0x7
    imm8 = hw2 & 0xFF
    return (imm4 << 12) | (i << 11) | (imm3 << 8) | imm8


def _ldr_pc16(pc, rt, target):
    base = (pc + 4) & ~3
    diff = target - base
    if diff < 0 or (diff & 3) or diff > 1020:
        raise ValueError(f"ldr_pc16 out of range: pc={pc:#x} target={target:#x}")
    return struct.pack("<H", 0x4800 | (rt << 8) | (diff >> 2))


def _cbz16(pc, rn, target, nonzero=False):
    diff = target - (pc + 4)
    if diff < 0 or (diff & 1) or diff > 126:
        raise ValueError(f"cbz16 out of range: pc={pc:#x} target={target:#x}")
    i = (diff >> 6) & 1
    imm5 = (diff >> 1) & 0x1F
    op = 0xB900 if nonzero else 0xB100
    return struct.pack("<H", op | (i << 9) | (imm5 << 3) | rn)


def _bcond16(pc, cond, target):
    diff = target - (pc + 4)
    if diff < -256 or diff > 254 or (diff & 1):
        raise ValueError(f"bcond16 out of range: pc={pc:#x} target={target:#x}")
    return struct.pack("<H", 0xD000 | (cond << 8) | ((diff >> 1) & 0xFF))


def _b16(pc, target):
    diff = target - (pc + 4)
    if diff < -2048 or diff > 2046 or (diff & 1):
        raise ValueError(f"b16 out of range: pc={pc:#x} target={target:#x}")
    return struct.pack("<H", 0xE000 | ((diff >> 1) & 0x7FF))


# 16-byte Thumb-2 stub at 0x86378000:
# Restores sl=0x08AB1078, r5=0x090C2F88, r7=1 and jumps directly from sub=3 -> out=3 (0x864C984E)
STUB = (
    bytes.fromhex("aa46024d0127")
    + bw(CAVE + 6, 0x864C984E)
    + bytes.fromhex("00bf")
    + struct.pack("<I", 0x090C2F88)
)


def build_adaptive_cave(
    amb_thresh=DEFAULT_AMB_THRESH,
    bright_min=DEFAULT_BRIGHT_MIN,
    pf_low=DEFAULT_ADAPTIVE_PF_LOW,
    pf_mid=DEFAULT_ADAPTIVE_PF_MID,
    pf_high=DEFAULT_ADAPTIVE_PF_HIGH,
    pf_fallback=DEFAULT_ADAPTIVE_PF_FALLBACK,
    bounce_report=True,
):
    """Build 512-byte Thumb-2 code cave at 0x86378500..0x863786FF for ADAPTIVE v4.5 TTL metering.

    Upgrades in v4.5 (over v4.4):
      - Invalid focus distance filter: signed `dist_mm < 50` (catches 0, 1..49mm bogus codes, AND
        0x80000000..0xFFFFFFFF invalid sentinels such as -1) is zeroed -> last_dist_mm=0, Dv=0.
        Valid infinity (0x7FFFFFFF) remains >= 8000 -> Dv=+1024.
      - Configurable `bounce_report` flag in ADAPTIVE_STATE[+0x1d] (1=flash reports bounce head via
        [ext+0x24] bit0; 0=flash does not report bounce / wireless trigger -> ignores [ext+0x24] & D,
        locks Dv=0, last_bounce=2, using pure Sv-Av + 144z + dynamic -2EV fallback).
      - Null/zero guard on [ext+0x24] == 0 so unpopulated flash bytes never trigger false bounce!

    Layout (0x86378500..0x863786FF, 512B):
      0x000..0x007 ( 8B): adaptive_get_pf_pwr() -> r0 = state.pf_pwr
      0x008..0x053 (76B): adaptive_ae_ready(r0=ae_obj, r1) + check_hw_stable(r0=ae_obj) @ +0x00E
      0x054..0x05F (12B): adaptive_out6_commit(r0=ae_obj, r1) @ 0x864C9346
      0x060..0x07B (28B): adaptive_out6_entry() @ 0x864C923E (calls 0x8671F7D6 + decide_core, defers -2EV)
      0x07C..0x093 (24B): adaptive_decide(r0=ae_obj, r1) @ 0x864C9254 (calls decide_core + optional -2EV)
      0x094..0x1CF      : adaptive_decide_core(r4=ctx) -> r0=pf_pwr, r1=skip_ae
      0x1D0..0x1DF (16B): shared literals {SENSOR_MODE_ADDR, SL_AE_BASE_ADDR, ADAPTIVE_STATE, FOCUS_DIST_ADDR}
      0x1E0..0x1FF (32B): ADAPTIVE_STATE (<HBBHBBhHIhhIHhBBH):
                          pf_pwr, skip_ae, tier, last_amb_max, last_bright, bright_min,
                          last_live_sv, amb_thresh, hit_count, last_act_av, last_eff_R, out6_hits,
                          last_dist_mm, last_dv, last_bounce (0=dir,1=bnc,2=compat), bounce_report (0/1), rsv
    """
    if not (0 <= amb_thresh <= 0xFFFF):
        raise ValueError(f"amb_thresh must be 0..65535 (got {amb_thresh})")
    if not (1 <= bright_min <= 144):
        raise ValueError(f"bright_min must be 1..144 (got {bright_min})")
    if not (1 <= pf_low <= 4095):
        raise ValueError(f"pf_low must be 1..4095 (got {pf_low})")
    if not (1 <= pf_mid <= 255):
        raise ValueError(f"pf_mid must be 1..255 (got {pf_mid})")
    if not (1 <= pf_high <= 255):
        raise ValueError(f"pf_high must be 1..255 (got {pf_high})")
    if not (1 <= pf_fallback <= 4095):
        raise ValueError(f"pf_fallback must be 1..4095 (got {pf_fallback})")

    base = ADAPTIVE_CAVE
    buf = bytearray(ADAPTIVE_CAVE_SIZE)

    LIT_SENS = base + 0x1D0
    LIT_SL = base + 0x1D4
    LIT_STATE = base + 0x1D8

    # --- 1) adaptive_get_pf_pwr @ +0x000 (6B + 2B pad = 8B) ---
    g = bytearray()
    g += _ldr_pc16(base + 0x000, 0, LIT_STATE)        # ldr r0, =ADAPTIVE_STATE
    g += bytes.fromhex("0088")                        # ldrh r0, [r0, #0]
    g += bytes.fromhex("7047")                        # bx lr
    g += bytes.fromhex("00bf")                        # nop (align +0x008)
    assert len(g) == 8
    buf[0x000:0x008] = g

    # --- 2) adaptive_ae_ready + check_hw_stable @ +0x008 (74B + 2B pad = 76B, 0x008..0x053) ---
    # Preserves r0, r1 when tail-calling 0x866F6A4E (skip_ae == 0).
    # Entry @ +0x00E (check_hw_stable): r0=ae_obj, clobbers r0-r3, returns 1 (stable) or 0 (transient).
    ae_off = 0x008
    a = bytearray()
    a += _ldr_pc16(base + ae_off + len(a), 2, LIT_STATE)      # +0x008: ldr r2, =ADAPTIVE_STATE
    a += bytes.fromhex("9378")                                # +0x00a: ldrb r3, [r2, #2] (skip_ae)
    a += _cbz16(base + ae_off + len(a), 3, base + 0x04E)      # +0x00c: cbz r3, tail_stock (0x04e)
    # --- check_hw_stable @ +0x00E ---
    assert ae_off + len(a) == 0x00E
    # Gate 0: sensor_mode settled (mode_req == mode_act @ 0x08AAC218)
    a += _ldr_pc16(base + ae_off + len(a), 2, LIT_SENS)       # +0x00e: ldr r2, =SENSOR_MODE_ADDR
    a += bytes.fromhex("1168")                                # +0x010: ldr r1, [r2, #0]
    a += bytes.fromhex("5368")                                # +0x012: ldr r3, [r2, #4]
    a += bytes.fromhex("9942")                                # +0x014: cmp r1, r3
    a += _bcond16(base + ae_off + len(a), 1, base + 0x04A)    # +0x016: bne ret_zero (0x04a)
    # Gate 1: AE hardware live & unblanked: ae_obj[+0xb7c]==1 && ae_obj[+0xb7e]==0
    a += bytes.fromhex("d0f87c1b")                            # +0x018: ldr.w r1, [r0, #0xb7c]
    a += bytes.fromhex("21f47f41")                            # +0x01c: bic.w r1, r1, #0xff00
    a += bytes.fromhex("0129")                                # +0x020: cmp r1, #1
    a += _bcond16(base + ae_off + len(a), 1, base + 0x04A)    # +0x022: bne ret_zero (0x04a)
    # Gate 2: CMOS exposure settled within +-32 (1/8 EV) on tv & sv
    a += _ldr_pc16(base + ae_off + len(a), 2, LIT_SL)         # +0x024: ldr r2, =SL_AE_BASE_ADDR
    a += bytes.fromhex("02f2d443")                            # +0x026: addw r3, r2, #0x4d4 (ACT_AE_BASE_ADDR)
    # Check tv: sl_tv=[r2,#0], act_tv=[r3,#4]
    a += bytes.fromhex("1088")                                # +0x02a: ldrh r0, [r2, #0]
    a += bytes.fromhex("9988")                                # +0x02c: ldrh r1, [r3, #4]
    a += bytes.fromhex("401a")                                # +0x02e: subs r0, r0, r1
    a += bytes.fromhex("2030")                                # +0x030: adds r0, #32
    a += bytes.fromhex("80b2")                                # +0x032: uxth r0, r0
    a += bytes.fromhex("4028")                                # +0x034: cmp r0, #64
    a += _bcond16(base + ae_off + len(a), 8, base + 0x04A)    # +0x036: bhi ret_zero (0x04a)
    # Check sv: sl_sv=[r2,#0x36], act_sv=[r3,#6]
    a += bytes.fromhex("d08e")                                # +0x038: ldrh r0, [r2, #0x36]
    a += bytes.fromhex("d988")                                # +0x03a: ldrh r1, [r3, #6]
    a += bytes.fromhex("401a")                                # +0x03c: subs r0, r0, r1
    a += bytes.fromhex("2030")                                # +0x03e: adds r0, #32
    a += bytes.fromhex("80b2")                                # +0x040: uxth r0, r0
    a += bytes.fromhex("4028")                                # +0x042: cmp r0, #64
    a += _bcond16(base + ae_off + len(a), 8, base + 0x04A)    # +0x044: bhi ret_zero (0x04a)
    # ret_one @ +0x046:
    a += bytes.fromhex("0120")                                # +0x046: movs r0, #1
    a += bytes.fromhex("7047")                                # +0x048: bx lr
    # ret_zero @ +0x04A:
    assert ae_off + len(a) == 0x04A
    a += bytes.fromhex("0020")                                # +0x04a: movs r0, #0
    a += bytes.fromhex("7047")                                # +0x04c: bx lr
    # tail_stock @ +0x04E:
    assert ae_off + len(a) == 0x04E
    a += bw(base + 0x04E, 0x866F6A4E)                         # +0x04e: b.w 0x866F6A4E
    a += bytes.fromhex("00bf")                                # +0x052: nop (align +0x054)
    assert ae_off + len(a) == 0x054
    buf[0x008:0x054] = a

    # --- 3) adaptive_out6_commit @ +0x054 (12B, 0x054..0x05F) ---
    # Hooked at 0x864C9346 (replaces stock `bl 0x866F6B0E` after out=6 finishes).
    # Preserves r0=ae_obj, r1=*(0x08AB1108) when tail-calling 0x866F6B0E (skip_ae==0).
    oc = bytearray()
    oc += _ldr_pc16(base + 0x054, 2, LIT_STATE)               # +0x054: ldr r2, =ADAPTIVE_STATE
    oc += bytes.fromhex("9378")                               # +0x056: ldrb r3, [r2, #2] (skip_ae)
    oc += _cbz16(base + 0x058, 3, base + 0x05C)               # +0x058: cbz r3, tail_drop
    oc += bytes.fromhex("7047")                               # +0x05a: bx lr
    oc += bw(base + 0x05C, 0x866F6B0E)                        # +0x05c: b.w 0x866F6B0E
    assert len(oc) == 12
    buf[0x054:0x060] = oc

    # --- 4) adaptive_out6_entry @ +0x060 (28B, 0x060..0x07B) ---
    # Hooked at 0x864C923E (replaces stock `bl 0x8671F7D6` when out6_flag >= 1 on Frame 0).
    # Calls 0x8671F7D6 first, increments out6_hits, runs adaptive_decide_core, updates caller [sp,#0x84],
    # and returns (deferring any -2EV drop to adaptive_out6_commit @ 0x864C9346).
    CORE_OFF = 0x094
    oe = bytearray()
    oe += bytes.fromhex("efb5")                               # +0x060: push {r0,r1,r2,r3,r5,r6,r7,lr} (32B -> [sp,#0xa4]==caller[sp,#0x84])
    oe += bl(base + 0x062, 0x8671F7D6)                        # +0x062: bl 0x8671F7D6 (stock slow-shutter LV exit)
    oe += _ldr_pc16(base + 0x066, 5, LIT_STATE)               # +0x066: ldr r5, =ADAPTIVE_STATE
    oe += bytes.fromhex("6a69")                               # +0x068: ldr r2, [r5, #0x14] (out6_hits)
    oe += bytes.fromhex("0132")                               # +0x06a: adds r2, #1
    oe += bytes.fromhex("6a61")                               # +0x06c: str r2, [r5, #0x14]
    oe += bl(base + 0x06E, base + CORE_OFF)                   # +0x06e: bl adaptive_decide_core -> r0=pf_pwr, r1=skip_ae
    oe += bytes.fromhex("2990")                               # +0x072: str r0, [sp, #0xa4] (update Frame 0 TX_CMD02 slot!)
    oe += bytes.fromhex("efbd")                               # +0x074: pop {r0,r1,r2,r3,r5,r6,r7,pc}
    oe += bytes.fromhex("00bf00bf00bf")                       # +0x076..0x07B: pad to +0x07C
    assert len(oe) == 0x1C
    buf[0x060:0x07C] = oe

    # --- 5) adaptive_decide @ +0x07C (24B, 0x07C..0x093) ---
    # Hooked at 0x864C9254 (normal Frame 0 path when out6_flag == 0).
    # Runs adaptive_decide_core, updates caller [sp,#0x84], and tail-calls 0x866F6B0E if skip_ae==0.
    dn = bytearray()
    dn += bytes.fromhex("efb5")                               # +0x07c: push {r0,r1,r2,r3,r5,r6,r7,lr} (32B)
    dn += bl(base + 0x07E, base + CORE_OFF)                   # +0x07e: bl adaptive_decide_core -> r0=pf_pwr, r1=skip_ae
    dn += bytes.fromhex("2990")                               # +0x082: str r0, [sp, #0xa4]
    dn += _cbz16(base + 0x084, 1, base + 0x088)               # +0x084: cbz r1, do_drop (skip_ae==0)
    dn += bytes.fromhex("efbd")                               # +0x086: pop {r0,r1,r2,r3,r5,r6,r7,pc}
    # do_drop @ +0x088:
    dn += bytes.fromhex("bde8ef40")                           # +0x088: pop.w {r0,r1,r2,r3,r5,r6,r7,lr}
    dn += bw(base + 0x08C, 0x866F6B0E)                        # +0x08c: b.w 0x866F6B0E
    dn += bytes.fromhex("00bf00bf")                           # +0x090..0x093: pad to +0x094
    assert len(dn) == 0x18
    buf[0x07C:0x094] = dn

    # --- 6) adaptive_decide_core @ +0x094 (ADAPTIVE v4.4) ---
    # Input: r4=ctx ([r4+0]=ae_obj, [r4+0x0c]=&ae_144_ptr, [r4+0x40]=ext_flash_struct).
    # Output: r0=pf_pwr, r1=skip_ae (0 or 1). Preserves r4, r8, r9; clobbers r0-r3, r5-r7.
    #
    # Physics (APEX 256/EV, identical to Canon E-TTL II / Nikon i-TTL / Sony ADI):
    #   - Reads live lens focus distance D (mm) @ 0x08B46B54 & flash head bounce flag ([ext+0x24] & 1 == 0)
    #   - Computes Dv = 512 * log2(D / 1024mm) via single-cycle Thumb-2 CLZ + UBFX (0=1m, -512=0.5m, +512=2m)
    #     * Bounce head tilted (bit0==0) -> Dv = +512 (+2 EV bounce loss baseline, ignores direct D)
    #     * No-distance manual lens (D==0) -> Dv = 0 (1m neutral baseline)
    #     * Far / Infinity (D >= 8000mm) -> Dv = +1024 (+4 EV cap)
    #   - Computes flash saturation risk R = act_sv - act_av - Dv
    #   - Stage 1 (-2EV fallback checks):
    #       tier=0 (BRIGHT):   bright_cnt >= bright_min (or null 144z ptr)
    #       tier=4 (UNSTABLE): check_hw_stable(ae_obj) == 0
    #       tier=5 (CLOSE/HOT): R + (256 if amb_max >= 30000 else 0) >= +384 (+1.5 EV ceiling guard)
    #   - Stage 2A (FAST path, skip_ae=1): R >= 0 -> pf_high(135), -384 <= R < 0 -> pf_mid(192), R < -384 -> pf_low(271)
    #   - Stage 2B (FALLBACK path, skip_ae=0, stock -2EV opens aperture wide open):
    #       Uses R_fb = act_sv - Dv:
    #         R_fb >= 768 -> pf_high(135, -4.25 EV total headroom!)
    #         384 <= R_fb < 768 -> pf_mid(192, -3.0 EV total headroom!)
    #         R_fb < 384 -> pf_fallback(280, stock -2.0 EV)
    LIT_DIST = base + 0x1DC
    d = bytearray()
    d += bytes.fromhex("2de90043")                            # push.w {r8, r9, lr}
    d += _ldr_pc16(base + CORE_OFF + len(d), 5, LIT_STATE)    # ldr r5, =ADAPTIVE_STATE
    d += bytes.fromhex("ea68")                                # ldr r2, [r5, #0x0c] (hit_count)
    d += bytes.fromhex("0132")                                # adds r2, #1
    d += bytes.fromhex("ea60")                                # str r2, [r5, #0x0c]
    d += bytes.fromhex("6989")                                # ldrh r1, [r5, #0x0a] (amb_thresh)
    d += bytes.fromhex("9027")                                # movs r7, #144 (default bright_cnt if null)
    d += bytes.fromhex("0022")                                # movs r2, #0 (default amb_max=0 if null)
    d += bytes.fromhex("e368")                                # ldr r3, [r4, #0x0c]
    off_cbz1 = len(d); d += b"\x00\x00"                       # cbz r3, null_ptr
    d += bytes.fromhex("1b68")                                # ldr r3, [r3, #0]
    off_cbz2 = len(d); d += b"\x00\x00"                       # cbz r3, null_ptr
    d += bytes.fromhex("0027")                                # movs r7, #0 (bright_cnt)
    d += bytes.fromhex("9026")                                # movs r6, #144
    off_loop = len(d)
    d += bytes.fromhex("53f8040b")                            # ldr r0, [r3], #4
    d += bytes.fromhex("9042")                                # cmp r0, r2
    d += bytes.fromhex("88bf")                                # it hi
    d += bytes.fromhex("0246")                                # movhi r2, r0
    d += bytes.fromhex("8842")                                # cmp r0, r1
    d += bytes.fromhex("28bf")                                # it hs
    d += bytes.fromhex("0137")                                # addhs r7, #1
    d += bytes.fromhex("013e")                                # subs r6, #1
    d += _bcond16(base + CORE_OFF + len(d), 1, base + CORE_OFF + off_loop)  # bne loop
    off_null = len(d)
    d[off_cbz1 : off_cbz1 + 2] = _cbz16(base + CORE_OFF + off_cbz1, 3, base + CORE_OFF + off_null)
    d[off_cbz2 : off_cbz2 + 2] = _cbz16(base + CORE_OFF + off_cbz2, 3, base + CORE_OFF + off_null)

    # Clamp amb_max to 0xFFFF, store to [r5, #4] and keep in r8
    d += movw(0, 0xFFFF)                                      # movw r0, #0xffff
    d += bytes.fromhex("8242")                                # cmp r2, r0
    d += bytes.fromhex("88bf")                                # it hi
    d += bytes.fromhex("0246")                                # movhi r2, r0
    d += bytes.fromhex("aa80")                                # strh r2, [r5, #4] (last_amb_max)
    d += bytes.fromhex("9046")                                # mov r8, r2 (keep amb_max in r8)
    d += bytes.fromhex("af71")                                # strb r7, [r5, #6] (last_bright)

    # Read lens focus distance (mm) @ 0x08B46B54 -> r0.
    # Filter unsupported / erroneous distances: signed r0 < 50 catches 0 (unchipped/manual lens),
    # 1..49mm (physically impossible / bogus code), AND 0x80000000..0xFFFFFFFF (invalid sentinel / -1),
    # while keeping valid 50mm..0x7FFFFFFF (including inf = 0x7FFFFFFF) intact!
    d += _ldr_pc16(base + CORE_OFF + len(d), 3, LIT_DIST)     # ldr r3, =FOCUS_DIST_ADDR
    d += bytes.fromhex("1868")                                # ldr r0, [r3, #0] (u32 dist_mm)
    d += bytes.fromhex("3228")                                # cmp r0, #50 (signed < 50 -> invalid!)
    d += bytes.fromhex("b8bf")                                # it lt
    d += bytes.fromhex("0020")                                # movlt r0, #0
    d += bytes.fromhex("0246")                                # mov r2, r0
    d += movw(1, 0xFFFF)                                      # movw r1, #0xffff
    d += bytes.fromhex("8a42")                                # cmp r2, r1
    d += bytes.fromhex("88bf")                                # it hi
    d += bytes.fromhex("0a46")                                # movhi r2, r1
    d += bytes.fromhex("2a83")                                # strh r2, [r5, #0x18] (last_dist_mm: 0=N/A, 0xFFFF=inf)

    # Check configurable bounce_report flag @ ADAPTIVE_STATE[+0x1d] (1=supports bounce report, 0=compat Dv=0)
    d += bytes.fromhex("697f")                                # ldrb r1, [r5, #0x1d] (bounce_report)
    off_cbnz_br = len(d); d += b"\x00\x00"                    # cbnz r1, check_bounce_hw
    # Compat path (flash does NOT report bounce / off-camera trigger): last_bounce=2, Dv=0 (pure Sv-Av)
    d += bytes.fromhex("0223")                                # movs r3, #2 (compat/no-bounce-report)
    d += bytes.fromhex("0022")                                # movs r2, #0 (Dv = 0 neutral 1m baseline)
    off_b_dv_compat = len(d); d += b"\x00\x00"                # b dv_done

    # Bounce-report enabled path: check [r4 + 0x40] + 0x24 bit0 (1=direct, 0=bounce; 0x00 byte=invalid -> direct)
    off_chk_bnc = len(d)
    d[off_cbnz_br : off_cbnz_br + 2] = _cbz16(base + CORE_OFF + off_cbnz_br, 1, base + CORE_OFF + off_chk_bnc, nonzero=True)
    d += bytes.fromhex("0023")                                # movs r3, #0 (bounce=0: DIRECT)
    d += bytes.fromhex("216c")                                # ldr r1, [r4, #0x40] (ext_flash)
    off_cbz_ext = len(d); d += b"\x00\x00"                    # cbz r1, calc_direct_dv
    d += bytes.fromhex("91f82410")                            # ldrb.w r1, [r1, #0x24]
    off_cbz_b24 = len(d); d += b"\x00\x00"                    # cbz r1, calc_direct_dv (0x00=unpopulated -> never false bounce!)
    d += bytes.fromhex("c907")                                # lsls r1, r1, #31 (bit0 -> N)
    off_bmi_direct = len(d); d += b"\x00\x00"                 # bmi calc_direct_dv (bit0==1 -> direct!)
    # Bounce path: bounce=1, Dv = +512 (+2 EV)
    d += bytes.fromhex("0123")                                # movs r3, #1 (bounce=1)
    d += movw(2, 512)                                         # movw r2, #512 (Dv = +2 EV)
    off_b_dv_done1 = len(d); d += b"\x00\x00"                 # b dv_done

    # Direct path: convert dist_mm (r0) to APEX Dv (r2)
    off_direct = len(d)
    d[off_cbz_ext : off_cbz_ext + 2] = _cbz16(base + CORE_OFF + off_cbz_ext, 1, base + CORE_OFF + off_direct)
    d[off_cbz_b24 : off_cbz_b24 + 2] = _cbz16(base + CORE_OFF + off_cbz_b24, 1, base + CORE_OFF + off_direct)
    d[off_bmi_direct : off_bmi_direct + 2] = _bcond16(base + CORE_OFF + off_bmi_direct, 4, base + CORE_OFF + off_direct)
    d += bytes.fromhex("0022")                                # movs r2, #0 (default Dv=0 if dist==0/invalid)
    off_cbz_d0 = len(d); d += b"\x00\x00"                     # cbz r0, dv_done (manual/unchipped/invalid lens)
    d += movw(1, 8000)                                        # movw r1, #8000 (8m cap)
    d += bytes.fromhex("8842")                                # cmp r0, r1
    off_blo_clz = len(d); d += b"\x00\x00"                    # blo do_clz
    d += movw(2, 1024)                                        # movw r2, #1024 (+4 EV cap for >=8m / inf)
    off_b_dv_done2 = len(d); d += b"\x00\x00"                 # b dv_done

    off_clz = len(d)
    d[off_blo_clz : off_blo_clz + 2] = _bcond16(base + CORE_OFF + off_blo_clz, 3, base + CORE_OFF + off_clz)
    d += bytes.fromhex("9628")                                # cmp r0, #150
    d += bytes.fromhex("38bf")                                # it lo
    d += bytes.fromhex("9620")                                # movlo r0, #150
    d += bytes.fromhex("b0fa80f1")                            # clz r1, r0 (z = clz(dist_mm))
    d += bytes.fromhex("8840")                                # lsls r0, r0, r1 (normalize MSB to bit31)
    d += bytes.fromhex("c0f38850")                            # ubfx r0, r0, #22, #9 (9-bit mantissa 0..511)
    d += bytes.fromhex("c1f11501")                            # rsb.w r1, r1, #21 (k - 10 = 21 - z)
    d += bytes.fromhex("00eb4122")                            # add.w r2, r0, r1, lsl #9 (Dv = ((21-z)<<9)+frac)

    off_dv_done = len(d)
    d[off_b_dv_compat : off_b_dv_compat + 2] = _b16(base + CORE_OFF + off_b_dv_compat, base + CORE_OFF + off_dv_done)
    d[off_b_dv_done1 : off_b_dv_done1 + 2] = _b16(base + CORE_OFF + off_b_dv_done1, base + CORE_OFF + off_dv_done)
    d[off_cbz_d0 : off_cbz_d0 + 2] = _cbz16(base + CORE_OFF + off_cbz_d0, 0, base + CORE_OFF + off_dv_done)
    d[off_b_dv_done2 : off_b_dv_done2 + 2] = _b16(base + CORE_OFF + off_b_dv_done2, base + CORE_OFF + off_dv_done)
    d += bytes.fromhex("2b77")                                # strb r3, [r5, #0x1c] (last_bounce: 0=dir,1=bnc,2=compat)
    d += bytes.fromhex("6a83")                                # strh r2, [r5, #0x1a] (last_dv)

    # Read ACT_AE: act_av=[ACT,#0], act_sv=[ACT,#6]; R = act_sv - act_av - Dv; R_fb = act_sv - Dv
    d += _ldr_pc16(base + CORE_OFF + len(d), 3, LIT_SL)       # ldr r3, =SL_AE_BASE_ADDR
    d += bytes.fromhex("03f2d443")                            # addw r3, r3, #0x4d4 (ACT_AE_BASE_ADDR)
    d += bytes.fromhex("1888")                                # ldrh r0, [r3, #0] (act_av)
    d += bytes.fromhex("d988")                                # ldrh r1, [r3, #6] (act_sv)
    d += bytes.fromhex("2981")                                # strh r1, [r5, #8] (last_live_sv)
    d += bytes.fromhex("2882")                                # strh r0, [r5, #0x10] (last_act_av)
    d += bytes.fromhex("09b2")                                # sxth r1, r1 (sign-extend act_sv)
    d += bytes.fromhex("00b2")                                # sxth r0, r0 (sign-extend act_av)
    d += bytes.fromhex("12b2")                                # sxth r2, r2 (sign-extend Dv)
    d += bytes.fromhex("891a")                                # subs r1, r1, r2 (r1 = R_fb = act_sv - Dv)
    d += bytes.fromhex("8946")                                # mov r9, r1 (save R_fb in r9 across check_hw_stable!)
    d += bytes.fromhex("0e1a")                                # subs r6, r1, r0 (r6 = R = act_sv - act_av - Dv)
    d += bytes.fromhex("6e82")                                # strh r6, [r5, #0x12] (last_eff_R)

    # Check 1: bright_cnt >= bright_min -> fallback tier=0 (BRIGHT)
    d += bytes.fromhex("0021")                                # movs r1, #0 (tier=0)
    d += bytes.fromhex("e879")                                # ldrb r0, [r5, #7] (bright_min)
    d += bytes.fromhex("8742")                                # cmp r7, r0
    off_bhs_fb = len(d); d += b"\x00\x00"                     # bhs do_fallback

    # Check 2: check_hw_stable(r0=[r4,#0]=ae_obj) == 0 -> fallback tier=4 (UNSTABLE)
    d += bytes.fromhex("2068")                                # ldr r0, [r4, #0] (ae_obj)
    d += bl(base + CORE_OFF + len(d), ADAPTIVE_CHECK_STABLE)  # bl check_hw_stable
    d += bytes.fromhex("0421")                                # movs r1, #4 (tier=4)
    off_cbz_fb = len(d); d += b"\x00\x00"                     # cbz r0, do_fallback

    # Check 3: Saturation ceiling guard -> fallback tier=5 (CLOSE/HOT)
    # R_eff = R + (256 if amb_max >= 30000 else 0); if R_eff >= +384 -> -2EV fallback!
    d += bytes.fromhex("3046")                                # mov r0, r6 (R)
    d += movw(3, 30000)                                       # movw r3, #30000
    d += bytes.fromhex("9845")                                # cmp r8, r3 (amb_max >= 30000?)
    d += bytes.fromhex("28bf")                                # it hs
    d += bytes.fromhex("00f58070")                            # addhs.w r0, r0, #256 (+1 EV headroom penalty)
    d += bytes.fromhex("0521")                                # movs r1, #5 (tier=5: CLOSE/HOT)
    d += bytes.fromhex("b0f5c07f")                            # cmp.w r0, #384
    off_bge_fb = len(d); d += b"\x00\x00"                     # bge do_fallback

    # Fast path (Stage 2A): skip_ae=1, branchless R = act_sv - act_av - Dv micro-preflash tiering
    d += bytes.fromhex("f611")                                # asrs r6, r6, #7 (floor(R / 128))
    d += bytes.fromhex("0336")                                # adds r6, #3 ([-3,0)->[0,3), >=0->[3,..))
    d += bytes.fromhex("0120")                                # movs r0, #1
    d += bytes.fromhex("a870")                                # strb r0, [r5, #2] (skip_ae=1)
    d += bytes.fromhex("0121")                                # movs r1, #1 (tier=1)
    off_pf_low = CORE_OFF + len(d)
    d += movw(0, pf_low)                                      # movw r0, #pf_low (default 271)
    d += bytes.fromhex("002e")                                # cmp r6, #0 (R >= -384?)
    d += bytes.fromhex("a4bf")                                # itt ge
    off_pf_mid = CORE_OFF + len(d)
    d += struct.pack("<H", 0x2000 | pf_mid)                   # movge r0, #pf_mid (default 192)
    d += bytes.fromhex("0221")                                # movge r1, #2
    d += bytes.fromhex("032e")                                # cmp r6, #3 (R >= 0?)
    d += bytes.fromhex("a4bf")                                # itt ge
    off_pf_high = CORE_OFF + len(d)
    d += struct.pack("<H", 0x2000 | pf_high)                  # movge r0, #pf_high (default 135)
    d += bytes.fromhex("0321")                                # movge r1, #3
    d += bytes.fromhex("2880")                                # strh r0, [r5, #0] (pf_pwr)
    d += bytes.fromhex("e970")                                # strb r1, [r5, #3] (tier)
    d += bytes.fromhex("0121")                                # movs r1, #1 (return skip_ae=1)
    d += bytes.fromhex("bde80083")                            # pop.w {r8, r9, pc}

    # do_fallback (Stage 2B): r1 = 0 (BRIGHT), 4 (UNSTABLE), or 5 (CLOSE/HOT)
    # Dynamically scales -2EV fallback pre-flash power by R_fb = act_sv - Dv (S5 opens lens wide open!)
    off_fb = len(d)
    d[off_bhs_fb : off_bhs_fb + 2] = _bcond16(base + CORE_OFF + off_bhs_fb, 2, base + CORE_OFF + off_fb)
    d[off_cbz_fb : off_cbz_fb + 2] = _cbz16(base + CORE_OFF + off_cbz_fb, 0, base + CORE_OFF + off_fb)
    d[off_bge_fb : off_bge_fb + 2] = _bcond16(base + CORE_OFF + off_bge_fb, 10, base + CORE_OFF + off_fb)
    d += bytes.fromhex("4feae912")                            # asr.w r2, r9, #7 (floor(R_fb / 128))
    off_pf_fb = CORE_OFF + len(d)
    d += movw(0, pf_fallback)                                 # movw r0, #pf_fallback (default 280, high16=0!)
    d += bytes.fromhex("032a")                                # cmp r2, #3 (R_fb >= 384?)
    d += bytes.fromhex("a8bf")                                # it ge
    d += struct.pack("<H", 0x2000 | pf_mid)                   # movge r0, #pf_mid (default 192, -3 EV total!)
    d += bytes.fromhex("062a")                                # cmp r2, #6 (R_fb >= 768?)
    d += bytes.fromhex("a8bf")                                # it ge
    d += struct.pack("<H", 0x2000 | pf_high)                  # movge r0, #pf_high (default 135, -4.25 EV total!)
    d += bytes.fromhex("2860")                                # str  r0, [r5, #0] (pf_pwr=r0, skip_ae=0)
    d += bytes.fromhex("e970")                                # strb r1, [r5, #3] (tier=0, 4, or 5)
    d += bytes.fromhex("0021")                                # movs r1, #0 (return skip_ae=0)
    d += bytes.fromhex("bde80083")                            # pop.w {r8, r9, pc}

    assert CORE_OFF + len(d) <= 0x1D0, f"ADAPTIVE v4.4 code overflow: {CORE_OFF + len(d):#x} > 0x1D0"
    assert (off_pf_low, off_pf_mid, off_pf_high, off_pf_fb) == (
        ADAPTIVE_OFF_PF_LOW, ADAPTIVE_OFF_PF_MID, ADAPTIVE_OFF_PF_HIGH, ADAPTIVE_OFF_PF_FALLBACK
    ), f"Update ADAPTIVE_OFF_PF_* constants to {(hex(off_pf_low), hex(off_pf_mid), hex(off_pf_high), hex(off_pf_fb))}"
    buf[CORE_OFF : CORE_OFF + len(d)] = d

    # --- 7) Shared 4-word literal pool @ +0x1D0 (16B) ---
    buf[0x1D0:0x1E0] = struct.pack("<IIII", SENSOR_MODE_ADDR, SL_AE_BASE_ADDR, ADAPTIVE_STATE, FOCUS_DIST_ADDR)

    # --- 8) Initial ADAPTIVE_STATE @ +0x1E0 (32B) ---
    br_val = 1 if bounce_report else 0
    init_bnc = 0 if bounce_report else 2
    buf[0x1E0:0x200] = struct.pack(
        "<HBBHBBhHIhhIHhBBH",
        pf_low, 0, 0, 0, 0, bright_min, 0, amb_thresh, 0, 0, 0, 0, 0, 0, init_bnc, br_val, 0
    )
    return bytes(buf)


def build_flash120_cave(dfd120=False):
    """Build 256-byte Thumb-2 code cave at 0x86378400 for standalone flash-detect auto-120fps.

    Hooked at 0x86805A5E (0 Hz cold-path settings packet builder 0x86805A04, replacing `strb.w r0, [r4, #0x1a2]`;
    uses 3-step `00e0` staged branch replacement for 100% tear-free install/removal and zero collision with
    live-preview's 0x86805A4C hook):
      - Executes displaced `strb.w r0, [r4, #0x1a2]` first, preserving all registers r0-r5.
      - Reads external flash active flag `ext18 = *(u32*)0x08CA9744` (non-zero when mounted & ON).
      - If ext18 != 0 and TBL0.fps != 120: writes EVF120/DFD120 to TBL0 & TBL18, sets req[0]=2 if req[0]==1.
      - If ext18 == 0 and TBL0.fps != 60:  restores STOCK 60fps to TBL0 & TBL18, sets req[0]=2 if req[0]==1.
      - Camera's own unmodified 60 Hz arbitrator (0x866648C6 -> 0x866646B4) picks up req[0]=2 on the next frame
        and cleanly commits 60 <-> 120 fps with zero EVF/MENU toggle and zero slot-0x0F risk.

    Layout (0x86378400..0x863784FF):
      0x00..0xBF: Thumb-2 handler (padded with 0x00 to 0xC0)
      0xC0..0xDF: literal pool (7 words)
      0xE0..0xEF: HI120 profile {f1, sidx, fps, cfg} (16B)
      0xF0..0xFF: FLASH120_STATE {u32 hits, u32 last_ext18, u32 switches, u8 active, u8 dfd120, u16 rsv}
    """
    buf = bytearray(FLASH120_CAVE_SIZE)
    base = FLASH120_CAVE
    LIT_STATE = base + 0xC0
    LIT_EXT = base + 0xC4
    LIT_TBL0 = base + 0xC8
    LIT_HI = base + 0xCC
    LIT_STK0 = base + 0xD0
    LIT_STK18 = base + 0xD4
    LIT_REQ0 = base + 0xD8
    LIT_FPS = base + 0xDC

    # FLASH120_STATE @ 0xF0 (16B):
    #   +0x00: u32 hits
    #   +0x04: u32 last_ui_cmd
    #   +0x08: u32 switches (actual req[0]=2 nudges)
    #   +0x0C: u8  active (0=60fps, 1=120fps, 0xFF=init)
    #   +0x0D: u8  dfd120
    #   +0x0E: u8  pending_nudge (1 ONLY after real TBL0 60<->120 edge; cleared once live_fps==target_fps!)
    #   +0x0F: u8  rsv
    c = bytearray()
    c += FLASH120_HOOK_ORIG                               # 0x00: strb.w r0, [r4, #0x1a2] (displaced orig insn)
    c += bytes.fromhex("3fb5")                            # 0x04: push {r0, r1, r2, r3, r4, r5, lr}
    c += _ldr_pc16(base + len(c), 4, LIT_STATE)           # ldr r4, =FLASH120_STATE
    c += bytes.fromhex("2068")                            # ldr r0, [r4, #0] (hits)
    c += bytes.fromhex("0130")                            # adds r0, #1
    c += bytes.fromhex("2060")                            # str r0, [r4, #0]
    c += _ldr_pc16(base + len(c), 1, LIT_EXT)             # ldr r1, =EXT_FLASH_DET_ADDR (0x08CC1824)
    c += bytes.fromhex("0888")                            # ldrh r0, [r1, #0] (ui_cmd)
    c += bytes.fromhex("6060")                            # str r0, [r4, #4] (last_ui_cmd)
    c += bytes.fromhex("c0b2")                            # uxtb r0, r0 (0x04=no flash, >=0x05=mounted)
    c += _ldr_pc16(base + len(c), 5, LIT_TBL0)            # ldr r5, =TBL0_ADDR (0x86FAF7F8)
    c += bytes.fromhex("0428")                            # cmp r0, #4
    off_bls_stock = len(c)
    c += b"\x00\x00"                                      # bls want_stock

    # want_hi120:
    c += bytes.fromhex("e968")                            # ldr r1, [r5, #0x0c] (TBL0.fps)
    c += bytes.fromhex("7829")                            # cmp r1, #120
    off_beq_chk1 = len(c)
    c += b"\x00\x00"                                      # beq chk_hi (no edge; only finish pending_nudge if set)
    c += _ldr_pc16(base + len(c), 0, LIT_HI)              # ldr r0, =HI_PROFILE (0x863784E0)
    c += bytes.fromhex("4168")                            # ldr r1, [r0, #4]  (sidx)
    c += bytes.fromhex("8268")                            # ldr r2, [r0, #8]  (fps=120)
    c += bytes.fromhex("c368")                            # ldr r3, [r0, #12] (cfg)
    c += bytes.fromhex("0068")                            # ldr r0, [r0, #0]  (f1)
    c += bytes.fromhex("6860")                            # str r0, [r5, #0x04] (TBL0.f1)
    c += bytes.fromhex("a960")                            # str r1, [r5, #0x08] (TBL0.sidx)
    c += bytes.fromhex("ea60")                            # str r2, [r5, #0x0c] (TBL0.fps)
    c += bytes.fromhex("2b61")                            # str r3, [r5, #0x10] (TBL0.cfg)
    c += bytes.fromhex("c5f8f400")                        # str.w r0, [r5, #0xf4] (TBL18.f1)
    c += bytes.fromhex("c5f8f810")                        # str.w r1, [r5, #0xf8] (TBL18.sidx)
    c += bytes.fromhex("c5f8fc20")                        # str.w r2, [r5, #0xfc] (TBL18.fps)
    c += bytes.fromhex("c5f80031")                        # str.w r3, [r5, #0x100] (TBL18.cfg)
    c += bytes.fromhex("0120")                            # movs r0, #1
    c += bytes.fromhex("a073")                            # strb r0, [r4, #0x0e] (pending_nudge = 1 on REAL edge!)
    off_chk_hi = len(c)
    c += bytes.fromhex("0120")                            # movs r0, #1 (active=1)
    c += bytes.fromhex("7822")                            # movs r2, #120 (target_fps)
    off_b_check = len(c)
    c += b"\x00\x00"                                      # b check_nudge

    # want_stock:
    off_want_stock = len(c)
    c += bytes.fromhex("e968")                            # ldr r1, [r5, #0x0c] (TBL0.fps)
    c += bytes.fromhex("3c29")                            # cmp r1, #60
    off_beq_chk2 = len(c)
    c += b"\x00\x00"                                      # beq chk_stk (no edge; only finish pending_nudge if set)
    c += bytes.fromhex("0020")                            # movs r0, #0
    c += bytes.fromhex("3c22")                            # movs r2, #60
    c += _ldr_pc16(base + len(c), 1, LIT_STK0)            # ldr r1, =0x08AAC02B (STOCK TBL0 cfg)
    c += _ldr_pc16(base + len(c), 3, LIT_STK18)           # ldr r3, =0x08AAC1D8 (STOCK TBL18 cfg)
    c += bytes.fromhex("6860")                            # str r0, [r5, #0x04] (TBL0.f1=0)
    c += bytes.fromhex("a860")                            # str r0, [r5, #0x08] (TBL0.sidx=0)
    c += bytes.fromhex("ea60")                            # str r2, [r5, #0x0c] (TBL0.fps=60)
    c += bytes.fromhex("2961")                            # str r1, [r5, #0x10] (TBL0.cfg)
    c += bytes.fromhex("c5f8f400")                        # str.w r0, [r5, #0xf4] (TBL18.f1=0)
    c += bytes.fromhex("c5f8f800")                        # str.w r0, [r5, #0xf8] (TBL18.sidx=0)
    c += bytes.fromhex("c5f8fc20")                        # str.w r2, [r5, #0xfc] (TBL18.fps=60)
    c += bytes.fromhex("c5f80031")                        # str.w r3, [r5, #0x100] (TBL18.cfg)
    c += bytes.fromhex("0120")                            # movs r0, #1
    c += bytes.fromhex("a073")                            # strb r0, [r4, #0x0e] (pending_nudge = 1 on REAL edge!)
    off_chk_stk = len(c)
    c += bytes.fromhex("0020")                            # movs r0, #0 (active=0)
    c += bytes.fromhex("3c22")                            # movs r2, #60 (target_fps)

    # check_nudge: r0 = active (0/1), r2 = target_fps (60/120)
    # CRITICAL SAFETY: NEVER nudge req[0]=2 unless pending_nudge==1 (real flash attach/detach edge)!
    # This prevents nudging during post-shutter 60fps blackout which would wedge sensor_mode=(5,5) sv=0!
    off_check_nudge = len(c)
    c += bytes.fromhex("2073")                            # strb r0, [r4, #0x0c] (state.active)
    c += bytes.fromhex("a17b")                            # ldrb r1, [r4, #0x0e] (pending_nudge)
    off_cbz_done = len(c)
    c += b"\x00\x00"                                      # cbz r1, done (ZERO writes during normal shooting!)
    c += _ldr_pc16(base + len(c), 3, LIT_FPS)             # ldr r3, =LIVE_FPS_ADDR (0x08B44240)
    c += bytes.fromhex("1b68")                            # ldr r3, [r3, #0] (live_fps)
    c += bytes.fromhex("9342")                            # cmp r3, r2
    off_beq_clear = len(c)
    c += b"\x00\x00"                                      # beq clear_pending (reached target_fps -> disarm!)
    c += _ldr_pc16(base + len(c), 1, LIT_REQ0)            # ldr r1, =REQ_SLOTS_ADDR (0x08AABA48)
    c += bytes.fromhex("51f8143c")                        # ldr.w r3, [r1, #-0x14] (0x08AABA34 = ARB state; must be 0!)
    off_cbnz_done1 = len(c)
    c += b"\x00\x00"                                      # cbnz r3, done (arbitrator busy -> wait!)
    # Check ALL other sensor slots req[1..19] == 0 (protects EVF, AF, shutter, playback, power-save!)
    c += bytes.fromhex("0a1d")                            # adds r2, r1, #4 (&req[1])
    c += bytes.fromhex("1323")                            # movs r3, #19
    off_slot_loop = len(c)
    c += bytes.fromhex("52f8040b")                        # ldr r0, [r2], #4
    off_cbnz_slot = len(c)
    c += b"\x00\x00"                                      # cbnz r0, done (any other slot active -> wait!)
    c += bytes.fromhex("013b")                            # subs r3, #1
    c += _bcond16(base + len(c), 1, base + off_slot_loop) # bne slot_loop
    c += bytes.fromhex("0a68")                            # ldr r2, [r1, #0] (req[0])
    c += bytes.fromhex("012a")                            # cmp r2, #1
    off_bne_done = len(c)
    c += b"\x00\x00"                                      # bne done (playback/other slot -> wait!)
    c += bytes.fromhex("0222")                            # movs r2, #2
    c += bytes.fromhex("0a60")                            # str r2, [r1, #0] (req[0] = 2 -> native refresh!)
    c += bytes.fromhex("a068")                            # ldr r0, [r4, #0x08] (switches++)
    c += bytes.fromhex("0130")                            # adds r0, #1
    c += bytes.fromhex("a060")                            # str r0, [r4, #0x08]
    off_b_done = len(c)
    c += b"\x00\x00"                                      # b done

    # clear_pending:
    off_clear = len(c)
    c += bytes.fromhex("0020")                            # movs r0, #0
    c += bytes.fromhex("a073")                            # strb r0, [r4, #0x0e] (pending_nudge = 0)

    # done:
    off_done = len(c)
    c += bytes.fromhex("3fbd")                            # pop {r0, r1, r2, r3, r4, r5, pc}

    # Patch local branches
    c[off_bls_stock : off_bls_stock + 2] = _bcond16(base + off_bls_stock, 9, base + off_want_stock)
    c[off_beq_chk1 : off_beq_chk1 + 2] = _bcond16(base + off_beq_chk1, 0, base + off_chk_hi)
    c[off_b_check : off_b_check + 2] = _b16(base + off_b_check, base + off_check_nudge)
    c[off_beq_chk2 : off_beq_chk2 + 2] = _bcond16(base + off_beq_chk2, 0, base + off_chk_stk)
    c[off_cbz_done : off_cbz_done + 2] = _cbz16(base + off_cbz_done, 1, base + off_done)
    c[off_beq_clear : off_beq_clear + 2] = _bcond16(base + off_beq_clear, 0, base + off_clear)
    c[off_cbnz_done1 : off_cbnz_done1 + 2] = _cbz16(base + off_cbnz_done1, 3, base + off_done, nonzero=True)
    c[off_cbnz_slot : off_cbnz_slot + 2] = _cbz16(base + off_cbnz_slot, 0, base + off_done, nonzero=True)
    c[off_bne_done : off_bne_done + 2] = _bcond16(base + off_bne_done, 1, base + off_done)
    c[off_b_done : off_b_done + 2] = _b16(base + off_b_done, base + off_done)

    assert len(c) <= 0xC0, f"flash120 cave code overflow: {len(c)}B > 192B"
    buf[:len(c)] = c

    # Literal pool @ 0xC0..0xDF (8 words)
    buf[0xC0:0xE0] = struct.pack(
        "<8I",
        FLASH120_STATE,
        EXT_FLASH_DET_ADDR,
        TBL0_ADDR,
        base + 0xE0,
        TBL0_PROFILES["STOCK"][3],
        TBL18_PROFILES["STOCK"][3],
        REQ_SLOTS_ADDR,
        LIVE_FPS_ADDR,
    )
    # HI120 profile @ 0xE0..0xEF
    hi_name = "DFD120" if dfd120 else "EVF120"
    buf[0xE0:0xF0] = struct.pack("<4I", *TBL0_PROFILES[hi_name])
    # Initial FLASH120_STATE @ 0xF0..0xFF: pending_nudge=0
    buf[0xF0:0x100] = struct.pack("<IIIBBBB", 0, 0, 0, 0xFF, 1 if dfd120 else 0, 0, 0)
    return bytes(buf)


BL_FLASH120 = bl(FLASH120_HOOK_ADDR, FLASH120_CAVE)


def classify_flash120_cave(cave_full):
    if all(b == 0 for b in cave_full):
        return "ZERO"
    for dfd in (False, True):
        ref = build_flash120_cave(dfd120=dfd)
        if cave_full[:0xF0] == ref[:0xF0]:
            return "FLASH120_DFD" if dfd else "FLASH120_EVF"
    if cave_full[:6] == FLASH120_HOOK_ORIG + bytes.fromhex("3fb5"):
        return "FLASH120_OLD"
    return "OTHER"


def _enc_ldrb_w(rt, rn, imm12):
    return struct.pack("<HH", 0xF890 | rn, (rt << 12) | imm12)


def _enc_strb_w(rt, rn, imm12):
    return struct.pack("<HH", 0xF880 | rn, (rt << 12) | imm12)


def _enc_push16(regs_mask, lr=False):
    return struct.pack("<H", 0xB400 | (0x0100 if lr else 0) | regs_mask)


def _enc_pop16(regs_mask, pc=False):
    return struct.pack("<H", 0xBC00 | (0x0100 if pc else 0) | regs_mask)


def _enc_pop_w(regs_mask, lr=False, pc=False):
    m = regs_mask | (0x4000 if lr else 0) | (0x8000 if pc else 0)
    return struct.pack("<HH", 0xE8BD, m)


def decode_thumb_bl_target(src, raw4):
    """Decode a 32-bit Thumb-2 BL target address, or return None if raw4 is not a BL."""
    if len(raw4) != 4:
        return None
    hw1, hw2 = struct.unpack("<HH", raw4)
    if (hw1 & 0xF800) != 0xF000 or (hw2 & 0xD000) != 0xD000:
        return None
    s = (hw1 >> 10) & 1
    j1 = (hw2 >> 13) & 1
    j2 = (hw2 >> 11) & 1
    i1 = (~(j1 ^ s)) & 1
    i2 = (~(j2 ^ s)) & 1
    imm = (s << 24) | (i1 << 23) | (i2 << 22) | ((hw1 & 0x3FF) << 12) | ((hw2 & 0x7FF) << 1)
    if s:
        imm -= 1 << 25
    return src + 4 + imm


def build_mburst_cave(enabled=1):
    """Build 512-byte Thumb-2 code cave at 0x86378700..0x863788FF for MBURST v1.4 (修复闪光灯M档连拍降速).

    State block @ 0x86378880 (128 B):
      +0x00 u32 magic_enable     (0x4D420401 = 'MB' v1.4, bit0=enabled)
      +0x04 u16 upper_hits       (0x866A28F0)
      +0x06 u16 burst_lv_hits    (0x867207F4 — unlocks mode=2 No-LV H-burst in AF-S!)
      +0x08 u16 lv_hits          (0x86720C46)
      +0x0a u16 cap_hits         (0x86819028 & 0x866A29B4)
      +0x0c u16 skip_hits        (0x867363DE)
      +0x0e u16 seq_hits         (0x866D1B92)
      +0x10 u32 arm_hits         (0x86710F66)
      +0x14 u32 shot_count       (total shots observed at 0x86710F66)
      +0x18 u8  who_mask         (bit ridx&7: 1=ActorB last at 0x867363DE, 0=ActorA last)
      +0x19 u8  last_mode
      +0x1a u8  last_rdy
      +0x1b u8  last_arm_before
      +0x1c u32 ring_idx
      +0x20 u32 ts_arm_ring[8]   (+0x20..+0x3F)
      +0x40 u32 ts_upper_ring[8] (+0x40..+0x5F)
      +0x60 u32 ts_skip_ring[8]  (+0x60..+0x7F)
    """
    syms = {}
    for _pass in range(2):
        buf = bytearray()

        def pc():
            return MBURST_CAVE + len(buf)

        def mark(name):
            syms[name] = pc()

        def emit(b):
            buf.extend(b)

        def addr(name, aligned4=False):
            if name in syms:
                return syms[name]
            p = pc() + 4
            return (p + 3) & ~3 if aligned4 else p

        # 1. m_capmode_uiflash (0x86819028 & 0x866A29B4)
        mark("m_capmode_uiflash")
        emit(_enc_push16((1 << 0) | (1 << 1) | (1 << 4), lr=True))
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("cap_stock")))
        emit(struct.pack("<H", 0x8961))          # ldrh r1, [r4, #0x0a] (cap_hits)
        emit(struct.pack("<H", 0x3101))          # adds r1, #1
        emit(struct.pack("<H", 0x8161))          # strh r1, [r4, #0x0a]
        emit(struct.pack("<H", 0x2005))          # movs r0, #5
        emit(struct.pack("<H", 0xB002))          # add sp, #8
        emit(_enc_pop16(1 << 4, pc=True))
        mark("cap_stock")
        emit(_enc_pop_w((1 << 0) | (1 << 1) | (1 << 4), lr=True))
        emit(bw(pc(), MBURST_FN_GET_UIFLASH))

        # 2. m_burst_lv_gate (0x867207F4: bl 0x86514008)
        mark("m_burst_lv_gate")
        emit(_enc_push16(1 << 4, lr=True))
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("blv_stock")))
        emit(struct.pack("<H", 0x88E1))          # ldrh r1, [r4, #0x06] (burst_lv_hits)
        emit(struct.pack("<H", 0x3101))          # adds r1, #1
        emit(struct.pack("<H", 0x80E1))          # strh r1, [r4, #0x06]
        emit(struct.pack("<H", 0x2000))          # movs r0, #0
        emit(_enc_pop16(1 << 4, pc=True))
        mark("blv_stock")
        emit(_enc_pop_w(1 << 4, lr=True))
        emit(bw(pc(), MBURST_FN_FLASH_LV_CHK))

        # 3. m_upper_gate (0x866A28F0)
        mark("m_upper_gate")
        emit(_enc_push16(1 << 4, lr=True))
        emit(_ldr_pc16(pc(), 4, addr("lit_state", True)))
        emit(bl(pc(), MBURST_FN_HW_TIMER))
        emit(struct.pack("<H", 0x69E1))          # ldr r1, [r4, #0x1c] (ring_idx)
        emit(struct.pack("<HH", 0xF001, 0x0207)) # and.w r2, r1, #7
        emit(struct.pack("<HH", 0xF104, 0x0340)) # add.w r3, r4, #0x40
        emit(struct.pack("<HH", 0xF843, 0x0022)) # str.w r0, [r3, r2, lsl #2]
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("upper_stock")))
        emit(struct.pack("<H", 0x88A1))          # ldrh r1, [r4, #4] (upper_hits)
        emit(struct.pack("<H", 0x3101))          # adds r1, #1
        emit(struct.pack("<H", 0x80A1))          # strh r1, [r4, #4]
        emit(struct.pack("<H", 0x2000))          # movs r0, #0
        emit(_enc_pop16(1 << 4, pc=True))
        mark("upper_stock")
        emit(_enc_pop_w(1 << 4, lr=True))
        emit(bw(pc(), MBURST_FN_EN_A_GATE))

        # 4. m_lv_gate (0x86720C46)
        mark("m_lv_gate")
        emit(_enc_push16(1 << 4, lr=True))
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("skip_stock")))
        emit(struct.pack("<H", 0x8921))          # ldrh r1, [r4, #0x08] (lv_hits)
        emit(struct.pack("<H", 0x3101))          # adds r1, #1
        emit(struct.pack("<H", 0x8121))          # strh r1, [r4, #0x08]
        emit(struct.pack("<H", 0x2000))          # movs r0, #0
        emit(_enc_pop16(1 << 4, pc=True))

        # 5. m_seq_skip (0x866D1B92)
        mark("m_seq_skip")
        emit(_enc_push16(1 << 4, lr=True))
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("skip_stock")))
        emit(struct.pack("<H", 0x89E1))          # ldrh r1, [r4, #0x0e] (seq_hits)
        emit(struct.pack("<H", 0x3101))          # adds r1, #1
        emit(struct.pack("<H", 0x81E1))          # strh r1, [r4, #0x0e]
        emit(bl(pc(), MBURST_FN_HW_TIMER))
        emit(struct.pack("<H", 0x69E1))
        emit(struct.pack("<HH", 0xF001, 0x0207))
        emit(struct.pack("<HH", 0xF104, 0x0360))
        emit(struct.pack("<HH", 0xF843, 0x0022))
        emit(struct.pack("<H", 0x2000))
        emit(_enc_pop16(1 << 4, pc=True))

        # 6. m_overlap_skip (0x867363DE)
        mark("m_overlap_skip")
        emit(_enc_push16((1 << 4) | (1 << 5) | (1 << 6), lr=True))
        emit(struct.pack("<H", 0x0005))          # movs r5, r0
        emit(_ldr_pc16(pc(), 4, addr("lit_state", True)))
        emit(bl(pc(), MBURST_FN_HW_TIMER))
        emit(struct.pack("<H", 0x69E1))
        emit(struct.pack("<HH", 0xF001, 0x0207))
        emit(struct.pack("<HH", 0xF104, 0x0360))
        emit(struct.pack("<HH", 0xF843, 0x0022))
        emit(struct.pack("<H", 0x2301))          # movs r3, #1
        emit(struct.pack("<H", 0x4093))          # lsls r3, r2
        emit(struct.pack("<H", 0x7E21))          # ldrb r1, [r4, #0x18]
        emit(struct.pack("<H", 0x4399))          # bics r1, r3
        emit(_cbz16(pc(), 5, addr("who_clr")))
        emit(struct.pack("<H", 0x4319))          # orrs r1, r3
        mark("who_clr")
        emit(struct.pack("<H", 0x7621))          # strb r1, [r4, #0x18]
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("ovl_stock")))
        emit(struct.pack("<H", 0x89A1))          # ldrh r1, [r4, #0x0c] (skip_hits)
        emit(struct.pack("<H", 0x3101))
        emit(struct.pack("<H", 0x81A1))
        emit(struct.pack("<H", 0x2000))
        emit(_enc_pop16((1 << 4) | (1 << 5) | (1 << 6), pc=True))
        mark("ovl_stock")
        emit(_enc_pop_w((1 << 4) | (1 << 5) | (1 << 6), lr=True))
        emit(bw(pc(), MBURST_FN_IS_FLASH_NEED))

        mark("skip_stock")
        emit(_enc_pop_w(1 << 4, lr=True))
        emit(bw(pc(), MBURST_FN_IS_FLASH_NEED))

        # 7. m_arm_hook (0x86710F66)
        mark("m_arm_hook")
        emit(_enc_push16((1 << 4) | (1 << 5) | (1 << 6), lr=True))
        emit(_ldr_pc16(pc(), 4, addr("lit_state", True)))
        emit(_ldr_pc16(pc(), 5, addr("lit_flbase", True)))
        emit(_enc_ldrb_w(0, 5, 0x22B))           # FLASH_MODE
        emit(struct.pack("<H", 0x7660))          # strb r0, [r4, #0x19]
        emit(_enc_ldrb_w(1, 5, 0x233))           # FLASH_FIRE_RDY
        emit(struct.pack("<H", 0x76A1))          # strb r1, [r4, #0x1a]
        emit(_enc_ldrb_w(2, 5, 0x232))           # ARM_MAIN_FLASH before
        emit(struct.pack("<H", 0x76E2))          # strb r2, [r4, #0x1b]
        emit(struct.pack("<H", 0x6962))          # shot_count++
        emit(struct.pack("<H", 0x3201))
        emit(struct.pack("<H", 0x6162))
        emit(bl(pc(), addr("is_m_ready")))
        emit(_cbz16(pc(), 0, addr("arm_log_ts")))
        emit(struct.pack("<H", 0x2201))
        emit(_enc_strb_w(2, 5, 0x232))           # ARM_MAIN_FLASH = 1
        emit(_enc_strb_w(2, 5, 0x231))           # done = 1
        emit(_enc_strb_w(2, 5, 0x597))           # EXIF flash fired = 1
        emit(struct.pack("<H", 0x6922))          # arm_hits++
        emit(struct.pack("<H", 0x3201))
        emit(struct.pack("<H", 0x6122))
        mark("arm_log_ts")
        emit(bl(pc(), MBURST_FN_HW_TIMER))
        emit(struct.pack("<H", 0x69E1))          # ring_idx
        emit(struct.pack("<HH", 0xF001, 0x0207))
        emit(struct.pack("<HH", 0xF104, 0x0320))
        emit(struct.pack("<HH", 0xF843, 0x0022))
        emit(struct.pack("<H", 0x3101))          # ring_idx++
        emit(struct.pack("<H", 0x61E1))
        emit(_enc_pop_w((1 << 4) | (1 << 5) | (1 << 6), lr=True))
        emit(bw(pc(), MBURST_FN_PRE_ARM_HOOKED))

        # 8. is_m_ready() — 5-condition safety guard (sets r4=STATE)
        mark("is_m_ready")
        emit(_ldr_pc16(pc(), 4, addr("lit_state", True)))
        emit(struct.pack("<H", 0x7820))          # ldrb r0, [r4, #0] (enabled)
        emit(_cbz16(pc(), 0, addr("ready_no")))
        emit(_ldr_pc16(pc(), 1, addr("lit_flbase", True)))
        emit(_enc_ldrb_w(0, 1, 0x233))           # FLASH_FIRE_RDY
        emit(_cbz16(pc(), 0, addr("ready_no")))
        emit(_enc_ldrb_w(0, 1, 0x22B))           # FLASH_MODE
        emit(struct.pack("<H", 0x2803))          # cmp r0, #3 (M-mode)
        emit(_bcond16(pc(), 1, addr("ready_no")))
        emit(_ldr_pc16(pc(), 1, addr("lit_diag", True)))
        emit(struct.pack("<H", 0x8808))          # ldrh r0, [r1, #0] (DIAG_HNDL)
        emit(struct.pack("<H", 0x280C))          # cmp r0, #0x0c
        emit(_bcond16(pc(), 1, addr("ready_no")))
        emit(_ldr_pc16(pc(), 1, addr("lit_firecfg", True)))
        emit(struct.pack("<H", 0x6988))          # ldr r0, [r1, #0x18] (FIRE_CFG pulse)
        emit(_cbz16(pc(), 0, addr("ready_no")))
        emit(struct.pack("<H", 0x2001))          # movs r0, #1
        emit(struct.pack("<H", 0x4770))          # bx lr
        mark("ready_no")
        emit(struct.pack("<H", 0x2000))          # movs r0, #0
        emit(struct.pack("<H", 0x4770))          # bx lr

        while len(buf) & 3:
            emit(b"\x00\x00")

        mark("lit_state")
        emit(struct.pack("<I", MBURST_STATE_ADDR))
        mark("lit_flbase")
        emit(struct.pack("<I", MBURST_FL_BASE))
        mark("lit_diag")
        emit(struct.pack("<I", MBURST_DIAG_HNDL))
        mark("lit_firecfg")
        emit(struct.pack("<I", MBURST_FIRE_CFG))

        assert len(buf) <= (MBURST_STATE_ADDR - MBURST_CAVE), (
            f"MBURST code overflow: {len(buf)} > {MBURST_STATE_ADDR - MBURST_CAVE}"
        )
        while len(buf) < (MBURST_STATE_ADDR - MBURST_CAVE):
            emit(b"\x00")

        magic = (MBURST_MAGIC_EN & ~1) | (1 if enabled else 0)
        emit(struct.pack("<I", magic))
        emit(b"\x00" * (MBURST_CAVE_SIZE - len(buf)))

    assert len(buf) == MBURST_CAVE_SIZE
    return bytes(buf), syms


def build_mburst_hook_patches(syms=None):
    if syms is None:
        syms = MBURST_SYMS
    return {addr: bl(addr, syms[sym]) for addr, _, sym, _ in MBURST_HOOK_SPECS}


_MBURST_REF_CAVE, MBURST_SYMS = build_mburst_cave(enabled=1)
MBURST_CODE_LEN = MBURST_SYMS["lit_firecfg"] + 4 - MBURST_CAVE
MBURST_HOOK_PATCHES = build_mburst_hook_patches(MBURST_SYMS)


def is_valid_mburst_hook_bytes(addr, got, stock):
    if len(got) != 4:
        return False
    if got == stock or got == MBURST_HOOK_PATCHES.get(addr):
        return True
    tgt = decode_thumb_bl_target(addr, got)
    return tgt is not None and (MBURST_CAVE <= tgt < MBURST_CAVE + MBURST_CAVE_SIZE)


def classify_mburst_cave(cave_full):
    if len(cave_full) != MBURST_CAVE_SIZE:
        return "OTHER"
    if all(b == 0 for b in cave_full):
        return "ZERO"
    if cave_full[:MBURST_CODE_LEN] == _MBURST_REF_CAVE[:MBURST_CODE_LEN]:
        return "MBURST_V14"
    if any((struct.unpack_from("<I", cave_full, off)[0] >> 16) == 0x4D42 for off in (0x100, 0x120, 0x140, 0x160, 0x180)):
        return "MBURST_OLD"
    return "OTHER"


def mburst_ticks_to_ms(t_prev, t_cur):
    return ((t_prev - t_cur) & 0xFFFFFFFF) * 32.0 / 54000.0


B_CAVE = bw(0x864C9604, CAVE)
BL_GET_PF = bl(0x864C90CA, ADAPTIVE_GET_PF)
BL_OUT6_ENTRY = bl(0x864C923E, ADAPTIVE_OUT6_ENTRY)
BL_DECIDE = bl(0x864C9254, ADAPTIVE_DECIDE)
BL_OUT6_COMMIT = bl(0x864C9346, ADAPTIVE_OUT6_COMMIT)
BL_AE_READY = bl(0x864C93B6, ADAPTIVE_AE_READY)
# Previous v1/v2/v3/v4.1/v4.2 entry addresses for seamless live upgrade & rollback
BL_GET_PF_LEGACY = {bl(0x864C90CA, CAVE + 0x10)}
BL_DECIDE_LEGACY = {
    bl(0x864C9254, CAVE + 0x40),
    bl(0x864C9254, CAVE + 0x60),
    bl(0x864C9254, CAVE + 0x62),
    bl(0x864C9254, CAVE + 0x68),
}
BL_AE_READY_LEGACY = {
    bl(0x864C93B6, CAVE + 0x16),
    bl(0x864C93B6, CAVE + 0x1C),
    bl(0x864C93B6, CAVE + 0x20),
}
MOVW_280 = movw_r0(280)  # 40f21810

# Canonical stock bytes & allowed variants at each patch address
PATCH_SPECS = [
    (0x864C9034, bytes.fromhex("00d2"),     {bytes.fromhex("00d2"), bytes.fromhex("00e0")},                                        "bypass flash min_pwr clamp in 0x864c9020 (bhs->b)"),
    (0x864C9080, bytes.fromhex("0120"),     {bytes.fromhex("0120"), bytes.fromhex("0020")},                                        "disable 120fps extra frame-split ([sp,#0x74]=0)"),
    (0x864C90C8, bytes.fromhex("10b1"),     {bytes.fromhex("10b1"), bytes.fromhex("00bf")},                                        "pf1 power selector (10b1=table 150, 00bf=imm/hook)"),
    (0x864C90CA, MOVW_280,                  None,                                                                                  "pf1 power value (movw r0, #imm OR bl adaptive_get_pf)"),
    (0x864C90EE, bytes.fromhex("00b1"),     {bytes.fromhex("00b1"), bytes.fromhex("00bf")},                                        "enable native single_preflash=1"),
    (0x864C923E, bytes.fromhex("56f2cafa"), {bytes.fromhex("56f2cafa"), BL_OUT6_ENTRY},                                            "slow-shutter LV out=6 entry (stock 0x8671f7d6 / bl adaptive_out6_entry)"),
    (0x864C9254, bytes.fromhex("2df25bfc"), {bytes.fromhex("2df25bfc"), bytes.fromhex("00bf00bf"), BL_DECIDE, *BL_DECIDE_LEGACY},  "-2EV AE drop (stock / nop / bl adaptive_decide)"),
    (0x864C9346, bytes.fromhex("2df2e2fb"), {bytes.fromhex("2df2e2fb"), bytes.fromhex("00bf00bf"), BL_OUT6_COMMIT},                "out=6 deferred -2EV AE drop (stock / nop / bl adaptive_out6_commit)"),
    (0x864C93B6, bytes.fromhex("2df24afb"), {bytes.fromhex("2df24afb"), BL_AE_READY, *BL_AE_READY_LEGACY},                         "AE sync check (stock 0x866f6a4e / bl adaptive_ae_ready)"),
    (0x864C93C0, bytes.fromhex("00d9"),     {bytes.fromhex("00d9"), bytes.fromhex("00bf")},                                        "skip 3-frame AE sync wait (bls->nop)"),
    (0x864C9604, bytes.fromhex("0320cfe0"), {bytes.fromhex("0320cfe0"), B_CAVE},                                                   "skip 1-frame out=3 yield via 0x86378000 stub"),
    (0x864C98F6, bytes.fromhex("38b1"),     {bytes.fromhex("38b1"), bytes.fromhex("07e0")},                                        "merge out=3->out=4 at 120fps without killing [sp,#0x74]"),
]

VALID_MODES = ("stock-opt", "safe-single", "adaptive", "stock")


def is_valid_patch_bytes(addr, got):
    for p_addr, orig, allowed, _ in PATCH_SPECS:
        if p_addr == addr:
            if len(got) != len(orig):
                return False
            if allowed is None:
                return (got == BL_GET_PF) or (got in BL_GET_PF_LEGACY) or (decode_movw_r0(got) is not None)
            return got in allowed
    return False


def build_mode_patches(mode, pf_power=None, no_min_clamp=False):
    if mode not in VALID_MODES:
        raise ValueError(f"Unknown mode: {mode}. Expected one of {VALID_MODES}")
    if mode == "stock":
        if pf_power is not None or no_min_clamp:
            raise ValueError("--pf-power / --no-min-clamp cannot be combined with --mode stock")
        return {addr: orig for addr, orig, _, _ in PATCH_SPECS}, "NONE"
    if pf_power is not None and not (1 <= pf_power <= 4095):
        raise ValueError(f"--pf-power must be between 1 and 4095 (got {pf_power})")
    if mode == "adaptive" and pf_power is not None:
        raise ValueError("--pf-power cannot be combined with --mode adaptive (adaptive selects power dynamically)")

    pmap = {addr: orig for addr, orig, _, _ in PATCH_SPECS}
    # Keep stock [sp,#0x74]=1 at 120fps so native 120fps AE sync ([0x08AB1078+0x25]=1) stays intact!
    # Merge out=3 -> out=4 directly at 0x864C98F6 (cbz -> b) to save 8.33ms safely.
    pmap[0x864C98F6] = bytes.fromhex("07e0")
    if no_min_clamp:
        pmap[0x864C9034] = bytes.fromhex("00e0")

    cave_kind = "NONE"  # "NONE" | "STUB" | "ADAPTIVE"
    if mode == "stock-opt":
        cave_kind = "NONE"
    elif mode == "safe-single":
        pmap[0x864C90C8] = bytes.fromhex("00bf")
        pmap[0x864C90EE] = bytes.fromhex("00bf")
        pmap[0x864C9604] = B_CAVE
        cave_kind = "STUB"
    elif mode == "adaptive":
        pmap[0x864C9034] = bytes.fromhex("00e0")   # allow micro-preflash 135/192 below 271
        pmap[0x864C90C8] = bytes.fromhex("00bf")
        pmap[0x864C90CA] = BL_GET_PF
        pmap[0x864C90EE] = bytes.fromhex("00bf")
        pmap[0x864C923E] = BL_OUT6_ENTRY           # handle slow-shutter LV out=6 path on Frame 0!
        pmap[0x864C9254] = BL_DECIDE
        pmap[0x864C9346] = BL_OUT6_COMMIT          # commit/skip deferred -2EV after out=6!
        pmap[0x864C93B6] = BL_AE_READY
        pmap[0x864C9604] = B_CAVE
        cave_kind = "ADAPTIVE"

    if pf_power is not None:
        pmap[0x864C90C8] = bytes.fromhex("00bf")
        pmap[0x864C90CA] = movw_r0(pf_power)

    return pmap, cave_kind


def r16(svc, addr):
    r = svc.exchange(s5svc.build_0x9b(addr))
    if len(r) < 6 or r[3] != 0x36:
        raise RuntimeError(f"0x9b read failed @{addr:#010x}: {r.hex()}")
    return struct.unpack_from("<H", r, 4)[0]


def rb(svc, addr, length):
    out = bytearray()
    for off in range(0, length, 2):
        out += struct.pack("<H", r16(svc, addr + off))
    return bytes(out)


def wb(svc, addr, data):
    for off in range(0, len(data), 2):
        val = struct.unpack_from("<H", data, off)[0]
        svc.exchange_write(s5svc.build_0x9c(addr + off, val))
    got = rb(svc, addr, len(data))
    if got != data:
        raise RuntimeError(f"Readback mismatch @{addr:#010x}: got {got.hex()} != {data.hex()}")


def rd(svc, addr, length):
    base = addr & ~0x3FF
    off = addr & 0x3FF
    blocks = ((off + length + 1023) // 1024) * 1024
    return s5svc.read_mem(svc, base, blocks)[off : off + length]


def read_tbl_entry(svc, addr, profiles):
    key, f1, sidx, fps, cfg = struct.unpack("<5I", rb(svc, addr, 20))
    tag = "UNK"
    for name, vals in profiles.items():
        if (f1, sidx, fps, cfg) == vals:
            tag = name
            break
    return key, (f1, sidx, fps, cfg), tag


def set_tbl_entry(svc, addr, expected_key, profiles, profile_name, label, log_fn=print):
    key, cur_vals, cur_tag = read_tbl_entry(svc, addr, profiles)
    if key != expected_key or cur_tag == "UNK":
        raise SystemExit(f"ABORT: unexpected {label} @{addr:#010x}: key={key:#x} vals={cur_vals}")
    f1, sidx, fps, cfg = profiles[profile_name]
    if cur_vals == (f1, sidx, fps, cfg):
        log_fn(f"  {label} {addr:#010x}: already {profile_name} (sensor_idx={sidx}, fps={fps})")
        return
    # Pure atomic 16-bit writes (only low 16 bits of each u32 field differ)
    wb(svc, addr + 0x04, struct.pack("<H", f1))
    wb(svc, addr + 0x08, struct.pack("<H", sidx))
    wb(svc, addr + 0x0C, struct.pack("<H", fps))
    wb(svc, addr + 0x10, struct.pack("<H", cfg & 0xFFFF))
    log_fn(f"  {label} {addr:#010x} -> {profile_name} (sensor_idx={sidx}, fps={fps}, cfg={cfg:#010x}) OK")


def read_tbl0(svc):
    return read_tbl_entry(svc, TBL0_ADDR, TBL0_PROFILES)


def set_tbl0(svc, profile_name, log_fn=print):
    set_tbl_entry(svc, TBL0_ADDR, 0x00, TBL0_PROFILES, profile_name, "TBL0 ", log_fn=log_fn)


def read_tbl18(svc):
    return read_tbl_entry(svc, TBL18_ADDR, TBL18_PROFILES)


def set_tbl18(svc, profile_name, log_fn=print):
    set_tbl_entry(svc, TBL18_ADDR, 0x12, TBL18_PROFILES, profile_name, "TBL18", log_fn=log_fn)


def parse_adaptive_cave_powers(cave_full):
    if len(cave_full) < 0x1E0:
        return None
    pf_low = decode_movw_r0(cave_full[ADAPTIVE_OFF_PF_LOW : ADAPTIVE_OFF_PF_LOW + 4])
    pf_fallback = decode_movw_r0(cave_full[ADAPTIVE_OFF_PF_FALLBACK : ADAPTIVE_OFF_PF_FALLBACK + 4])
    if pf_low is None or pf_fallback is None:
        return None
    if cave_full[ADAPTIVE_OFF_PF_MID + 1] != 0x20 or cave_full[ADAPTIVE_OFF_PF_HIGH + 1] != 0x20:
        return None
    pf_mid = cave_full[ADAPTIVE_OFF_PF_MID]
    pf_high = cave_full[ADAPTIVE_OFF_PF_HIGH]
    if not (1 <= pf_low <= 4095 and 1 <= pf_mid <= 255 and 1 <= pf_high <= 255 and 1 <= pf_fallback <= 4095):
        return None
    return pf_low, pf_mid, pf_high, pf_fallback


def classify_cave(cave_full):
    if all(b == 0 for b in cave_full):
        return "ZERO"
    if cave_full[:16] == STUB and all(b == 0 for b in cave_full[16:]):
        return "STUB"
    if cave_full[:16] == STUB and cave_full[0x12:0x14] == bytes.fromhex("0088"):
        return "ADAPTIVE_OLD"
    return "OTHER"


def classify_adaptive_cave(adapt_full):
    if all(b == 0 for b in adapt_full):
        return "ZERO"
    pwrs = parse_adaptive_cave_powers(adapt_full)
    if pwrs is not None:
        ref_adapt = build_adaptive_cave(
            pf_low=pwrs[0], pf_mid=pwrs[1], pf_high=pwrs[2], pf_fallback=pwrs[3]
        )
        if adapt_full[:0x1E0] == ref_adapt[:0x1E0]:
            return "ADAPTIVE_V45"
    if adapt_full[2:6] == bytes.fromhex("00887047"):
        return "ADAPTIVE_OLD"
    return "OTHER"


def parse_pf_buf(buf):
    pwr = struct.unpack_from("<H", buf, 0)[0]
    amb = struct.unpack_from("<144H", buf, 2)
    fl = struct.unpack_from("<144H", buf, 0x122)
    diffs = [f - a for a, f in zip(amb, fl)]
    ev, av, tv, sv = struct.unpack_from("<4h", buf, 0x242)
    return {
        "pwr": pwr,
        "amb_avg": sum(amb) // 144,
        "amb_max": max(amb),
        "amb_clip": sum(1 for x in amb if x == 0xFFFF),
        "fl_avg": sum(fl) // 144,
        "fl_max": max(fl),
        "fl_clip": sum(1 for x in fl if x == 0xFFFF),
        "dmax": max(diffs),
        "ev": ev,
        "av": av,
        "tv": tv,
        "sv": sv,
    }


def format_pf_buf(label, buf):
    p = parse_pf_buf(buf) if isinstance(buf, (bytes, bytearray)) else buf
    return (
        f"  {label:8s}  : pwr={p['pwr']:3d} | amb(avg={p['amb_avg']:5d} max={p['amb_max']:5d} clip={p['amb_clip']:2d}) "
        f"| fl(avg={p['fl_avg']:5d} max={p['fl_max']:5d} clip={p['fl_clip']:2d}) "
        f"| dmax={p['dmax']:6d} | ev={p['ev']} av={p['av']} tv={p['tv']} sv={p['sv']}"
    )


def detect_mode_info(
    cur_map,
    cave_tag,
    tbl_tag,
    tbl18_tag="STOCK",
    flash120_tag="ZERO",
    flash120_hooked=False,
    adapt_tag="ZERO",
    mburst_active=False,
):
    stock_map = {addr: orig for addr, orig, _, _ in PATCH_SPECS}
    if flash120_hooked and flash120_tag in ("FLASH120_EVF", "FLASH120_DFD"):
        fps_mode = "flash120"
        dfd120 = (flash120_tag == "FLASH120_DFD")
        hi_name = "DFD120" if dfd120 else "EVF120"
        fps_tag = f"flash120/{hi_name}"
    elif tbl_tag != "STOCK" and tbl18_tag != "STOCK":
        fps_mode = "always120"
        fps_tag = f"always120/{tbl_tag}"
        dfd120 = (tbl_tag == "DFD120" or tbl18_tag == "DFD120")
    elif tbl_tag == "STOCK" and tbl18_tag != "STOCK":
        fps_mode = "eco120"
        fps_tag = f"eco120/{tbl18_tag}"
        dfd120 = (tbl18_tag == "DFD120")
    else:
        fps_mode = "stock60"
        fps_tag = "stock60"
        dfd120 = False

    no_min_clamp = (cur_map[0x864C9034] == bytes.fromhex("00e0"))
    pwr_imm = decode_movw_r0(cur_map[0x864C90CA])
    eff_pwr = pwr_imm if cur_map[0x864C90C8] == bytes.fromhex("00bf") else 150
    mb_suffix = " + M-BURST v1.4" if mburst_active else ""

    if cur_map == stock_map and tbl_tag == "STOCK" and tbl18_tag == "STOCK" and not flash120_hooked:
        return {
            "mode_id": "stock",
            "fps_mode": fps_mode,
            "dfd120": dfd120,
            "no_min_clamp": no_min_clamp,
            "pf_power": eff_pwr,
            "pf_custom": False,
            "m_burst": bool(mburst_active),
            "summary": f"STOCK (dual ~185ms){mb_suffix}",
        }

    if (
        adapt_tag in ("ADAPTIVE_V45", "ADAPTIVE_OLD")
        and cur_map[0x864C90CA] == BL_GET_PF
        and cur_map[0x864C923E] == BL_OUT6_ENTRY
        and cur_map[0x864C9254] == BL_DECIDE
        and cur_map[0x864C9346] == BL_OUT6_COMMIT
        and cur_map[0x864C93B6] == BL_AE_READY
        and cur_map[0x864C9604] == B_CAVE
    ):
        ver = "v4.5" if adapt_tag == "ADAPTIVE_V45" else "v4.4-old"
        return {
            "mode_id": "adaptive",
            "fps_mode": fps_mode,
            "dfd120": dfd120,
            "no_min_clamp": no_min_clamp,
            "pf_power": None,
            "pf_custom": False,
            "m_burst": bool(mburst_active),
            "summary": f"ADAPTIVE-{ver} ({fps_tag}, Sv-Av-Dv + bounce/dist-guard + dynamic -2EV){mb_suffix}",
        }

    if (
        cave_tag == "ADAPTIVE_OLD"
        and cur_map[0x864C90CA] in BL_GET_PF_LEGACY
        and cur_map[0x864C9254] in BL_DECIDE_LEGACY
        and cur_map[0x864C93B6] in BL_AE_READY_LEGACY
        and cur_map[0x864C9604] == B_CAVE
    ):
        return {
            "mode_id": "adaptive",
            "fps_mode": fps_mode,
            "dfd120": dfd120,
            "no_min_clamp": no_min_clamp,
            "pf_power": None,
            "pf_custom": False,
            "m_burst": bool(mburst_active),
            "summary": f"ADAPTIVE-old ({fps_tag}, legacy cave @0x86378000){mb_suffix}",
        }

    no_split = (cur_map[0x864C9080] == bytes.fromhex("0020")) or (cur_map[0x864C98F6] == bytes.fromhex("07e0"))
    single = cur_map[0x864C90EE] == bytes.fromhex("00bf")
    skip_ae = cur_map[0x864C9254] == bytes.fromhex("00bf00bf") and cur_map[0x864C93C0] == bytes.fromhex("00bf")
    keep_ae = cur_map[0x864C9254] == bytes.fromhex("2df25bfc") and cur_map[0x864C93C0] == bytes.fromhex("00d9")
    skip_out3 = cur_map[0x864C9604] == B_CAVE and cave_tag in ("STUB", "ADAPTIVE_OLD")
    keep_out3 = cur_map[0x864C9604] == bytes.fromhex("0320cfe0")

    if cur_map == stock_map:
        mode_id = "stock"
        pf_custom = False
        summary = f"STOCK ({fps_tag}){mb_suffix}"
    elif no_split and not single and keep_ae and keep_out3:
        mode_id = "stock-opt"
        pf_custom = (cur_map[0x864C90C8] == bytes.fromhex("00bf"))
        summary = f"STOCK-OPT (dual {fps_tag}, pf1={eff_pwr}, ~80-95ms){mb_suffix}"
    elif no_split and single and keep_ae and skip_out3:
        mode_id = "safe-single"
        pf_custom = (eff_pwr != 280)
        summary = f"SAFE-SINGLE ({fps_tag}, pf1={eff_pwr}, -2EV kept, ~45-59ms){mb_suffix}"
    else:
        mode_id = "custom"
        pf_custom = (cur_map[0x864C90C8] == bytes.fromhex("00bf"))
        summary = f"CUSTOM/MIXED (fps={fps_tag}, cave={cave_tag}, pf1={eff_pwr}){mb_suffix}"

    return {
        "mode_id": mode_id,
        "fps_mode": fps_mode,
        "dfd120": dfd120,
        "no_min_clamp": no_min_clamp,
        "pf_power": eff_pwr,
        "pf_custom": pf_custom,
        "m_burst": bool(mburst_active),
        "summary": summary,
    }


def detect_mode(cur_map, cave_tag, tbl_tag, tbl18_tag="STOCK"):
    return detect_mode_info(cur_map, cave_tag, tbl_tag, tbl18_tag)["summary"]


def read_live_flash_sensor(svc):
    """Lightweight read of live hotshoe flash state, bounce byte [ext+0x24], and lens focus distance."""
    ui_cmd = r16(svc, EXT_FLASH_DET_ADDR)
    flash_on = ((ui_cmd & 0xFF) > 4)
    ext_b24 = rd(svc, EXT_FLASH_STRUCT_ADDR + 0x24, 1)[0]
    focus_mm_raw = struct.unpack("<I", rd(svc, FOCUS_DIST_ADDR, 4))[0]
    focus_valid = (50 <= focus_mm_raw < 0x80000000)
    focus_mm = focus_mm_raw if focus_valid else 0
    bounce_live = (ext_b24 != 0) and ((ext_b24 & 1) == 0)
    return {
        "ui_cmd": ui_cmd,
        "flash_on": flash_on,
        "ext_b24": ext_b24,
        "bounce": bounce_live,
        "focus_mm_raw": focus_mm_raw,
        "focus_valid": focus_valid,
        "focus_mm": focus_mm,
    }


def read_status_snapshot(svc):
    cave_full = rd(svc, CAVE, CAVE_SIZE)
    cave_tag = classify_cave(cave_full)
    adapt_full = rd(svc, ADAPTIVE_CAVE, ADAPTIVE_CAVE_SIZE)
    adapt_tag = classify_adaptive_cave(adapt_full)

    cur_map = {}
    patches = []
    for addr, orig, _, desc in PATCH_SPECS:
        got = rb(svc, addr, len(orig))
        cur_map[addr] = got
        if addr == 0x864C90CA:
            if got == BL_GET_PF:
                tag = "ADAPTIVE"
            elif got in BL_GET_PF_LEGACY:
                tag = "ADAPT-OLD"
            else:
                imm = decode_movw_r0(got)
                tag = f"IMM={imm}" if imm is not None else f"UNK({got.hex()})"
        elif addr == 0x864C923E and got == BL_OUT6_ENTRY:
            tag = "ADAPTIVE"
        elif addr == 0x864C9254 and got == BL_DECIDE:
            tag = "ADAPTIVE"
        elif addr == 0x864C9346 and got == BL_OUT6_COMMIT:
            tag = "ADAPTIVE"
        elif addr == 0x864C93B6 and got == BL_AE_READY:
            tag = "ADAPTIVE"
        elif got == orig:
            tag = "STOCK"
        elif is_valid_patch_bytes(addr, got):
            tag = "PATCHED"
        else:
            tag = f"UNK({got.hex()})"
        patches.append({"addr": addr, "orig": orig, "got": got, "tag": tag, "desc": desc})

    _, (f1, sidx, tbl_fps, cfg), tbl_tag = read_tbl0(svc)
    _, (f18, sidx18, fps18, cfg18), tbl18_tag = read_tbl18(svc)
    f120_cave = rd(svc, FLASH120_CAVE, FLASH120_CAVE_SIZE)
    f120_tag = classify_flash120_cave(f120_cave)
    f120_hook_got = rb(svc, FLASH120_HOOK_ADDR, 4)
    f120_hooked = (f120_hook_got == BL_FLASH120)
    f120_state = None
    if f120_tag in ("FLASH120_EVF", "FLASH120_DFD"):
        hits, last_ext, switches, active, dfd_flag, pend_nudge, _ = struct.unpack_from("<IIIBBBB", f120_cave, 0xF0)
        f120_state = {
            "tag": f120_tag,
            "hooked": f120_hooked,
            "hook_bytes": f120_hook_got,
            "hits": hits,
            "last_ext18": last_ext,
            "switches": switches,
            "active": active,
            "dfd120": bool(dfd_flag),
            "pending_nudge": pend_nudge,
        }

    # MBURST v1.4 (修复闪光灯M档连拍降速)
    mb_cave = rd(svc, MBURST_CAVE, MBURST_CAVE_SIZE)
    mb_tag = classify_mburst_cave(mb_cave)
    mb_hooks = []
    mb_hooked_count = 0
    for addr, orig, _sym, desc in MBURST_HOOK_SPECS:
        got = rb(svc, addr, 4)
        if got == MBURST_HOOK_PATCHES[addr]:
            htag = "MBURST"
            mb_hooked_count += 1
        elif got == orig:
            htag = "STOCK"
        elif is_valid_mburst_hook_bytes(addr, got, orig):
            htag = "MB-OLD"
        else:
            htag = f"UNK({got.hex()})"
        mb_hooks.append({"addr": addr, "orig": orig, "got": got, "tag": htag, "desc": desc})

    cap_mode_live = struct.unpack("<I", rd(svc, MBURST_CAP_MODE_ADDR, 4))[0]
    burst_lv_mode_live = struct.unpack("<I", rd(svc, MBURST_LV_MODE_ADDR, 4))[0]
    mb_state = None
    mb_enabled = False
    if mb_tag == "MBURST_V14":
        magic, uh, bh, lh, ch, sh, qh, ah, sc, wm, lm, lr, la, ridx = struct.unpack_from(
            "<IHHHHHHIIBBBBI", mb_cave, MBURST_STATE_ADDR - MBURST_CAVE
        )
        mb_enabled = bool(magic & 1)
        ts_arm = struct.unpack_from("<8I", mb_cave, MBURST_STATE_ADDR - MBURST_CAVE + 0x20)
        ts_up = struct.unpack_from("<8I", mb_cave, MBURST_STATE_ADDR - MBURST_CAVE + 0x40)
        ts_sk = struct.unpack_from("<8I", mb_cave, MBURST_STATE_ADDR - MBURST_CAVE + 0x60)
        n_ring = min(ridx, 8)
        burst_dts = []
        if n_ring >= 2:
            idxs = [(ridx - n_ring + i) & 7 for i in range(n_ring)]
            all_dts = [mburst_ticks_to_ms(ts_arm[idxs[i - 1]], ts_arm[idxs[i]]) for i in range(1, n_ring)]
            burst_dts = [dt for dt in all_dts if 40.0 <= dt < 1500.0]
        avg_ms = (sum(burst_dts) / len(burst_dts)) if burst_dts else None
        avg_fps = (1000.0 / avg_ms) if avg_ms else None
        mb_state = {
            "magic": magic,
            "enabled": mb_enabled,
            "upper_hits": uh,
            "burst_lv_hits": bh,
            "lv_hits": lh,
            "cap_hits": ch,
            "skip_hits": sh,
            "seq_hits": qh,
            "arm_hits": ah,
            "shot_count": sc,
            "who_mask": wm,
            "last_mode": lm,
            "last_rdy": lr,
            "last_arm_before": la,
            "ring_idx": ridx,
            "burst_intervals": len(burst_dts),
            "avg_ms": avg_ms,
            "avg_fps": avg_fps,
        }
    mb_active = (mb_tag == "MBURST_V14") and (mb_hooked_count == len(MBURST_HOOK_SPECS)) and mb_enabled
    mburst_info = {
        "cave_tag": mb_tag,
        "hooks": mb_hooks,
        "hooked_count": mb_hooked_count,
        "total_hooks": len(MBURST_HOOK_SPECS),
        "active": mb_active,
        "cap_mode": cap_mode_live,
        "burst_lv_mode": burst_lv_mode_live,
        "state": mb_state,
    }

    mode_info = detect_mode_info(
        cur_map,
        cave_tag,
        tbl_tag,
        tbl18_tag,
        f120_tag,
        f120_hooked,
        adapt_tag=adapt_tag,
        mburst_active=mb_active,
    )

    adaptive_state = None
    if adapt_tag in ("ADAPTIVE_V45", "ADAPTIVE_OLD"):
        (
            pf_pwr, skip_ae, tier, amb_max, bright_cnt, bright_min,
            live_sv, amb_thresh, hits, act_av, eff_sens, out6_hits,
            dist_mm, dv_val, bounce_flag, bounce_report_flag,
        ) = struct.unpack_from("<HBBHBBhHIhhIHhBB", adapt_full, 0x1E0)
        pwrs = parse_adaptive_cave_powers(adapt_full) if adapt_tag == "ADAPTIVE_V45" else None
        pf_low, pf_mid, pf_high, pf_fallback = pwrs if pwrs else (
            DEFAULT_ADAPTIVE_PF_LOW, DEFAULT_ADAPTIVE_PF_MID, DEFAULT_ADAPTIVE_PF_HIGH, DEFAULT_ADAPTIVE_PF_FALLBACK
        )
        tier_s = {
            0: f"FALLBACK-BRIGHT(-2EV/{pf_pwr})",
            1: f"FAST-LOW({pf_low})",
            2: f"FAST-MID({pf_mid})",
            3: f"FAST-HIGH({pf_high})",
            4: f"FALLBACK-UNSTABLE(-2EV/{pf_pwr})",
            5: f"FALLBACK-CLOSE(-2EV/{pf_pwr})",
        }.get(tier, f"T{tier}")
        bounce_report_en = bool(bounce_report_flag) if adapt_tag == "ADAPTIVE_V45" else True
        adaptive_state = {
            "version": "v4.5" if adapt_tag == "ADAPTIVE_V45" else "v4.4-old",
            "pf_pwr": pf_pwr,
            "skip_ae": skip_ae,
            "tier": tier,
            "tier_name": tier_s,
            "amb_max": amb_max,
            "bright_cnt": bright_cnt,
            "bright_min": bright_min,
            "live_sv": live_sv,
            "act_av": act_av,
            "eff_sens": eff_sens,
            "out6_hits": out6_hits,
            "dist_mm": dist_mm,
            "dv": dv_val,
            "bounce_state": bounce_flag,         # 0=DIRECT, 1=BOUNCE, 2=COMPAT(no bounce report)
            "bounce": (bounce_flag == 1),
            "bounce_report": bounce_report_en,
            "amb_thresh": amb_thresh,
            "hits": hits,
            "pf_low": pf_low,
            "pf_mid": pf_mid,
            "pf_high": pf_high,
            "pf_fallback": pf_fallback,
        }
    elif cave_tag == "ADAPTIVE_OLD":
        pf_pwr, skip_ae, tier, amb_max, bright_cnt, bright_min, live_sv, amb_thresh, hits = struct.unpack_from(
            "<HBBHBBhHI", cave_full, 0xF0
        )
        pf_low, pf_mid, pf_high, pf_fallback = (
            DEFAULT_ADAPTIVE_PF_LOW, DEFAULT_ADAPTIVE_PF_MID, DEFAULT_ADAPTIVE_PF_HIGH, DEFAULT_ADAPTIVE_PF_FALLBACK
        )
        tier_s = {
            0: f"FALLBACK-BRIGHT(-2EV/{pf_fallback})",
            1: f"FAST-LOW-SV({pf_low})",
            2: f"FAST-MID-SV({pf_mid})",
            3: f"FAST-HIGH-SV({pf_high})",
            4: f"FALLBACK-UNSTABLE(-2EV/{pf_fallback})",
        }.get(tier, f"T{tier}")
        adaptive_state = {
            "version": "old",
            "pf_pwr": pf_pwr,
            "skip_ae": skip_ae,
            "tier": tier,
            "tier_name": tier_s,
            "amb_max": amb_max,
            "bright_cnt": bright_cnt,
            "bright_min": bright_min,
            "live_sv": live_sv,
            "act_av": None,
            "eff_sens": None,
            "out6_hits": 0,
            "amb_thresh": amb_thresh,
            "hits": hits,
            "pf_low": pf_low,
            "pf_mid": pf_mid,
            "pf_high": pf_high,
            "pf_fallback": pf_fallback,
        }

    b_aa = rd(svc, 0x08AABA48, 0x50)
    b_ac = rd(svc, 0x08AAC218, 0x20)
    b_b4_all = rd(svc, 0x08B44000, 0x800)
    req0 = struct.unpack_from("<I", b_aa, 0)[0]
    req15 = struct.unpack_from("<I", b_aa, 15 * 4)[0]
    active_slots = [i for i in range(20) if struct.unpack_from("<I", b_aa, i * 4)[0] != 0]
    m_req, m_act = struct.unpack_from("<II", b_ac, 0)
    fps_live = struct.unpack_from("<I", b_b4_all, 0x240)[0]

    sl_tv = struct.unpack_from("<h", b_b4_all, 0x272)[0]
    sl_av = struct.unpack_from("<h", b_b4_all, 0x27A)[0]
    out6_flag = struct.unpack_from("<H", b_b4_all, 0x284)[0]
    sl_sv = struct.unpack_from("<h", b_b4_all, 0x2A8)[0]
    act_av, _act_unk, act_tv, act_sv = struct.unpack_from("<4h", b_b4_all, 0x746)
    focus_mm_raw = struct.unpack("<I", rd(svc, FOCUS_DIST_ADDR, 4))[0]
    focus_valid = (50 <= focus_mm_raw < 0x80000000)
    focus_mm = focus_mm_raw if focus_valid else 0
    ext_b24 = rd(svc, EXT_FLASH_STRUCT_ADDR + 0x24, 1)[0]
    bounce_live = (ext_b24 != 0) and ((ext_b24 & 1) == 0)

    b_ext = rd(svc, 0x08CA972C, 0x20)
    b_diag = rd(svc, 0x08C9AA98, 0x60)
    ui_cmd = r16(svc, 0x08CC1824)
    ctrl = b_b4_all[0x417]
    ctrl_s = "TTL" if ctrl == 0 else ("M" if ctrl == 3 else f"ctrl={ctrl}")
    ui_s = {0x0105: "OFF", 0x0106: "ON", 0x010F: "REDEYE"}.get(ui_cmd, f"{ui_cmd:#06x}")
    chosen_pf = b_diag[2]
    b_diag_hi = rd(svc, 0x08C9A928, 0x20)
    gn_norm = struct.unpack_from("<H", b_diag_hi, 0x0A)[0]   # +0x79a
    sent_pwr = struct.unpack_from("<H", b_diag, 0x0C)[0]     # +0x90c
    calc_pwr = struct.unpack_from("<H", b_diag, 0x2A)[0]     # +0x92a
    ae_err = r16(svc, 0x08C9AB0A)                            # +0x972

    pf1 = parse_pf_buf(rd(svc, PF1_BUF_ADDR, 0x250))
    pf2 = parse_pf_buf(rd(svc, PF2_BUF_ADDR, 0x250)) if chosen_pf in (0x02, 0x0B) else None

    return {
        "cave_tag": cave_tag,
        "cave_head": cave_full[:16],
        "adapt_tag": adapt_tag,
        "patches": patches,
        "tbl0": {"tag": tbl_tag, "f1": f1, "sidx": sidx, "fps": tbl_fps, "cfg": cfg},
        "tbl18": {"tag": tbl18_tag, "f1": f18, "sidx": sidx18, "fps": fps18, "cfg": cfg18},
        "flash120": {
            "cave_tag": f120_tag,
            "hook_got": f120_hook_got,
            "hooked": f120_hooked,
            "state": f120_state,
        },
        "mburst": mburst_info,
        "mode_info": mode_info,
        "adaptive": adaptive_state,
        "liveview": {
            "req0": req0,
            "req15": req15,
            "active_slots": active_slots,
            "mode_req": m_req,
            "mode_act": m_act,
            "live_fps": fps_live,
        },
        "ae": {
            "sl_av": sl_av,
            "sl_tv": sl_tv,
            "sl_sv": sl_sv,
            "act_av": act_av,
            "act_tv": act_tv,
            "act_sv": act_sv,
            "out6_flag": out6_flag,
            "focus_mm": focus_mm,
            "focus_mm_raw": focus_mm_raw,
            "focus_valid": focus_valid,
            "ext_b24": ext_b24,
            "bounce": bounce_live,
        },
        "camera": {
            "ctrl": ctrl_s,
            "ui": ui_s,
            "handler": struct.unpack_from("<H", b_diag, 0)[0],
            "chosen_pf": chosen_pf,
            "diag_fps": struct.unpack_from("<H", b_diag, 0x5A)[0],
            "ext18": struct.unpack_from("<I", b_ext, 0x18)[0],
            "ae_err": ae_err,
            "gn100": gn_norm,
            "calc_pwr": calc_pwr,
            "sent_pwr": sent_pwr,
        },
        "pf1": pf1,
        "pf2": pf2,
    }


def print_status(svc, snap=None, log_fn=print):
    if snap is None:
        snap = read_status_snapshot(svc)
    log_fn(f"  CAVE {CAVE:#010x}: [{snap['cave_tag']}] head={snap['cave_head'].hex()}")
    if snap.get("adapt_tag", "ZERO") != "ZERO":
        log_fn(f"  ADPT {ADAPTIVE_CAVE:#010x}: [{snap['adapt_tag']}]")
    for p in snap["patches"]:
        log_fn(f"  {p['addr']:#010x}: {p['got'].hex():8s} [{p['tag']:8s}] {p['desc']}")

    t0 = snap["tbl0"]
    t18 = snap["tbl18"]
    log_fn(f"  TBL0  {TBL0_ADDR:#010x}: [{t0['tag']:6s}] sensor_idx={t0['sidx']} fps={t0['fps']} f1={t0['f1']} cfg={t0['cfg']:#010x}")
    log_fn(f"  TBL18 {TBL18_ADDR:#010x}: [{t18['tag']:6s}] sensor_idx={t18['sidx']} fps={t18['fps']} f1={t18['f1']} cfg={t18['cfg']:#010x}")
    f120 = snap.get("flash120")
    if f120 is not None and (f120["hooked"] or f120["cave_tag"] != "ZERO"):
        st = f120["state"]
        if st:
            act_s = "120fps(ON)" if st["active"] == 1 else ("60fps(OFF)" if st["active"] == 0 else "WAIT")
            log_fn(
                f"  FLASH120  : [{f120['cave_tag']}] hook={f120['hook_got'].hex()} "
                f"| hits={st['hits']} switches={st['switches']} pend={st['pending_nudge']} last_ui_cmd={st['last_ext18']:#x} -> {act_s}"
            )
        else:
            log_fn(f"  FLASH120  : [{f120['cave_tag']}] hook={f120['hook_got'].hex()}")
    mb = snap.get("mburst")
    if mb is not None and (mb["cave_tag"] != "ZERO" or mb["hooked_count"] > 0):
        st = mb["state"]
        act_s = "ACTIVE" if mb["active"] else ("PARTIAL" if mb["hooked_count"] > 0 else "INACTIVE")
        lv_s = "2(No-LV ~7fps)" if mb["burst_lv_mode"] == 2 else ("1(LV 5fps)" if mb["burst_lv_mode"] == 1 else str(mb["burst_lv_mode"]))
        if st:
            fps_s = (
                f" | recent={st['avg_ms']:.1f}ms ({st['avg_fps']:.2f}fps, {st['burst_intervals']}段)"
                if st["avg_ms"] is not None
                else ""
            )
            log_fn(
                f"  M-BURST   : [{mb['cave_tag']}] {act_s} ({mb['hooked_count']}/{mb['total_hooks']} hooks) "
                f"| cap_mode={mb['cap_mode']:#06x} lv_mode={lv_s} "
                f"| blv={st['burst_lv_hits']} cap={st['cap_hits']} up={st['upper_hits']} lv={st['lv_hits']} "
                f"seq={st['seq_hits']} skip={st['skip_hits']} arm={st['arm_hits']} shots={st['shot_count']}{fps_s}"
            )
        else:
            log_fn(
                f"  M-BURST   : [{mb['cave_tag']}] {act_s} ({mb['hooked_count']}/{mb['total_hooks']} hooks) "
                f"| cap_mode={mb['cap_mode']:#06x} lv_mode={lv_s}"
            )
    log_fn(f"  PATCH MODE: {snap['mode_info']['summary']}")

    ad = snap["adaptive"]
    if ad is not None:
        if ad["version"] in ("v4.5", "v4.4-old"):
            d_mm = ad["dist_mm"]
            d_s = "inf" if d_mm >= 65000 else (f"{d_mm/1000:.2f}m" if d_mm > 0 else "N/A")
            bs = ad.get("bounce_state", 1 if ad["bounce"] else 0)
            b_s = {0: "DIRECT", 1: "BOUNCE", 2: "NO-RPT/COMPAT"}.get(bs, f"B{bs}")
            br_s = "ON" if ad.get("bounce_report", True) else "OFF(Dv=0)"
            log_fn(
                f"  ADAPTIVE  : hits={ad['hits']} (out6={ad['out6_hits']}) | bright={ad['bright_cnt']}/{ad['bright_min']} "
                f"(max={ad['amb_max']} vs {ad['amb_thresh']}) | bounce_rpt={br_s} "
                f"| sv={ad['live_sv']} av={ad['act_av']} D={d_s}({b_s},Dv={ad['dv']:+d}) R={ad['eff_sens']:+d} "
                f"-> {ad['tier_name']} (pf_pwr={ad['pf_pwr']}, skip_ae={ad['skip_ae']})"
            )
            if (ad["pf_low"], ad["pf_mid"], ad["pf_high"], ad["pf_fallback"]) != (
                DEFAULT_ADAPTIVE_PF_LOW, DEFAULT_ADAPTIVE_PF_MID, DEFAULT_ADAPTIVE_PF_HIGH, DEFAULT_ADAPTIVE_PF_FALLBACK
            ):
                log_fn(
                    f"  ADAPT-PWR : low={ad['pf_low']} mid={ad['pf_mid']} high={ad['pf_high']} fallback={ad['pf_fallback']}"
                )
        else:
            log_fn(
                f"  ADAPTIVEold: hits={ad['hits']} | bright={ad['bright_cnt']}/{ad['bright_min']} "
                f"max={ad['amb_max']} | live_sv={ad['live_sv']} | pf={ad['pf_pwr']} skip_ae={ad['skip_ae']}"
            )

    lv = snap["liveview"]
    log_fn(
        f"  LIVEVIEW  : req[0]={lv['req0']} req[15]={lv['req15']} slots={lv['active_slots']} | "
        f"sensor_mode=({lv['mode_req']},{lv['mode_act']}) | live_fps={lv['live_fps']}"
    )

    ae = snap.get("ae")
    if ae is not None:
        fm = ae.get("focus_mm", 0)
        fm_raw = ae.get("focus_mm_raw", fm)
        if not ae.get("focus_valid", fm > 0):
            fm_s = f"N/A(raw={fm_raw:#x})" if fm_raw != 0 else "N/A"
        else:
            fm_s = "inf" if fm >= 0x7FFFF000 else f"{fm/1000:.2f}m({fm}mm)"
        b24 = ae.get("ext_b24", 0)
        b_live = "UNPOP(0x00)" if b24 == 0 else (f"BOUNCE({b24:#04x})" if ae.get("bounce") else f"DIRECT({b24:#04x})")
        log_fn(
            f"  LIVE AE   : SL(av={ae['sl_av']} tv={ae['sl_tv']} sv={ae['sl_sv']}) | "
            f"ACT(av={ae['act_av']} tv={ae['act_tv']} sv={ae['act_sv']}) | "
            f"diff(tv={ae['sl_tv'] - ae['act_tv']:+d}, sv={ae['sl_sv'] - ae['act_sv']:+d}) | "
            f"out6={ae['out6_flag']} | D={fm_s} head={b_live}"
        )

    cam = snap["camera"]
    log_fn(
        f"  CAMERA    : {cam['ctrl']} / {cam['ui']} | handler={cam['handler']:#x} "
        f"chosen_pf={cam['chosen_pf']:#x} diag_fps={cam['diag_fps']} "
        f"ext18={cam['ext18']:#x} ae_err={cam['ae_err']:#x} | main_pwr: gn100={cam['gn100']} calc={cam['calc_pwr']} sent={cam['sent_pwr']}"
    )

    log_fn(format_pf_buf("LAST PF1", snap["pf1"]))
    if snap["pf2"] is not None:
        log_fn(format_pf_buf("LAST PF2", snap["pf2"]))
    return snap


def _write_cave_diff_at(svc, base_addr, target_bytes):
    cur = rd(svc, base_addr, len(target_bytes))
    written = 0
    for off in range(0, len(target_bytes), 2):
        if cur[off : off + 2] != target_bytes[off : off + 2]:
            wb(svc, base_addr + off, target_bytes[off : off + 2])
            written += 2
    return written


def _write_cave_diff(svc, target_bytes):
    return _write_cave_diff_at(svc, CAVE, target_bytes)


def _replace_flash120_hook_staged(svc, desired):
    """3-step tear-free 16-bit write using 00e0 (b +4) staging, identical to _settings_hook.py."""
    live = rb(svc, FLASH120_HOOK_ADDR, 4)
    if live == desired:
        return False
    valid = {
        FLASH120_HOOK_ORIG,
        BL_FLASH120,
        FLASH120_HOOK_STAGE + FLASH120_HOOK_ORIG[2:],
        FLASH120_HOOK_STAGE + BL_FLASH120[2:],
    }
    if live not in valid:
        raise SystemExit(
            f"ABORT: unexpected bytes {live.hex()} at {FLASH120_HOOK_ADDR:#010x} (expected {FLASH120_HOOK_ORIG.hex()})"
        )
    if live[:2] == desired[:2]:
        wb(svc, FLASH120_HOOK_ADDR + 2, desired[2:])
        return True
    if live[:2] != FLASH120_HOOK_STAGE:
        wb(svc, FLASH120_HOOK_ADDR, FLASH120_HOOK_STAGE)
    if live[2:] != desired[2:]:
        wb(svc, FLASH120_HOOK_ADDR + 2, desired[2:])
    wb(svc, FLASH120_HOOK_ADDR, desired[:2])
    return True


def _detach_flash120(svc, log_fn=print):
    if _replace_flash120_hook_staged(svc, FLASH120_HOOK_ORIG):
        log_fn(f"  Restored FLASH120 hook {FLASH120_HOOK_ADDR:#010x} -> {FLASH120_HOOK_ORIG.hex()} (staged) OK")
    f120_cur = rd(svc, FLASH120_CAVE, FLASH120_CAVE_SIZE)
    f120_tag = classify_flash120_cave(f120_cur)
    if f120_tag in ("FLASH120_EVF", "FLASH120_DFD", "FLASH120_OLD"):
        n = _write_cave_diff_at(svc, FLASH120_CAVE, bytes(FLASH120_CAVE_SIZE))
        log_fn(f"  Zeroed FLASH120 cave {FLASH120_CAVE:#010x} ({n}B) OK")


def _install_flash120(svc, dfd120=False, log_fn=print):
    hook_got = rb(svc, FLASH120_HOOK_ADDR, 4)
    valid = {
        FLASH120_HOOK_ORIG,
        BL_FLASH120,
        FLASH120_HOOK_STAGE + FLASH120_HOOK_ORIG[2:],
        FLASH120_HOOK_STAGE + BL_FLASH120[2:],
    }
    if hook_got not in valid:
        raise SystemExit(
            f"ABORT: unexpected bytes {hook_got.hex()} at {FLASH120_HOOK_ADDR:#010x} (expected {FLASH120_HOOK_ORIG.hex()})"
        )
    f120_cur = rd(svc, FLASH120_CAVE, FLASH120_CAVE_SIZE)
    f120_tag = classify_flash120_cave(f120_cur)
    if f120_tag == "OTHER":
        raise SystemExit(
            f"ABORT: FLASH120 cave {FLASH120_CAVE:#010x}..{FLASH120_CAVE+FLASH120_CAVE_SIZE-1:#010x} contains unknown bytes!"
        )
    payload = build_flash120_cave(dfd120=dfd120)
    if hook_got == BL_FLASH120 and f120_cur[:0xF0] != payload[:0xF0]:
        _replace_flash120_hook_staged(svc, FLASH120_HOOK_ORIG)
        log_fn("  Detached active FLASH120 hook before cave update (staged) OK")
    n = _write_cave_diff_at(svc, FLASH120_CAVE, payload)
    log_fn(f"  Wrote FLASH120 cave @{FLASH120_CAVE:#010x} ({n}B updated, dfd120={dfd120}) OK")
    if _replace_flash120_hook_staged(svc, BL_FLASH120):
        log_fn(f"  Patched FLASH120 hook {FLASH120_HOOK_ADDR:#010x} -> {BL_FLASH120.hex()} (staged) OK")


def _install_mburst(svc, log_fn=print):
    """Safely deploy MBURST v1.4 (修复闪光灯M档连拍降速) into 0x86378700..0x863788FF."""
    # Validate legacy v1.2 hook site (keep stock)
    for addr, stock in MBURST_LEGACY_HOOKS_STOCK.items():
        cur = rb(svc, addr, 4)
        if cur != stock:
            if not is_valid_mburst_hook_bytes(addr, cur, stock):
                raise SystemExit(f"ABORT: unexpected bytes {cur.hex()} at legacy M-burst site {addr:#010x}!")
            wb(svc, addr, stock)
            log_fn(f"  Restored legacy M-burst hook {addr:#010x} -> {stock.hex()} OK")

    # Validate all 8 hook sites before modifying anything
    cur_hooks = {}
    for addr, stock, _, _ in MBURST_HOOK_SPECS:
        cur = rb(svc, addr, 4)
        if not is_valid_mburst_hook_bytes(addr, cur, stock):
            raise SystemExit(
                f"ABORT: unexpected bytes {cur.hex()} at M-burst hook {addr:#010x} (expected {stock.hex()})!"
            )
        cur_hooks[addr] = cur

    cur_cave = rd(svc, MBURST_CAVE, MBURST_CAVE_SIZE)
    cave_tag = classify_mburst_cave(cur_cave)
    if cave_tag == "OTHER":
        raise SystemExit(
            f"ABORT: M-burst cave {MBURST_CAVE:#010x}..{MBURST_CAVE + MBURST_CAVE_SIZE - 1:#010x} contains unknown bytes!"
        )
    if cave_tag == "MBURST_OLD" and (struct.unpack_from("<I", cur_cave, 0x180)[0] >> 16) != 0x4D42:
        if cur_cave[0x1E0:] != b"\x00" * 0x20:
            raise SystemExit("ABORT: M-burst cave tail 0x863788E0..0x863788FF is non-zero!")

    need_cave_rewrite = (cave_tag != "MBURST_V14")
    if need_cave_rewrite:
        # Unhook all 8 sites FIRST before writing cave instructions
        for addr, stock, _, _ in MBURST_HOOK_SPECS:
            if cur_hooks[addr] != stock:
                wb(svc, addr, stock)
                cur_hooks[addr] = stock
        n = _write_cave_diff_at(svc, MBURST_CAVE, _MBURST_REF_CAVE)
        log_fn(f"  Wrote MBURST v1.4 cave @{MBURST_CAVE:#010x} ({n}B updated) OK")
    else:
        cur_magic = struct.unpack_from("<I", cur_cave, MBURST_STATE_ADDR - MBURST_CAVE)[0]
        if cur_magic != MBURST_MAGIC_EN:
            wb(svc, MBURST_STATE_ADDR, struct.pack("<I", MBURST_MAGIC_EN))
            log_fn(f"  Enabled MBURST v1.4 state magic @{MBURST_STATE_ADDR:#010x} -> {MBURST_MAGIC_EN:#010x} OK")
        else:
            log_fn(f"  MBURST v1.4 cave @{MBURST_CAVE:#010x} already up to date (preserving counters)")

    installed = 0
    for addr, _stock, sym, _desc in MBURST_HOOK_SPECS:
        pb = MBURST_HOOK_PATCHES[addr]
        if cur_hooks[addr] != pb:
            wb(svc, addr, pb)
            installed += 1
            log_fn(f"  Patched M-burst {addr:#010x} -> {pb.hex()} ({sym}) OK")
    if installed == 0:
        log_fn(f"  All {len(MBURST_HOOK_SPECS)} MBURST v1.4 hooks already installed OK")


def _detach_mburst(svc, log_fn=print):
    """Safely unhook all 8 MBURST v1.4 hooks (plus legacy v1.2 site) and zero 0x86378700..0x863788FF."""
    for addr, stock in MBURST_LEGACY_HOOKS_STOCK.items():
        cur = rb(svc, addr, 4)
        if cur != stock:
            if not is_valid_mburst_hook_bytes(addr, cur, stock):
                raise SystemExit(f"ABORT: unexpected bytes {cur.hex()} at legacy M-burst site {addr:#010x}!")
            wb(svc, addr, stock)
            log_fn(f"  Restored legacy M-burst hook {addr:#010x} -> {stock.hex()} OK")

    for addr, stock, _, _ in MBURST_HOOK_SPECS:
        cur = rb(svc, addr, 4)
        if cur != stock:
            if not is_valid_mburst_hook_bytes(addr, cur, stock):
                raise SystemExit(f"ABORT: unexpected bytes {cur.hex()} at M-burst hook {addr:#010x}!")
            wb(svc, addr, stock)
            log_fn(f"  Restored M-burst hook {addr:#010x} -> {stock.hex()} OK")

    cur_cave = rd(svc, MBURST_CAVE, MBURST_CAVE_SIZE)
    cave_tag = classify_mburst_cave(cur_cave)
    if cave_tag in ("MBURST_V14", "MBURST_OLD"):
        n = _write_cave_diff_at(svc, MBURST_CAVE, bytes(MBURST_CAVE_SIZE))
        log_fn(f"  Zeroed MBURST cave {MBURST_CAVE:#010x} ({n}B) OK")


def cmd_mburst(svc, enable=True, log_fn=print):
    """Standalone toggle for 修复闪光灯M档连拍降速 (MBURST v1.4) without modifying TTL/FPS patches."""
    if enable:
        _install_mburst(svc, log_fn=log_fn)
        log_fn("ENABLED MBURST v1.4 (修复闪光灯M档连拍降速): AF-S ~6.66fps / AF-C stock-like speed, TTL/OFF pass-through.")
    else:
        _detach_mburst(svc, log_fn=log_fn)
        log_fn("DISABLED MBURST v1.4 (修复闪光灯M档连拍降速): all 8 hooks & cave restored to STOCK.")


def _nudge_slot0_if_active(svc, log_fn=print):
    """Trigger native 60Hz arbitrator (0x866648C6 -> 0x866646B4) to immediately re-apply TBL0 without EVF/MENU."""
    req0 = struct.unpack("<I", rd(svc, REQ_SLOTS_ADDR, 4))[0]
    if req0 == 1:
        # Firmware consumes req[0]=2 -> 1 within ~16ms, so do not assert readback==2!
        svc.exchange_write(s5svc.build_0x9c(REQ_SLOTS_ADDR, 2))
        log_fn("  Nudged req[0]=2 -> immediate TBL0 refresh OK")


def cmd_apply(
    svc,
    mode="adaptive",
    pf_power=None,
    no_min_clamp=False,
    amb_thresh=DEFAULT_AMB_THRESH,
    bright_min=DEFAULT_BRIGHT_MIN,
    fps_mode="always120",
    dfd120=False,
    pf_low=DEFAULT_ADAPTIVE_PF_LOW,
    pf_mid=DEFAULT_ADAPTIVE_PF_MID,
    pf_high=DEFAULT_ADAPTIVE_PF_HIGH,
    pf_fallback=DEFAULT_ADAPTIVE_PF_FALLBACK,
    bounce_report=True,
    m_burst=False,
    log_fn=print,
):
    if fps_mode not in VALID_FPS_MODES:
        raise ValueError(f"Unknown --fps-mode: {fps_mode}. Expected one of {VALID_FPS_MODES}")
    target_map, cave_kind = build_mode_patches(mode, pf_power=pf_power, no_min_clamp=no_min_clamp)

    cave_cur = rd(svc, CAVE, CAVE_SIZE)
    cave_tag = classify_cave(cave_cur)
    if cave_tag == "OTHER":
        raise SystemExit(f"ABORT: cave {CAVE:#010x}..{CAVE+CAVE_SIZE-1:#010x} contains unknown bytes, refusing to overwrite!")
    adapt_cur = rd(svc, ADAPTIVE_CAVE, ADAPTIVE_CAVE_SIZE)
    adapt_tag = classify_adaptive_cave(adapt_cur)
    if adapt_tag == "OTHER":
        raise SystemExit(
            f"ABORT: adaptive cave {ADAPTIVE_CAVE:#010x}..{ADAPTIVE_CAVE+ADAPTIVE_CAVE_SIZE-1:#010x} contains unknown bytes, refusing to overwrite!"
        )

    for addr, orig, _, _ in PATCH_SPECS:
        got = rb(svc, addr, len(orig))
        if not is_valid_patch_bytes(addr, got):
            raise SystemExit(f"ABORT: unexpected bytes {got.hex()} at {addr:#010x}, refusing to patch!")

    # Safe deployment ordering:
    # - Always detach old hooks before rewriting active cave instructions.
    # - Always write target cave BEFORE attaching hooks pointing into it.
    if cave_kind == "ADAPTIVE":
        payload = build_adaptive_cave(
            amb_thresh=amb_thresh,
            bright_min=bright_min,
            pf_low=pf_low,
            pf_mid=pf_mid,
            pf_high=pf_high,
            pf_fallback=pf_fallback,
            bounce_report=bounce_report,
        )
        if cave_tag == "ADAPTIVE_OLD" or adapt_tag == "ADAPTIVE_OLD" or (
            adapt_tag == "ADAPTIVE_V45" and adapt_cur[:0x1E0] != payload[:0x1E0]
        ):
            for addr, orig, _, _ in PATCH_SPECS:
                if addr in (0x864C90CA, 0x864C923E, 0x864C9254, 0x864C9346, 0x864C93B6):
                    wb(svc, addr, orig)
            log_fn("  Detached active ADAPTIVE hooks safely before cave instruction update OK")
        if cave_cur[:16] != STUB:
            wb(svc, CAVE, STUB)
            log_fn(f"  Wrote 16B stub to {CAVE:#010x} OK")
        if any(b != 0 for b in cave_cur[16:]):
            n_old = _write_cave_diff(svc, STUB + bytes(CAVE_SIZE - 16))
            log_fn(f"  Zeroed legacy cave tail 0x86378010..FF ({n_old}B) OK")
        n = _write_cave_diff_at(svc, ADAPTIVE_CAVE, payload)
        log_fn(
            f"  Wrote ADAPTIVE v4.5 cave @{ADAPTIVE_CAVE:#010x} ({n}B updated, amb_thresh={amb_thresh}, "
            f"bright_min={bright_min}, bounce_report={int(bool(bounce_report))}, tiers={pf_low}/{pf_mid}/{pf_high}/fb={pf_fallback}) OK"
        )
        for addr, _, _, _ in PATCH_SPECS:
            wb(svc, addr, target_map[addr])
            log_fn(f"  Patched {addr:#010x} -> {target_map[addr].hex()} OK")
    elif cave_kind == "STUB":
        if cave_cur[:16] != STUB:
            wb(svc, CAVE, STUB)
            log_fn(f"  Wrote 16B stub to {CAVE:#010x} OK")
        for addr, _, _, _ in PATCH_SPECS:
            wb(svc, addr, target_map[addr])
            log_fn(f"  Patched {addr:#010x} -> {target_map[addr].hex()} OK")
        if any(b != 0 for b in cave_cur[16:]):
            n = _write_cave_diff(svc, STUB + bytes(CAVE_SIZE - 16))
            log_fn(f"  Zeroed unused cave tail 0x86378010..FF ({n}B) OK")
        if adapt_tag != "ZERO":
            n_a = _write_cave_diff_at(svc, ADAPTIVE_CAVE, bytes(ADAPTIVE_CAVE_SIZE))
            log_fn(f"  Zeroed unused ADAPTIVE cave {ADAPTIVE_CAVE:#010x} ({n_a}B) OK")
    else:
        for addr, _, _, _ in PATCH_SPECS:
            wb(svc, addr, target_map[addr])
            log_fn(f"  Patched {addr:#010x} -> {target_map[addr].hex()} OK")
        if cave_tag != "ZERO":
            n = _write_cave_diff(svc, bytes(CAVE_SIZE))
            log_fn(f"  Zeroed cave {CAVE:#010x} ({n}B) OK")
        if adapt_tag != "ZERO":
            n_a = _write_cave_diff_at(svc, ADAPTIVE_CAVE, bytes(ADAPTIVE_CAVE_SIZE))
            log_fn(f"  Zeroed ADAPTIVE cave {ADAPTIVE_CAVE:#010x} ({n_a}B) OK")

    hi_prof = "DFD120" if dfd120 else "EVF120"
    if fps_mode == "flash120":
        _install_flash120(svc, dfd120=dfd120, log_fn=log_fn)
        ui_cmd_now = r16(svc, EXT_FLASH_DET_ADDR)
        if (ui_cmd_now & 0xFF) > 4:
            p0, p18 = hi_prof, hi_prof
        else:
            p0, p18 = "STOCK", "STOCK"
        set_tbl0(svc, p0, log_fn=log_fn)
        set_tbl18(svc, p18, log_fn=log_fn)
        _nudge_slot0_if_active(svc, log_fn=log_fn)
        log_fn(f"  FLASH120 initial sync: ui_cmd={ui_cmd_now:#06x} -> tbl0={p0}, tbl18={p18}")
    else:
        _detach_flash120(svc, log_fn=log_fn)
        if fps_mode == "always120":
            p0, p18 = hi_prof, hi_prof
        elif fps_mode == "eco120":
            p0, p18 = "STOCK", hi_prof
        else:
            p0, p18 = "STOCK", "STOCK"
        set_tbl0(svc, p0, log_fn=log_fn)
        set_tbl18(svc, p18, log_fn=log_fn)
        _nudge_slot0_if_active(svc, log_fn=log_fn)

    if m_burst:
        _install_mburst(svc, log_fn=log_fn)
    else:
        _detach_mburst(svc, log_fn=log_fn)

    extra = []
    if mode == "adaptive":
        extra.append(f"amb_thresh={amb_thresh}, bright_min={bright_min}, bounce_report={'ON' if bounce_report else 'OFF'}")
        if (pf_low, pf_mid, pf_high, pf_fallback) != (
            DEFAULT_ADAPTIVE_PF_LOW, DEFAULT_ADAPTIVE_PF_MID, DEFAULT_ADAPTIVE_PF_HIGH, DEFAULT_ADAPTIVE_PF_FALLBACK
        ):
            extra.append(f"tiers={pf_low}/{pf_mid}/{pf_high}/fb={pf_fallback}")
    if pf_power is not None:
        extra.append(f"pf_power={pf_power}")
    if no_min_clamp:
        extra.append("no_min_clamp")
    if m_burst:
        extra.append("m_burst=v1.4")
    note = (", " + ", ".join(extra)) if extra else ""
    exp_idle = 120 if p0 != "STOCK" else 60
    log_fn(f"APPLIED mode={mode}{note}, fps_mode={fps_mode} (tbl0={p0}, tbl18={p18}). (If idle live_fps != {exp_idle}, toggle EVF/MENU once.)")


def cmd_rollback(svc, log_fn=print):
    cave_cur = rd(svc, CAVE, CAVE_SIZE)
    cave_tag = classify_cave(cave_cur)
    adapt_cur = rd(svc, ADAPTIVE_CAVE, ADAPTIVE_CAVE_SIZE)
    adapt_tag = classify_adaptive_cave(adapt_cur)
    for addr, orig, _, _ in PATCH_SPECS:
        got = rb(svc, addr, len(orig))
        if not is_valid_patch_bytes(addr, got):
            raise SystemExit(f"ABORT: unexpected bytes {got.hex()} at {addr:#010x}!")
    # Restore hooks FIRST, then zero caves, then restore data tables
    _detach_mburst(svc, log_fn=log_fn)
    _detach_flash120(svc, log_fn=log_fn)
    for addr, orig, _, _ in PATCH_SPECS:
        wb(svc, addr, orig)
        log_fn(f"  Restored {addr:#010x} -> {orig.hex()} OK")
    if cave_tag in ("STUB", "ADAPTIVE_OLD"):
        n = _write_cave_diff(svc, bytes(CAVE_SIZE))
        log_fn(f"  Zeroed cave {CAVE:#010x} ({n}B) OK")
    if adapt_tag in ("ADAPTIVE_V45", "ADAPTIVE_OLD"):
        n_a = _write_cave_diff_at(svc, ADAPTIVE_CAVE, bytes(ADAPTIVE_CAVE_SIZE))
        log_fn(f"  Zeroed ADAPTIVE cave {ADAPTIVE_CAVE:#010x} ({n_a}B) OK")
    set_tbl0(svc, "STOCK", log_fn=log_fn)
    set_tbl18(svc, "STOCK", log_fn=log_fn)
    _nudge_slot0_if_active(svc, log_fn=log_fn)
    log_fn("FULL ROLLBACK TO STOCK COMPLETE AND VERIFIED.")


def cmd_capture(svc, timeout_s=60.0):
    print_status(svc)
    print(f"\nARMED: waiting up to {timeout_s:.0f}s for TTL flash trigger (req=1)...", flush=True)
    t_start = time.perf_counter()
    t_trig = None
    while True:
        now = time.perf_counter()
        if (now - t_start) > timeout_s:
            print("TIMEOUT: no trigger seen.", flush=True)
            return
        b4 = s5svc.read_mem(svc, 0x08B44000, 1024)
        req = struct.unpack_from("<I", b4, 0x210)[0]
        rdy = struct.unpack_from("<I", b4, 0x214)[0]
        if req != 0:
            t_trig = now
            b_aa = rd(svc, 0x08AABA48, 0x50)
            b_ac = rd(svc, 0x08AAC218, 0x20)
            slots = [i for i in range(20) if struct.unpack_from("<I", b_aa, i * 4)[0] != 0]
            m_req, m_act = struct.unpack_from("<II", b_ac, 0)
            fps_tr = struct.unpack_from("<I", b4, 0x240)[0]
            print(
                f"TRIGGERED at +{now - t_start:.3f}s! (req={req}, rdy={rdy}, sensor_mode=({m_req},{m_act}), live_fps={fps_tr}, active_slots={slots})",
                flush=True,
            )
            break

    prev = None
    t_idle = None
    samples = 0
    while True:
        now = time.perf_counter()
        b4 = s5svc.read_mem(svc, 0x08B44000, 1024)
        ab = s5svc.read_mem(svc, 0x08AB1000, 1024)
        samples += 1

        req = struct.unpack_from("<I", b4, 0x210)[0]
        rdy = struct.unpack_from("<I", b4, 0x214)[0]
        s = ab[0x78 : 0x78 + 0x60]
        sub, ae, f4 = s[0], s[3], s[4:12].hex()
        out = struct.unpack_from("<I", s, 0x54)[0]
        pf1 = struct.unpack_from("<I", s, 0x4C)[0]
        pf2 = struct.unpack_from("<I", s, 0x50)[0]

        cur = (req, rdy, out, sub, ae, f4)
        if cur != prev:
            dt_ms = (now - t_trig) * 1000.0
            print(
                f"  t={dt_ms:7.1f} ms | req={req} rdy={rdy} | out={out} sub={sub:2d} "
                f"ae={ae:2d} flags={f4} | pf1={pf1:#x} pf2={pf2:#x}",
                flush=True,
            )
            prev = cur

        if req == 0 and out == 0:
            if t_idle is None:
                t_idle = now
            elif (now - t_idle) >= 1.0:
                break
        else:
            t_idle = None
        if (now - t_trig) > 5.0:
            break

    total_s = time.perf_counter() - t_trig
    print(f"CAPTURE DONE: {samples} samples in {total_s:.2f}s ({samples / total_s:.1f} Hz)\n", flush=True)
    print_status(svc)


def parse_opt_value(args, flag):
    for i, tok in enumerate(args):
        if tok == flag and i + 1 < len(args):
            return args[i + 1]
        if tok.startswith(flag + "="):
            return tok.split("=", 1)[1]
    return None


def main():
    args = sys.argv[1:]
    cmd = args[0] if args else "status"
    if cmd in ("-h", "--help", "help"):
        print(
            "Usage: python s5_ttl_fast.py [status | apply [--mode adaptive|safe-single|stock-opt|stock] "
            "[--fps-mode flash120|always120|eco120|stock60] [--m-burst|--no-m-burst] "
            "[--amb-thresh N] [--bright-min N] [--pf-low N] [--pf-mid N] [--pf-high N] [--pf-fallback N] "
            "[--no-bounce-report] [--pf-power N] [--no-min-clamp] [--dfd120] | mburst-on | mburst-off | rollback | capture [sec]]"
        )
        return
    settle = 0.0005 if cmd == "capture" else 0.005
    svc = s5svc.Service(settle=settle)
    try:
        if cmd == "status":
            print_status(svc)
        elif cmd == "apply":
            mode = parse_opt_value(args, "--mode")
            if mode is None:
                mode = "adaptive"
            pf_raw = parse_opt_value(args, "--pf-power")
            pf_power = int(pf_raw) if pf_raw is not None else (280 if "--power280" in args else None)
            th_raw = parse_opt_value(args, "--amb-thresh")
            amb_thresh = int(th_raw) if th_raw is not None else DEFAULT_AMB_THRESH
            bm_raw = parse_opt_value(args, "--bright-min")
            bright_min = int(bm_raw) if bm_raw is not None else DEFAULT_BRIGHT_MIN
            pl_raw = parse_opt_value(args, "--pf-low")
            pf_low = int(pl_raw) if pl_raw is not None else DEFAULT_ADAPTIVE_PF_LOW
            pm_raw = parse_opt_value(args, "--pf-mid")
            pf_mid = int(pm_raw) if pm_raw is not None else DEFAULT_ADAPTIVE_PF_MID
            ph_raw = parse_opt_value(args, "--pf-high")
            pf_high = int(ph_raw) if ph_raw is not None else DEFAULT_ADAPTIVE_PF_HIGH
            pfb_raw = parse_opt_value(args, "--pf-fallback")
            pf_fallback = int(pfb_raw) if pfb_raw is not None else DEFAULT_ADAPTIVE_PF_FALLBACK
            fps_mode = parse_opt_value(args, "--fps-mode")
            if fps_mode is None:
                fps_mode = "stock60" if "--no-lcd120" in args else "always120"
            m_burst = ("--m-burst" in args) and ("--no-m-burst" not in args)
            cmd_apply(
                svc,
                mode=mode,
                pf_power=pf_power,
                no_min_clamp=("--no-min-clamp" in args),
                amb_thresh=amb_thresh,
                bright_min=bright_min,
                fps_mode=fps_mode,
                dfd120=("--dfd120" in args),
                pf_low=pf_low,
                pf_mid=pf_mid,
                pf_high=pf_high,
                pf_fallback=pf_fallback,
                bounce_report=("--no-bounce-report" not in args),
                m_burst=m_burst,
            )
        elif cmd == "mburst-on":
            cmd_mburst(svc, enable=True)
        elif cmd == "mburst-off":
            cmd_mburst(svc, enable=False)
        elif cmd == "rollback":
            cmd_rollback(svc)
        elif cmd == "capture":
            timeout = float(args[1]) if len(args) > 1 else 60.0
            cmd_capture(svc, timeout)
        else:
            raise SystemExit(
                "Usage: python s5_ttl_fast.py [status | apply [--mode adaptive|safe-single|stock-opt|stock] [--fps-mode flash120|always120|eco120|stock60] [--m-burst|--no-m-burst] [--amb-thresh N] [--bright-min N] [--pf-low N] [--pf-mid N] [--pf-high N] [--pf-fallback N] [--no-bounce-report] [--pf-power N] [--no-min-clamp] [--dfd120] | mburst-on | mburst-off | rollback | capture [sec]]"
            )
    finally:
        svc.close()


if __name__ == "__main__":
    main()
