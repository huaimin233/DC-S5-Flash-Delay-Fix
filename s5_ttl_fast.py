"""Panasonic Lumix DC-S5 (FW 2.9) TTL Flash Shutter-Lag Optimizer (Volatile RAM Patch).

Removes redundant TTL pre-flash latency on DC-S5 (MC801, FW 2.9):
  - Stock dual pre-flash:                          ~165-185 ms (10-11 frames @ 60 fps)
  - Stage 1 (--stage1): single pre-flash only:     ~117-125 ms (7 frames @ 60 fps)
  - Stage 2 (default):  single pre-flash + skip
                        3-frame AE gain-drop wait
                        + skip 1-frame out=3 yield: ~53-74 ms (3-4 frames @ 60 fps)

Coexists safely with the Live-View Preview patch (uses code cave 0x86378000,
leaving 0x86370000..0x86377FFF completely untouched).

RAM-only (never touches Flash/EEPROM). Battery pull or `rollback` restores stock 100%.

Usage:
    python s5_ttl_fast.py status
    python s5_ttl_fast.py apply              # Stage 2 (~53-74 ms, default)
    python s5_ttl_fast.py apply --stage1     # Stage 1 (~117-125 ms, keeps -2EV AE headroom)
    python s5_ttl_fast.py rollback           # Restore exact stock bytes & clear cave
    python s5_ttl_fast.py capture [timeout]  # 80 Hz live timing + 144-zone metering check
"""
import struct
import sys
import time
import s5svc

CAVE = 0x86378000
PF1_BUF_ADDR = 0x090C2ADC


def bw(src, dst):
    delta = dst - (src + 4)
    sign = (delta >> 24) & 1
    i1 = (delta >> 23) & 1
    i2 = (delta >> 22) & 1
    imm10 = (delta >> 12) & 0x3FF
    imm11 = (delta >> 1) & 0x7FF
    j1 = ((i1 ^ 1) & 1) ^ sign
    j2 = ((i2 ^ 1) & 1) ^ sign
    return struct.pack(
        "<HH",
        0xF000 | (sign << 10) | imm10,
        0x9000 | (j1 << 13) | (j2 << 11) | imm11,
    )


# 16-byte Thumb-2 stub at 0x86378000:
# Restores sl=0x08AB1078, r5=0x090C2F88, r7=1 and jumps directly from sub=3 -> out=3 (0x864C984E)
STUB = (
    bytes.fromhex("aa46024d0127")
    + bw(CAVE + 6, 0x864C984E)
    + bytes.fromhex("00bf")
    + struct.pack("<I", 0x090C2F88)
)

# (addr, stock_bytes, stage1_bytes, stage2_bytes, description)
PATCHES = [
    (0x864C90C8, bytes.fromhex("10b1"),     bytes.fromhex("00bf"),     bytes.fromhex("10b1"),     "pf1 power (stock=150, stage1=280)"),
    (0x864C90EE, bytes.fromhex("00b1"),     bytes.fromhex("00bf"),     bytes.fromhex("00bf"),     "enable native single_preflash=1"),
    (0x864C9254, bytes.fromhex("2df25bfc"), bytes.fromhex("2df25bfc"), bytes.fromhex("00bf00bf"), "skip bl 0x866f6b0e (-2EV AE gain drop)"),
    (0x864C93C0, bytes.fromhex("00d9"),     bytes.fromhex("00d9"),     bytes.fromhex("00bf"),     "skip 3-frame AE sync wait (bls->nop)"),
    (0x864C9604, bytes.fromhex("0320cfe0"), bytes.fromhex("0320cfe0"), bw(0x864C9604, CAVE),      "skip 1-frame out=3 yield via 0x86378000 stub"),
]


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


def print_status(svc):
    cave_cur = rb(svc, CAVE, len(STUB))
    cave_tag = "ZERO" if all(b == 0 for b in cave_cur) else ("STUB" if cave_cur == STUB else "OTHER")
    print(f"  CAVE {CAVE:#010x}: {cave_cur.hex()} [{cave_tag}]")

    all_stock = all_s1 = all_s2 = True
    for addr, orig, s1, s2, desc in PATCHES:
        got = rb(svc, addr, len(orig))
        if got != orig:
            all_stock = False
        if got != s1:
            all_s1 = False
        if got != s2:
            all_s2 = False
        if got == orig and got == s2:
            tag = "STOCK/S2"
        elif got == orig:
            tag = "STOCK"
        elif got == s2:
            tag = "STAGE2"
        elif got == s1:
            tag = "STAGE1"
        else:
            tag = f"UNK({got.hex()})"
        print(f"  {addr:#010x}: {got.hex():8s} [{tag:8s}] {desc}")

    mode_name = "STAGE2 (fast ~53-74ms)" if (all_s2 and cave_cur == STUB) else (
        "STAGE1 (safe ~117ms)" if all_s1 else ("STOCK (dual ~185ms)" if all_stock else "CUSTOM/MIXED")
    )
    print(f"  PATCH MODE: {mode_name}")

    b_ext = rd(svc, 0x08CA972C, 0x20)
    b_ae = rd(svc, 0x08B44400, 0x30)
    b_diag = rd(svc, 0x08C9AA98, 0x60)
    ui_cmd = r16(svc, 0x08CC1824)
    ctrl = b_ae[0x17]
    ctrl_s = "TTL" if ctrl == 0 else ("M" if ctrl == 3 else f"ctrl={ctrl}")
    ui_s = {0x0105: "OFF", 0x0106: "ON", 0x010F: "REDEYE"}.get(ui_cmd, f"{ui_cmd:#06x}")
    print(
        f"  CAMERA    : {ctrl_s} / {ui_s} | handler={struct.unpack_from('<H', b_diag, 0)[0]:#x} "
        f"chosen_pf={b_diag[2]:#x} fps={struct.unpack_from('<H', b_diag, 0x5a)[0]} "
        f"ext18={struct.unpack_from('<I', b_ext, 0x18)[0]:#x}"
    )

    pf = rd(svc, PF1_BUF_ADDR, 0x250)
    amb = struct.unpack_from("<144H", pf, 2)
    fl = struct.unpack_from("<144H", pf, 0x122)
    print(
        f"  LAST PF1  : amb_max={max(amb)} fl_max={max(fl)} fl_clip={sum(1 for x in fl if x == 0xFFFF)} "
        f"ev={struct.unpack_from('<h', pf, 0x242)[0]} tv={struct.unpack_from('<h', pf, 0x244)[0]} "
        f"sv={struct.unpack_from('<h', pf, 0x248)[0]}"
    )


def cmd_apply(svc, stage1=False, power280=False):
    cave_cur = rb(svc, CAVE, len(STUB))
    if not stage1 and not (all(b == 0 for b in cave_cur) or cave_cur == STUB):
        raise SystemExit(f"ABORT: cave {CAVE:#010x} is occupied by unknown bytes: {cave_cur.hex()}")

    for addr, orig, s1, s2, _ in PATCHES:
        got = rb(svc, addr, len(orig))
        if got not in (orig, s1, s2):
            raise SystemExit(f"ABORT: unexpected bytes {got.hex()} at {addr:#010x}, refusing to patch!")

    if stage1:
        # Restore any Stage 2 hooks first before clearing cave
        for addr, orig, s1, s2, _ in PATCHES:
            wb(svc, addr, s1)
            print(f"  Patched {addr:#010x} -> {s1.hex()} OK")
        if cave_cur == STUB:
            wb(svc, CAVE, bytes(len(STUB)))
            print(f"  Zeroed cave {CAVE:#010x} OK")
        print("STAGE 1 PATCH APPLIED AND VERIFIED (~117-125 ms single pre-flash).")
    else:
        # Write stub to cave FIRST, then hooks
        if cave_cur != STUB:
            wb(svc, CAVE, STUB)
            print(f"  Wrote 16B stub to {CAVE:#010x} OK")
        for addr, orig, s1, s2, _ in PATCHES:
            target = bytes.fromhex("00bf") if (addr == 0x864C90C8 and power280) else s2
            wb(svc, addr, target)
            print(f"  Patched {addr:#010x} -> {target.hex()} OK")
        print("STAGE 2 PATCH APPLIED AND VERIFIED (~53-74 ms fast TTL).")


def cmd_rollback(svc):
    cave_cur = rb(svc, CAVE, len(STUB))
    for addr, orig, s1, s2, _ in PATCHES:
        got = rb(svc, addr, len(orig))
        if got not in (orig, s1, s2):
            raise SystemExit(f"ABORT: unexpected bytes {got.hex()} at {addr:#010x}!")
    # Restore hooks FIRST, then zero cave
    for addr, orig, _, _, _ in PATCHES:
        wb(svc, addr, orig)
        print(f"  Restored {addr:#010x} -> {orig.hex()} OK")
    if cave_cur == STUB:
        wb(svc, CAVE, bytes(len(STUB)))
        print(f"  Zeroed cave {CAVE:#010x} OK")
    print("FULL ROLLBACK TO STOCK COMPLETE AND VERIFIED.")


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
            print(f"TRIGGERED at +{now - t_start:.3f}s! (req={req}, rdy={rdy})", flush=True)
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


def main():
    args = sys.argv[1:]
    cmd = args[0] if args else "status"
    settle = 0.0005 if cmd == "capture" else 0.005
    svc = s5svc.Service(settle=settle)
    try:
        if cmd == "status":
            print_status(svc)
        elif cmd == "apply":
            cmd_apply(svc, stage1=("--stage1" in args), power280=("--power280" in args))
        elif cmd == "rollback":
            cmd_rollback(svc)
        elif cmd == "capture":
            timeout = float(args[1]) if len(args) > 1 else 60.0
            cmd_capture(svc, timeout)
        else:
            raise SystemExit("Usage: python s5_ttl_fast.py [status | apply [--stage1] [--power280] | rollback | capture [sec]]")
    finally:
        svc.close()


if __name__ == "__main__":
    main()
