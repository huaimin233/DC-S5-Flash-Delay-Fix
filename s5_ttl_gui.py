"""Windows Tkinter GUI for Panasonic Lumix DC-S5 (FW 2.9) TTL Flash Delay & M-Mode Burst Optimizer.

Features:
  - Visual overview & one-click flashing of 3 verified TTL modes (ADAPTIVE v4.5 / SAFE-SINGLE / STOCK-OPT) + Stock rollback
  - Dedicated「修复闪光灯m档连拍降速」(MBURST v1.4): unlocks AF-S mechanical H-burst from 3.55 fps to ~6.66 fps
    and restores stock-like AF-C burst speed in manual flash M-mode, with 5-condition TTL/OFF pass-through guard
  - Full per-mode parameter controls (FPS policy, 120fps sensor table, pre-flash power,
    min-power clamp bypass, ADAPTIVE v4.5 APEX thresholds, bounce-report toggle/detector & 4-tier powers)
  - Explicit stock/default baseline labels & live modification badges for easy comparison
  - Continuous Live Shot Latency Probe: arm while connected over USB to automatically
    detect each TTL flash shot and measure req=1 -> done=1 latency in real time
  - Live RAM telemetry, 144-zone PF1/PF2 metering readout, byte-level patch diff table,
    and offline Capstone + Unicorn verification trigger

RAM-only (never touches Flash/EEPROM). Battery pull or rollback restores stock 100%.
"""
from __future__ import annotations

from collections import deque
import ctypes
from datetime import datetime
from pathlib import Path
import queue
import struct
import subprocess
import sys
import threading
import time
import tkinter as tk
from tkinter import messagebox, ttk
import webbrowser

import s5_ttl_fast as core
import s5svc

ROOT = Path(__file__).resolve().parent
LOG_FILE = ROOT / "ttl_gui.log"
MAX_LOG_LINES = 1000
STOCK_REF_MS = 175.0  # Midpoint of stock ~165-185 ms reference
GITHUB_URL = "https://github.com/huaimin233/DC-S5-Flash-Delay-Fix"

# --- Dark studio palette ---
BG = "#14171D"
PANEL = "#1C2029"
CARD = "#232834"
CARD_HOVER = "#2A303E"
CARD_ACTIVE = "#2B3242"
BORDER = "#323A4A"
ACCENT = "#F5A623"       # Lumix amber
ACCENT_DARK = "#C98212"
GREEN = "#2ECC71"
CYAN = "#38BDF8"
RED = "#EF4444"
RED_DARK = "#B91C1C"
FG = "#E8ECF1"
FG_DIM = "#96A0B0"
FG_MUTED = "#6D7788"
INPUT_BG = "#161A22"

FONT_UI = ("Microsoft YaHei UI", 9)
FONT_UI_BOLD = ("Microsoft YaHei UI", 9, "bold")
FONT_TITLE = ("Microsoft YaHei UI", 12, "bold")
FONT_SECTION = ("Microsoft YaHei UI", 10, "bold")
FONT_SMALL = ("Microsoft YaHei UI", 8)
FONT_MONO = ("Consolas", 9)
FONT_MONO_SM = ("Consolas", 8)
FONT_HERO = ("Consolas", 30, "bold")

MODE_CATALOG = [
    {
        "id": "adaptive",
        "title": "ADAPTIVE v4.5",
        "badge": "推荐",
        "badge_color": GREEN,
        "latency": "~19-35 ms（回退 ~40-67 ms）",
        "summary": "APEX R=Sv-Av-Dv (光圈+ISO+距离防错过滤+跳闪开关/检测) + 动态微预闪 -2EV + out=6 全拦截",
        "default_pf": None,
        "stock_pf_note": "原厂双闪 150+440 / 单闪 280",
        "lock_no_clamp": True,
    },
    {
        "id": "safe-single",
        "title": "SAFE-SINGLE",
        "badge": "稳妥",
        "badge_color": CYAN,
        "latency": "~45-59 ms",
        "summary": "原生单预闪 + 固定保留 -2EV 降增益 + 跳过 out=3 让出（16B 跳板，曝光极稳）",
        "default_pf": 280,
        "stock_pf_note": "本模式默认: 280（原厂单预闪）| 原厂双闪 PF1: 150",
        "lock_no_clamp": False,
    },
    {
        "id": "stock-opt",
        "title": "STOCK-OPT",
        "badge": "原厂双闪",
        "badge_color": "#60A5FA",
        "latency": "~80-95 ms",
        "summary": "100% 原厂双预闪 (150+440) 测光逻辑，仅通过 120fps 与合并 out=3→4 提速 ~2×",
        "default_pf": 150,
        "stock_pf_note": "本模式默认: 150（原厂双闪 PF1 查表，PF2=440）",
        "lock_no_clamp": False,
    },
]
MODE_BY_ID = {m["id"]: m for m in MODE_CATALOG}

PF_PRESETS = [
    (124, "124 (-2.25EV)"),
    (135, "135 (微预闪)"),
    (150, "150 (原厂PF1)"),
    (192, "192 (-1EV)"),
    (271, "271 (iT32下限)"),
    (280, "280 (原厂单闪)"),
]


def enable_dpi_awareness():
    try:
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        try:
            ctypes.windll.user32.SetProcessDPIAware()
        except Exception:
            pass


class CameraController:
    """Thread-safe coordinator for WinUSB one-shot actions and continuous latency probing."""

    def __init__(self, event_queue: queue.Queue):
        self.q = event_queue
        self._op_lock = threading.Lock()
        self._probe_thread: threading.Thread | None = None
        self._probe_stop = threading.Event()
        self._probe_pause_req = threading.Event()
        self._probe_paused_ack = threading.Event()
        self._probe_active = False
        self._probe_fast_only = False

    def is_probing(self) -> bool:
        return self._probe_active and self._probe_thread is not None and self._probe_thread.is_alive()

    def set_probe_fast_only(self, fast_only: bool):
        self._probe_fast_only = bool(fast_only)

    def start_probe(self, fast_only: bool = False):
        if self.is_probing():
            return
        self._probe_fast_only = bool(fast_only)
        self._probe_stop.clear()
        self._probe_pause_req.clear()
        self._probe_paused_ack.clear()
        self._probe_active = True
        self._probe_thread = threading.Thread(target=self._probe_loop, name="ttl-probe", daemon=True)
        self._probe_thread.start()

    def stop_probe(self):
        self._probe_stop.set()
        self._probe_pause_req.clear()
        t = self._probe_thread
        if t is not None and t.is_alive() and threading.current_thread() is not t:
            t.join(timeout=2.5)
        self._probe_active = False
        self._probe_thread = None

    def _pause_probe_for_action(self) -> bool:
        if not self.is_probing():
            return False
        self._probe_paused_ack.clear()
        self._probe_pause_req.set()
        self._probe_paused_ack.wait(timeout=3.0)
        return True

    def _resume_probe_after_action(self, was_paused: bool):
        if was_paused:
            self._probe_pause_req.clear()

    def run_action_async(self, name: str, fn):
        """Run a camera action on a worker thread, cleanly pausing live probe if running."""
        def _worker():
            with self._op_lock:
                paused = self._pause_probe_for_action()
                svc = None
                try:
                    self.q.put(("busy", True, name))
                    svc = s5svc.Service(settle=0.005)
                    res = fn(svc)
                    self.q.put(("action_ok", name, res))
                except (Exception, SystemExit) as exc:
                    self.q.put(("action_err", name, str(exc)))
                finally:
                    if svc is not None:
                        try:
                            svc.close()
                        except Exception:
                            pass
                    self._resume_probe_after_action(paused)
                    self.q.put(("busy", False, name))

        threading.Thread(target=_worker, name=f"cam-{name}", daemon=True).start()

    def _probe_loop(self):
        svc = None
        winmm = None
        timer_boosted = False
        try:
            winmm = ctypes.WinDLL("winmm")
            if winmm.timeBeginPeriod(1) == 0:
                timer_boosted = True
        except Exception:
            winmm = None
        try:
            self.q.put(("probe_state", "connecting", "正在连接相机 (04DA:2370)..."))
            while not self._probe_stop.is_set():
                # Honor pause requests from apply / rollback / status refresh
                if self._probe_pause_req.is_set():
                    if svc is not None:
                        try:
                            svc.close()
                        except Exception:
                            pass
                        svc = None
                    self._probe_paused_ack.set()
                    self.q.put(("probe_state", "paused", "探测已暂停（正在执行读写操作）..."))
                    while self._probe_pause_req.is_set() and not self._probe_stop.is_set():
                        time.sleep(0.02)
                    if self._probe_stop.is_set():
                        break
                    self.q.put(("probe_state", "connecting", "正在恢复延迟探测..."))

                if svc is None:
                    try:
                        # settle=0.0 + timeBeginPeriod(1) hits camera USB ceiling (~111 Hz / 9.0 ms per block)
                        svc = s5svc.Service(settle=0.0)
                        # Sync initial status on probe connect
                        snap = core.read_status_snapshot(svc)
                        self.q.put(("status_snapshot", snap, False))
                        self.q.put(("probe_state", "armed", "已布防 · 等待快门触发 TTL 闪光 (req=1)..."))
                    except (Exception, SystemExit) as exc:
                        self.q.put(("probe_error", f"连接失败: {exc}"))
                        break

                # Idle wait for req rising edge (0 -> non-zero)
                prev_req = None
                t_trig = None
                fps_at_trig = 0
                rdy_at_trig = 0
                req_at_trig = 0
                while not self._probe_stop.is_set() and not self._probe_pause_req.is_set():
                    b4 = s5svc.read_mem(svc, 0x08B44000, 1024)
                    now = time.perf_counter()
                    req = struct.unpack_from("<I", b4, 0x210)[0]
                    rdy = struct.unpack_from("<I", b4, 0x214)[0]
                    if prev_req is None:
                        prev_req = req
                        if req != 0:
                            # Already mid-shot when armed; wait for it to return to 0
                            continue
                    if prev_req == 0 and req != 0:
                        t_trig = now
                        req_at_trig = req
                        rdy_at_trig = rdy
                        fps_at_trig = struct.unpack_from("<I", b4, 0x240)[0]
                        break
                    prev_req = req
                    # Gentle 2ms idle pacing avoids hammering S5's USB service task during long waits
                    time.sleep(0.002)

                if t_trig is None:
                    continue

                self.q.put(("probe_state", "capturing", f"检测到快门触发 (req={req_at_trig}, {fps_at_trig}fps)，正在测量..."))
                fast_only = self._probe_fast_only
                timeline: list[str] = [
                    f"  t=    0.0 ms | TRIGGER req={req_at_trig} rdy={rdy_at_trig} | live_fps={fps_at_trig}"
                ]

                t_done = None
                saw_rdy_zero = (rdy_at_trig == 0)
                t_req_zero = None
                done_source = ""
                t_idle = None
                prev_state = None
                samples = 0
                peak_fps = fps_at_trig

                while not self._probe_stop.is_set():
                    b4 = s5svc.read_mem(svc, 0x08B44000, 1024)
                    now = time.perf_counter()
                    req = struct.unpack_from("<I", b4, 0x210)[0]
                    rdy = struct.unpack_from("<I", b4, 0x214)[0]
                    fps_now = struct.unpack_from("<I", b4, 0x240)[0]
                    if fps_now > peak_fps:
                        peak_fps = fps_now

                    out = 0
                    if not fast_only:
                        ab = s5svc.read_mem(svc, 0x08AB1000, 1024)
                        s = ab[0x78 : 0x78 + 0x60]
                        sub, ae, f4 = s[0], s[3], s[4:12].hex()
                        out = struct.unpack_from("<I", s, 0x54)[0]
                        pf1_ptr = struct.unpack_from("<I", s, 0x4C)[0]
                        pf2_ptr = struct.unpack_from("<I", s, 0x50)[0]
                        cur_state = (req, rdy, out, sub, ae, f4)
                        if cur_state != prev_state:
                            dt_ms = (now - t_trig) * 1000.0
                            timeline.append(
                                f"  t={dt_ms:7.1f} ms | req={req} rdy={rdy} | out={out} sub={sub:2d} "
                                f"ae={ae:2d} flags={f4} | pf1={pf1_ptr:#x} pf2={pf2_ptr:#x}"
                            )
                            prev_state = cur_state
                    else:
                        cur_state = (req, rdy, fps_now)
                        if cur_state != prev_state:
                            dt_ms = (now - t_trig) * 1000.0
                            timeline.append(f"  t={dt_ms:7.1f} ms | req={req} rdy={rdy} | live_fps={fps_now}")
                            prev_state = cur_state

                    samples += 1

                    if rdy == 0:
                        saw_rdy_zero = True
                    elif t_done is None and saw_rdy_zero and rdy != 0:
                        t_done = now
                        done_source = "rdy=1"
                    if t_req_zero is None and req == 0:
                        t_req_zero = now

                    idle_ok = (req == 0) if fast_only else (req == 0 and out == 0)
                    if idle_ok:
                        if t_idle is None:
                            t_idle = now
                        elif (now - t_idle) >= 0.22:
                            break
                    else:
                        t_idle = None

                    if (now - t_trig) > 3.5:
                        break

                total_s = max(time.perf_counter() - t_trig, 1e-6)
                if t_done is not None:
                    latency_ms = (t_done - t_trig) * 1000.0
                elif t_req_zero is not None:
                    latency_ms = (t_req_zero - t_trig) * 1000.0
                    done_source = "req=0(回退)"
                else:
                    latency_ms = total_s * 1000.0
                    done_source = "超时"

                hz = samples / total_s
                snap = None
                try:
                    snap = core.read_status_snapshot(svc)
                except Exception:
                    pass

                shot = {
                    "time_str": datetime.now().strftime("%H:%M:%S"),
                    "latency_ms": latency_ms,
                    "done_source": done_source,
                    "fps_trig": fps_at_trig,
                    "fps_peak": peak_fps,
                    "samples": samples,
                    "poll_hz": hz,
                    "fast_only": fast_only,
                    "timeline": timeline,
                    "snapshot": snap,
                }
                self.q.put(("probe_shot", shot))
                if snap is not None:
                    self.q.put(("status_snapshot", snap, False))
                if not self._probe_stop.is_set() and not self._probe_pause_req.is_set():
                    self.q.put(("probe_state", "armed", "已布防 · 等待下一次快门触发 (req=1)..."))

        except (Exception, SystemExit) as exc:
            self.q.put(("probe_error", f"探测中断（相机断开或通信错误）: {exc}"))
        finally:
            if svc is not None:
                try:
                    svc.close()
                except Exception:
                    pass
            if timer_boosted and winmm is not None:
                try:
                    winmm.timeEndPeriod(1)
                except Exception:
                    pass
            self._probe_active = False
            self._probe_paused_ack.set()
            self.q.put(("probe_state", "stopped", "探测未开启"))


class ScrollableFrame(tk.Frame):
    """Vertical scrollable container with smooth Windows mousewheel binding."""

    def __init__(self, parent, bg=BG, **kwargs):
        super().__init__(parent, bg=bg, **kwargs)
        self.canvas = tk.Canvas(self, bg=bg, highlightthickness=0, bd=0)
        self.vsb = ttk.Scrollbar(self, orient="vertical", command=self.canvas.yview)
        self.inner = tk.Frame(self.canvas, bg=bg)
        self._win_id = self.canvas.create_window((0, 0), window=self.inner, anchor="nw")
        self.canvas.configure(yscrollcommand=self.vsb.set)

        self.canvas.pack(side="left", fill="both", expand=True)
        self.vsb.pack(side="right", fill="y")

        self.inner.bind("<Configure>", self._on_inner_configure)
        self.canvas.bind("<Configure>", self._on_canvas_configure)
        self.canvas.bind("<Enter>", self._bind_wheel)
        self.canvas.bind("<Leave>", self._unbind_wheel)

    def _on_inner_configure(self, _evt=None):
        self.canvas.configure(scrollregion=self.canvas.bbox("all"))

    def _on_canvas_configure(self, evt):
        self.canvas.itemconfigure(self._win_id, width=evt.width)

    def _bind_wheel(self, _evt=None):
        self.canvas.bind_all("<MouseWheel>", self._on_mousewheel)

    def _unbind_wheel(self, _evt=None):
        self.canvas.unbind_all("<MouseWheel>")

    def _on_mousewheel(self, evt):
        # Scroll only when content taller than viewport
        bbox = self.canvas.bbox("all")
        if bbox and (bbox[3] - bbox[1]) > self.canvas.winfo_height():
            self.canvas.yview_scroll(int(-1 * (evt.delta / 120)), "units")


class S5TTLApp(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("Lumix DC-S5 (FW 2.9) TTL 闪光灯延迟优化工具")
        self.configure(bg=BG)
        self.geometry("1260x840")
        self.minsize(1060, 680)

        self.event_q: queue.Queue = queue.Queue()
        self.cam = CameraController(self.event_q)
        self.latest_snapshot: dict | None = None
        self.shot_history: list[dict] = []
        self._busy = False
        self._first_sync_done = False
        self._last_adapt_hits: int | None = None

        # --- Tk variables ---
        self.var_mode = tk.StringVar(value="adaptive")
        self.var_fps_mode = tk.StringVar(value="flash120")
        self.var_dfd120 = tk.BooleanVar(value=False)
        self.var_m_burst = tk.BooleanVar(value=True)

        # Non-adaptive mode parameters
        self.var_use_custom_pf = tk.BooleanVar(value=False)
        self.var_pf_power = tk.IntVar(value=135)
        self.var_no_min_clamp = tk.BooleanVar(value=False)

        # Adaptive v4.5 parameters
        self.var_amb_thresh = tk.IntVar(value=core.DEFAULT_AMB_THRESH)
        self.var_bright_min = tk.IntVar(value=core.DEFAULT_BRIGHT_MIN)
        self.var_pf_low = tk.IntVar(value=core.DEFAULT_ADAPTIVE_PF_LOW)
        self.var_pf_mid = tk.IntVar(value=core.DEFAULT_ADAPTIVE_PF_MID)
        self.var_pf_high = tk.IntVar(value=core.DEFAULT_ADAPTIVE_PF_HIGH)
        self.var_pf_fallback = tk.IntVar(value=core.DEFAULT_ADAPTIVE_PF_FALLBACK)
        self.var_bounce_report = tk.BooleanVar(value=True)
        self._bounce_detect_stop: threading.Event | None = None
        self._bounce_detect_dlg: tk.Toplevel | None = None
        self._bounce_detect_lbl: tk.Label | None = None
        self._bounce_detect_sub: tk.Label | None = None
        self._bounce_detect_note: str = ""
        self._bounce_detect_note_fg: str = FG_DIM

        # Probe option (default True -> 1-block ~111Hz / 9ms step, 2x higher accuracy than 2-block trace)
        self.var_probe_fast_only = tk.BooleanVar(value=True)
        self._suppress_shot_select_log = False
        self._log_ring: deque[str] = deque(maxlen=MAX_LOG_LINES)
        self._load_existing_log()

        self._setup_styles()
        self._build_ui()
        self._bind_var_traces()
        self._refresh_mode_cards()
        self._rebuild_param_panel()
        self._update_cli_preview()

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.after(50, self._poll_events)
        # Auto-read camera status once on launch (non-blocking; fails silently to disconnected pill)
        self.after(200, lambda: self.on_refresh_status(silent_err=True, sync_ui=True))

    def _setup_styles(self):
        style = ttk.Style(self)
        style.theme_use("clam")
        style.configure(".", background=BG, foreground=FG, font=FONT_UI)
        style.configure("TFrame", background=BG)
        style.configure("Panel.TFrame", background=PANEL)
        style.configure("TLabel", background=BG, foreground=FG, font=FONT_UI)
        style.configure("TNotebook", background=PANEL, borderwidth=0)
        style.configure(
            "TNotebook.Tab",
            background=CARD,
            foreground=FG_DIM,
            padding=(12, 6),
            font=FONT_UI_BOLD,
            borderwidth=0,
        )
        style.map(
            "TNotebook.Tab",
            background=[("selected", ACCENT_DARK), ("active", CARD_HOVER)],
            foreground=[("selected", "#FFFFFF"), ("active", FG)],
        )
        style.configure(
            "Dark.Treeview",
            background=INPUT_BG,
            fieldbackground=INPUT_BG,
            foreground=FG,
            rowheight=24,
            borderwidth=0,
            font=FONT_MONO_SM,
        )
        style.configure(
            "Dark.Treeview.Heading",
            background=CARD,
            foreground=FG_DIM,
            font=FONT_SMALL,
            relief="flat",
            padding=(4, 4),
        )
        style.map("Dark.Treeview", background=[("selected", "#2E3B52")], foreground=[("selected", "#FFFFFF")])
        style.configure("Vertical.TScrollbar", background=CARD, troughcolor=BG, arrowcolor=FG_DIM, borderwidth=0)

    def _build_ui(self):
        # --- Header bar ---
        hdr = tk.Frame(self, bg=PANEL, highlightthickness=1, highlightbackground=BORDER)
        hdr.pack(fill="x", padx=10, pady=(10, 6))

        hdr_left = tk.Frame(hdr, bg=PANEL)
        hdr_left.pack(side="left", padx=14, pady=10)
        title_row = tk.Frame(hdr_left, bg=PANEL)
        title_row.pack(anchor="w")
        tk.Label(title_row, text="Lumix DC-S5 (FW 2.9) TTL 闪光灯延迟优化", font=FONT_TITLE, bg=PANEL, fg=FG).pack(side="left")
        lbl_gh = tk.Label(
            title_row,
            text="GitHub 发布页 ↗",
            font=("Microsoft YaHei UI", 8, "underline"),
            bg=PANEL,
            fg=CYAN,
            cursor="hand2",
            padx=10,
        )
        lbl_gh.pack(side="left", pady=(3, 0))
        lbl_gh.bind("<Button-1>", lambda _e: webbrowser.open(GITHUB_URL))
        tk.Label(
            hdr_left,
            text="易失性 RAM 热补丁（绝不写 Flash/EEPROM）· 断电/回滚 100% 恢复原厂 · 兼容闪光灯实时预览",
            font=FONT_SMALL,
            bg=PANEL,
            fg=FG_DIM,
        ).pack(anchor="w", pady=(2, 0))

        hdr_right = tk.Frame(hdr, bg=PANEL)
        hdr_right.pack(side="right", padx=12, pady=10)

        self.lbl_conn = tk.Label(
            hdr_right,
            text="● 未连接相机",
            font=FONT_UI_BOLD,
            bg="#2A2F3A",
            fg=FG_DIM,
            padx=10,
            pady=4,
        )
        self.lbl_conn.pack(side="left", padx=(0, 8))

        self.btn_refresh = self._make_btn(hdr_right, "读取机身状态", self.on_refresh_status, bg=CARD, hover=CARD_HOVER)
        self.btn_refresh.pack(side="left", padx=4)

        self.btn_verify = self._make_btn(hdr_right, "离线仿真自检", self.on_run_verify_sim, bg=CARD, hover=CARD_HOVER)
        self.btn_verify.pack(side="left", padx=4)

        self.btn_help = self._make_btn(hdr_right, "帮助 / 调参指南", self.on_open_help_tab, bg=CARD, hover=CARD_HOVER)
        self.btn_help.pack(side="left", padx=4)

        self.btn_rollback_top = self._make_btn(
            hdr_right, "回滚原厂 STOCK", self.on_rollback, bg=RED_DARK, hover=RED, fg="#FFFFFF", bold=True
        )
        self.btn_rollback_top.pack(side="left", padx=(4, 0))

        # --- Main 2-column paned body ---
        body = tk.PanedWindow(self, orient="horizontal", bg=BG, sashwidth=6, sashrelief="flat", bd=0)
        body.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        left_wrap = ScrollableFrame(body, bg=BG)
        right_wrap = tk.Frame(body, bg=BG)
        body.add(left_wrap, minsize=560, stretch="always")
        body.add(right_wrap, minsize=460, stretch="always")
        self.after(80, lambda: body.sash_place(0, 695, 0))

        self._build_left_column(left_wrap.inner)
        self._build_right_column(right_wrap)

    def _make_btn(self, parent, text, cmd, bg=CARD, hover=CARD_HOVER, fg=FG, bold=False, padx=12, pady=5):
        btn = tk.Button(
            parent,
            text=text,
            command=cmd,
            bg=bg,
            fg=fg,
            activebackground=hover,
            activeforeground=fg,
            relief="flat",
            bd=0,
            cursor="hand2",
            font=FONT_UI_BOLD if bold else FONT_UI,
            padx=padx,
            pady=pady,
            disabledforeground=FG_MUTED,
        )
        btn._base_bg = bg
        btn._hover_bg = hover
        btn.bind("<Enter>", lambda _e: btn.configure(bg=btn._hover_bg) if btn["state"] != "disabled" else None)
        btn.bind("<Leave>", lambda _e: btn.configure(bg=btn._base_bg) if btn["state"] != "disabled" else None)
        return btn

    def _section_card(self, parent, title: str, right_widget_fn=None):
        outer = tk.Frame(parent, bg=PANEL, highlightthickness=1, highlightbackground=BORDER)
        outer.pack(fill="x", pady=(0, 8), padx=(0, 4))
        top = tk.Frame(outer, bg=PANEL)
        top.pack(fill="x", padx=12, pady=(9, 6))
        tk.Label(top, text=title, font=FONT_SECTION, bg=PANEL, fg=FG).pack(side="left")
        if right_widget_fn is not None:
            right_widget_fn(top)
        body = tk.Frame(outer, bg=PANEL)
        body.pack(fill="x", padx=12, pady=(0, 10))
        return outer, body

    # =========================================================================
    # LEFT COLUMN: Modes, FPS policy, Mode parameters, Flash action bar
    # =========================================================================
    def _build_left_column(self, parent):
        # 1. Mode Selection Cards
        _, sec_modes = self._section_card(
            parent,
            "1. 优化模式选择（点击切换，绿色标签为机身当前运行模式）",
            right_widget_fn=lambda top: tk.Label(
                top,
                text="原厂基准: STOCK 双预闪 (150+440) @ 60fps · ~165-185 ms",
                font=FONT_SMALL,
                bg=PANEL,
                fg=FG_DIM,
            ).pack(side="right"),
        )

        self.mode_cards: dict[str, dict] = {}
        for m in MODE_CATALOG:
            mid = m["id"]
            card = tk.Frame(sec_modes, bg=CARD, highlightthickness=1, highlightbackground=BORDER, cursor="hand2")
            card.pack(fill="x", pady=3)

            row1 = tk.Frame(card, bg=CARD)
            row1.pack(fill="x", padx=10, pady=(7, 2))

            dot = tk.Label(row1, text="○", font=("Consolas", 11, "bold"), bg=CARD, fg=FG_DIM)
            dot.pack(side="left", padx=(0, 6))

            lbl_title = tk.Label(row1, text=m["title"], font=FONT_UI_BOLD, bg=CARD, fg=FG)
            lbl_title.pack(side="left")

            lbl_badge = tk.Label(
                row1, text=m["badge"], font=FONT_SMALL, bg=m["badge_color"], fg="#111418", padx=6, pady=1
            )
            lbl_badge.pack(side="left", padx=(8, 0))

            lbl_active = tk.Label(
                row1, text="机身当前运行", font=FONT_SMALL, bg="#19422B", fg=GREEN, padx=6, pady=1
            )
            # Hidden by default until camera snapshot matches

            lbl_lat = tk.Label(row1, text=m["latency"], font=FONT_MONO, bg=CARD, fg=ACCENT)
            lbl_lat.pack(side="right")

            lbl_sum = tk.Label(card, text=m["summary"], font=FONT_SMALL, bg=CARD, fg=FG_DIM, anchor="w", justify="left")
            lbl_sum.pack(fill="x", padx=28, pady=(0, 7))

            widgets = [card, row1, dot, lbl_title, lbl_badge, lbl_active, lbl_lat, lbl_sum]
            for w in widgets:
                w.bind("<Button-1>", lambda _e, mode_id=mid: self._select_mode(mode_id))

            self.mode_cards[mid] = {
                "card": card,
                "row1": row1,
                "dot": dot,
                "lbl_title": lbl_title,
                "lbl_active": lbl_active,
                "lbl_lat": lbl_lat,
                "lbl_sum": lbl_sum,
            }

        # 2. FPS Policy (common to all modes)
        def _fps_hdr_right(top):
            self.lbl_fps_delta = tk.Label(top, text="", font=FONT_SMALL, bg=PANEL, fg=ACCENT)
            self.lbl_fps_delta.pack(side="right")

        _, sec_fps = self._section_card(parent, "2. 帧率策略（所有模式通用 · 原厂初始值: stock60 / 60 fps）", _fps_hdr_right)

        fps_opts = [
            ("flash120", "flash120（插灯全程 120fps · 推荐）", "机顶插入并开启闪光灯时全程 120fps，关灯/拔灯自动回 60fps（脱机生效）"),
            ("always120", "always120（始终 120fps）", "无论是否插闪光灯，TBL0 + TBL18 均常驻 120fps"),
            ("eco120", "eco120（仅 AF 按需 120fps）", "待机 60fps，仅 AF 活跃拉起 slot 18 时升 120fps（AF-S/抢拍可能 60fps）"),
            ("stock60", "stock60（原厂初始值）", "TBL0 + TBL18 保持原厂 60fps（单预闪约 70-120 ms）"),
        ]
        for val, label, desc in fps_opts:
            r = tk.Frame(sec_fps, bg=PANEL)
            r.pack(fill="x", pady=2)
            rb = tk.Radiobutton(
                r,
                text=label,
                variable=self.var_fps_mode,
                value=val,
                bg=PANEL,
                fg=FG,
                selectcolor=INPUT_BG,
                activebackground=PANEL,
                activeforeground=ACCENT,
                font=FONT_UI_BOLD if val == "flash120" else FONT_UI,
                cursor="hand2",
            )
            rb.pack(side="left")
            tk.Label(r, text=desc, font=FONT_SMALL, bg=PANEL, fg=FG_DIM).pack(side="left", padx=(8, 0))

        # 120fps sensor profile sub-row
        prof_row = tk.Frame(sec_fps, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        prof_row.pack(fill="x", pady=(6, 0))
        self.chk_dfd120 = tk.Checkbutton(
            prof_row,
            text="使用 DFD120 传感器表项 (--dfd120, sidx=5, 0x08AAC0D0)",
            variable=self.var_dfd120,
            bg=CARD,
            fg=FG,
            selectcolor=INPUT_BG,
            activebackground=CARD,
            activeforeground=ACCENT,
            font=FONT_UI,
            cursor="hand2",
        )
        self.chk_dfd120.pack(side="left", padx=8, pady=5)
        tk.Label(
            prof_row,
            text="默认: EVF120 (sidx=2) | 原厂初始: STOCK (sidx=0, 60fps)",
            font=FONT_SMALL,
            bg=CARD,
            fg=FG_DIM,
        ).pack(side="right", padx=8)

        # 3. 修复闪光灯m档连拍降速 (MBURST v1.4 — independent, coexists with all TTL modes)
        def _mb_hdr_right(top):
            self.lbl_mburst_badge = tk.Label(top, text="机身当前: 未读取", font=FONT_SMALL, bg=PANEL, fg=FG_DIM)
            self.lbl_mburst_badge.pack(side="right")

        _, sec_mb = self._section_card(
            parent, "3. 修复闪光灯m档连拍降速（MBURST v1.4 · 可与上方 TTL 优化共存）", _mb_hdr_right
        )
        mb_card = tk.Frame(sec_mb, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        mb_card.pack(fill="x")
        mb_r1 = tk.Frame(mb_card, bg=CARD)
        mb_r1.pack(fill="x", padx=8, pady=(6, 2))
        self.chk_m_burst = tk.Checkbutton(
            mb_r1,
            text="启用「修复闪光灯m档连拍降速」（AF-S 机械 H 连拍 3.55 → ~6.66 fps，AF-C 恢复原厂追焦连拍）",
            variable=self.var_m_burst,
            bg=CARD,
            fg=FG,
            selectcolor=INPUT_BG,
            activebackground=CARD,
            activeforeground=ACCENT,
            font=FONT_UI_BOLD,
            cursor="hand2",
        )
        self.chk_m_burst.pack(side="left")

        mb_r2 = tk.Frame(mb_card, bg=CARD)
        mb_r2.pack(fill="x", padx=10, pady=(0, 6))
        tk.Label(
            mb_r2,
            text="仅在外置闪光灯切手动 M 档时介入（5 重安全门禁，TTL / 关闪 100% 透传原厂）；代码洞 0x86378700..8FF，8 处 BL Hook。",
            font=FONT_SMALL,
            bg=CARD,
            fg=FG_DIM,
            anchor="w",
            justify="left",
        ).pack(side="left")
        self.btn_mburst_only = self._make_btn(
            mb_r2,
            "仅单独开启此项",
            self.on_apply_mburst_only,
            bg="#1D4E6E",
            hover=CYAN,
            fg="#FFFFFF",
            bold=True,
            padx=8,
            pady=2,
        )
        self.btn_mburst_only.configure(font=FONT_SMALL)
        self.btn_mburst_only.pack(side="right", padx=(8, 0))

        # 4. Mode-Specific Tunable Parameters
        def _param_hdr_right(top):
            self.btn_reset_defaults = self._make_btn(
                top, "恢复本模式默认", self.on_reset_mode_defaults, bg=CARD, hover=CARD_HOVER, padx=8, pady=2
            )
            self.btn_reset_defaults.pack(side="right")

        _, self.sec_params = self._section_card(
            parent, "4. 当前模式可调参数（右侧标注初始/默认值便于对比）", _param_hdr_right
        )
        self.param_container = tk.Frame(self.sec_params, bg=PANEL)
        self.param_container.pack(fill="x")

        # Power reference legend bar (always visible)
        ref_bar = tk.Frame(self.sec_params, bg=INPUT_BG, highlightthickness=1, highlightbackground=BORDER)
        ref_bar.pack(fill="x", pady=(8, 0))
        tk.Label(
            ref_bar,
            text="预闪功率参考 (每 8 档≈1EV):  124(code5, -2.25EV) · 135(高ISO微闪) · 150(原厂PF1) · 192(code15, -1EV) · 271(code23, iT32下限) · 280(原厂单闪) · 440(原厂PF2)",
            font=FONT_SMALL,
            bg=INPUT_BG,
            fg=FG_DIM,
            wraplength=630,
            justify="left",
        ).pack(anchor="w", padx=8, pady=5)

        # 5. Apply & Action Bar
        _, sec_act = self._section_card(parent, "5. 刷写到机身 RAM（写前校验原字节 · 写后自动回读校验）")

        self.lbl_cli_preview = tk.Label(
            sec_act,
            text="",
            font=FONT_MONO_SM,
            bg=INPUT_BG,
            fg=CYAN,
            anchor="w",
            justify="left",
            wraplength=630,
            padx=8,
            pady=6,
            highlightthickness=1,
            highlightbackground=BORDER,
        )
        self.lbl_cli_preview.pack(fill="x", pady=(0, 8))

        btn_row = tk.Frame(sec_act, bg=PANEL)
        btn_row.pack(fill="x")

        self.btn_apply = self._make_btn(
            btn_row,
            "⚡ 立即刷写到机身 RAM",
            self.on_apply,
            bg=ACCENT,
            hover="#FFB940",
            fg="#111418",
            bold=True,
            padx=18,
            pady=8,
        )
        self.btn_apply.pack(side="left")

        self.btn_sync_from_cam = self._make_btn(
            btn_row,
            "从机身同步当前参数",
            lambda: self.on_refresh_status(silent_err=False, sync_ui=True),
            bg=CARD,
            hover=CARD_HOVER,
            padx=12,
            pady=8,
        )
        self.btn_sync_from_cam.pack(side="left", padx=8)

        self.btn_rollback_bottom = self._make_btn(
            btn_row,
            "一键回滚原厂",
            self.on_rollback,
            bg=RED_DARK,
            hover=RED,
            fg="#FFFFFF",
            bold=True,
            padx=12,
            pady=8,
        )
        self.btn_rollback_bottom.pack(side="right")

    def _rebuild_param_panel(self):
        self.spin_pf_power = None
        self.lbl_clamp_hint = None
        self._delta_labels = {}
        for child in self.param_container.winfo_children():
            child.destroy()

        mode = self.var_mode.get()
        meta = MODE_BY_ID[mode]

        if mode == "adaptive":
            self._add_spin_param(
                self.param_container,
                key="amb_thresh",
                label="亮区亮度阈值 (amb_thresh)",
                var=self.var_amb_thresh,
                frm=0,
                to=65535,
                inc=1000,
                default_val=core.DEFAULT_AMB_THRESH,
                baseline_text="默认: 38000 | 144区亮度≥此值计为亮区",
            )
            self._add_spin_param(
                self.param_container,
                key="bright_min",
                label="回退 -2EV 最少亮区数 (bright_min)",
                var=self.var_bright_min,
                frm=1,
                to=144,
                inc=1,
                default_val=core.DEFAULT_BRIGHT_MIN,
                baseline_text="默认: 6 / 144区 | 达到即回退原厂 -2EV",
            )

            # Bounce reporting option + live hardware support detector (ADAPTIVE v4.5)
            bnc_box = tk.Frame(self.param_container, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
            bnc_box.pack(fill="x", pady=(6, 4))

            b_r1 = tk.Frame(bnc_box, bg=CARD)
            b_r1.pack(fill="x", padx=8, pady=(6, 2))
            tk.Checkbutton(
                b_r1,
                text="闪光灯向机身汇报跳闪状态（支持跳闪勾选；不支持则取消切换兼容逻辑）",
                variable=self.var_bounce_report,
                command=lambda: setattr(self, "_bounce_detect_note", ""),
                bg=CARD,
                fg=FG,
                selectcolor=INPUT_BG,
                activebackground=CARD,
                activeforeground=ACCENT,
                font=FONT_UI_BOLD,
                cursor="hand2",
            ).pack(side="left")

            self.btn_detect_bounce = self._make_btn(
                b_r1,
                "🔍 检测是否支持跳闪",
                self.on_detect_bounce,
                bg="#1D4E6E",
                hover=CYAN,
                fg="#FFFFFF",
                bold=True,
                padx=8,
                pady=2,
            )
            self.btn_detect_bounce.configure(font=FONT_SMALL)
            self.btn_detect_bounce.pack(side="right")

            self.lbl_bounce_status = tk.Label(
                bnc_box,
                text="",
                font=FONT_SMALL,
                bg=CARD,
                fg=FG_DIM,
                anchor="w",
                justify="left",
            )
            self.lbl_bounce_status.pack(fill="x", padx=10, pady=(0, 6))

            sep = tk.Label(
                self.param_container,
                text="ADAPTIVE v4.5 四档动态预闪功率（勾选跳闪汇报: R=Sv-Av-Dv + 无效距离自动过滤；取消勾选: 兼容模式 Dv=0, R=Sv-Av）",
                font=FONT_SMALL,
                bg=PANEL,
                fg=ACCENT,
            )
            sep.pack(anchor="w", pady=(6, 3))

            self._add_spin_param(
                self.param_container,
                key="pf_low",
                label="低风险档功率 (Tier 1, R < -384)",
                var=self.var_pf_low,
                frm=1,
                to=4095,
                inc=5,
                default_val=core.DEFAULT_ADAPTIVE_PF_LOW,
                baseline_text="默认: 271 (低ISO/小光圈/远距/跳闪)",
            )
            self._add_spin_param(
                self.param_container,
                key="pf_mid",
                label="中风险档功率 (Tier 2, -384 ≤ R < 0)",
                var=self.var_pf_mid,
                frm=1,
                to=255,
                inc=5,
                default_val=core.DEFAULT_ADAPTIVE_PF_MID,
                baseline_text="默认: 192 (约 -1EV, 上限 255)",
            )
            self._add_spin_param(
                self.param_container,
                key="pf_high",
                label="高风险档功率 (Tier 3, 0 ≤ R < +384)",
                var=self.var_pf_high,
                frm=1,
                to=255,
                inc=5,
                default_val=core.DEFAULT_ADAPTIVE_PF_HIGH,
                baseline_text="默认: 135 (约 -2.25EV 微闪, 上限 255)",
            )
            self._add_spin_param(
                self.param_container,
                key="pf_fallback",
                label="回退档基准功率 (Tier 0/4/5, -2EV)",
                var=self.var_pf_fallback,
                frm=1,
                to=4095,
                inc=5,
                default_val=core.DEFAULT_ADAPTIVE_PF_FALLBACK,
                baseline_text="默认: 280 (R_fb<384用此值; 高风险动态降192/135)",
            )

            lock_row = tk.Frame(self.param_container, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
            lock_row.pack(fill="x", pady=(6, 0))
            tk.Label(
                lock_row,
                text="✔ 解除最低功率钳位 (0x864C9034: 00d2 → 00e0)：ADAPTIVE 模式自动强制开启",
                font=FONT_SMALL,
                bg=CARD,
                fg=GREEN,
            ).pack(side="left", padx=8, pady=5)
            tk.Label(
                lock_row,
                text="原厂初始: 关闭 (钳位≥271)",
                font=FONT_SMALL,
                bg=CARD,
                fg=FG_DIM,
            ).pack(side="right", padx=8)
        else:
            # Non-adaptive modes: custom pf_power + presets + no_min_clamp
            pf_box = tk.Frame(self.param_container, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
            pf_box.pack(fill="x", pady=3)

            r1 = tk.Frame(pf_box, bg=CARD)
            r1.pack(fill="x", padx=8, pady=(6, 4))
            chk = tk.Checkbutton(
                r1,
                text="自定义预闪功率 (--pf-power)",
                variable=self.var_use_custom_pf,
                bg=CARD,
                fg=FG,
                selectcolor=INPUT_BG,
                activebackground=CARD,
                activeforeground=ACCENT,
                font=FONT_UI_BOLD,
                cursor="hand2",
            )
            chk.pack(side="left")

            self.spin_pf_power = tk.Spinbox(
                r1,
                from_=1,
                to=4095,
                increment=5,
                textvariable=self.var_pf_power,
                width=7,
                bg=INPUT_BG,
                fg=FG,
                insertbackground=FG,
                buttonbackground=PANEL,
                relief="flat",
                font=FONT_MONO,
            )
            self.spin_pf_power.pack(side="left", padx=(10, 6))

            delta_lbl = tk.Label(r1, text="", font=FONT_SMALL, bg=CARD, fg=ACCENT)
            delta_lbl.pack(side="left", padx=4)
            self._delta_labels["pf_power"] = delta_lbl

            tk.Label(r1, text=meta["stock_pf_note"], font=FONT_SMALL, bg=CARD, fg=FG_DIM).pack(side="right")

            # Quick preset buttons
            r2 = tk.Frame(pf_box, bg=CARD)
            r2.pack(fill="x", padx=8, pady=(0, 6))
            tk.Label(r2, text="快捷预设:", font=FONT_SMALL, bg=CARD, fg=FG_DIM).pack(side="left", padx=(0, 4))
            for val, txt in PF_PRESETS:
                b = self._make_btn(
                    r2,
                    txt,
                    lambda v=val: self._apply_pf_preset(v),
                    bg=PANEL,
                    hover=CARD_HOVER,
                    fg=FG,
                    padx=6,
                    pady=2,
                )
                b.configure(font=FONT_SMALL)
                b.pack(side="left", padx=2)

            # No min clamp checkbox
            clamp_row = tk.Frame(self.param_container, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
            clamp_row.pack(fill="x", pady=(6, 0))
            tk.Checkbutton(
                clamp_row,
                text="解除相机侧最低功率钳位 (--no-min-clamp, 0x864C9034: 00d2 → 00e0)",
                variable=self.var_no_min_clamp,
                bg=CARD,
                fg=FG,
                selectcolor=INPUT_BG,
                activebackground=CARD,
                activeforeground=ACCENT,
                font=FONT_UI,
                cursor="hand2",
            ).pack(side="left", padx=8, pady=5)
            tk.Label(
                clamp_row,
                text="原厂初始: 关闭 (钳位≥271)",
                font=FONT_SMALL,
                bg=CARD,
                fg=FG_DIM,
            ).pack(side="right", padx=8)

            self.lbl_clamp_hint = tk.Label(
                self.param_container, text="", font=FONT_SMALL, bg=PANEL, fg=ACCENT, anchor="w"
            )
            self.lbl_clamp_hint.pack(fill="x", pady=(4, 0))

        self._update_param_indicators()

    def _add_spin_param(self, parent, key, label, var, frm, to, inc, default_val, baseline_text):
        row = tk.Frame(parent, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        row.pack(fill="x", pady=2)
        tk.Label(row, text=label, font=FONT_UI, bg=CARD, fg=FG, width=33, anchor="w").pack(side="left", padx=(8, 4), pady=5)
        sp = tk.Spinbox(
            row,
            from_=frm,
            to=to,
            increment=inc,
            textvariable=var,
            width=7,
            bg=INPUT_BG,
            fg=FG,
            insertbackground=FG,
            buttonbackground=PANEL,
            relief="flat",
            font=FONT_MONO,
        )
        sp.pack(side="left", padx=4)
        dl = tk.Label(row, text="", font=FONT_SMALL, bg=CARD, fg=ACCENT)
        dl.pack(side="left", padx=4)
        self._delta_labels[key] = dl
        tk.Label(row, text=baseline_text, font=FONT_SMALL, bg=CARD, fg=FG_DIM).pack(side="right", padx=8)

    def _apply_pf_preset(self, val: int):
        self.var_use_custom_pf.set(True)
        self.var_pf_power.set(val)
        if val < 271:
            self.var_no_min_clamp.set(True)

    # =========================================================================
    # RIGHT COLUMN: Live Latency Probe + Telemetry / Diff / Logs Tabs
    # =========================================================================
    def _build_right_column(self, parent):
        # --- Top Card: Live Shot Latency Probe ---
        probe_card = tk.Frame(parent, bg=PANEL, highlightthickness=1, highlightbackground=BORDER)
        probe_card.pack(fill="x", pady=(0, 8))

        p_top = tk.Frame(probe_card, bg=PANEL)
        p_top.pack(fill="x", padx=12, pady=(10, 6))
        tk.Label(p_top, text="实拍闪光灯延迟探测仪", font=FONT_SECTION, bg=PANEL, fg=FG).pack(side="left")

        self.btn_probe_toggle = self._make_btn(
            p_top,
            "▶ 开启实拍延迟探测",
            self.on_toggle_probe,
            bg="#1E6B43",
            hover=GREEN,
            fg="#FFFFFF",
            bold=True,
            padx=12,
            pady=4,
        )
        self.btn_probe_toggle.pack(side="right")

        tk.Label(
            p_top,
            text="⚠ 不需要探测时请及时关闭，否则影响内存写入且长时间开启有卡死风险",
            font=FONT_SMALL,
            bg=PANEL,
            fg=ACCENT,
            anchor="w",
            justify="left",
        ).pack(side="left", padx=(8, 8))

        # Status & option row
        p_opt = tk.Frame(probe_card, bg=PANEL)
        p_opt.pack(fill="x", padx=12, pady=(0, 6))
        self.lbl_probe_status = tk.Label(p_opt, text="● 探测未开启（开启后按快门拍照即自动显示本次延迟）", font=FONT_SMALL, bg=PANEL, fg=FG_DIM)
        self.lbl_probe_status.pack(side="left")

        tk.Checkbutton(
            p_opt,
            text="高精度模式 (~111Hz/9ms，取消可追踪 out/sub)",
            variable=self.var_probe_fast_only,
            command=lambda: self.cam.set_probe_fast_only(self.var_probe_fast_only.get()),
            bg=PANEL,
            fg=FG_DIM,
            selectcolor=INPUT_BG,
            activebackground=PANEL,
            activeforeground=FG,
            font=FONT_SMALL,
            cursor="hand2",
        ).pack(side="right")

        # Hero latency readout card
        hero = tk.Frame(probe_card, bg=INPUT_BG, highlightthickness=1, highlightbackground=BORDER)
        hero.pack(fill="x", padx=12, pady=(0, 8))

        hero_l = tk.Frame(hero, bg=INPUT_BG)
        hero_l.pack(side="left", padx=14, pady=10)
        tk.Label(hero_l, text="本次实拍 TTL 延迟 (req=1 → done=1)", font=FONT_SMALL, bg=INPUT_BG, fg=FG_DIM).pack(anchor="w")
        self.lbl_hero_ms = tk.Label(hero_l, text="--.- ms", font=FONT_HERO, bg=INPUT_BG, fg=FG_MUTED)
        self.lbl_hero_ms.pack(anchor="w")

        hero_r = tk.Frame(hero, bg=INPUT_BG)
        hero_r.pack(side="right", fill="y", padx=14, pady=10)
        self.lbl_hero_cmp = tk.Label(
            hero_r, text="原厂基准约 165-185 ms", font=FONT_UI_BOLD, bg=INPUT_BG, fg=FG_DIM, anchor="e"
        )
        self.lbl_hero_cmp.pack(anchor="e")
        self.lbl_hero_meta1 = tk.Label(
            hero_r, text="等待拍摄触发...", font=FONT_SMALL, bg=INPUT_BG, fg=FG_MUTED, anchor="e"
        )
        self.lbl_hero_meta1.pack(anchor="e", pady=(4, 0))
        self.lbl_hero_meta2 = tk.Label(
            hero_r, text="", font=FONT_MONO_SM, bg=INPUT_BG, fg=FG_DIM, anchor="e"
        )
        self.lbl_hero_meta2.pack(anchor="e", pady=(2, 0))

        # Shot history table + stats bar
        stat_row = tk.Frame(probe_card, bg=PANEL)
        stat_row.pack(fill="x", padx=12, pady=(0, 4))
        self.lbl_shot_stats = tk.Label(stat_row, text="已测 0 张 | 平均 -- ms | 最快 -- ms | 最慢 -- ms", font=FONT_SMALL, bg=PANEL, fg=FG_DIM)
        self.lbl_shot_stats.pack(side="left")
        btn_clr = self._make_btn(stat_row, "清空记录", self.on_clear_shots, bg=CARD, hover=CARD_HOVER, padx=8, pady=1)
        btn_clr.configure(font=FONT_SMALL)
        btn_clr.pack(side="right")

        tree_wrap = tk.Frame(probe_card, bg=PANEL)
        tree_wrap.pack(fill="x", padx=12, pady=(0, 10))
        cols = ("idx", "time", "ms", "tier", "fps", "pf", "err", "clip")
        self.tree_shots = ttk.Treeview(tree_wrap, columns=cols, show="headings", height=5, style="Dark.Treeview")
        headers = [
            ("idx", "#", 32),
            ("time", "时间", 66),
            ("ms", "延迟(ms)", 74),
            ("tier", "模式 / 档位", 145),
            ("fps", "FPS", 42),
            ("pf", "预闪", 44),
            ("err", "ae_err", 52),
            ("clip", "过曝", 42),
        ]
        for cid, htext, w in headers:
            self.tree_shots.heading(cid, text=htext)
            self.tree_shots.column(cid, width=w, anchor="center", stretch=(cid == "tier"))
        sb_shots = ttk.Scrollbar(tree_wrap, orient="vertical", command=self.tree_shots.yview)
        self.tree_shots.configure(yscrollcommand=sb_shots.set)
        self.tree_shots.pack(side="left", fill="x", expand=True)
        sb_shots.pack(side="right", fill="y")
        self.tree_shots.bind("<<TreeviewSelect>>", self._on_shot_select)

        # --- Bottom Tabbed Panel ---
        nb = ttk.Notebook(parent)
        nb.pack(fill="both", expand=True)
        self.notebook = nb

        # Tab 1: Live Camera Status & Metering
        tab_status = tk.Frame(nb, bg=PANEL)
        nb.add(tab_status, text="机身状态与测光")
        self.txt_status = tk.Text(
            tab_status,
            bg=INPUT_BG,
            fg=FG,
            font=FONT_MONO_SM,
            relief="flat",
            bd=0,
            padx=10,
            pady=8,
            wrap="none",
            state="disabled",
        )
        sb_st = ttk.Scrollbar(tab_status, orient="vertical", command=self.txt_status.yview)
        self.txt_status.configure(yscrollcommand=sb_st.set)
        self.txt_status.pack(side="left", fill="both", expand=True)
        sb_st.pack(side="right", fill="y")
        self._set_text(
            self.txt_status,
            "尚未读取机身状态。\n\n请将 Lumix DC-S5 置于 USB 服务模式 (04DA:2370, WinUSB)，\n然后点击右上角「读取机身状态」或直接点击「开启实拍延迟探测」。",
        )

        # Tab 2: Patch Byte Diff Table (Stock Original vs Current RAM)
        tab_diff = tk.Frame(nb, bg=PANEL)
        nb.add(tab_diff, text="补丁位点 & 初始值对比")
        dcols = ("addr", "orig", "cur", "state", "desc")
        self.tree_diff = ttk.Treeview(tab_diff, columns=dcols, show="headings", style="Dark.Treeview")
        for cid, htext, w in [
            ("addr", "位点 / 表项", 96),
            ("orig", "原厂初始", 88),
            ("cur", "当前 RAM", 88),
            ("state", "状态", 78),
            ("desc", "作用说明", 180),
        ]:
            self.tree_diff.heading(cid, text=htext)
            self.tree_diff.column(cid, width=w, anchor="w" if cid == "desc" else "center", stretch=(cid == "desc"))
        sb_diff = ttk.Scrollbar(tab_diff, orient="vertical", command=self.tree_diff.yview)
        self.tree_diff.configure(yscrollcommand=sb_diff.set)
        self.tree_diff.pack(side="left", fill="both", expand=True)
        sb_diff.pack(side="right", fill="y")
        self._populate_default_diff_table()

        # Tab 3: Timeline & Operation Log
        tab_log = tk.Frame(nb, bg=PANEL)
        nb.add(tab_log, text="时间轴与操作日志")
        self.txt_log = tk.Text(
            tab_log,
            bg=INPUT_BG,
            fg=FG,
            font=FONT_MONO_SM,
            relief="flat",
            bd=0,
            padx=10,
            pady=8,
            wrap="word",
            state="disabled",
        )
        sb_log = ttk.Scrollbar(tab_log, orient="vertical", command=self.txt_log.yview)
        self.txt_log.configure(yscrollcommand=sb_log.set)
        self.txt_log.pack(side="left", fill="both", expand=True)
        sb_log.pack(side="right", fill="y")

        # Tab 4: Help & Tuning Guide
        tab_help = tk.Frame(nb, bg=PANEL)
        self.tab_help = tab_help
        nb.add(tab_help, text="帮助与调参指南")
        self._build_help_tab(tab_help)

        self._log("GUI 就绪。仅修改易失性 RAM，断电或回滚可 100% 恢复原厂固件。")

    def _build_help_tab(self, parent):
        txt = tk.Text(
            parent,
            bg=INPUT_BG,
            fg=FG,
            font=FONT_UI,
            relief="flat",
            bd=0,
            padx=14,
            pady=10,
            wrap="word",
            spacing1=2,
            spacing3=4,
            cursor="arrow",
        )
        sb = ttk.Scrollbar(parent, orient="vertical", command=txt.yview)
        txt.configure(yscrollcommand=sb.set)
        txt.pack(side="left", fill="both", expand=True)
        sb.pack(side="right", fill="y")

        txt.tag_configure("h1", font=("Microsoft YaHei UI", 11, "bold"), foreground=ACCENT, spacing1=8, spacing3=4)
        txt.tag_configure("h2", font=FONT_UI_BOLD, foreground=CYAN, spacing1=6, spacing3=2)
        txt.tag_configure("bold", font=FONT_UI_BOLD, foreground="#FFFFFF")
        txt.tag_configure("good", font=FONT_UI_BOLD, foreground=GREEN)
        txt.tag_configure("warn", font=FONT_UI_BOLD, foreground=ACCENT)
        txt.tag_configure("code", font=FONT_MONO_SM, foreground="#FCD34D", background="#232834")
        txt.tag_configure("dim", font=FONT_SMALL, foreground=FG_DIM)
        txt.tag_configure("link", font=("Consolas", 9, "underline"), foreground=CYAN)
        txt.tag_bind("link", "<Button-1>", lambda _e: webbrowser.open(GITHUB_URL))
        txt.tag_bind("link", "<Enter>", lambda _e: txt.configure(cursor="hand2"))
        txt.tag_bind("link", "<Leave>", lambda _e: txt.configure(cursor="arrow"))

        def add(text, *tags):
            txt.insert("end", text, tags if tags else ())

        add("一、三种优化模式怎么选？\n", "h1")
        add("• ADAPTIVE v4.5（默认推荐，~19–35 ms / 自动回退 ~40–67 ms）：\n", "good")
        add("  基于 APEX 三变量 ", "")
        add("R = Sv - Av - Dv", "code")
        add("（ISO + 光圈 + 实时对焦距离/跳闪识别）与 144 区高光扫描、四道硬件稳态门禁的智能单预闪。\n", "")
        add("  常规室内、跳闪、正常人像自动走 ", "")
        add("19–35 ms", "good")
        add(" 极速微预闪；遇到强光亮区、近距高光过曝风险或暗室慢快门（", "")
        add("out=6", "code")
        add("）时自动回退原厂 ", "")
        add("-2EV", "code")
        add(" 动态微预闪保底，兼顾极致快门响应与全场景防过曝。\n", "")
        add("• SAFE-SINGLE（稳妥单闪，~45–59 ms）：\n", "bold")
        add("  启用松下原生单预闪（", "")
        add("280", "code")
        add("）并固定保留完整原厂 ", "")
        add("-2EV", "code")
        add(" 降增益流程，仅去掉多余双预闪与 ", "")
        add("out=3", "code")
        add(" 空让帧。延迟压缩约 3.5×，适合强逆光/换用未知副厂灯做基准对照。\n", "")
        add("• STOCK-OPT（原厂双闪提速，~80–95 ms）：\n", "bold")
        add("  100% 保留原厂双预闪（", "")
        add("150 + 440", "code")
        add("）测光逻辑，仅靠 120 fps 与合并 ", "")
        add("out=3→4", "code")
        add(" 提速约 2×，适合追求零改动原厂测光的保守场景。\n", "")

        add("\n二、ADAPTIVE v4.5 核心机制与暗室说明\n", "h1")
        add("1. 统一 APEX 风险指数（256 = 1 EV）：\n", "h2")
        add("   • 极速路：", "bold")
        add("R = act_sv - act_av - Dv", "code")
        add("，实时读取镜头对焦距离 ", "")
        add("D", "code")
        add("（", "")
        add("0x08B46B54", "code")
        add("）与灯头直闪/跳闪标志（", "")
        add("[ext+0x24] bit0", "code")
        add("），异常/无触点手动头距离（", "")
        add("< 50mm", "code")
        add(" 或负哨兵值）自动归零为 ", "")
        add("Dv=0", "code")
        add(" 防误判。\n", "")
        add("   • 第一关（是否回退 -2EV）：", "bold")
        add("亮区数 ≥ ", "")
        add("bright_min", "code")
        add("（", "")
        add("BRIGHT", "code")
        add("）、硬件稳态门禁未过（", "")
        add("UNSTABLE", "code")
        add("）、或 ", "")
        add("R + (amb_max≥30000 ? 256 : 0) ≥ +384", "code")
        add("（", "")
        add("CLOSE/HOT", "code")
        add("）时走原厂 ", "")
        add("-2EV", "code")
        add("。\n", "")
        add("   • 第二关（动态微预闪分级）：", "bold")
        add("极速路按 ", "")
        add("R", "code")
        add(" 选 ", "")
        add("271 / 192 / 135", "code")
        add("；回退路按 ", "")
        add("R_fb = act_sv - Dv", "code")
        add(" 动态选 ", "")
        add("280 / 192 / 135", "code")
        add("（防近距高 ISO 即使降 -2EV 仍打满 62k 饱和过曝）。\n", "")

        add("2. 为什么暗室有时会触发 FALLBACK-UNSTABLE（~50–67 ms）？\n", "h2")
        add("   120 fps 下每帧仅 ", "")
        add("8.33 ms (1/120 s)", "code")
        add("。当环境较暗且镜头光圈较小（如 20-60mm @ F5.6）时，实时预览快门会慢于 ", "")
        add("1/120 s", "code")
        add(" 进入跨帧慢快门（", "")
        add("out6 ≥ 1", "code")
        add("，如 1/40 s）。此时 ", "")
        add("ae_b7c", "code")
        add(" 门禁会拦截并调用原厂 ", "")
        add("0x866F6B0E (-2EV)", "code")
        add(" 把传感器快门强制拉回 ", "")
        add("1/120 s", "code")
        add("，这是", "")
        add("硬件单帧读出刚需", "warn")
        add("——强行跳过会导致环境帧与预闪帧采到同一张旧帧（", "")
        add("dmax=0, ae_err=0x18", "code")
        add("）并全功率过曝。换用 F1.4–F2.8 大光圈镜头稳住 ", "")
        add("1/120 s (out6=0)", "code")
        add(" 时，暗室同样直接走 20–32 ms 极速档。\n", "")

        add("3. 跳闪状态汇报开关与「🔍 检测是否支持跳闪」：\n", "h2")
        add("   • 支持向机身汇报跳闪的闪光灯（如神牛 iT32，", "")
        add("[ext+0x24] bit0", "code")
        add(" 在直闪/跳闪间翻转）：保持", "")
        add("勾选", "good")
        add("，直闪用实时对焦距离，跳闪自动切 ", "")
        add("Dv=+512", "code")
        add(" 避免近距跳闪被误压功率。\n", "")
        add("   • 老副厂灯或离机引闪器（不汇报跳闪或灯位与机顶距离无关）：点", "")
        add("「🔍 检测是否支持跳闪」", "bold")
        add("8 秒内扳动灯头即可自动识别；不支持时", "")
        add("取消勾选", "warn")
        add("（CLI 参数 ", "")
        add("--no-bounce-report", "code")
        add("），自动切入 ", "")
        add("Dv=0", "code")
        add(" 兼容逻辑（纯 ", "")
        add("R = Sv - Av", "code")
        add(" + 144 区高光 + 动态 -2EV）。\n", "")

        add("\n三、预闪功率与实拍过曝/偏暗调参指南\n", "h1")
        add("• 档位换算（每 8 档 ≈ 1 EV）：", "bold")
        add("271", "code")
        add("（iT32 报告下限，0 EV）→ ", "")
        add("192", "code")
        add("（约 -1 EV）→ ", "")
        add("135", "code")
        add("（约 -2 EV）→ ", "")
        add("124", "code")
        add("（code 5，约 -2.25 EV）；原厂双预闪为 ", "")
        add("150 + 440", "code")
        add("，原厂单预闪默认 ", "")
        add("280", "code")
        add("。\n", "")

        add("1. 室内高 ISO / 近距人物偏亮或过曝（ae_err=0x0）：\n", "h2")
        add("   说明预闪叠加 LiveView 增益接近 S5 线性上限（~55k–59k）。建议在 ", "")
        add("ADAPTIVE v4.5", "bold")
        add(" 中调低对应风险档功率（如高风险档 ", "")
        add("135 → 124", "code")
        add("，中风险档 ", "")
        add("192 → 165~180", "code")
        add("）。若在 ", "")
        add("SAFE-SINGLE", "bold")
        add(" 中手动下调功率至 ", "")
        add("< 271", "code")
        add("，务必勾选「解除最低功率钳位」。\n", "")

        add("2. 强光 / 窗边 / 亮屏幕背景拍出来过曝：\n", "h2")
        add("   降低「亮区亮度阈值 ", "")
        add("amb_thresh", "code")
        add("」（", "")
        add("38000 → 32000~35000", "code")
        add("）或减少「最少亮区数 ", "")
        add("bright_min", "code")
        add("」（", "")
        add("6 → 3~4", "code")
        add("），让强光更早触发 ", "")
        add("-2EV", "code")
        add(" 回退；强逆光室外补光也可直接切到 ", "")
        add("SAFE-SINGLE", "bold")
        add("。\n", "")

        add("3. 远距 / 跳闪 / 换用其他型号闪光灯时偏暗或曝光起伏：\n", "h2")
        add("   • 先点「🔍 检测是否支持跳闪」确认跳闪开关设置正确；\n", "")
        add("   • 适当调高对应档预闪功率（高风险档 ", "")
        add("135 → 150~165", "code")
        add("，中风险档 ", "")
        add("192 → 210~230", "code")
        add("）以增强 ", "")
        add("dmax", "code")
        add(" 信噪比；\n", "")
        add("   • 不同品牌闪光灯微预闪线性度可能不同，换新灯建议先用 ", "")
        add("SAFE-SINGLE", "bold")
        add(" 拍基准对照。\n", "")

        add("4. 画面只有零星小灯泡就频繁回退 -2EV（延迟变 ~45–53 ms）：\n", "h2")
        add("   适当调大 ", "")
        add("bright_min", "code")
        add("（", "")
        add("6 → 8~10", "code")
        add("）或调高 ", "")
        add("amb_thresh", "code")
        add("（", "")
        add("38000 → 42000", "code")
        add("）。\n", "")

        add("\n四、帧率策略与专业开关详解\n", "h1")
        add("• 帧率策略对比（flash120 / always120 / eco120 / stock60）：\n", "bold")
        add("  - ", "")
        add("flash120（强烈推荐，脱机自动）", "good")
        add("：插上并开启机顶闪光灯时自动全程 120 fps（AF-S/AF-C/MF/抢拍永不掉 60 fps），关灯或拔灯自动回 60 fps 省电降热，拔掉 USB 同样生效。\n", "")
        add("  - ", "")
        add("always120", "bold")
        add("：无论是否插灯，待机与拍照始终锁定 120 fps。\n", "")
        add("  - ", "")
        add("eco120", "bold")
        add("：零代码 Hook，仅 AF 活跃拉起 slot 18 时切 120 fps（AF-S 合焦停稳或直接抢拍可能回 60 fps）。\n", "")
        add("  - ", "")
        add("stock60", "bold")
        add("：原厂初始 60 fps（单预闪约 70–120 ms）。\n", "")

        add("• 传感器 120fps 表项（EVF120 vs DFD120）：\n", "bold")
        add("  默认 ", "")
        add("EVF120", "good")
        add("（", "")
        add("sidx=2, cfg=0x08AAC04C", "code")
        add("）为原厂 EVF 120 fps 全画质模式，色彩与预览增益正常，", "")
        add("日常请保持不勾选 DFD120", "good")
        add("。DFD120（", "")
        add("sidx=5", "code")
        add("）仅作对比测试。\n", "")

        add("• 解除最低功率钳位（--no-min-clamp，0x864C9034: 00d2 → 00e0）：\n", "bold")
        add("  允许下发低于闪光灯报告下限（如 271）的微预闪编码（192 / 135 / 124），", "")
        add("ADAPTIVE v4.5", "bold")
        add(" 自动强制开启。\n", "")

        add("• 实拍延迟探测仪：\n", "bold")
        add("  连接 USB 实时测量 ", "")
        add("req=1 → done=1", "code")
        add(" 延迟并滚动保存最近 1000 行日志至 ", "")
        add("ttl_gui.log", "code")
        add("。长时间高频轮询如偶发 USB 服务任务超时（GetLastError=121/31），请拔掉 USB 线并抠电池几秒冷重启恢复。\n", "")

        add("\n五、修复闪光灯m档连拍降速（MBURST v1.4）\n", "h1")
        add("• 核心效果（机械快门 H 连拍，外置闪光灯 M 档，实测神牛 iT32 1/128）：\n", "good")
        add("  - ", "")
        add("AF-S 机械 H 连拍", "bold")
        add("：从原厂 ", "")
        add("3.55 fps (281.5 ms)", "code")
        add(" 解锁至 ", "")
        add("~6.66 fps (150.2 ms)", "good")
        add("，每一张正常触发硬件 X-sync 引闪、零漏闪/零黑帧。\n", "")
        add("  - ", "")
        add("AF-C 机械 H 连拍", "bold")
        add("：解除原厂将开灯 AF-C 降级为单拍的限制，恢复至与原厂关灯相近的追焦连拍速度。\n", "")
        add("• 5 重安全门禁（TTL / 关闪 100% 透传原厂）：\n", "bold")
        add("  仅当外闪就绪、处于手动 M 档（", "")
        add("FLASH_MODE==3", "code")
        add("）、主闪句柄与脉冲配置均有效时才介入；切回 TTL 或关闭闪光灯时自动 100% 走原厂逻辑，与 ", "")
        add("ADAPTIVE v4.5 + flash120", "code")
        add(" 可同机共存。\n", "")
        add("• 使用提示：", "warn")
        add("高速连拍要求闪光灯功率足以跟上连拍回电（如 1/128–1/16）；若大功率回电跟不上，硬件回电自然限速。\n", "")

        add("\n六、限制、风险与安全须知\n", "h1")
        add("• 仅限机型与固件：", "warn")
        add("仅在 ", "")
        add("Panasonic DC-S5 一代（MC801，FW 2.9）", "bold")
        add(" 上实机验证，写前虽有原厂字节校验，但严禁强改脚本盲刷其他机型或固件版本。\n", "")
        add("• 易失性 RAM 生命周期：", "bold")
        add("绝不写入机身 Flash / EEPROM。电源开关 OFF→ON 属于软休眠（补丁保留），彻底拔电池断电或点击「回滚原厂 STOCK」均会 100% 恢复原厂固件。\n", "")
        add("• 与「闪光灯实时预览」共存：", "good")
        add("两者代码洞（", "")
        add("0x86370000..7FFF", "code")
        add(" vs ", "")
        add("0x86378000 / 8400 / 8500 / 8700", "code")
        add("）及冷路径 Hook 位点（", "")
        add("0x86805A4C", "code")
        add(" vs ", "")
        add("0x86805A5E", "code")
        add("）完全错开，互不冲突。\n", "")

        add("\n七、项目主页与更新发布\n", "h1")
        add("GitHub 发布页（点击浏览器打开）：", "bold")
        add(GITHUB_URL + "\n", "link")
        add("说明：本工具仅修改相机易失性 RAM，绝不写入 Flash / EEPROM；随时可一键回滚或拔电池恢复原厂。\n", "dim")

        txt.configure(state="disabled")

    def on_open_help_tab(self):
        self.notebook.select(self.tab_help)

    # =========================================================================
    # UI STATE & VALIDATION
    # =========================================================================
    def _bind_var_traces(self):
        for v in (
            self.var_fps_mode,
            self.var_dfd120,
            self.var_m_burst,
            self.var_use_custom_pf,
            self.var_pf_power,
            self.var_no_min_clamp,
            self.var_amb_thresh,
            self.var_bright_min,
            self.var_pf_low,
            self.var_pf_mid,
            self.var_pf_high,
            self.var_pf_fallback,
            self.var_bounce_report,
        ):
            v.trace_add("write", lambda *_a: self._on_any_param_change())

    def _select_mode(self, mode_id: str):
        if self.var_mode.get() == mode_id:
            return
        self.var_mode.set(mode_id)
        # Keep sensible defaults when switching modes if custom pf was unchecked
        if not self.var_use_custom_pf.get():
            meta = MODE_BY_ID[mode_id]
            if meta["default_pf"] is not None:
                self.var_pf_power.set(meta["default_pf"])
        self._refresh_mode_cards()
        self._rebuild_param_panel()
        self._update_cli_preview()

    def _refresh_mode_cards(self):
        sel = self.var_mode.get()
        active_cam_mode = None
        if self.latest_snapshot is not None:
            active_cam_mode = self.latest_snapshot["mode_info"]["mode_id"]

        for mid, w in self.mode_cards.items():
            is_sel = (mid == sel)
            bg = CARD_ACTIVE if is_sel else CARD
            bd = ACCENT if is_sel else BORDER
            w["card"].configure(bg=bg, highlightbackground=bd, highlightthickness=2 if is_sel else 1)
            w["row1"].configure(bg=bg)
            w["dot"].configure(text="●" if is_sel else "○", bg=bg, fg=ACCENT if is_sel else FG_DIM)
            w["lbl_title"].configure(bg=bg, fg="#FFFFFF" if is_sel else FG)
            w["lbl_lat"].configure(bg=bg)
            w["lbl_sum"].configure(bg=bg)
            if mid == active_cam_mode:
                w["lbl_active"].pack(side="left", padx=(6, 0))
            else:
                w["lbl_active"].pack_forget()

    def _safe_int(self, var: tk.IntVar, fallback: int) -> int:
        try:
            return int(var.get())
        except Exception:
            return fallback

    def _on_any_param_change(self):
        self._update_param_indicators()
        self._update_cli_preview()

    def _update_param_indicators(self):
        # FPS mode baseline indicator
        fps_mode = self.var_fps_mode.get()
        if fps_mode == "stock60":
            self.chk_dfd120.configure(state="disabled")
            self.lbl_fps_delta.configure(text="与原厂初始一致 (60 fps)", fg=FG_DIM)
        else:
            self.chk_dfd120.configure(state="normal")
            prof = "DFD120" if self.var_dfd120.get() else "EVF120"
            self.lbl_fps_delta.configure(text=f"相对原厂(stock60)已修改 → {fps_mode}/{prof}", fg=ACCENT)

        btn_mb = getattr(self, "btn_mburst_only", None)
        if btn_mb is not None and btn_mb.winfo_exists():
            btn_mb.configure(text="仅单独开启此项" if self.var_m_burst.get() else "仅单独关闭此项")

        mode = self.var_mode.get()
        if mode == "adaptive":
            checks = [
                ("amb_thresh", self.var_amb_thresh, core.DEFAULT_AMB_THRESH),
                ("bright_min", self.var_bright_min, core.DEFAULT_BRIGHT_MIN),
                ("pf_low", self.var_pf_low, core.DEFAULT_ADAPTIVE_PF_LOW),
                ("pf_mid", self.var_pf_mid, core.DEFAULT_ADAPTIVE_PF_MID),
                ("pf_high", self.var_pf_high, core.DEFAULT_ADAPTIVE_PF_HIGH),
                ("pf_fallback", self.var_pf_fallback, core.DEFAULT_ADAPTIVE_PF_FALLBACK),
            ]
            for key, var, dft in checks:
                lbl = self._delta_labels.get(key)
                if lbl is None or not lbl.winfo_exists():
                    continue
                cur = self._safe_int(var, dft)
                if cur == dft:
                    lbl.configure(text="默认", fg=FG_MUTED)
                else:
                    diff = cur - dft
                    sign = "+" if diff > 0 else ""
                    lbl.configure(text=f"已改 ({sign}{diff})", fg=ACCENT)
            self._update_bounce_status_label()
        else:
            use_pf = self.var_use_custom_pf.get()
            sp = getattr(self, "spin_pf_power", None)
            if sp is not None and sp.winfo_exists():
                sp.configure(state="normal" if use_pf else "disabled")
            meta = MODE_BY_ID[mode]
            dft_pf = meta["default_pf"] or 150
            cur_pf = self._safe_int(self.var_pf_power, dft_pf)
            lbl = self._delta_labels.get("pf_power")
            if lbl is not None and lbl.winfo_exists():
                if not use_pf:
                    lbl.configure(text=f"使用默认 ({dft_pf})", fg=FG_MUTED)
                elif cur_pf == dft_pf:
                    lbl.configure(text="同默认", fg=FG_DIM)
                else:
                    diff = cur_pf - dft_pf
                    sign = "+" if diff > 0 else ""
                    lbl.configure(text=f"已覆写 ({sign}{diff})", fg=ACCENT)
            hint = getattr(self, "lbl_clamp_hint", None)
            if hint is not None and hint.winfo_exists():
                if use_pf and cur_pf < 271 and not self.var_no_min_clamp.get():
                    hint.configure(
                        text="⚠ 提示：预闪功率 < 271 时建议勾选上方“解除最低功率钳位”，否则相机会将下发功率钳位回 271！"
                    )
                else:
                    hint.configure(text="")

    def _collect_apply_params(self) -> dict:
        mode = self.var_mode.get()
        fps_mode = self.var_fps_mode.get()
        dfd120 = self.var_dfd120.get() if fps_mode != "stock60" else False
        params: dict = {
            "mode": mode,
            "fps_mode": fps_mode,
            "dfd120": dfd120,
            "m_burst": bool(self.var_m_burst.get()),
        }

        if mode == "adaptive":
            amb_thresh = int(self.var_amb_thresh.get())
            bright_min = int(self.var_bright_min.get())
            pf_low = int(self.var_pf_low.get())
            pf_mid = int(self.var_pf_mid.get())
            pf_high = int(self.var_pf_high.get())
            pf_fallback = int(self.var_pf_fallback.get())
            if not (0 <= amb_thresh <= 65535):
                raise ValueError("亮区亮度阈值 amb_thresh 必须在 0 ~ 65535 之间")
            if not (1 <= bright_min <= 144):
                raise ValueError("最少亮区数 bright_min 必须在 1 ~ 144 之间")
            if not (1 <= pf_low <= 4095):
                raise ValueError("低 ISO 档功率必须在 1 ~ 4095 之间")
            if not (1 <= pf_mid <= 255):
                raise ValueError("中 ISO 档功率必须在 1 ~ 255 之间（Thumb 8-bit 立即数上限）")
            if not (1 <= pf_high <= 255):
                raise ValueError("高 ISO 档功率必须在 1 ~ 255 之间（Thumb 8-bit 立即数上限）")
            if not (1 <= pf_fallback <= 4095):
                raise ValueError("回退档功率必须在 1 ~ 4095 之间")
            params.update(
                amb_thresh=amb_thresh,
                bright_min=bright_min,
                pf_low=pf_low,
                pf_mid=pf_mid,
                pf_high=pf_high,
                pf_fallback=pf_fallback,
                bounce_report=bool(self.var_bounce_report.get()),
                pf_power=None,
                no_min_clamp=True,
            )
        else:
            pf_power = None
            if self.var_use_custom_pf.get():
                pf_power = int(self.var_pf_power.get())
                if not (1 <= pf_power <= 4095):
                    raise ValueError("预闪功率 pf_power 必须在 1 ~ 4095 之间")
            params.update(
                pf_power=pf_power,
                no_min_clamp=bool(self.var_no_min_clamp.get()),
            )
        return params

    def _build_cli_string(self) -> str:
        try:
            p = self._collect_apply_params()
        except Exception as exc:
            return f"[参数校验提示] {exc}"
        parts = ["python s5_ttl_fast.py apply", f"--mode {p['mode']}", f"--fps-mode {p['fps_mode']}"]
        if p["dfd120"]:
            parts.append("--dfd120")
        if p.get("m_burst"):
            parts.append("--m-burst")
        if p["mode"] == "adaptive":
            if p["amb_thresh"] != core.DEFAULT_AMB_THRESH:
                parts.append(f"--amb-thresh {p['amb_thresh']}")
            if p["bright_min"] != core.DEFAULT_BRIGHT_MIN:
                parts.append(f"--bright-min {p['bright_min']}")
            if p["pf_low"] != core.DEFAULT_ADAPTIVE_PF_LOW:
                parts.append(f"--pf-low {p['pf_low']}")
            if p["pf_mid"] != core.DEFAULT_ADAPTIVE_PF_MID:
                parts.append(f"--pf-mid {p['pf_mid']}")
            if p["pf_high"] != core.DEFAULT_ADAPTIVE_PF_HIGH:
                parts.append(f"--pf-high {p['pf_high']}")
            if p["pf_fallback"] != core.DEFAULT_ADAPTIVE_PF_FALLBACK:
                parts.append(f"--pf-fallback {p['pf_fallback']}")
            if not p.get("bounce_report", True):
                parts.append("--no-bounce-report")
        else:
            if p["pf_power"] is not None:
                parts.append(f"--pf-power {p['pf_power']}")
            if p["no_min_clamp"]:
                parts.append("--no-min-clamp")
        return " ".join(parts)

    def _update_cli_preview(self):
        self.lbl_cli_preview.configure(text=self._build_cli_string())

    def on_reset_mode_defaults(self):
        mode = self.var_mode.get()
        if mode == "adaptive":
            self.var_amb_thresh.set(core.DEFAULT_AMB_THRESH)
            self.var_bright_min.set(core.DEFAULT_BRIGHT_MIN)
            self.var_pf_low.set(core.DEFAULT_ADAPTIVE_PF_LOW)
            self.var_pf_mid.set(core.DEFAULT_ADAPTIVE_PF_MID)
            self.var_pf_high.set(core.DEFAULT_ADAPTIVE_PF_HIGH)
            self.var_pf_fallback.set(core.DEFAULT_ADAPTIVE_PF_FALLBACK)
            self.var_bounce_report.set(True)
            self._bounce_detect_note = ""
        else:
            meta = MODE_BY_ID[mode]
            self.var_use_custom_pf.set(False)
            self.var_pf_power.set(meta["default_pf"] or 150)
            self.var_no_min_clamp.set(False)
        self._update_param_indicators()
        self._update_cli_preview()
        self._log(f"已恢复 {mode} 模式默认参数。")

    # =========================================================================
    # CAMERA ACTIONS
    # =========================================================================
    def _set_busy(self, busy: bool, op_name: str = ""):
        self._busy = busy
        state = "disabled" if busy else "normal"
        for btn in (self.btn_apply, self.btn_refresh, self.btn_rollback_top, self.btn_rollback_bottom, self.btn_sync_from_cam, self.btn_mburst_only):
            btn.configure(state=state)
        b_det = getattr(self, "btn_detect_bounce", None)
        if b_det is not None and b_det.winfo_exists():
            b_det.configure(state=state)
        if busy:
            self.lbl_conn.configure(text=f"● 正在执行: {op_name}...", bg="#3B311B", fg=ACCENT)

    def _update_bounce_status_label(self):
        lbl = getattr(self, "lbl_bounce_status", None)
        if lbl is None or not lbl.winfo_exists():
            return
        if self._bounce_detect_note:
            lbl.configure(text=self._bounce_detect_note, fg=self._bounce_detect_note_fg)
            return
        enabled = bool(self.var_bounce_report.get())
        mode_s = "当前逻辑：距离 + 跳闪识别 (R=Sv-Av-Dv，自动过滤无效距离)" if enabled else "当前逻辑：兼容模式 (忽略跳闪位与对焦距离，锁定 Dv=0，R=Sv-Av)"
        live_s = ""
        if self.latest_snapshot is not None and self.latest_snapshot.get("ae") is not None:
            ae = self.latest_snapshot["ae"]
            b24 = ae.get("ext_b24", 0)
            b_txt = "未上报(0x00)" if b24 == 0 else (f"跳闪({b24:#04x})" if ae.get("bounce") else f"直闪({b24:#04x})")
            fm = ae.get("focus_mm", 0)
            fm_raw = ae.get("focus_mm_raw", fm)
            if not ae.get("focus_valid", fm > 0):
                d_txt = f"无效/不支持(raw={fm_raw:#x} 已过滤)" if fm_raw != 0 else "不支持/手动头(Dv=0)"
            else:
                d_txt = "∞" if fm >= 0x7FFFF000 else f"{fm/1000:.2f}m"
            live_s = f" | 实时热靴: {b_txt} · 镜头距离: {d_txt}"
        lbl.configure(text=f"{mode_s}{live_s}", fg=GREEN if enabled else ACCENT)

    def _close_bounce_detect_dialog(self):
        if self._bounce_detect_stop is not None:
            self._bounce_detect_stop.set()
        dlg = self._bounce_detect_dlg
        self._bounce_detect_dlg = None
        self._bounce_detect_lbl = None
        self._bounce_detect_sub = None
        if dlg is not None and dlg.winfo_exists():
            try:
                dlg.grab_release()
            except Exception:
                pass
            dlg.destroy()

    def on_detect_bounce(self):
        if self._busy:
            return
        stop_ev = threading.Event()
        self._bounce_detect_stop = stop_ev

        dlg = tk.Toplevel(self)
        dlg.title("检测闪光灯是否支持跳闪汇报")
        dlg.configure(bg=PANEL)
        dlg.geometry("490x235")
        dlg.resizable(False, False)
        dlg.transient(self)
        dlg.grab_set()
        dlg.protocol("WM_DELETE_WINDOW", self._close_bounce_detect_dialog)
        self._bounce_detect_dlg = dlg

        tk.Label(
            dlg,
            text="实时检测闪光灯跳闪汇报支持情况",
            font=FONT_SECTION,
            bg=PANEL,
            fg=FG,
        ).pack(anchor="w", padx=16, pady=(14, 6))

        lbl_main = tk.Label(
            dlg,
            text="正在读取相机热靴与镜头距离状态...",
            font=FONT_UI_BOLD,
            bg=INPUT_BG,
            fg=CYAN,
            anchor="w",
            justify="left",
            wraplength=440,
            padx=12,
            pady=10,
        )
        lbl_main.pack(fill="x", padx=16, pady=(0, 8))
        self._bounce_detect_lbl = lbl_main

        lbl_sub = tk.Label(
            dlg,
            text="说明：请确保外置闪光灯已装在热靴并开机。检测开始后，将灯头在「0° 直闪」与「向上抬起跳闪」之间扳动一次即可。",
            font=FONT_SMALL,
            bg=PANEL,
            fg=FG_DIM,
            anchor="w",
            justify="left",
            wraplength=456,
        )
        lbl_sub.pack(fill="x", padx=16, pady=(0, 12))
        self._bounce_detect_sub = lbl_sub

        btn_row = tk.Frame(dlg, bg=PANEL)
        btn_row.pack(fill="x", padx=16, pady=(0, 12))
        self._make_btn(
            btn_row,
            "取消 / 关闭",
            self._close_bounce_detect_dialog,
            bg=CARD,
            hover=CARD_HOVER,
            fg=FG,
            padx=14,
            pady=4,
        ).pack(side="right")

        self._log(">>> 开始检测闪光灯是否支持向机身汇报跳闪状态...")

        def _do(svc):
            s0 = core.read_live_flash_sensor(svc)
            if not s0["flash_on"]:
                return {"status": "no_flash", "s0": s0}
            init_b24 = s0["ext_b24"]
            if init_b24 == 0:
                return {"status": "unsupported_zero", "s0": s0}

            init_head = "跳闪" if s0["bounce"] else "直闪"
            d_s = (
                "∞" if s0["focus_mm"] >= 0x7FFFF000
                else (f"{s0['focus_mm']/1000:.2f}m" if s0["focus_valid"] else f"不支持/无效(raw={s0['focus_mm_raw']:#x})")
            )
            t0 = time.perf_counter()
            timeout_s = 8.0
            while not stop_ev.is_set():
                rem = timeout_s - (time.perf_counter() - t0)
                if rem <= 0:
                    break
                cur = core.read_live_flash_sensor(svc)
                cur_b24 = cur["ext_b24"]
                cur_head = "跳闪" if cur["bounce"] else "直闪"
                self.event_q.put((
                    "bounce_detect_progress",
                    f"请在 {rem:.1f} 秒内扳动闪光灯灯头（直闪 ↔ 向上跳闪）...",
                    f"初始: {init_head} ({init_b24:#04x}) → 当前: {cur_head} ({cur_b24:#04x}) | 镜头距离: {d_s}",
                ))
                if cur_b24 != 0 and ((cur_b24 & 1) != (init_b24 & 1)):
                    return {"status": "supported", "s0": s0, "s1": cur}
                time.sleep(0.12)

            if stop_ev.is_set():
                return {"status": "cancelled", "s0": s0}
            return {"status": "unsupported_timeout", "s0": s0}

        self._last_silent = False
        self.cam.run_action_async("检测跳闪", _do)

    def on_refresh_status(self, silent_err: bool = False, sync_ui: bool = False):
        if self._busy:
            return

        def _do(svc):
            snap = core.read_status_snapshot(svc)
            return {"snap": snap, "sync_ui": sync_ui, "silent_err": silent_err}

        self._last_silent = silent_err
        self.cam.run_action_async("读取状态", _do)

    def on_apply(self):
        if self._busy:
            return
        try:
            params = self._collect_apply_params()
        except Exception as exc:
            messagebox.showerror("参数错误", str(exc), parent=self)
            return

        self._log(f">>> 开始刷写: {self._build_cli_string()}")

        def _do(svc):
            logs: list[str] = []
            core.cmd_apply(
                svc,
                mode=params["mode"],
                pf_power=params["pf_power"],
                no_min_clamp=params["no_min_clamp"],
                amb_thresh=params.get("amb_thresh", core.DEFAULT_AMB_THRESH),
                bright_min=params.get("bright_min", core.DEFAULT_BRIGHT_MIN),
                fps_mode=params["fps_mode"],
                dfd120=params["dfd120"],
                pf_low=params.get("pf_low", core.DEFAULT_ADAPTIVE_PF_LOW),
                pf_mid=params.get("pf_mid", core.DEFAULT_ADAPTIVE_PF_MID),
                pf_high=params.get("pf_high", core.DEFAULT_ADAPTIVE_PF_HIGH),
                pf_fallback=params.get("pf_fallback", core.DEFAULT_ADAPTIVE_PF_FALLBACK),
                bounce_report=params.get("bounce_report", True),
                m_burst=params.get("m_burst", False),
                log_fn=logs.append,
            )
            snap = core.read_status_snapshot(svc)
            return {"logs": logs, "snap": snap, "params": params}

        self._last_silent = False
        self.cam.run_action_async("刷写补丁", _do)

    def on_apply_mburst_only(self):
        if self._busy:
            return
        enable = bool(self.var_m_burst.get())
        action_txt = "开启" if enable else "关闭"
        self._log(f">>> 单独{action_txt}「修复闪光灯m档连拍降速」(MBURST v1.4，不改动当前 TTL/帧率配置)...")

        def _do(svc):
            logs: list[str] = []
            core.cmd_mburst(svc, enable=enable, log_fn=logs.append)
            snap = core.read_status_snapshot(svc)
            return {"logs": logs, "snap": snap, "enable": enable}

        self._last_silent = False
        self.cam.run_action_async("M档连拍修复", _do)

    def on_rollback(self):
        if self._busy:
            return
        if not messagebox.askyesno(
            "确认回滚原厂",
            "确定将机身 RAM 补丁、代码洞与帧率表全部恢复为原厂 STOCK 状态吗？",
            parent=self,
        ):
            return
        self._log(">>> 开始一键回滚原厂 STOCK...")

        def _do(svc):
            logs: list[str] = []
            core.cmd_rollback(svc, log_fn=logs.append)
            snap = core.read_status_snapshot(svc)
            return {"logs": logs, "snap": snap}

        self._last_silent = False
        self.cam.run_action_async("回滚原厂", _do)

    def on_toggle_probe(self):
        if self.cam.is_probing():
            self.cam.stop_probe()
            self._set_probe_btn(False)
            self._log("实拍延迟探测已停止。")
        else:
            self.cam.start_probe(fast_only=self.var_probe_fast_only.get())
            self._set_probe_btn(True)
            self._log("已开启实拍延迟探测：请保持相机连接电脑并直接按快门拍摄。")

    def _set_probe_btn(self, active: bool):
        if active:
            self.btn_probe_toggle._base_bg = RED_DARK
            self.btn_probe_toggle._hover_bg = RED
            self.btn_probe_toggle.configure(text="■ 停止延迟探测", bg=RED_DARK, activebackground=RED)
        else:
            self.btn_probe_toggle._base_bg = "#1E6B43"
            self.btn_probe_toggle._hover_bg = GREEN
            self.btn_probe_toggle.configure(text="▶ 开启实拍延迟探测", bg="#1E6B43", activebackground=GREEN)

    def on_clear_shots(self):
        self.shot_history.clear()
        for iid in self.tree_shots.get_children():
            self.tree_shots.delete(iid)
        self.lbl_hero_ms.configure(text="--.- ms", fg=FG_MUTED)
        self.lbl_hero_cmp.configure(text="原厂基准约 165-185 ms", fg=FG_DIM)
        self.lbl_hero_meta1.configure(text="等待拍摄触发...", fg=FG_MUTED)
        self.lbl_hero_meta2.configure(text="")
        self.lbl_shot_stats.configure(text="已测 0 张 | 平均 -- ms | 最快 -- ms | 最慢 -- ms")

    def on_run_verify_sim(self):
        self.btn_verify.configure(state="disabled")
        self._log(">>> 正在运行离线 Capstone + Unicorn 全分支仿真自检 (verify_sim.py)...")

        def _worker():
            try:
                proc = subprocess.run(
                    [sys.executable, str(ROOT / "verify_sim.py")],
                    cwd=str(ROOT),
                    capture_output=True,
                    text=True,
                    timeout=30,
                )
                self.event_q.put(("verify_done", proc.returncode, proc.stdout, proc.stderr))
            except Exception as exc:
                self.event_q.put(("verify_done", -1, "", str(exc)))

        threading.Thread(target=_worker, daemon=True).start()

    # =========================================================================
    # EVENT LOOP & DISPLAY UPDATES
    # =========================================================================
    def _poll_events(self):
        try:
            while True:
                ev = self.event_q.get_nowait()
                kind = ev[0]
                if kind == "busy":
                    _, busy, op = ev
                    self._set_busy(busy, op)
                elif kind == "action_ok":
                    _, name, res = ev
                    if "logs" in res:
                        for line in res["logs"]:
                            self._log(line)
                    if "snap" in res and res["snap"] is not None:
                        self._apply_status_snapshot(res["snap"], sync_ui=res.get("sync_ui", False))
                    if name == "刷写补丁":
                        p = res["params"]
                        tip = ""
                        if p["fps_mode"] == "always120" and res["snap"]["liveview"]["live_fps"] != 120:
                            tip = "\n提示：当前 live_fps 尚未切到 120，请轻遮一次 EVF 或进出一次 MENU 激活。"
                        self._log(f"✔ 刷写完成：{res['snap']['mode_info']['summary']}{tip}")
                    elif name == "M档连拍修复":
                        act_s = "已开启" if res.get("enable") else "已关闭"
                        self._log(f"✔ 「修复闪光灯m档连拍降速」{act_s}：{res['snap']['mode_info']['summary']}")
                    elif name == "回滚原厂":
                        self._log("✔ 已全部恢复原厂 STOCK 状态。")
                    elif name == "检测跳闪":
                        self._handle_bounce_detect_done(res)
                elif kind == "bounce_detect_progress":
                    _, main_txt, sub_txt = ev
                    if self._bounce_detect_lbl is not None and self._bounce_detect_lbl.winfo_exists():
                        self._bounce_detect_lbl.configure(text=main_txt, fg=ACCENT)
                    if self._bounce_detect_sub is not None and self._bounce_detect_sub.winfo_exists():
                        self._bounce_detect_sub.configure(text=sub_txt, fg=FG)
                elif kind == "action_err":
                    _, name, msg = ev
                    if name == "检测跳闪":
                        self._close_bounce_detect_dialog()
                    self.lbl_conn.configure(text="● 未连接相机", bg="#2A2F3A", fg=FG_DIM)
                    if not getattr(self, "_last_silent", False):
                        self._log(f"✖ [{name}] 失败: {msg}")
                        messagebox.showerror(f"{name}失败", msg, parent=self)
                elif kind == "status_snapshot":
                    _, snap, sync_ui = ev
                    self._apply_status_snapshot(snap, sync_ui=sync_ui)
                elif kind == "probe_state":
                    _, st, text = ev
                    color = {
                        "armed": GREEN,
                        "capturing": ACCENT,
                        "connecting": CYAN,
                        "paused": ACCENT,
                        "stopped": FG_DIM,
                    }.get(st, FG_DIM)
                    self.lbl_probe_status.configure(text=f"● {text}", fg=color)
                    if st == "stopped":
                        self._set_probe_btn(False)
                elif kind == "probe_error":
                    _, msg = ev
                    self._log(f"✖ {msg}")
                    self.lbl_probe_status.configure(text=f"● {msg}", fg=RED)
                    self._set_probe_btn(False)
                elif kind == "probe_shot":
                    _, shot = ev
                    self._handle_probe_shot(shot)
                elif kind == "verify_done":
                    _, rc, out, err = ev
                    self.btn_verify.configure(state="normal")
                    if rc == 0:
                        self._log("✔ 离线仿真自检全部通过 (Capstone + Unicorn 全分支含 out=6 / Sv-Av-Dv / flash120 / MBURST v1.4)！")
                        messagebox.showinfo("离线仿真自检通过", "verify_sim.py 全部测试通过！\n（详细输出已写入日志标签页）", parent=self)
                    else:
                        self._log(f"✖ 离线仿真自检失败 (rc={rc}):\n{err or out}")
                        messagebox.showerror("离线仿真自检失败", err or out[-600:], parent=self)
        except queue.Empty:
            pass
        self.after(40, self._poll_events)

    def _handle_bounce_detect_done(self, res: dict):
        st = res.get("status")
        s0 = res.get("s0", {})
        s1 = res.get("s1", {})
        d_s = (
            "∞" if s0.get("focus_mm", 0) >= 0x7FFFF000
            else (
                f"{s0['focus_mm']/1000:.2f}m (有效)"
                if s0.get("focus_valid")
                else f"不支持/无效 (raw={s0.get('focus_mm_raw', 0):#x}，已自动过滤 Dv=0)"
            )
        )
        self._close_bounce_detect_dialog()

        if st == "cancelled":
            self._log("已取消闪光灯跳闪支持检测。")
            return
        if st == "no_flash":
            msg = f"未检测到已开机的外置闪光灯 (ui_cmd={s0.get('ui_cmd', 0):#06x})，请装好并打开闪光灯后重试。"
            self._log(f"⚠ {msg}")
            messagebox.showwarning("未检测到闪光灯", msg, parent=self)
            return
        if st == "supported":
            b0, b1 = s0["ext_b24"], s1["ext_b24"]
            self._bounce_detect_note = f"✔ 实测支持跳闪汇报 ({b0:#04x} ↔ {b1:#04x})，已自动勾选 | 镜头距离: {d_s}"
            self._bounce_detect_note_fg = GREEN
            self.var_bounce_report.set(True)
            self._update_bounce_status_label()
            self._log(f"✔ {self._bounce_detect_note}")
            messagebox.showinfo(
                "检测通过：支持跳闪汇报",
                f"检测到热靴跳闪状态位正常翻转：{b0:#04x} ↔ {b1:#04x}！\n"
                f"当前镜头对焦距离：{d_s}\n\n"
                "已自动勾选「闪光灯向机身汇报跳闪状态」，按完整距离+跳闪逻辑运行。\n"
                "（请点击「立即应用到相机 RAM」写入当前设置）",
                parent=self,
            )
            return

        # unsupported_zero or unsupported_timeout
        b0 = s0.get("ext_b24", 0)
        reason = "热靴状态字节为 0x00（未上报）" if st == "unsupported_zero" else f"8 秒内跳闪状态位无变化（始终 {b0:#04x}）"
        self._bounce_detect_note = f"⚠ 未检测到跳闪汇报 ({reason})，已自动取消勾选（兼容模式 Dv=0） | 镜头距离: {d_s}"
        self._bounce_detect_note_fg = ACCENT
        self.var_bounce_report.set(False)
        self._update_bounce_status_label()
        self._log(f"⚠ {self._bounce_detect_note}")
        messagebox.showinfo(
            "检测结果：不支持跳闪汇报",
            f"原因：{reason}。\n"
            f"当前镜头对焦距离：{d_s}\n\n"
            "已自动取消勾选「闪光灯向机身汇报跳闪状态」，切换为防错兼容逻辑：\n"
            "• 忽略不可靠的热靴跳闪位与对焦距离（锁定 Dv=0）\n"
            "• 改由 R = Sv - Av + 144区环境光守护 + 动态 -2EV 回退控制预闪\n\n"
            "请点击「立即应用到相机 RAM」使新逻辑生效！",
            parent=self,
        )

    def _apply_status_snapshot(self, snap: dict, sync_ui: bool = False):
        self.latest_snapshot = snap
        if snap.get("adaptive") is not None:
            self._last_adapt_hits = snap["adaptive"]["hits"]
        else:
            self._last_adapt_hits = None
        mi = snap["mode_info"]
        lv = snap["liveview"]
        cam = snap["camera"]

        short_mode = mi["mode_id"].upper()
        mb = snap.get("mburst")
        mb_active = bool(mb and mb.get("active"))
        mb_pill = " + M连拍" if mb_active else ""
        self.lbl_conn.configure(
            text=f"● 已连接 · {short_mode} / {mi['fps_mode']}{mb_pill} · {lv['live_fps']}fps",
            bg="#173828",
            fg=GREEN,
        )

        # Update MBURST live status badge
        if mb is not None:
            st = mb.get("state")
            if mb_active:
                fps_txt = f" · 最近连拍 {st['avg_fps']:.2f} fps ({st['avg_ms']:.1f}ms)" if (st and st.get("avg_fps")) else ""
                self.lbl_mburst_badge.configure(
                    text=f"● 机身当前已启用 ({mb['hooked_count']}/{mb['total_hooks']}){fps_txt}",
                    fg=GREEN,
                )
            elif mb["hooked_count"] > 0 or mb["cave_tag"] != "ZERO":
                self.lbl_mburst_badge.configure(
                    text=f"▲ 机身部分/旧版 ({mb['cave_tag']}, {mb['hooked_count']}/{mb['total_hooks']})",
                    fg=ACCENT,
                )
            else:
                self.lbl_mburst_badge.configure(text="机身当前: 原厂未启用 (STOCK)", fg=FG_DIM)

        # Render structured status text
        lines = []
        core.print_status(None, snap=snap, log_fn=lines.append)
        self._set_text(self.txt_status, "\n".join(lines))

        # Populate byte-diff table
        self._populate_diff_table(snap)
        self._refresh_mode_cards()

        # Sync UI form with live camera state if requested
        if sync_ui:
            self.var_m_burst.set(mb_active)
            if mi["mode_id"] in MODE_BY_ID:
                self.var_mode.set(mi["mode_id"])
                self.var_fps_mode.set(mi["fps_mode"])
                self.var_dfd120.set(mi["dfd120"])
                if mi["mode_id"] == "adaptive" and snap["adaptive"] is not None:
                    ad = snap["adaptive"]
                    self.var_amb_thresh.set(ad["amb_thresh"])
                    self.var_bright_min.set(ad["bright_min"])
                    self.var_pf_low.set(ad["pf_low"])
                    self.var_pf_mid.set(ad["pf_mid"])
                    self.var_pf_high.set(ad["pf_high"])
                    self.var_pf_fallback.set(ad["pf_fallback"])
                    self.var_bounce_report.set(bool(ad.get("bounce_report", True)))
                else:
                    self.var_use_custom_pf.set(bool(mi["pf_custom"]))
                    if mi["pf_power"] is not None:
                        self.var_pf_power.set(mi["pf_power"])
                    self.var_no_min_clamp.set(bool(mi["no_min_clamp"]))
                self._refresh_mode_cards()
                self._rebuild_param_panel()
            else:
                self._update_param_indicators()
            self._update_cli_preview()
            if not self._first_sync_done:
                self._first_sync_done = True
                self._log(f"已连接相机并自动同步当前机身配置：{mi['summary']}（{cam['ctrl']}/{cam['ui']}）")
            else:
                self._log(f"已同步机身配置到界面：{mi['summary']}")
        else:
            self._update_bounce_status_label()

    def _populate_default_diff_table(self):
        for iid in self.tree_diff.get_children():
            self.tree_diff.delete(iid)
        for addr, orig, _, desc in core.PATCH_SPECS:
            self.tree_diff.insert("", "end", values=(f"{addr:#010x}", orig.hex(), "--", "未读取", desc))
        self.tree_diff.insert("", "end", values=(f"CAVE {core.CAVE:#x}", "256B 全零", "--", "未读取", "0x86378000..FF 代码洞"))
        self.tree_diff.insert("", "end", values=("TBL0 (slot 0)", "STOCK 60fps", "--", "未读取", "LCD 待机帧率表 0x86FAF7F8"))
        self.tree_diff.insert("", "end", values=("TBL18 (slot 18)", "STOCK 60fps", "--", "未读取", "AF/预快门帧率表 0x86FAF8E8"))
        self.tree_diff.insert("", "end", values=(f"MBURST {core.MBURST_CAVE:#x}", "512B 全零", "--", "未读取", "修复闪光灯m档连拍降速代码洞 0x86378700..8FF"))
        for addr, orig, _, desc in core.MBURST_HOOK_SPECS:
            self.tree_diff.insert("", "end", values=(f"{addr:#010x}", orig.hex(), "--", "未读取", desc))

    def _populate_diff_table(self, snap: dict):
        for iid in self.tree_diff.get_children():
            self.tree_diff.delete(iid)
        for p in snap["patches"]:
            state = "原厂" if p["got"] == p["orig"] else p["tag"]
            self.tree_diff.insert(
                "",
                "end",
                values=(f"{p['addr']:#010x}", p["orig"].hex(), p["got"].hex(), state, p["desc"]),
            )
        self.tree_diff.insert(
            "",
            "end",
            values=(f"CAVE {core.CAVE:#x}", "ZERO (256B)", snap["cave_tag"], "原厂" if snap["cave_tag"] == "ZERO" else "已写入", "跳板代码洞 0x86378000..FF"),
        )
        atag = snap.get("adapt_tag", "ZERO")
        self.tree_diff.insert(
            "",
            "end",
            values=(f"ADPT {core.ADAPTIVE_CAVE:#x}", "ZERO (512B)", atag, "原厂" if atag == "ZERO" else "已写入", "ADAPTIVE v4.5 代码洞 0x86378500..6FF"),
        )
        t0, t18 = snap["tbl0"], snap["tbl18"]
        self.tree_diff.insert(
            "",
            "end",
            values=("TBL0 (slot 0)", "STOCK 60fps", f"{t0['tag']} {t0['fps']}fps", "原厂" if t0["tag"] == "STOCK" else "已修改", "LCD 待机帧率表 0x86FAF7F8"),
        )
        self.tree_diff.insert(
            "",
            "end",
            values=("TBL18 (slot 18)", "STOCK 60fps", f"{t18['tag']} {t18['fps']}fps", "原厂" if t18["tag"] == "STOCK" else "已修改", "AF/预快门帧率表 0x86FAF8E8"),
        )
        f120 = snap.get("flash120")
        if f120 is not None:
            self.tree_diff.insert(
                "",
                "end",
                values=(
                    f"{core.FLASH120_HOOK_ADDR:#010x}",
                    core.FLASH120_HOOK_ORIG.hex(),
                    f120["hook_got"].hex(),
                    "已启用" if f120["hooked"] else "原厂",
                    f"flash120 冷路径 Hook (cave={f120['cave_tag']})",
                ),
            )
        mb = snap.get("mburst")
        if mb is not None:
            mb_tag = mb["cave_tag"]
            self.tree_diff.insert(
                "",
                "end",
                values=(
                    f"MBURST {core.MBURST_CAVE:#x}",
                    "ZERO (512B)",
                    mb_tag,
                    "已启用" if mb["active"] else ("原厂" if mb_tag == "ZERO" else mb_tag),
                    "修复闪光灯m档连拍降速代码洞 0x86378700..8FF",
                ),
            )
            for h in mb["hooks"]:
                hst = "原厂" if h["got"] == h["orig"] else h["tag"]
                self.tree_diff.insert(
                    "",
                    "end",
                    values=(f"{h['addr']:#010x}", h["orig"].hex(), h["got"].hex(), hst, h["desc"]),
                )

    def _handle_probe_shot(self, shot: dict):
        ms = shot["latency_ms"]
        snap = shot["snapshot"]
        idx = len(self.shot_history) + 1
        shot["idx"] = idx
        self.shot_history.append(shot)

        # Color code hero ms
        if ms < 45.0:
            ms_color = GREEN
        elif ms < 75.0:
            ms_color = CYAN
        elif ms < 120.0:
            ms_color = ACCENT
        else:
            ms_color = RED

        self.lbl_hero_ms.configure(text=f"{ms:.1f} ms", fg=ms_color)
        saved = STOCK_REF_MS - ms
        speedup = STOCK_REF_MS / max(ms, 1.0)
        if saved > 5:
            self.lbl_hero_cmp.configure(
                text=f"对比原厂 (~175 ms): 提速 {speedup:.1f}× · 节省 {saved:.0f} ms", fg=GREEN
            )
        else:
            self.lbl_hero_cmp.configure(text=f"接近原厂双闪基准 (~165-185 ms)", fg=ACCENT)

        tier_txt = "--"
        pf_txt = "--"
        err_txt = "--"
        clip_txt = "--"
        meta2 = f"采样: {shot['poll_hz']:.0f} Hz ({shot['samples']} 点, 终点={shot['done_source']})"
        adapt_stale = False
        adapt_dhits = None

        if snap is not None:
            mi = snap["mode_info"]
            cam = snap["camera"]
            pf1 = snap["pf1"]
            ae = snap.get("ae")
            err_txt = f"{cam['ae_err']:#x}"
            clip_txt = str(pf1["fl_clip"])
            pf_txt = str(pf1["pwr"])
            if mi["mode_id"] == "adaptive" and snap["adaptive"] is not None:
                ad = snap["adaptive"]
                if self._last_adapt_hits is not None:
                    adapt_dhits = ad["hits"] - self._last_adapt_hits
                    if adapt_dhits == 0:
                        adapt_stale = True
                self._last_adapt_hits = ad["hits"]
                tier_txt = f"{ad['tier_name']} [未进decide]" if adapt_stale else ad["tier_name"]
                out6_s = f" out6={ae['out6_flag']}" if ae is not None else ""
                eff_s = ""
                if ad.get("eff_sens") is not None:
                    d_mm = ad.get("dist_mm", 0)
                    d_s = "inf" if d_mm >= 65000 else (f"{d_mm/1000:.2f}m" if d_mm > 0 else "N/A")
                    bs = ad.get("bounce_state", 1 if ad.get("bounce") else 0)
                    b_s = {0: "", 1: "/B", 2: "/COMPAT"}.get(bs, "")
                    eff_s = f" D={d_s}{b_s} R={ad['eff_sens']:+d}"
                meta2 = (
                    f"hits={ad['hits']}{f'(+{adapt_dhits})' if adapt_dhits is not None else ''} "
                    f"bright={ad['bright_cnt']}/{ad['bright_min']} max={ad['amb_max']} sv={ad['live_sv']}{eff_s}{out6_s} | "
                    f"gn100={cam['gn100']} sent={cam['sent_pwr']} ae_err={err_txt}"
                )
            else:
                tier_txt = mi["mode_id"].upper()
                meta2 = (
                    f"PF1 pwr={pf1['pwr']} dmax={pf1['dmax']} fl_max={pf1['fl_max']} clip={clip_txt} | "
                    f"gn100={cam['gn100']} sent={cam['sent_pwr']} ae_err={err_txt}"
                )

        fps_show = shot["fps_peak"] or shot["fps_trig"]
        self.lbl_hero_meta1.configure(
            text=f"第 #{idx} 张 ({shot['time_str']}) · {tier_txt} · 触发 {fps_show}fps · 终点 {shot['done_source']}",
            fg=FG,
        )
        self.lbl_hero_meta2.configure(text=meta2, fg=FG_DIM)

        # Insert into top of history table without triggering duplicate replay log
        self._last_auto_selected_iid = str(idx)
        self.tree_shots.insert(
            "",
            0,
            iid=str(idx),
            values=(idx, shot["time_str"], f"{ms:.1f}", tier_txt, fps_show, pf_txt, err_txt, clip_txt),
        )
        self.tree_shots.selection_set(str(idx))

        # Update summary stats
        vals = [s["latency_ms"] for s in self.shot_history]
        avg_ms = sum(vals) / len(vals)
        self.lbl_shot_stats.configure(
            text=f"已测 {len(vals)} 张 | 平均 {avg_ms:.1f} ms | 最快 {min(vals):.1f} ms | 最慢 {max(vals):.1f} ms"
        )

        # Append rich summary + metering/AE diagnostics + timeline to rolling log
        extra_diag = ""
        detail_lines: list[str] = []
        if snap is not None:
            cam = snap["camera"]
            pf1 = snap["pf1"]
            ae = snap.get("ae")
            ad = snap.get("adaptive")
            lv = snap.get("liveview")
            extra_diag = (
                f" | dmax={pf1['dmax']} gn100={cam['gn100']} calc={cam['calc_pwr']} sent={cam['sent_pwr']} "
                f"sv={pf1['sv']} diag_fps={cam['diag_fps']}"
            )
            detail_lines.append(
                f"  [测光] PF1: amb(avg={pf1['amb_avg']} max={pf1['amb_max']} clip={pf1['amb_clip']}) "
                f"fl(avg={pf1['fl_avg']} max={pf1['fl_max']} clip={pf1['fl_clip']}) dmax={pf1['dmax']} | "
                f"ev={pf1['ev']} av={pf1['av']} tv={pf1['tv']} sv={pf1['sv']}"
            )
            dec_parts: list[str] = []
            if ad is not None:
                dh_s = f"(+{adapt_dhits})" if adapt_dhits is not None else ""
                stale_s = " [STALE/未触发adaptive_decide!]" if adapt_stale else ""
                eff_s = ""
                if ad.get("eff_sens") is not None:
                    d_mm = ad.get("dist_mm", 0)
                    d_s = "inf" if d_mm >= 65000 else (f"{d_mm/1000:.2f}m" if d_mm > 0 else "N/A")
                    bs = ad.get("bounce_state", 1 if ad.get("bounce") else 0)
                    b_s = {0: "DIRECT", 1: "BOUNCE", 2: "NO-RPT/COMPAT"}.get(bs, f"B{bs}")
                    eff_s = (
                        f" av={ad['act_av']} D={d_s}({b_s},Dv={ad.get('dv', 0):+d}) "
                        f"R={ad['eff_sens']:+d} out6_hits={ad['out6_hits']}"
                    )
                dec_parts.append(
                    f"ADAPTIVE: hits={ad['hits']}{dh_s}{stale_s} bright={ad['bright_cnt']}/{ad['bright_min']} "
                    f"amb_max={ad['amb_max']}/{ad['amb_thresh']} live_sv={ad['live_sv']}{eff_s} "
                    f"pf_pwr={ad['pf_pwr']} skip_ae={ad['skip_ae']}"
                )
            if ae is not None:
                fm = ae.get("focus_mm", 0)
                fm_raw = ae.get("focus_mm_raw", fm)
                if not ae.get("focus_valid", fm > 0):
                    fm_s = f"N/A(raw={fm_raw:#x})" if fm_raw != 0 else "N/A"
                else:
                    fm_s = "inf" if fm >= 0x7FFFF000 else f"{fm/1000:.2f}m"
                b24 = ae.get("ext_b24", 0)
                b_live = "UNPOP(0x00)" if b24 == 0 else (f"BOUNCE({b24:#04x})" if ae.get("bounce") else f"DIRECT({b24:#04x})")
                dec_parts.append(
                    f"LIVE_AE: act(av={ae['act_av']} tv={ae['act_tv']} sv={ae['act_sv']}) "
                    f"sl(av={ae['sl_av']} tv={ae['sl_tv']} sv={ae['sl_sv']}) "
                    f"diff(tv={ae['sl_tv']-ae['act_tv']:+d} sv={ae['sl_sv']-ae['act_sv']:+d}) "
                    f"out6={ae['out6_flag']} D={fm_s} head={b_live}"
                )
            if lv is not None:
                dec_parts.append(f"mode=({lv['mode_req']},{lv['mode_act']}) slots={lv['active_slots']}")
            if dec_parts:
                detail_lines.append("  [决策] " + " | ".join(dec_parts))
        self._log(
            f"[实拍 #{idx}] 延迟 = {ms:.1f} ms ({shot['done_source']}) | {tier_txt} | fps={fps_show} | "
            f"pf={pf_txt} | ae_err={err_txt} | clip={clip_txt} | {shot['poll_hz']:.0f}Hz{extra_diag}"
        )
        for dl in detail_lines:
            self._log(dl)
        for tl in shot["timeline"]:
            self._log(tl)

    def _on_shot_select(self, _evt=None):
        sel = self.tree_shots.selection()
        if not sel:
            return
        if sel[0] == getattr(self, "_last_auto_selected_iid", None):
            self._last_auto_selected_iid = None
            return
        idx = int(sel[0])
        shot = next((s for s in self.shot_history if s["idx"] == idx), None)
        if shot is None:
            return
        self._log(f"--- 回看实拍 #{idx} ({shot['time_str']}) 延迟 {shot['latency_ms']:.1f} ms 时间轴 ---")
        for tl in shot["timeline"]:
            self._log(tl)

    def _set_text(self, widget: tk.Text, content: str):
        widget.configure(state="normal")
        widget.delete("1.0", "end")
        widget.insert("1.0", content)
        widget.configure(state="disabled")

    def _load_existing_log(self):
        try:
            if LOG_FILE.exists():
                lines = LOG_FILE.read_text(encoding="utf-8", errors="replace").splitlines()
                self._log_ring.extend(lines[-MAX_LOG_LINES:])
        except Exception:
            pass

    def _flush_log_file(self):
        try:
            LOG_FILE.write_text("\n".join(self._log_ring) + "\n", encoding="utf-8")
        except Exception:
            pass

    def _log(self, msg: str):
        ts = datetime.now().strftime("%H:%M:%S")
        line = f"[{ts}] {msg}"
        self._log_ring.append(line)
        self._flush_log_file()
        self.txt_log.configure(state="normal")
        self.txt_log.insert("end", line + "\n")
        # Keep in-window text widget trimmed to MAX_LOG_LINES too
        cur_lines = int(self.txt_log.index("end-1c").split(".")[0])
        if cur_lines > MAX_LOG_LINES + 20:
            self.txt_log.delete("1.0", f"{cur_lines - MAX_LOG_LINES}.0")
        self.txt_log.see("end")
        self.txt_log.configure(state="disabled")

    def _on_close(self):
        self.cam.stop_probe()
        self.destroy()


def main():
    enable_dpi_awareness()
    app = S5TTLApp()
    app.mainloop()


if __name__ == "__main__":
    main()
