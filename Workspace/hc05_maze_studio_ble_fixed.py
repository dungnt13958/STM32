#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
STM32F411 Micromouse - HC-05 Bluetooth Terminal + Live Map Studio
(Phiên bản khóa cứng mục tiêu: HC-05 [7E:9B:47:3E:D8:CB])
"""

import json
import math
import os
import queue
import re
import socket
import subprocess
import sys
import threading
import time
import tkinter as tk
import traceback
from collections import deque
from datetime import datetime
from tkinter import filedialog, messagebox, simpledialog, ttk

try:
    import serial
    import serial.tools.list_ports
    HAVE_SERIAL = True
except ImportError:
    HAVE_SERIAL = False

try:
    import bluetooth as pybluez  # PyBluez (tuỳ chọn)
    HAVE_PYBLUEZ = hasattr(pybluez, "discover_devices")
except Exception:
    pybluez = None
    HAVE_PYBLUEZ = False

HAVE_NATIVE_BT = hasattr(socket, "AF_BLUETOOTH") and hasattr(socket, "BTPROTO_RFCOMM")

_BASE_DIR = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
CONFIG_FILE = os.path.join(_BASE_DIR, "hc05_studio_config.json")

# ================= KHOA CUNG DIA CHI MAC CUA HC-05 =================
TARGET_HC05_MAC   = "7E:9B:47:3E:D8:CB"
TARGET_HC05_HEX   = "7E9B473ED8CB"  # Chuoi MAC nam trong Hardware ID cua cong COM Outgoing
TARGET_HC05_LABEL = f"HC-05  [{TARGET_HC05_MAC}]"

RETRY_DELAYS      = (1, 2, 3)       # Thu ket noi lai nhanh sau 1 -> 2 -> 3 giay
DEFAULT_PING_SEC  = 3.0             # Ping moi 3 giay khi ranh de giu Windows khong ngat SPP

# ================= CAU HINH HANG SO ME CUNG (KHOP VOI MAZE.C) =================
MAZE_SIZE    = 16
WALL_NORTH   = 0x01
WALL_EAST    = 0x02
WALL_SOUTH   = 0x04
WALL_WEST    = 0x08
CELL_VISITED = 0x80
DIST_INF     = 999

DX = [0, 1, 0, -1]
DY = [1, 0, -1, 0]
WALL_BITS  = [WALL_NORTH, WALL_EAST, WALL_SOUTH, WALL_WEST]
OPP_BITS   = [WALL_SOUTH, WALL_WEST, WALL_NORTH, WALL_EAST]
DIR_NAMES  = ["BẮC (N)", "ĐÔNG (E)", "NAM (S)", "TÂY (W)"]
DIR_ARROWS = ["▲", "▶", "▼", "◀"]

# Bang mau giao dien TokyoNight
COLOR_BG        = "#1a1b26"
COLOR_PANEL     = "#24283b"
COLOR_INPUT     = "#1f2335"
COLOR_CELL_UNV  = "#1f2335"
COLOR_CELL_VIS  = "#1b3236"
COLOR_CELL_GOAL = "#3b3120"
COLOR_GRID      = "#292e42"
COLOR_WALL      = "#f7768e"
COLOR_POST      = "#ff9e64"
COLOR_ROBOT     = "#7aa2f7"
COLOR_PATH      = "#73daca"
COLOR_TEXT      = "#c0caf5"
COLOR_SUBTEXT   = "#565f89"
COLOR_RX        = "#9ece6a"
COLOR_TX        = "#7aa2f7"
COLOR_ERR       = "#f7768e"
COLOR_INFO      = "#e0af68"
COLOR_SIM       = "#bb9af7"
COLOR_BTN       = "#3b4261"

UI_FONT = "Segoe UI"
MONO    = "Consolas"

MODE_BT  = "Bluetooth trực tiếp (RFCOMM / SPP)"
MODE_COM = "Cổng COM Outgoing (pyserial)"

NEWLINE_OPTS = [
    ("Không", b""),
    ("CR  (\\r)", b"\r"),
    ("LF  (\\n)", b"\n"),
    ("CR+LF  (\\r\\n)", b"\r\n"),
]
NEWLINE_MAP = dict(NEWLINE_OPTS)

MACRO_COUNT   = 6
MAX_LOG_LINES = 1500
EOL_RE = re.compile(rb"[\r\n]")


# =============================================================================
# TANG TRUYEN THONG: KHOA CUNG RFCOMM & SERIAL CHO 7E:9B:47:3E:D8:CB
# =============================================================================
class BtRfcommTransport:
    """Ket noi truc tiep toi HC-05 [7E:9B:47:3E:D8:CB] qua RFCOMM."""

    def __init__(self, mac=TARGET_HC05_MAC, channel=1):
        self.mac = mac
        self.channel = channel
        self.sock = None
        self._wlock = threading.Lock()

    def open(self):
        if HAVE_NATIVE_BT:
            s = socket.socket(socket.AF_BLUETOOTH, socket.SOCK_STREAM, socket.BTPROTO_RFCOMM)
        elif HAVE_PYBLUEZ:
            s = pybluez.BluetoothSocket(pybluez.RFCOMM)
        else:
            raise RuntimeError(
                "Python này không có socket Bluetooth (AF_BLUETOOTH) và chưa cài PyBluez. "
                "Hãy chuyển sang chế độ 'Cổng COM Outgoing'.")
        try:
            try:
                s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
            except Exception:
                pass
            s.settimeout(5.0)  # Tránh treo lâu khi HC-05 đang tắt hoặc reset
            s.connect((self.mac, self.channel))
            s.settimeout(0.2)  # Sau khi nối: recv không treo vô hạn
        except Exception:
            try:
                s.close()
            except Exception:
                pass
            raise
        self.sock = s

    def read(self):
        s = self.sock
        if s is None:
            raise ConnectionError("Socket đã đóng")
        try:
            data = s.recv(1024)
        except socket.timeout as e:
            if getattr(e, "errno", None) is None:
                return b""
            raise
        except Exception as e:
            if "timed out" in str(e).lower():
                return b""
            raise
        if not data:
            raise ConnectionError("HC-05 đã đóng kết nối")
        return data

    def write(self, data):
        s = self.sock
        if s is None:
            raise ConnectionError("Chưa kết nối")
        with self._wlock:
            s.sendall(data)

    def close(self):
        s, self.sock = self.sock, None
        if s is not None:
            try:
                s.close()
            except Exception:
                pass


class SerialTransport:
    """Cổng COM ảo Outgoing của riêng HC-05 [7E:9B:47:3E:D8:CB]."""

    def __init__(self, port, baud):
        self.port = port
        self.baud = baud
        self.ser = None
        self._wlock = threading.Lock()

    def open(self):
        if not HAVE_SERIAL:
            raise RuntimeError("Chưa cài pyserial: pip install pyserial")
        self.ser = serial.Serial(
            self.port,
            self.baud,
            timeout=0.1,
            write_timeout=2.0,
        )

    def read(self):
        ser = self.ser
        if ser is None or not ser.is_open:
            raise ConnectionError("Cổng đã đóng")
        return ser.read(ser.in_waiting or 1)

    def write(self, data):
        ser = self.ser
        if ser is None or not ser.is_open:
            raise ConnectionError("Chưa kết nối")
        with self._wlock:
            ser.write(data)
            ser.flush()

    def close(self):
        ser, self.ser = self.ser, None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass


def find_target_hc05_com_ports():
    """Chỉ tìm đúng cổng COM Outgoing gắn với địa chỉ MAC 7E:9B:47:3E:D8:CB."""
    if not HAVE_SERIAL:
        return []
    matched = []
    for p in serial.tools.list_ports.comports():
        hw = (p.hwid or "").upper()
        if TARGET_HC05_HEX in hw:
            label = f"{p.device} - {TARGET_HC05_LABEL}"
            matched.append((label, p.device))
    return matched


def explain_error(e):
    s = str(e).lower()
    code = getattr(e, "winerror", None) or getattr(e, "errno", None)
    if code in (10061, 111) or "refused" in s:
        return "Gợi ý: Kiểm tra kênh RFCOMM = 1 và đảm bảo không có phần mềm/điện thoại nào khác đang nối vào HC-05."
    return (
        f"Gợi ý: Đảm bảo {TARGET_HC05_LABEL} đang được cấp đủ nguồn 5V, đã ghép đôi với Windows "
        f"(PIN 1234 hoặc 0000) và không bị thiết bị khác chiếm kết nối."
    )


def unescape(s):
    return s.replace("\\r", "\r").replace("\\n", "\n").replace("\\t", "\t")


# =============================================================================
# UNG DUNG CHINH
# =============================================================================
class HC05MazeStudio:
    def __init__(self, root):
        self.root = root
        self.root.title(f"STM32F411 Micromouse - Locked to {TARGET_HC05_LABEL}")
        self.root.configure(bg=COLOR_BG)
        self.root.resizable(False, False)

        self.cfg = self._load_config()

        # Trang thai ban do & robot
        self.walls = [[0 for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)]
        self.dists = [[DIST_INF for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)]
        self.rx = 0
        self.ry = 0
        self.rdir = 0
        self.norm_l = 0.0
        self.norm_r = 0.0
        self.t_ms = 0
        self.enc_l = 0
        self.enc_r = 0
        self.angle_deg = 0.0
        self.target_mode = "GOAL"

        # Trang thai ket noi (Khoa cung vao TARGET_HC05_MAC)
        self.transport = None
        self.is_connected = False
        self.is_busy = False
        self.stop_evt = threading.Event()
        self._auto_reconnect = True
        self._auto_find = True
        self._keepalive = True
        self.cfg.setdefault("keepalive_byte", "?")
        self.cfg.setdefault("keepalive_sec", DEFAULT_PING_SEC)
        self._keepalive_bytes = unescape(str(self.cfg["keepalive_byte"])).encode("utf-8") or b"?"
        try:
            self._keepalive_sec = max(2.0, min(5.0, float(self.cfg["keepalive_sec"])))
        except (TypeError, ValueError):
            self._keepalive_sec = DEFAULT_PING_SEC

        self._prefer = TARGET_HC05_MAC
        self._ping_hide_until = 0.0
        self.evq = queue.Queue()
        self.dev_map = {TARGET_HC05_LABEL: TARGET_HC05_MAC}
        self._scanning = False
        self.demo_running = False
        self.packet_count = 0

        # Bo dem nhan / giao dien
        self.rx_buf = bytearray()
        self.rx_last = 0.0
        self.map_dirty = False
        self.tele_dirty = False
        self._last_draw = 0.0
        self._last_tele = 0.0
        self._scroll_pending = False
        self.history = []
        self.hist_idx = 0

        saved = self.cfg.get("macros")
        self.macros = []
        for i in range(MACRO_COUNT):
            m = saved[i] if isinstance(saved, list) and i < len(saved) and isinstance(saved[i], dict) else {}
            self.macros.append({"name": str(m.get("name", "")), "value": str(m.get("value", ""))})

        self._build_ui()
        self.reset_maze_border()
        self.on_mode_change(initial=True)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(25, self._pump)
        if self.auto_start_var.get():
            self.root.after(400, self._auto_start_connect)

    # =========================================================================
    # CAU HINH LUU TRU
    # =========================================================================
    def _load_config(self):
        try:
            with open(CONFIG_FILE, "r", encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def _save_config(self):
        try:
            self.cfg.update(
                mode=self.mode_var.get(),
                device_bt=TARGET_HC05_MAC,
                channel=self.chan_var.get(),
                baud=self.baud_var.get(),
                auto_reconnect=self._auto_reconnect,
                auto_find=self._auto_find,
                auto_start=self.auto_start_var.get(),
                keepalive=self._keepalive,
                keepalive_sec=self._keepalive_sec,
                newline=self.newline_var.get(),
                view=self.view_mode.get(),
                macros=self.macros,
                hide_stream=self.hide_stream.get(),
                timestamp=self.show_ts.get(),
                echo=self.local_echo.get(),
            )
            with open(CONFIG_FILE, "w", encoding="utf-8") as f:
                json.dump(self.cfg, f, ensure_ascii=False, indent=2)
        except Exception:
            pass

    # =========================================================================
    # 1. XAY DUNG GIAO DIEN
    # =========================================================================
    def _setup_style(self):
        style = ttk.Style()
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.configure("TNotebook", background=COLOR_PANEL, borderwidth=0)
        style.configure("TNotebook.Tab", background=COLOR_BTN, foreground=COLOR_TEXT,
                        padding=(10, 4), font=(UI_FONT, 9, "bold"), borderwidth=0)
        style.map("TNotebook.Tab",
                  background=[("selected", "#7aa2f7")], foreground=[("selected", "#15161e")])
        style.configure("TCombobox", fieldbackground=COLOR_INPUT, background=COLOR_BTN,
                        foreground=COLOR_TEXT, arrowcolor=COLOR_TEXT, bordercolor=COLOR_GRID)
        style.map("TCombobox",
                  fieldbackground=[("readonly", COLOR_INPUT), ("disabled", COLOR_PANEL)],
                  foreground=[("readonly", COLOR_TEXT), ("disabled", COLOR_SUBTEXT)],
                  selectbackground=[("readonly", COLOR_INPUT)],
                  selectforeground=[("readonly", COLOR_TEXT)])
        style.configure("Vertical.TScrollbar", background=COLOR_BTN, troughcolor=COLOR_BG,
                        bordercolor=COLOR_BG, arrowcolor=COLOR_TEXT)
        self.root.option_add("*TCombobox*Listbox.background", COLOR_INPUT)
        self.root.option_add("*TCombobox*Listbox.foreground", COLOR_TEXT)
        self.root.option_add("*TCombobox*Listbox.selectBackground", "#7aa2f7")
        self.root.option_add("*TCombobox*Listbox.selectForeground", "#15161e")

    def _section(self, parent, text, pady=(0, 3)):
        tk.Label(parent, text=text, bg=COLOR_PANEL, fg="#7dcfff",
                 font=(UI_FONT, 9, "bold")).pack(anchor="w", pady=pady)

    def _chk(self, parent, text, var, command=None):
        return tk.Checkbutton(parent, text=text, variable=var, command=command,
                              bg=COLOR_PANEL, fg=COLOR_TEXT, selectcolor=COLOR_INPUT,
                              activebackground=COLOR_PANEL, activeforeground=COLOR_TEXT,
                              font=(UI_FONT, 8), bd=0, highlightthickness=0)

    def _build_ui(self):
        self._setup_style()
        main_frame = tk.Frame(self.root, bg=COLOR_BG, padx=10, pady=10)
        main_frame.pack(fill=tk.BOTH, expand=True)

        # --- COT TRAI: BAN DO ME CUNG 16x16 ---
        self.cell_px = 36
        self.margin_px = 26
        canvas_w = MAZE_SIZE * self.cell_px + 2 * self.margin_px
        self.canvas = tk.Canvas(
            main_frame, width=canvas_w, height=canvas_w,
            bg=COLOR_BG, highlightthickness=1, highlightbackground=COLOR_GRID
        )
        self.canvas.grid(row=0, column=0, padx=(0, 12), sticky="ns")
        self.canvas.bind("<Button-1>", self.on_canvas_click)

        # --- COT PHAI: KET NOI + TERMINAL + ROBOT ---
        side = tk.Frame(main_frame, bg=COLOR_PANEL, width=440, height=canvas_w + 2, padx=10, pady=8)
        side.grid(row=0, column=1, sticky="ns")
        side.pack_propagate(False)

        self._build_connection_panel(side)
        self._build_quick_commands(side)

        nb = ttk.Notebook(side)
        nb.pack(fill=tk.BOTH, expand=True, pady=(8, 0))
        tab_term = tk.Frame(nb, bg=COLOR_PANEL, padx=6, pady=6)
        tab_robot = tk.Frame(nb, bg=COLOR_PANEL, padx=8, pady=6)
        nb.add(tab_term, text="📟 Terminal")
        nb.add(tab_robot, text="🤖 Robot & Bản đồ")
        self._build_terminal_tab(tab_term)
        self._build_robot_tab(tab_robot)

    def _build_connection_panel(self, parent):
        self._section(parent, f"KẾT NỐI CỐ ĐỊNH: {TARGET_HC05_LABEL}")

        default_mode = MODE_BT if (HAVE_NATIVE_BT or HAVE_PYBLUEZ) else MODE_COM
        saved_mode = self.cfg.get("mode")
        if saved_mode not in (MODE_BT, MODE_COM):
            saved_mode = default_mode

        g = tk.Frame(parent, bg=COLOR_PANEL)
        g.pack(fill=tk.X)
        g.columnconfigure(1, weight=1)

        tk.Label(g, text="Kiểu:", bg=COLOR_PANEL, fg=COLOR_TEXT, font=(UI_FONT, 9)).grid(row=0, column=0, sticky="w")
        self.mode_var = tk.StringVar(value=saved_mode)
        self.mode_cb = ttk.Combobox(g, textvariable=self.mode_var, values=[MODE_BT, MODE_COM], state="readonly")
        self.mode_cb.grid(row=0, column=1, columnspan=3, sticky="ew", padx=4, pady=2)
        self.mode_cb.bind("<<ComboboxSelected>>", lambda e: self.on_mode_change())

        tk.Label(g, text="Thiết bị:", bg=COLOR_PANEL, fg=COLOR_TEXT, font=(UI_FONT, 9)).grid(row=1, column=0, sticky="w")
        self.dev_var = tk.StringVar(value=TARGET_HC05_LABEL)
        self.dev_cb = ttk.Combobox(g, textvariable=self.dev_var, state="readonly")
        self.dev_cb.grid(row=1, column=1, sticky="ew", padx=4, pady=2)
        self.btn_scan = tk.Button(g, text="🔍 Làm mới", bg=COLOR_BTN, fg=COLOR_TEXT, relief="flat",
                                  font=(UI_FONT, 8), command=self.scan_devices)
        self.btn_scan.grid(row=1, column=2, padx=1)
        self.btn_pair = tk.Button(g, text="⚙", bg=COLOR_BTN, fg=COLOR_TEXT, relief="flat",
                                  font=(UI_FONT, 8), command=self.open_bt_settings)
        self.btn_pair.grid(row=1, column=3, padx=1)

        o = tk.Frame(parent, bg=COLOR_PANEL)
        o.pack(fill=tk.X, pady=(2, 0))
        tk.Label(o, text="Kênh:", bg=COLOR_PANEL, fg=COLOR_TEXT, font=(UI_FONT, 9)).pack(side=tk.LEFT)
        self.chan_var = tk.StringVar(value=str(self.cfg.get("channel", "1")))
        self.chan_sp = tk.Spinbox(o, from_=1, to=30, width=3, textvariable=self.chan_var,
                                  bg=COLOR_INPUT, fg=COLOR_TEXT, buttonbackground=COLOR_BTN,
                                  insertbackground=COLOR_TEXT, relief="flat",
                                  disabledbackground=COLOR_PANEL, disabledforeground=COLOR_SUBTEXT)
        self.chan_sp.pack(side=tk.LEFT, padx=(3, 10))
        tk.Label(o, text="Baud:", bg=COLOR_PANEL, fg=COLOR_TEXT, font=(UI_FONT, 9)).pack(side=tk.LEFT)
        self.baud_var = tk.StringVar(value=str(self.cfg.get("baud", "9600")))
        self.baud_cb = ttk.Combobox(o, textvariable=self.baud_var, width=7,
                                    values=["9600", "38400", "57600", "115200"])
        self.baud_cb.pack(side=tk.LEFT, padx=(3, 10))
        self.auto_var = tk.BooleanVar(value=True)
        self._chk(o, "Tự nối lại", self.auto_var,
                  command=lambda: setattr(self, "_auto_reconnect", self.auto_var.get())).pack(side=tk.LEFT)

        o2 = tk.Frame(parent, bg=COLOR_PANEL)
        o2.pack(fill=tk.X)
        self.auto_find_var = tk.BooleanVar(value=True)
        self._chk(o2, "Khóa 7E:9B:47:3E:D8:CB", self.auto_find_var,
                  command=lambda: setattr(self, "_auto_find", self.auto_find_var.get())).pack(side=tk.LEFT)
        self.auto_start_var = tk.BooleanVar(value=bool(self.cfg.get("auto_start", True)))
        self._chk(o2, "Tự nối khi mở", self.auto_start_var).pack(side=tk.LEFT, padx=(6, 0))
        self.keepalive_var = tk.BooleanVar(value=True)
        self._chk(o2, "Ping giữ nối (3s)", self.keepalive_var,
                  command=lambda: setattr(self, "_keepalive", self.keepalive_var.get())).pack(side=tk.LEFT, padx=(6, 0))

        self.btn_connect = tk.Button(
            parent, text="KẾT NỐI", bg="#9ece6a", fg="#15161e",
            font=(UI_FONT, 9, "bold"), relief="flat", pady=3, command=self.toggle_connection)
        self.btn_connect.pack(fill=tk.X, pady=(6, 2))

        self.lbl_status = tk.Label(parent, text="● Chưa kết nối", bg=COLOR_PANEL, fg=COLOR_SUBTEXT,
                                   font=(UI_FONT, 9), anchor="w")
        self.lbl_status.pack(fill=tk.X)

    def _build_quick_commands(self, parent):
        self._section(parent, "LỆNH NHANH XUỐNG ROBOT (bt_hc05.c)", pady=(6, 3))
        row = tk.Frame(parent, bg=COLOR_PANEL)
        row.pack(fill=tk.X)
        cmds = [
            ("▶ Chạy", "S", "#9ece6a", "#15161e"),
            ("🔄 Sync", "D", "#7aa2f7", "#15161e"),
            ("🗑 Xóa", "R", "#f7768e", "#15161e"),
            ("📡 Stream", "1", COLOR_BTN, COLOR_TEXT),
            ("⏹ Dừng", "0", COLOR_BTN, COLOR_TEXT),
            ("📍 Hỏi", "?", COLOR_BTN, COLOR_TEXT),
        ]
        for i, (txt, ch, bg, fg) in enumerate(cmds):
            row.columnconfigure(i, weight=1, uniform="q")
            tk.Button(row, text=f"{txt}\n'{ch}'", bg=bg, fg=fg, font=(UI_FONT, 8, "bold"),
                      relief="flat", pady=1,
                      command=lambda c=ch: self.send_bt_cmd(c)).grid(row=0, column=i, padx=1, sticky="ew")

    def _build_terminal_tab(self, parent):
        mg = tk.Frame(parent, bg=COLOR_PANEL)
        mg.pack(side=tk.BOTTOM, fill=tk.X)
        self.macro_btns = []
        for i in range(MACRO_COUNT):
            mg.columnconfigure(i % 3, weight=1, uniform="m")
            b = tk.Button(mg, text="", bg=COLOR_BTN, fg=COLOR_TEXT, font=(UI_FONT, 8),
                          relief="flat", pady=1, command=lambda i=i: self.on_macro(i))
            b.grid(row=i // 3, column=i % 3, padx=2, pady=1, sticky="ew")
            b.bind("<Button-3>", lambda e, i=i: self.edit_macro(i))
            b.bind("<Button-2>", lambda e, i=i: self.edit_macro(i))
            self.macro_btns.append(b)
            self._refresh_macro_caption(i)
        tk.Label(parent, text="Macro (chuột phải để sửa nút):", bg=COLOR_PANEL, fg=COLOR_SUBTEXT,
                 font=(UI_FONT, 8)).pack(side=tk.BOTTOM, anchor="w", pady=(4, 0))

        ir = tk.Frame(parent, bg=COLOR_PANEL)
        ir.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        self.input_var = tk.StringVar()
        self.input_entry = tk.Entry(ir, textvariable=self.input_var, bg=COLOR_INPUT, fg=COLOR_TEXT,
                                    insertbackground=COLOR_TEXT, relief="flat", font=(MONO, 10))
        self.input_entry.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=3)
        self.input_entry.bind("<Return>", self.send_from_entry)
        self.input_entry.bind("<Up>", lambda e: self._history_step(-1))
        self.input_entry.bind("<Down>", lambda e: self._history_step(+1))
        self.hex_send = tk.BooleanVar(value=False)
        self._chk(ir, "HEX", self.hex_send).pack(side=tk.LEFT, padx=2)
        tk.Button(ir, text="Gửi ➤", bg="#7aa2f7", fg="#15161e", font=(UI_FONT, 8, "bold"),
                  relief="flat", command=self.send_from_entry).pack(side=tk.LEFT, padx=(2, 0))

        r2 = tk.Frame(parent, bg=COLOR_PANEL)
        r2.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        self.show_ts = tk.BooleanVar(value=bool(self.cfg.get("timestamp", True)))
        self.local_echo = tk.BooleanVar(value=bool(self.cfg.get("echo", True)))
        self.autoscroll = tk.BooleanVar(value=True)
        self.hide_stream = tk.BooleanVar(value=bool(self.cfg.get("hide_stream", True)))
        self._chk(r2, "Giờ", self.show_ts).pack(side=tk.LEFT)
        self._chk(r2, "Echo", self.local_echo).pack(side=tk.LEFT)
        self._chk(r2, "Cuộn", self.autoscroll).pack(side=tk.LEFT)
        self._chk(r2, "Ẩn stream 5ms", self.hide_stream).pack(side=tk.LEFT)

        r1 = tk.Frame(parent, bg=COLOR_PANEL)
        r1.pack(side=tk.BOTTOM, fill=tk.X, pady=(4, 0))
        tk.Label(r1, text="Xuống dòng:", bg=COLOR_PANEL, fg=COLOR_TEXT, font=(UI_FONT, 8)).pack(side=tk.LEFT)
        nl_keys = [k for k, _ in NEWLINE_OPTS]
        nl_saved = self.cfg.get("newline")
        self.newline_var = tk.StringVar(value=nl_saved if nl_saved in nl_keys else nl_keys[0])
        ttk.Combobox(r1, textvariable=self.newline_var, values=nl_keys, state="readonly",
                     width=12).pack(side=tk.LEFT, padx=(3, 8))
        tk.Label(r1, text="Hiển thị:", bg=COLOR_PANEL, fg=COLOR_TEXT, font=(UI_FONT, 8)).pack(side=tk.LEFT)
        view_saved = self.cfg.get("view")
        self.view_mode = tk.StringVar(value=view_saved if view_saved in ("ASCII", "HEX") else "ASCII")
        ttk.Combobox(r1, textvariable=self.view_mode, values=["ASCII", "HEX"], state="readonly",
                     width=6).pack(side=tk.LEFT, padx=(3, 8))
        tk.Button(r1, text="💾", bg=COLOR_BTN, fg=COLOR_TEXT, relief="flat", font=(UI_FONT, 8),
                  command=self.save_log).pack(side=tk.RIGHT, padx=1)
        tk.Button(r1, text="🧹 Xóa", bg=COLOR_BTN, fg=COLOR_TEXT, relief="flat", font=(UI_FONT, 8),
                  command=self.clear_log).pack(side=tk.RIGHT, padx=1)

        lf = tk.Frame(parent, bg=COLOR_PANEL)
        lf.pack(side=tk.TOP, fill=tk.BOTH, expand=True)
        self.log_box = tk.Text(lf, height=8, bg="#16161e", fg=COLOR_RX, font=(MONO, 9), relief="flat",
                               wrap="word", state="disabled")
        sb = ttk.Scrollbar(lf, orient="vertical", command=self.log_box.yview)
        self.log_box.configure(yscrollcommand=sb.set)
        sb.pack(side=tk.RIGHT, fill=tk.Y)
        self.log_box.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.log_box.tag_configure("rx", foreground=COLOR_RX)
        self.log_box.tag_configure("tx", foreground=COLOR_TX)
        self.log_box.tag_configure("info", foreground=COLOR_INFO)
        self.log_box.tag_configure("err", foreground=COLOR_ERR)
        self.log_box.tag_configure("sim", foreground=COLOR_SIM)
        self.log_box.tag_configure("ts", foreground=COLOR_SUBTEXT)

    def _build_robot_tab(self, parent):
        self._section(parent, "TRẠNG THÁI ROBOT (LIVE)", pady=(0, 2))
        mk = lambda text, fg, bold=False, size=9: tk.Label(
            parent, text=text, bg=COLOR_PANEL, fg=fg, font=(MONO, size, "bold" if bold else "normal"))

        self.lbl_pos = mk("Tọa độ (X, Y) : (0, 0)", COLOR_TEXT)
        self.lbl_pos.pack(anchor="w")
        self.lbl_dir = mk("Hướng mũi     : BẮC (N) ▲", COLOR_TEXT)
        self.lbl_dir.pack(anchor="w")
        self.lbl_dist = mk("Bước tới đích : 14 ô", "#e0af68", bold=True)
        self.lbl_dist.pack(anchor="w")
        self.lbl_ir = mk("IR (Trái/Phải): 0.0 / 0.0", "#bb9af7")
        self.lbl_ir.pack(anchor="w")
        self.lbl_enc = mk("Enc (L / R)   : 0 / 0", "#73daca")
        self.lbl_enc.pack(anchor="w")
        self.lbl_imu = mk("Góc IMU / t   : 0.00° @ 0 ms", "#73daca")
        self.lbl_imu.pack(anchor="w")
        self.lbl_pkt = mk("Gói tin nhận  : 0", COLOR_SUBTEXT, size=8)
        self.lbl_pkt.pack(anchor="w", pady=(0, 8))

        self._section(parent, "CÔNG CỤ BẢN ĐỒ TRÊN PC", pady=(2, 4))
        self.btn_target = tk.Button(
            parent, text="Mục tiêu FloodFill: VÙNG ĐÍCH (7,7)", bg=COLOR_BTN, fg=COLOR_TEXT,
            font=(UI_FONT, 8), relief="flat", pady=3, command=self.toggle_target_mode)
        self.btn_target.pack(fill=tk.X, pady=2)

        tk.Button(
            parent, text="📋 Xuất Code C (PRESET_ASCII_MAP)", bg="#7aa2f7", fg="#15161e",
            font=(UI_FONT, 8, "bold"), relief="flat", pady=4, command=self.export_ascii_c_code
        ).pack(fill=tk.X, pady=2)

        sub = tk.Frame(parent, bg=COLOR_PANEL)
        sub.pack(fill=tk.X, pady=2)
        sub.columnconfigure(0, weight=1)
        sub.columnconfigure(1, weight=1)
        self.btn_demo = tk.Button(
            sub, text="Chạy Thử (Demo)", bg="#e0af68", fg="#15161e",
            font=(UI_FONT, 8, "bold"), relief="flat", pady=3, command=self.toggle_demo_mode)
        self.btn_demo.grid(row=0, column=0, padx=(0, 2), sticky="ew")
        tk.Button(
            sub, text="Xóa Map Trên PC", bg="#f7768e", fg="#15161e",
            font=(UI_FONT, 8, "bold"), relief="flat", pady=3, command=self.reset_maze_border
        ).grid(row=0, column=1, padx=(2, 0), sticky="ew")

        tk.Label(parent, text="Mẹo: bấm vào cạnh ô trên bản đồ để thêm / xóa tường thủ công.",
                 bg=COLOR_PANEL, fg=COLOR_SUBTEXT, font=(UI_FONT, 8), wraplength=380,
                 justify="left").pack(anchor="w", pady=(10, 0))

    # =========================================================================
    # 2. THUAT TOAN FLOODFILL & DONG BO TUONG TREN PC
    # =========================================================================
    def reset_maze_border(self):
        self.walls = [[0 for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)]
        for i in range(MAZE_SIZE):
            self.walls[i][MAZE_SIZE - 1] |= WALL_NORTH
            self.walls[MAZE_SIZE - 1][i] |= WALL_EAST
            self.walls[i][0]             |= WALL_SOUTH
            self.walls[0][i]             |= WALL_WEST

        self.sync_wall_bits(0, 0, WALL_WEST | WALL_SOUTH | WALL_EAST | CELL_VISITED)
        self.rx, self.ry, self.rdir = 0, 0, 0
        self.recompute_floodfill()
        self.draw_maze()

    def sync_wall_bits(self, x, y, w_mask):
        if not (0 <= x < MAZE_SIZE and 0 <= y < MAZE_SIZE):
            return
        self.walls[x][y] |= w_mask
        for d in range(4):
            if w_mask & WALL_BITS[d]:
                nx, ny = x + DX[d], y + DY[d]
                if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                    self.walls[nx][ny] |= OPP_BITS[d]

    def recompute_floodfill(self):
        self.dists = [[DIST_INF for _ in range(MAZE_SIZE)] for _ in range(MAZE_SIZE)]
        q = deque()

        if self.target_mode == "GOAL":
            for gx in (7, 8):
                for gy in (7, 8):
                    self.dists[gx][gy] = 0
                    q.append((gx, gy))
        else:
            self.dists[0][0] = 0
            q.append((0, 0))

        while q:
            cx, cy = q.popleft()
            cd = self.dists[cx][cy]
            for d in range(4):
                if (self.walls[cx][cy] & WALL_BITS[d]) == 0:
                    nx, ny = cx + DX[d], cy + DY[d]
                    if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                        if self.dists[nx][ny] == DIST_INF:
                            self.dists[nx][ny] = cd + 1
                            q.append((nx, ny))

    def get_shortest_path_from_robot(self):
        path = [(self.rx, self.ry)]
        cx, cy, cdir = self.rx, self.ry, self.rdir
        visited_guard = set()

        while 0 < self.dists[cx][cy] < DIST_INF:
            if (cx, cy) in visited_guard:
                break
            visited_guard.add((cx, cy))

            order = [cdir, (cdir + 1) % 4, (cdir + 3) % 4, (cdir + 2) % 4]
            best_next = None
            min_d = self.dists[cx][cy]

            for d in order:
                if (self.walls[cx][cy] & WALL_BITS[d]) == 0:
                    nx, ny = cx + DX[d], cy + DY[d]
                    if 0 <= nx < MAZE_SIZE and 0 <= ny < MAZE_SIZE:
                        if self.dists[nx][ny] < min_d:
                            min_d = self.dists[nx][ny]
                            best_next = (nx, ny, d)

            if best_next is None:
                break
            cx, cy, cdir = best_next
            path.append((cx, cy))

        return path

    # =========================================================================
    # 3. VE DO HOA ME CUNG & ROBOT
    # =========================================================================
    def cell_to_screen(self, x, y):
        sx = self.margin_px + x * self.cell_px
        sy = self.margin_px + (MAZE_SIZE - 1 - y) * self.cell_px
        return sx, sy

    def draw_maze(self):
        self.canvas.delete("all")
        cp = self.cell_px

        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                sx, sy = self.cell_to_screen(x, y)
                w = self.walls[x][y]

                bg = COLOR_CELL_UNV
                if 7 <= x <= 8 and 7 <= y <= 8:
                    bg = COLOR_CELL_GOAL
                elif w & CELL_VISITED:
                    bg = COLOR_CELL_VIS

                self.canvas.create_rectangle(sx, sy, sx + cp, sy + cp, fill=bg, outline=COLOR_GRID)

                d = self.dists[x][y]
                if d < DIST_INF:
                    txt_color = "#e0af68" if (7 <= x <= 8 and 7 <= y <= 8) else COLOR_SUBTEXT
                    if w & CELL_VISITED:
                        txt_color = COLOR_TEXT
                    self.canvas.create_text(sx + cp / 2, sy + cp / 2, text=str(d),
                                            fill=txt_color, font=(MONO, 8))

        for i in range(MAZE_SIZE):
            sx, _ = self.cell_to_screen(i, 0)
            _, sy = self.cell_to_screen(0, i)
            self.canvas.create_text(sx + cp / 2, self.margin_px / 2,
                                    text=str(i), fill=COLOR_SUBTEXT, font=(MONO, 8))
            self.canvas.create_text(self.margin_px / 2, sy + cp / 2,
                                    text=str(i), fill=COLOR_SUBTEXT, font=(MONO, 8))

        opt_path = self.get_shortest_path_from_robot()
        if len(opt_path) >= 2:
            pts = []
            for px, py in opt_path:
                sx, sy = self.cell_to_screen(px, py)
                pts.extend([sx + cp / 2, sy + cp / 2])
            self.canvas.create_line(*pts, fill=COLOR_PATH, width=2, dash=(4, 3))

        for x in range(MAZE_SIZE):
            for y in range(MAZE_SIZE):
                sx, sy = self.cell_to_screen(x, y)
                w = self.walls[x][y]
                if w & WALL_NORTH:
                    self.canvas.create_line(sx, sy, sx + cp, sy, fill=COLOR_WALL, width=3)
                if w & WALL_SOUTH:
                    self.canvas.create_line(sx, sy + cp, sx + cp, sy + cp, fill=COLOR_WALL, width=3)
                if w & WALL_EAST:
                    self.canvas.create_line(sx + cp, sy, sx + cp, sy + cp, fill=COLOR_WALL, width=3)
                if w & WALL_WEST:
                    self.canvas.create_line(sx, sy, sx, sy + cp, fill=COLOR_WALL, width=3)

        for x in range(MAZE_SIZE + 1):
            for y in range(MAZE_SIZE + 1):
                px = self.margin_px + x * cp
                py = self.margin_px + y * cp
                self.canvas.create_rectangle(px - 2, py - 2, px + 2, py + 2, fill=COLOR_POST, outline="")

        rx_s, ry_s = self.cell_to_screen(self.rx, self.ry)
        pad = 5
        self.canvas.create_oval(rx_s + pad, ry_s + pad, rx_s + cp - pad, ry_s + cp - pad,
                                fill=COLOR_ROBOT, outline="#ffffff", width=2)
        self.canvas.create_text(rx_s + cp / 2, ry_s + cp / 2, text=DIR_ARROWS[self.rdir & 3],
                                fill="#15161e", font=(UI_FONT, 10, "bold"))

        self.update_status_labels()

    def update_status_labels(self):
        self.lbl_pos.config(text=f"Tọa độ (X, Y) : ({self.rx}, {self.ry})")
        self.lbl_dir.config(text=f"Hướng mũi     : {DIR_NAMES[self.rdir & 3]} {DIR_ARROWS[self.rdir & 3]}")
        cur_d = self.dists[self.rx][self.ry]
        self.lbl_dist.config(text=f"Bước tới đích : {cur_d if cur_d < DIST_INF else '---'} ô")
        self.lbl_ir.config(text=f"IR (Trái/Phải): {self.norm_l:.1f} / {self.norm_r:.1f}")
        self.lbl_enc.config(text=f"Enc (L / R)   : {self.enc_l} / {self.enc_r}")
        self.lbl_imu.config(text=f"Góc IMU / t   : {self.angle_deg:.2f}° @ {self.t_ms} ms")
        self.lbl_pkt.config(text=f"Gói tin nhận  : {self.packet_count}")

    # =========================================================================
    # 4. KET NOI BLUETOOTH / SERIAL (CHI BAT DUY NHAT 7E:9B:47:3E:D8:CB)
    # =========================================================================
    def on_mode_change(self, initial=False):
        mode = self.mode_var.get()
        is_bt = mode == MODE_BT
        self.chan_sp.config(state="normal" if is_bt else "disabled")
        self.baud_cb.config(state="normal" if mode == MODE_COM else "disabled")
        self.scan_devices()

    def _resolve_target(self):
        text = self.dev_var.get().strip()
        if text in self.dev_map:
            return self.dev_map[text]
        if self.mode_var.get():