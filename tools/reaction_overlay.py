#!/usr/bin/env python3
"""
Reaction-Overlay — zeigt Live-Reaktion der Drohne auf Störungen.

Großes Tkinter-Fenster mit:
  - 3 Zahlen-Displays: Loop-Frequenz, Max-Tilt, Recovery-Time
  - Rolling-Plot (1s): pitch° / roll° + Slap-Events
  - Rolling-Plot: 4 Motor-Deltas (± vom Hover-Baseline)

Quellen (via TCP vom Kernel-UART):
  MOTOR:m0,m1,m2,m3      — aktuelle Motoren (rad/s)
  DBG:err0,err1,err2,err3,out0,out1,out2,out3,m0,m1,m2,m3
                         — Fehler, PID-Output, Motor-Float
  MODE:...               — Flight-Mode
  FREQ:hz                — gemessene Loop-Frequenz

Slap-Detektion intern: Tilt-Spike > 2° markiert Event-Start, Recovery gemessen
bis |tilt| < 0.5°.

Aufruf:
  python3 tools/reaction_overlay.py --tcp localhost:5557
"""

import argparse
import math
import re
import socket
import threading
import time
import tkinter as tk
from collections import deque

# ─── Konstanten ──────────────────────────────────────────────────────────────

PLOT_WINDOW_S = 2.0           # Sichtbare Zeitspanne im Rolling-Plot
UPDATE_HZ     = 30
HOVER_BASE    = 656.0

# Slap-Detektion
TILT_TRIGGER_DEG   = 2.0      # Spike > 2° → Event
TILT_RECOVERED_DEG = 0.5      # Zurück unter 0.5° → erholt

# Farben (dunkles Theme, video-tauglich)
BG       = "#0f1117"
BG_CARD  = "#181b24"
FG_DIM   = "#889"
FG       = "#e4e8ef"
FG_HI    = "#8ec6ff"
PITCH_C  = "#ff8c5a"   # orange
ROLL_C   = "#5ad0ff"   # cyan
MOTOR_C  = ["#ff5555", "#50c878", "#5ab8ff", "#ffd34d"]  # FR, FL, RL, RR
SLAP_C   = "#ff4060"
GRID_C   = "#232838"


# ─── Telemetrie-Reader ───────────────────────────────────────────────────────

class Telemetry:
    """Liest vom Kernel-UART (TCP) und aktualisiert atomare Samples."""

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self._lock = threading.Lock()
        self.pitch_deg = 0.0
        self.roll_deg  = 0.0
        self.motors    = [HOVER_BASE]*4
        self.loop_hz   = 0
        self.mode      = "idle"
        self._active = True

    def start(self):
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def snapshot(self):
        with self._lock:
            return (self.pitch_deg, self.roll_deg,
                    tuple(self.motors), self.loop_hz, self.mode)

    def _connect(self):
        while self._active:
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(2.0)
                s.connect((self.host, self.port))
                s.settimeout(None)
                print(f"[overlay] verbunden {self.host}:{self.port}")
                return s
            except OSError:
                time.sleep(1.0)
        return None

    def _run(self):
        re_dbg   = re.compile(r"^DBG:(-?\d+),(-?\d+),(-?\d+),(-?\d+),"
                              r"(-?\d+),(-?\d+),(-?\d+),(-?\d+),"
                              r"(-?\d+),(-?\d+),(-?\d+),(-?\d+)")
        re_motor = re.compile(r"^MOTOR:(\d+),(\d+),(\d+),(\d+)")
        re_freq  = re.compile(r"^FREQ:(\d+)")
        re_mode  = re.compile(r"^MODE:(\w+)")

        s = self._connect()
        if s is None: return
        buf = b""
        while self._active:
            try:
                chunk = s.recv(4096)
                if not chunk:
                    s = self._connect()
                    if s is None: return
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("utf-8", errors="ignore").strip()
                    m = re_dbg.match(text)
                    if m:
                        # dbg_err[1]=roll_err, dbg_err[2]=pitch_err (×100, in rad)
                        # Aber wir wollen den IST-Winkel. Der steht im roll/pitch.
                        # Trick: err = target - ist. Bei target=0 (hover) ist ist = -err.
                        # Besser: neue MODE-Variante... für jetzt Näherung.
                        re_val = int(m.group(2))   # roll_err ×100 rad
                        pi_val = int(m.group(3))   # pitch_err ×100 rad
                        # bei target_roll=0, target_pitch=0: ist = -err
                        roll_rad  = -re_val / 100.0
                        pitch_rad = -pi_val / 100.0
                        with self._lock:
                            self.roll_deg  = math.degrees(roll_rad)
                            self.pitch_deg = math.degrees(pitch_rad)
                        continue
                    m = re_motor.match(text)
                    if m:
                        vals = [float(m.group(i)) for i in (1,2,3,4)]
                        with self._lock:
                            self.motors = vals
                        continue
                    m = re_freq.match(text)
                    if m:
                        with self._lock:
                            self.loop_hz = int(m.group(1))
                        continue
                    m = re_mode.match(text)
                    if m:
                        with self._lock:
                            self.mode = m.group(1)
                        continue
            except OSError:
                s = self._connect()
                if s is None: return


# ─── Slap-Event Tracker ──────────────────────────────────────────────────────

class SlapTracker:
    """Erkennt Störungs-Events und misst Recovery-Zeit."""

    def __init__(self):
        self.in_event = False
        self.event_start_t = 0.0
        self.peak_tilt_deg = 0.0
        self.last_recovery_ms = None
        self.last_peak_deg    = None
        self.max_tilt_session = 0.0
        self.slap_markers = deque(maxlen=40)   # (t_wall, peak_deg)

    def update(self, pitch: float, roll: float, now: float):
        tilt = math.hypot(pitch, roll)
        if tilt > self.max_tilt_session:
            self.max_tilt_session = tilt
        if not self.in_event:
            if tilt > TILT_TRIGGER_DEG:
                self.in_event = True
                self.event_start_t = now
                self.peak_tilt_deg = tilt
        else:
            if tilt > self.peak_tilt_deg:
                self.peak_tilt_deg = tilt
            if tilt < TILT_RECOVERED_DEG:
                # Recovery abgeschlossen
                self.last_recovery_ms = (now - self.event_start_t) * 1000.0
                self.last_peak_deg    = self.peak_tilt_deg
                self.slap_markers.append((now, self.peak_tilt_deg))
                self.in_event = False
                self.peak_tilt_deg = 0.0


# ─── Rolling-Plot Canvas ─────────────────────────────────────────────────────

class RollingPlot:
    """Zeichnet gescrollte Zeitserien auf ein Tk-Canvas."""

    def __init__(self, canvas: tk.Canvas, y_min: float, y_max: float,
                 y_label: str, series: list, width: int, height: int,
                 zero_line: bool = True):
        self.c = canvas
        self.ymin, self.ymax = y_min, y_max
        self.y_label = y_label
        self.series = series   # list of (name, color, deque_of_(t,value))
        self.w = width
        self.h = height
        self.margin_l = 50
        self.margin_r = 10
        self.margin_t = 12
        self.margin_b = 22
        self.zero_line = zero_line
        self._static_drawn = False

    def _px_x(self, t_rel):
        """t_rel ∈ [0, PLOT_WINDOW_S] → Pixel"""
        plot_w = self.w - self.margin_l - self.margin_r
        return self.margin_l + plot_w * (t_rel / PLOT_WINDOW_S)

    def _px_y(self, v):
        plot_h = self.h - self.margin_t - self.margin_b
        frac = (v - self.ymin) / (self.ymax - self.ymin)
        return self.margin_t + plot_h * (1.0 - frac)

    def _draw_static(self):
        self.c.delete("static")
        # Rahmen
        self.c.create_rectangle(self.margin_l, self.margin_t,
                                self.w - self.margin_r, self.h - self.margin_b,
                                outline=GRID_C, tags="static")
        # Grid horizontal: 5 Linien
        for i in range(1, 5):
            v = self.ymin + (self.ymax - self.ymin) * i / 4
            y = self._px_y(v)
            self.c.create_line(self.margin_l, y, self.w - self.margin_r, y,
                               fill=GRID_C, tags="static")
        # Zero-Line
        if self.zero_line and self.ymin < 0 < self.ymax:
            y = self._px_y(0)
            self.c.create_line(self.margin_l, y, self.w - self.margin_r, y,
                               fill="#445", tags="static", dash=(2, 3))
        # Y-Achsen-Labels
        for i in range(5):
            v = self.ymin + (self.ymax - self.ymin) * i / 4
            y = self._px_y(v)
            self.c.create_text(self.margin_l - 6, y, text=f"{v:+.0f}",
                               fill=FG_DIM, font=("Monospace", 9),
                               anchor="e", tags="static")
        # Title
        self.c.create_text(self.margin_l + 4, self.margin_t + 2,
                           text=self.y_label, fill=FG,
                           font=("Monospace", 10, "bold"), anchor="nw",
                           tags="static")
        # Legende
        x = self.w - self.margin_r - 4
        for name, color, _deq in reversed(self.series):
            self.c.create_text(x, self.margin_t + 2, text=name,
                               fill=color, font=("Monospace", 10, "bold"),
                               anchor="ne", tags="static")
            x -= (len(name) * 8 + 12)
        self._static_drawn = True

    def draw(self, now: float, slap_markers=None):
        if not self._static_drawn:
            self._draw_static()
        self.c.delete("dyn")

        t0 = now - PLOT_WINDOW_S
        # Slap-Marker (vertikale Linien)
        if slap_markers:
            for t, peak in slap_markers:
                t_rel = t - t0
                if 0 <= t_rel <= PLOT_WINDOW_S:
                    x = self._px_x(t_rel)
                    self.c.create_line(x, self.margin_t, x, self.h - self.margin_b,
                                       fill=SLAP_C, width=2, tags="dyn", dash=(3,2))
                    self.c.create_text(x + 3, self.margin_t + 2,
                                       text=f"★{peak:.0f}°", fill=SLAP_C,
                                       font=("Monospace", 9, "bold"), anchor="nw",
                                       tags="dyn")

        # Serien zeichnen
        for name, color, deq in self.series:
            pts = []
            for (t, v) in deq:
                t_rel = t - t0
                if t_rel < 0 or t_rel > PLOT_WINDOW_S:
                    continue
                x = self._px_x(t_rel)
                y = self._px_y(max(self.ymin, min(self.ymax, v)))
                pts.extend([x, y])
            if len(pts) >= 4:
                self.c.create_line(*pts, fill=color, width=2,
                                   smooth=False, tags="dyn")


# ─── Hauptfenster ────────────────────────────────────────────────────────────

class OverlayApp:
    def __init__(self, telem: Telemetry):
        self.telem = telem
        self.slap  = SlapTracker()

        # Historien
        self.att_hist    = deque()   # (t, pitch, roll)
        self.motor_hist  = deque()   # (t, d0, d1, d2, d3)

        self.root = tk.Tk()
        self.root.title("UMT Reaction Overlay")
        self.root.configure(bg=BG)
        self.root.geometry("980x640")

        self._build_ui()
        self._tick()

    def _build_ui(self):
        W = 960
        # ─── Big Numbers (obere Zeile) ──
        top = tk.Frame(self.root, bg=BG)
        top.pack(fill="x", padx=10, pady=10)

        self.num_loop = self._make_stat(top, "LOOP RATE", "—", unit="MHz", color=FG_HI)
        self.num_tilt = self._make_stat(top, "MAX TILT",  "—", unit="°",   color="#ff8c5a")
        self.num_rec  = self._make_stat(top, "RECOVERY",  "—", unit="ms",  color="#50c878")
        self.num_peak = self._make_stat(top, "LAST PEAK", "—", unit="°",   color=SLAP_C)

        self.num_loop.pack(side="left", expand=True, fill="x", padx=4)
        self.num_tilt.pack(side="left", expand=True, fill="x", padx=4)
        self.num_rec.pack(side="left", expand=True, fill="x", padx=4)
        self.num_peak.pack(side="left", expand=True, fill="x", padx=4)

        # ─── Attitude-Plot ──
        plot_h = 230
        self.att_canvas = tk.Canvas(self.root, width=W, height=plot_h,
                                    bg=BG_CARD, highlightthickness=0)
        self.att_canvas.pack(padx=10, pady=(0, 8))
        self.att_plot = RollingPlot(
            self.att_canvas, -10.0, 10.0, "ATTITUDE  [°]",
            [("pitch", PITCH_C, deque()), ("roll", ROLL_C, deque())],
            W, plot_h)
        self.att_plot.series[0] = ("pitch", PITCH_C, self._ph_pitch())
        self.att_plot.series[1] = ("roll",  ROLL_C,  self._ph_roll())

        # ─── Motor-Delta-Plot ──
        motor_h = 170
        self.mot_canvas = tk.Canvas(self.root, width=W, height=motor_h,
                                    bg=BG_CARD, highlightthickness=0)
        self.mot_canvas.pack(padx=10, pady=(0, 10))
        self.mot_plot = RollingPlot(
            self.mot_canvas, -100.0, 100.0, "MOTOR Δ vs hover  [rad/s]",
            [("FR", MOTOR_C[0], self._ph_motor(0)),
             ("FL", MOTOR_C[1], self._ph_motor(1)),
             ("RL", MOTOR_C[2], self._ph_motor(2)),
             ("RR", MOTOR_C[3], self._ph_motor(3))],
            W, motor_h)

        # ─── Status-Zeile ──
        self.status = tk.Label(self.root, text="",
                               font=("Monospace", 10), fg=FG_DIM, bg=BG, anchor="w")
        self.status.pack(fill="x", padx=14, pady=(0,8))

    # Proxy-Deques, die gegen att_hist/motor_hist arbeiten
    def _ph_pitch(self):
        class P:
            def __iter__(s): return iter((t,p) for (t,p,r) in self.att_hist)
        return P()
    def _ph_roll(self):
        class P:
            def __iter__(s): return iter((t,r) for (t,p,r) in self.att_hist)
        return P()
    def _ph_motor(self, idx):
        class P:
            def __iter__(s): return iter((t, d[idx]) for (t,d) in self.motor_hist)
        return P()

    def _make_stat(self, parent, label, value, unit="", color=FG):
        card = tk.Frame(parent, bg=BG_CARD, relief="flat")
        tk.Label(card, text=label, font=("Monospace", 10, "bold"),
                 fg=FG_DIM, bg=BG_CARD).pack(pady=(10, 0))
        row = tk.Frame(card, bg=BG_CARD)
        row.pack(pady=(2, 10))
        val_lbl = tk.Label(row, text=value, font=("Monospace", 32, "bold"),
                           fg=color, bg=BG_CARD)
        val_lbl.pack(side="left")
        if unit:
            tk.Label(row, text=f" {unit}", font=("Monospace", 14),
                     fg=FG_DIM, bg=BG_CARD).pack(side="left", anchor="s", pady=(0, 8))
        card.value_label = val_lbl
        return card

    def _tick(self):
        now = time.monotonic()
        pitch, roll, motors, loop_hz, mode = self.telem.snapshot()
        self.slap.update(pitch, roll, now)

        # Historien anhängen
        self.att_hist.append((now, pitch, roll))
        self.motor_hist.append((now, [m - HOVER_BASE for m in motors]))

        # Alte Samples rausschmeißen
        cutoff = now - PLOT_WINDOW_S - 0.1
        while self.att_hist and self.att_hist[0][0] < cutoff:
            self.att_hist.popleft()
        while self.motor_hist and self.motor_hist[0][0] < cutoff:
            self.motor_hist.popleft()

        # Big Numbers aktualisieren
        if loop_hz > 0:
            mhz = loop_hz / 1_000_000.0
            self.num_loop.value_label.config(text=f"{mhz:5.1f}")
        self.num_tilt.value_label.config(text=f"{self.slap.max_tilt_session:5.1f}")
        if self.slap.last_recovery_ms is not None:
            self.num_rec.value_label.config(text=f"{self.slap.last_recovery_ms:5.0f}")
        if self.slap.last_peak_deg is not None:
            self.num_peak.value_label.config(text=f"{self.slap.last_peak_deg:5.1f}")

        # Plots neu zeichnen
        self.att_plot.draw(now, slap_markers=list(self.slap.slap_markers))
        self.mot_plot.draw(now)

        # Status-Zeile
        event_str = " [EVENT]" if self.slap.in_event else ""
        self.status.config(
            text=f"mode={mode}  pitch={pitch:+5.1f}°  roll={roll:+5.1f}°  "
                 f"motors=[{motors[0]:.0f} {motors[1]:.0f} {motors[2]:.0f} {motors[3]:.0f}]"
                 f"{event_str}")

        self.root.after(int(1000 / UPDATE_HZ), self._tick)

    def run(self):
        self.root.mainloop()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--tcp", default="localhost:5557", help="Kernel UART TCP host:port")
    args = p.parse_args()

    host, port = args.tcp.split(":")
    port = int(port)

    telem = Telemetry(host, port)
    telem.start()

    app = OverlayApp(telem)
    app.run()


if __name__ == "__main__":
    main()
