#!/usr/bin/env python3
"""
UMT Flight Bridge
==================
Verbindet den UMT Flight-Computer (QEMU via TCP) mit Gazebo-Sensoren
und stellt eine Curses-Steuerungsoberfläche bereit.

Protokoll Kernel → Bridge:
  MOTOR:m0,m1,m2,m3\\r\\n         Motordrehzahlen 0–800 RPM
  FREQ:hz\\r\\n                    Hart-0-Loop-Frequenz
  MODE:idle|...\\r\\n              Flugmodus
  WARN:UNDERRUN\\r\\n              Frequenz < 400 kHz
  LIDAR_STATUS:f,r,b,l,m\\r\\n    LiDAR-Spiegel aus dem Kernel

Protokoll Bridge → Kernel:
  IMU:roll,pitch,yaw,ax,ay,az,gx,gy,gz\\r\\n  (Werte × 10_000)
  BARO:alt_cm\\r\\n
  LIDAR:front,right,back,left,min\\r\\n        (cm)
  CMD:takeoff|land|hover|estop\\r\\n
  CMD:move,vx,vy,vz,yaw_rate\\r\\n

Verwendung:
  python3 monitoring/flight_bridge.py --tcp localhost:5555
  python3 monitoring/flight_bridge.py --tcp localhost:5555 --gz    # echte Gazebo-Sensoren
  python3 monitoring/flight_bridge.py --tcp localhost:5555 --ui    # mit Curses-TUI
  python3 monitoring/flight_bridge.py --simulate --ui              # ohne QEMU/Gazebo
"""

import argparse
import math
import re
import select
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import Optional, List

# ─── Drohnenzustand ───────────────────────────────────────────────────────────

@dataclass
class DroneState:
    # IMU-Werte
    roll:  float = 0.0
    pitch: float = 0.0
    yaw:   float = 0.0
    ax:    float = 0.0
    ay:    float = 0.0
    az:    float = -9.81
    gx:    float = 0.0
    gy:    float = 0.0
    gz:    float = 0.0

    # Höhe
    altitude: float = 0.0
    velocity: float = 0.0   # vertikal m/s

    # LiDAR (m)
    lidar_front: float = 100.0
    lidar_right: float = 100.0
    lidar_back:  float = 100.0
    lidar_left:  float = 100.0
    lidar_min:   float = 100.0

    # Kernel-Status
    motors:   list = field(default_factory=lambda: [0, 0, 0, 0])
    mode:     str  = "idle"
    loop_hz:  int  = 0
    underrun: bool = False

    connected: bool = False

    # Debug-Daten vom Kernel (DBG:-Frame, Werte ÷100 → float)
    dbg_err:  list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    dbg_out:  list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    dbg_mraw: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    # Pos-Hold Debug (PDBG:-Frame): vel_wy m/s, ay_cmd m/s², err_wy m, tr rad, ph_on, pose_y_cm, target_y_cm
    dbg_phold: list = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0, 0, 0, 0])

    # Gazebo Ground-Truth Pose (unabhängig von IMU)
    gt_x: float = 0.0
    gt_y: float = 0.0
    gt_z: float = 0.0
    gt_roll:  float = 0.0
    gt_pitch: float = 0.0
    gt_yaw:   float = 0.0
    gt_valid: bool = False

    # Zeitstempel letzter Sensor-Update (für Watchdog)
    _sensor_ts: float = field(default_factory=time.monotonic)
    _lock: object = field(default_factory=threading.Lock)

    def snapshot(self):
        with self._lock:
            return {
                "motors":    self.motors.copy(),
                "mode":      self.mode,
                "loop_hz":   self.loop_hz,
                "underrun":  self.underrun,
                "altitude":  self.altitude,
                "connected": self.connected,
                "roll":      self.roll,
                "pitch":     self.pitch,
                "yaw":       self.yaw,
                "ax":        self.ax,
                "ay":        self.ay,
                "az":        self.az,
                "gx":        self.gx,
                "gy":        self.gy,
                "gz":        self.gz,
                "lidar":     [self.lidar_front, self.lidar_right,
                              self.lidar_back,  self.lidar_left, self.lidar_min],
                "sensor_ts": self._sensor_ts,
                "dbg_err":   self.dbg_err.copy(),
                "dbg_out":   self.dbg_out.copy(),
                "dbg_mraw":  self.dbg_mraw.copy(),
                "dbg_phold": self.dbg_phold.copy(),
                "gt_pos":    [self.gt_x, self.gt_y, self.gt_z],
                "gt_rpy":    [self.gt_roll, self.gt_pitch, self.gt_yaw],
                "gt_valid":  self.gt_valid,
            }


# ─── Physik-Simulation (Fallback ohne Gazebo) ─────────────────────────────────

class PhysicsSimulator:
    HOVER_RPM   = 400.0
    MAX_RPM     = 800.0
    THRUST_GAIN = 2.5
    GRAVITY     = 9.81
    DRAG        = 0.8

    def __init__(self, state: DroneState):
        self.state = state
        self.last_time = time.monotonic()

    def tick(self):
        now = time.monotonic()
        dt  = now - self.last_time
        self.last_time = now
        if dt <= 0 or dt > 0.1:
            return

        with self.state._lock:
            motors = self.state.motors
            mode   = self.state.mode

        avg_rpm = sum(motors) / 4.0
        excess  = max(0.0, avg_rpm - self.HOVER_RPM)
        thrust  = (excess / self.HOVER_RPM) * self.THRUST_GAIN
        net_acc = thrust - self.GRAVITY if mode not in ("idle", "estop") else -self.GRAVITY

        with self.state._lock:
            self.state.velocity += net_acc * dt
            self.state.velocity *= (1.0 - self.DRAG * dt)
            self.state.altitude  = max(0.0, self.state.altitude + self.state.velocity * dt)
            if self.state.altitude <= 0.0:
                self.state.velocity = max(0.0, self.state.velocity)

            m = motors
            m_roll  = (m[1] + m[2] - m[0] - m[3]) / self.MAX_RPM
            m_pitch = (m[0] + m[1] - m[2] - m[3]) / self.MAX_RPM
            self.state.roll  += (m_roll  * 0.2 - self.state.roll)  * dt * 5.0
            self.state.pitch += (m_pitch * 0.2 - self.state.pitch) * dt * 5.0
            self.state.az = -self.GRAVITY + thrust if mode not in ("idle", "estop") \
                            else -self.GRAVITY
            self.state.ax = -self.state.pitch * self.GRAVITY
            self.state.ay =  self.state.roll  * self.GRAVITY
            self.state._sensor_ts = time.monotonic()


# ─── Gazebo-Sensor-Reader ─────────────────────────────────────────────────────

class GazeboSensorReader:
    """
    Liest IMU, Barometer und LiDAR direkt von Gazebo via `gz topic -e`.
    Läuft als Daemon-Thread, aktualisiert DroneState.

    Gazebo protobuf text format (gz-sim8):
      IMU (/umt/imu):
        orientation { x: 0 y: 0 z: 0 w: 1 }
        angular_velocity { x: ... y: ... z: ... }
        linear_acceleration { x: ... y: ... z: ... }

      Air pressure (/umt/baro):
        pressure: 101325.0

      LaserScan (/umt/lidar):
        count: 360
        vertical_count: 16
        ranges: 5.3
        ranges: 4.1
        ...   (count × vertical_count Werte, row-major: horizontal × vertical)
    """

    P0 = 101325.0   # Pa, Meeresspiegel

    def __init__(self, state: DroneState):
        self.state   = state
        self._active = True

    def start(self, ground_truth: bool = False):
        topics = [
            ("/umt/imu",   self._read_imu),
            ("/umt/baro",  self._read_baro),
            ("/umt/lidar", self._read_lidar),
        ]
        if ground_truth:
            topics.append(("/model/X3/pose", self._read_ground_truth))
        for topic, handler in topics:
            t = threading.Thread(target=self._topic_loop,
                                 args=(topic, handler), daemon=True)
            t.start()

    def stop(self):
        self._active = False

    # ── Topic-Reader-Schleife ─────────────────────────────────────────────────

    def _topic_loop(self, topic: str, handler):
        """Hält einen `gz topic -e -t TOPIC` Prozess am Laufen."""
        while self._active:
            try:
                proc = subprocess.Popen(
                    ["gz", "topic", "-e", "-t", topic],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    bufsize=1,
                )
                buf: List[str] = []
                for line in proc.stdout:
                    if not self._active:
                        break
                    line = line.rstrip()
                    # Leere Zeile = Nachrichtenende
                    if line == "":
                        if buf:
                            try:
                                handler(buf)
                            except Exception:
                                pass
                            buf = []
                    else:
                        buf.append(line)
                proc.terminate()
                proc.wait(timeout=2)
            except FileNotFoundError:
                print(f"[Bridge] 'gz' Befehl nicht gefunden — Gazebo-Sensoren deaktiviert")
                self._active = False
                return
            except Exception as e:
                if self._active:
                    time.sleep(2.0)   # kurz warten, dann neu verbinden

    # ── Protobuf-Text Parser ──────────────────────────────────────────────────

    @staticmethod
    def _extract_field(lines: List[str], field: str) -> Optional[str]:
        """Sucht 'field: VALUE' oder 'field { ... }' und gibt VALUE zurück."""
        pat = re.compile(rf'^\s*{re.escape(field)}\s*:\s*(.+)$')
        for line in lines:
            m = pat.match(line)
            if m:
                return m.group(1).strip()
        return None

    @staticmethod
    def _extract_struct_fields(lines: List[str], struct: str) -> dict:
        """Extrahiert x/y/z aus einem 'struct { x: y: z: }' Block."""
        result = {}
        inside = False
        for line in lines:
            if f"{struct} {{" in line or f"{struct}{{" in line:
                inside = True
            if inside:
                for axis in ("x", "y", "z", "w"):
                    m = re.search(rf'\b{axis}\s*:\s*([\-\d\.eE+]+)', line)
                    if m:
                        result[axis] = float(m.group(1))
                if "}" in line and inside:
                    inside = False
        return result

    def _read_imu(self, lines: List[str]):
        orient = self._extract_struct_fields(lines, "orientation")
        angvel = self._extract_struct_fields(lines, "angular_velocity")
        linacc = self._extract_struct_fields(lines, "linear_acceleration")

        if not orient or not angvel or not linacc:
            return

        # Quaternion → Euler (RPY)
        qx = orient.get("x", 0.0)
        qy = orient.get("y", 0.0)
        qz = orient.get("z", 0.0)
        qw = orient.get("w", 1.0)
        roll, pitch, yaw = _quat_to_euler(qx, qy, qz, qw)

        with self.state._lock:
            self.state.roll  = roll
            self.state.pitch = pitch
            self.state.yaw   = yaw
            self.state.gx = angvel.get("x", 0.0)
            self.state.gy = angvel.get("y", 0.0)
            self.state.gz = angvel.get("z", 0.0)
            self.state.ax = linacc.get("x", 0.0)
            self.state.ay = linacc.get("y", 0.0)
            self.state.az = linacc.get("z", -9.81)
            self.state._sensor_ts = time.monotonic()

    def _read_baro(self, lines: List[str]):
        val = self._extract_field(lines, "pressure")
        if val is None:
            return
        try:
            pressure = float(val)
            # Barometrische Formel: Höhe in m
            alt = 44330.0 * (1.0 - (pressure / self.P0) ** 0.1903)
            with self.state._lock:
                self.state.altitude = max(0.0, alt)
        except ValueError:
            pass

    def _read_lidar(self, lines: List[str]):
        # LiDAR: 360 × 16 Punkte, row-major (horizontal-fast, vertical-slow)
        count_h = 360
        count_v = 16

        # count / vertical_count aus Nachricht lesen
        cv = self._extract_field(lines, "vertical_count")
        ch = self._extract_field(lines, "count")
        if cv:
            try: count_v = int(cv)
            except ValueError: pass
        if ch:
            try: count_h = int(ch)
            except ValueError: pass

        # Alle ranges: Werte extrahieren
        pat = re.compile(r'^\s*ranges\s*:\s*([\d\.eE\+\-]+)')
        ranges = []
        for line in lines:
            m = pat.match(line)
            if m:
                try:
                    ranges.append(float(m.group(1)))
                except ValueError:
                    pass

        if len(ranges) < count_h:
            return

        # Nur die mittlere Vertikallage für Hinderniserkennung verwenden
        mid_v = count_v // 2
        h_ranges = []
        for hi in range(count_h):
            idx = mid_v * count_h + hi
            if idx < len(ranges):
                h_ranges.append(ranges[idx])
            else:
                h_ranges.append(100.0)

        # 5 Sektoren: Front (337.5°–22.5°), Rechts (67.5°–112.5°),
        #             Hinten (157.5°–202.5°), Links (247.5°–292.5°)
        def sector_min(center_deg: float, half_deg: float = 45.0) -> float:
            center_idx = int(center_deg / 360.0 * count_h) % count_h
            half_idx   = int(half_deg  / 360.0 * count_h)
            min_r = float("inf")
            for d in range(-half_idx, half_idx + 1):
                r = h_ranges[(center_idx + d) % count_h]
                if r < min_r:
                    min_r = r
            return min_r if min_r != float("inf") else 100.0

        front = sector_min(0.0)
        right = sector_min(90.0)
        back  = sector_min(180.0)
        left  = sector_min(270.0)
        glob_min = min(h_ranges) if h_ranges else 100.0

        with self.state._lock:
            self.state.lidar_front = front
            self.state.lidar_right = right
            self.state.lidar_back  = back
            self.state.lidar_left  = left
            self.state.lidar_min   = glob_min
        if glob_min < 0.5:
            print(f"\n[LIDAR-DEBUG] glob_min={glob_min:.3f}m sectors={front:.2f}/{right:.2f}/{back:.2f}/{left:.2f}", flush=True)

    def _read_ground_truth(self, lines: List[str]):
        pos    = self._extract_struct_fields(lines, "position")
        orient = self._extract_struct_fields(lines, "orientation")
        if not pos or not orient:
            return
        qx = orient.get("x", 0.0)
        qy = orient.get("y", 0.0)
        qz = orient.get("z", 0.0)
        qw = orient.get("w", 1.0)
        roll, pitch, yaw = _quat_to_euler(qx, qy, qz, qw)
        with self.state._lock:
            self.state.gt_x     = pos.get("x", 0.0)
            self.state.gt_y     = pos.get("y", 0.0)
            self.state.gt_z     = pos.get("z", 0.0)
            self.state.gt_roll  = roll
            self.state.gt_pitch = pitch
            self.state.gt_yaw   = yaw
            self.state.gt_valid = True


# ─── Quaternion → Euler ───────────────────────────────────────────────────────

def _quat_to_euler(qx, qy, qz, qw):
    """Konvertiert Quaternion (x,y,z,w) zu Euler-Winkeln (roll, pitch, yaw) in rad."""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


# ─── UART-Logger ──────────────────────────────────────────────────────────────

class UartLogger:
    """Bidirektionales UART-Logging in Datei mit Monotonic-Timestamp."""

    def __init__(self, path: str):
        self._f = open(path, "w", buffering=1)  # line-buffered
        self._lock = threading.Lock()
        self._t0 = time.monotonic()
        self._f.write(f"# UMT UART Log — {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
        self._f.write(f"# Format: timestamp_s direction frame\n")

    def log(self, direction: str, line: str):
        ts = time.monotonic() - self._t0
        with self._lock:
            self._f.write(f"{ts:10.3f} {direction} {line}\n")

    def close(self):
        self._f.close()


# Global logger (None if --log not used)
_uart_logger: Optional[UartLogger] = None


# ─── UART-Verbindung ──────────────────────────────────────────────────────────

class UartConnection:
    def __init__(self, host: str = "localhost", port: int = 5555):
        self.host   = host
        self.port   = port
        self._sock  = None
        self._file  = None
        self._wlock = threading.Lock()

    def connect(self) -> bool:
        while True:
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(5)
                s.connect((self.host, self.port))
                s.settimeout(None)
                self._sock = s
                self._file = s.makefile("rb")
                print(f"[Bridge] TCP verbunden: {self.host}:{self.port}")
                return True
            except (ConnectionRefusedError, OSError):
                print(f"[Bridge] Warte auf QEMU TCP {self.host}:{self.port}...", flush=True)
                time.sleep(1.0)

    def readline(self) -> Optional[str]:
        try:
            if self._file:
                raw = self._file.readline()
                if raw:
                    return raw.rstrip(b"\r\n").decode("ascii", errors="replace")
        except (OSError, BrokenPipeError):
            pass
        return None

    def send(self, line: str):
        data = (line + "\r\n").encode("ascii")
        if _uart_logger:
            _uart_logger.log("TX>", line)
        with self._wlock:
            try:
                if self._sock:
                    self._sock.sendall(data)
            except (OSError, BrokenPipeError):
                pass

    def close(self):
        if self._sock:
            try: self._sock.close()
            except OSError: pass


# ─── Frame-Parser (Kernel → Bridge) ──────────────────────────────────────────

def parse_kernel_frame(line: str, state: DroneState):
    if line.startswith("MOTOR:"):
        try:
            p = [int(x) for x in line[6:].split(",")]
            if len(p) == 4:
                with state._lock: state.motors = p
        except ValueError: pass
    elif line.startswith("FREQ:"):
        try:
            with state._lock: state.loop_hz = int(line[5:])
        except ValueError: pass
    elif line.startswith("MODE:"):
        with state._lock: state.mode = line[5:].strip()
    elif line == "WARN:UNDERRUN":
        with state._lock: state.underrun = True
    elif line.startswith("DBG:"):
        try:
            vals = [int(x) for x in line[4:].split(",")]
            if len(vals) == 12:
                with state._lock:
                    state.dbg_err  = [v / 100.0 for v in vals[0:4]]
                    state.dbg_out  = [v / 100.0 for v in vals[4:8]]
                    state.dbg_mraw = [v / 100.0 for v in vals[8:12]]
        except ValueError:
            pass
    elif line.startswith("LIDAR_STATUS:"):
        pass  # Spiegel — nur zur Diagnose, nicht weiterverarbeiten
    elif line.startswith("PDBG:"):
        try:
            vals = [int(x) for x in line[5:].split(",")]
            if len(vals) == 7:
                with state._lock:
                    # vel_wy/100, ay_cmd/100, err_wy/100, tr/100, ph_on, pose_y_cm, target_y_cm
                    state.dbg_phold = [vals[0]/100.0, vals[1]/100.0, vals[2]/100.0,
                                       vals[3]/100.0, vals[4], vals[5], vals[6]]
                    vwy, ay, ewy, tr, ph, py, ty = state.dbg_phold
                    print(f"[PDBG] hold={ph} pose_y={py}cm target_y={ty}cm "
                          f"err_wy={ewy:.2f}m vel_wy={vwy:.2f}m/s ay={ay:.2f}m/s² tr={tr:.3f}rad",
                          flush=True)
        except ValueError:
            pass
    elif line:
        print(f"[KERN] {line}", flush=True)


# ─── Sensor-Sender (Bridge → Kernel, 100 Hz) ─────────────────────────────────

SENSOR_WATCHDOG_S = 5.0   # Sekunden ohne Sensor-Update → E-Stop senden
_no_lidar_estop = False

def sensor_loop(conn: UartConnection, state: DroneState,
                sim: Optional[PhysicsSimulator]):
    interval = 0.010  # 100 Hz
    estop_sent = False

    while True:
        t0 = time.monotonic()

        try:
            if sim:
                sim.tick()

            s = state.snapshot()

            # ── Sensor-Watchdog ──────────────────────────────────────────────
            # Wenn keine Sensor-Updates kommen (z.B. Gazebo disconnected),
            # sofort E-Stop senden damit der Kernel die Motoren stoppt.
            sensor_age = t0 - s['sensor_ts']
            if sensor_age > SENSOR_WATCHDOG_S and s['connected']:
                if not estop_sent:
                    conn.send("CMD:estop")
                    estop_sent = True
                    print(f"\n[Bridge] ⚠ Sensor-Watchdog: keine Daten seit "
                          f"{sensor_age:.1f}s → E-Stop", flush=True)
            else:
                estop_sent = False

            def fp(v): return int(v * 10_000)

            imu = (f"IMU:{fp(s['roll'])},{fp(s['pitch'])},{fp(s['yaw'])},"
                   f"{fp(s['ax'])},{fp(s['ay'])},{fp(s['az'])},"
                   f"{fp(s['gx'])},{fp(s['gy'])},{fp(s['gz'])}")

            baro  = f"BARO:{int(s['altitude'] * 100)}"

            lf, lr, lb, ll, lm = [int(v * 100) for v in s['lidar']]
            if _no_lidar_estop:
                # Demo-Modus: Kernel soll NIE wegen lidar_min<40cm estoppen.
                lm = 10_000
            lidar = f"LIDAR:{lf},{lr},{lb},{ll},{lm}"

            if s['connected']:
                conn.send(imu)
                conn.send(baro)
                conn.send(lidar)

        except Exception as e:
            print(f"\n[Bridge] sensor_loop Fehler (wird ignoriert): {e}", flush=True)

        elapsed = time.monotonic() - t0
        rem = interval - elapsed
        if rem > 0:
            time.sleep(rem)


# ─── Xbox Controller Thread ───────────────────────────────────────────────────

class GamepadThread:
    """
    Liest den Xbox-Controller (js1) via pygame und sendet Flugbefehle.

    Axis-Mapping (Xbox 360, Linux xpad):
      Axis 1 — Left  stick Y  : Höhenrate  (oben=-1 → steigen, unten=+1 → sinken)
      Axis 3 — Right stick X  : Yaw-Rate   (rechts=+1 → Gieren rechts)

    Buttons:
      A (0)  = Takeoff   B (1) = Land
      X (2)  = Hover     Y (3) = E-Stop
      Back(6)= E-Stop    Start(7) = Takeoff

    D-Pad (Hat):
      ↑/↓ = Höhe ±25 cm (diskret, nur bei Flanke)
      ←/→ = Yaw-Schritt  (diskret, nur bei Flanke)

    Rate: 20 Hz. Yaw-Rate wird auf 0 gesetzt sobald Stick in Mitte zurückkehrt.
    """

    INTERVAL       = 0.05    # 20 Hz
    DEADBAND       = 0.08    # Stick-Totbereich
    ALT_CM_PER_TICK = 3      # cm pro Tick bei Vollausschlag → 60 cm/s max
    YAW_MAX        = 35      # ×100 intern → 0.35 rad/s max (20°/s)
    VEL_MAX        = 100     # cm/s Maximalgeschwindigkeit bei Vollausschlag

    # Axis-Indizes (Mode 2: Links=Throttle+Yaw, Rechts=Pitch+Roll)
    AX_LEFT_Y  = 1    # Throttle (Höhe)
    AX_LEFT_X  = 0    # Yaw
    AX_RIGHT_Y = 4    # Pitch (vorwärts/rückwärts)
    AX_RIGHT_X = 3    # Roll (links/rechts)

    def __init__(self, state: "DroneState", conn: "UartConnection"):
        self.state   = state
        self.conn    = conn
        self._active = True

    def start(self):
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def stop(self):
        self._active = False

    @staticmethod
    def _db(v: float, band: float) -> float:
        return 0.0 if abs(v) < band else v

    def _run(self):
        try:
            import pygame as pg
            import os
            os.environ.setdefault("SDL_VIDEODRIVER", "dummy")
            os.environ.setdefault("SDL_AUDIODRIVER", "dummy")
            pg.init()
            pg.joystick.init()
        except Exception as e:
            print(f"[Gamepad] pygame init fehlgeschlagen: {e}", flush=True)
            return

        # Xbox Controller suchen (js1 bevorzugt, sonst ersten verfügbaren)
        joy = None
        for i in range(pg.joystick.get_count()):
            j = pg.joystick.Joystick(i)
            j.init()
            name = j.get_name().lower()
            if "xbox" in name or "360" in name or "x-box" in name:
                joy = j
                break
        if joy is None and pg.joystick.get_count() > 0:
            joy = pg.joystick.Joystick(0)
            joy.init()

        if joy is None:
            print("[Gamepad] Kein Controller gefunden", flush=True)
            pg.quit()
            return

        print(f"[Gamepad] {joy.get_name()} aktiv  "
              f"(Achsen={joy.get_numaxes()} Tasten={joy.get_numbuttons()})",
              flush=True)
        print("[Gamepad] A=Takeoff  B=Land  X=Hover  Y=E-Stop  "
              "LS-Y=Höhe  RS-X=Yaw  D-Pad=Schritte", flush=True)

        prev_btns  = [0] * joy.get_numbuttons()
        prev_hat   = (0, 0)
        prev_nonzero = False   # ob letzter Tick non-zero Achsen hatte

        while self._active:
            t0 = time.monotonic()
            pg.event.pump()

            s = self.state.snapshot()

            # ── Tasten (nur auf steigende Flanke) ──────────────────────────────
            for i in range(min(joy.get_numbuttons(), len(prev_btns))):
                cur = joy.get_button(i)
                if cur and not prev_btns[i]:          # steigende Flanke
                    if   i in (0, 7): send_cmd(self.conn, self.state, "takeoff")
                    elif i == 1:      send_cmd(self.conn, self.state, "land")
                    elif i == 2:      send_cmd(self.conn, self.state, "hover")
                    elif i in (3, 6): send_cmd(self.conn, self.state, "estop")
                prev_btns[i] = cur

            # ── D-Pad (diskrete Höhen-/Yaw-Schritte, nur bei Flanke) ───────────
            hat = joy.get_hat(0)
            if hat != prev_hat:
                if hat[1] == 1:    send_cmd(self.conn, self.state, "move,0,0,25,0")
                elif hat[1] == -1: send_cmd(self.conn, self.state, "move,0,0,-25,0")
                if hat[0] == 1:    send_cmd(self.conn, self.state, "move,0,0,0,-100")  # rechts → CW
                elif hat[0] == -1: send_cmd(self.conn, self.state, "move,0,0,0,100")   # links → CCW
            prev_hat = hat

            # ── Analog-Achsen (nur in aktiven Flugmodi, Mode 2) ─────────────────
            if s['mode'] in ("hover", "fly", "takeoff"):
                ly = self._db(joy.get_axis(self.AX_LEFT_Y),  self.DEADBAND)
                lx = self._db(joy.get_axis(self.AX_LEFT_X),  self.DEADBAND)
                ry = self._db(joy.get_axis(self.AX_RIGHT_Y), self.DEADBAND)
                rx = self._db(joy.get_axis(self.AX_RIGHT_X), self.DEADBAND)

                vz  = int(-ly * self.ALT_CM_PER_TICK)   # oben = negativ → +vz
                yaw = int(-lx * self.YAW_MAX)            # links X → Yaw (rechts=CW=-)
                vx  = int(-ry * self.VEL_MAX)            # rechts Y → vorwärts/rückwärts
                vy  = int( rx * self.VEL_MAX)            # rechts X → links/rechts

                if vz != 0 or yaw != 0 or vx != 0 or vy != 0:
                    send_cmd(self.conn, self.state, f"move,{vx},{vy},{vz},{yaw}")
                    prev_nonzero = True
                elif prev_nonzero:
                    # Alle Sticks in Mitte → Translation + Yaw-Rate stoppen
                    send_cmd(self.conn, self.state, "move,0,0,0,0")
                    prev_nonzero = False
            else:
                prev_nonzero = False

            elapsed = time.monotonic() - t0
            rem = self.INTERVAL - elapsed
            if rem > 0:
                time.sleep(rem)

        pg.quit()


# ─── Gazebo Motor Publisher ───────────────────────────────────────────────────

# Gazebo X3 Motorparameter
MOTOR_TOPIC   = "/X3/gazebo/command/motor_speed"
MAX_MOTOR_RAD_S = 800.0   # Obergrenze rad/s — Gazebo X3 maxRotVelocity=800

class GazeboMotorPublisher:
    """
    Sendet Motorgeschwindigkeiten an den Gazebo MulticopterMotorModel via
    gz.transport13 Python-Bindings (persistenter Node, kein Subprocess).

    Rate: 50 Hz. In IDLE/ESTOP: 0 rad/s.
    Kernel-Einheiten (0–900) → rad/s direkt (1:1).
    """

    INTERVAL = 0.02   # 50 Hz

    def __init__(self, state: DroneState):
        self.state   = state
        self._active = True

    def start(self):
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def stop(self):
        self._active = False

    def _run(self):
        try:
            from gz.transport13 import Node
            from gz.msgs10.actuators_pb2 import Actuators
        except Exception as e:
            print(f"[MotorPub] gz.transport13/msgs10 nicht verfügbar: {e}", flush=True)
            return

        node = Node()
        pub  = node.advertise(MOTOR_TOPIC, Actuators)
        print(f"[MotorPub] 50 Hz Publisher → {MOTOR_TOPIC}", flush=True)

        # Kurz warten bis Subscriber discovered werden
        time.sleep(0.3)

        # Sofort 0 senden — Drohne soll am Boden bleiben
        msg = Actuators()
        msg.velocity.extend([0.0, 0.0, 0.0, 0.0])
        pub.publish(msg)

        while self._active:
            t0 = time.monotonic()

            s      = self.state.snapshot()
            mode   = s['mode']
            motors = s['motors']

            if mode in ("idle", "estop"):
                vels = [0.0, 0.0, 0.0, 0.0]
            else:
                # Kernel-Reihenfolge: [m0=FR, m1=FL, m2=RL, m3=RR]
                # Gazebo X3 rotor-Reihenfolge (aus model.sdf):
                #   rotor_0 = Front-Right, rotor_1 = Rear-Left,
                #   rotor_2 = Front-Left,  rotor_3 = Rear-Right
                # → m1 (FL) und m2 (RL) müssen getauscht werden.
                fr, fl, rl, rr = [min(float(m), MAX_MOTOR_RAD_S) for m in motors]
                vels = [fr, rl, fl, rr]

            msg = Actuators()
            msg.velocity.extend(vels)
            pub.publish(msg)

            elapsed = time.monotonic() - t0
            rem = self.INTERVAL - elapsed
            if rem > 0:
                time.sleep(rem)


# ─── Position-Hold (Pose-Streamer, Kernel regelt) ────────────────────────────

class PositionHold:
    """
    Dummer Pose-Streamer. KEIN Regler mehr auf Host-Seite.

    Streamt Gazebo Ground-Truth-Pose als POSE:x_cm,y_cm,yaw_fp an den Kernel.
    Sobald die Drohne LOCK_ALT erreicht hat, wird CMD:hold,1 gesendet — der
    Kernel latcht die aktuelle Pose als Ziel und hält sie mit seiner eigenen
    Pos-Hold-Schleife (Hart 3, läuft mit PID-Rate, ohne V_MAX-Clamp).

    Architektur-Zweck: zeigt was ein 30-MHz-Kernel-Control-Stack leistet,
    ohne dass Python-Regelung mit Host-Tick-Latenz und V_MAX-Clamping
    dazwischen sitzt.
    """

    RATE_HZ   = 100.0  # Pose-Streaming-Rate an Kernel
    LOCK_ALT  = 1.8    # m — erst nach Erreichen dieser Höhe Position halten

    def __init__(self, state: DroneState, conn: UartConnection, world: str):
        self.state = state
        self.conn = conn
        self.world = world
        self._active = True
        self._lock = threading.Lock()
        self.pos = [0.0, 0.0, 0.0]
        self.yaw = 0.0
        self._locked = False

    def start(self):
        threading.Thread(target=self._subscribe, daemon=True).start()
        threading.Thread(target=self._control, daemon=True).start()

    def _subscribe(self):
        try:
            from gz.transport13 import Node
            from gz.msgs10.pose_v_pb2 import Pose_V
        except ImportError as e:
            print(f"[PosHold] gz.transport13 fehlt: {e}", flush=True)
            return
        node = Node()
        topic = f"/world/{self.world}/dynamic_pose/info"
        if not node.subscribe(Pose_V, topic, self._cb):
            print(f"[PosHold] subscribe {topic} fehlgeschlagen", flush=True)
            return
        print(f"[PosHold] abonniert {topic}", flush=True)
        while self._active:
            time.sleep(1.0)

    def _cb(self, msg):
        for p in msg.pose:
            if p.name == "X3":
                with self._lock:
                    self.pos = [p.position.x, p.position.y, p.position.z]
                    qx, qy, qz, qw = (p.orientation.x, p.orientation.y,
                                      p.orientation.z, p.orientation.w)
                    # Yaw aus Quaternion
                    siny_cosp = 2.0 * (qw * qz + qx * qy)
                    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
                    self.yaw = math.atan2(siny_cosp, cosy_cosp)
                return

    def _control(self):
        dt = 1.0 / self.RATE_HZ
        while self._active:
            t0 = time.monotonic()
            with self._lock:
                x, y, z = self.pos
                yaw = self.yaw

            # Pose-Stream an Kernel: x_cm, y_cm, yaw × 10_000 (Telemetrie-Frame)
            x_cm  = int(x * 100.0)
            y_cm  = int(y * 100.0)
            yaw_fp = int(yaw * 10_000.0)
            if self.state.connected:
                self.conn.send(f"POSE:{x_cm},{y_cm},{yaw_fp}")

            # Einmaliger Hold-Lock bei Takeoff-Höhe
            if not self._locked and z >= self.LOCK_ALT:
                send_cmd(self.conn, self.state, "hold,1")
                self._locked = True
                print(f"[PosHold] Kernel-hold aktiviert @ ({x:.2f}, {y:.2f}, {z:.2f})",
                      flush=True)

            elapsed = time.monotonic() - t0
            rem = dt - elapsed
            if rem > 0:
                time.sleep(rem)


# ─── Empfangs-Thread ──────────────────────────────────────────────────────────

def recv_loop(conn: UartConnection, state: DroneState):
    while True:
        try:
            line = conn.readline()
            if line is None:
                time.sleep(0.1)
                continue
            if line:
                if _uart_logger:
                    _uart_logger.log("<RX", line)
                parse_kernel_frame(line, state)
        except Exception as e:
            print(f"\n[Bridge] recv_loop Fehler: {e}", flush=True)
            time.sleep(0.1)


# ─── Kommando-Sender ──────────────────────────────────────────────────────────

def send_cmd(conn: UartConnection, state: DroneState, cmd: str):
    if state.connected:
        conn.send(f"CMD:{cmd}")


# ─── IMU-Diagnose ─────────────────────────────────────────────────────────────

def diag_ui(state: DroneState, conn: UartConnection):
    """
    Zeigt alle 500 ms eine Diagnosezeile:
      LAGE: roll/pitch/yaw in Grad
      MOTOREN: FR FL RL RR mit Differenz-Pfeilen
      KORREKTUR: ob die Motorasymmetrie die Lage korrigiert (↓) oder verstärkt (✗)

    Logik:
      Roll > 0 → rechte Seite unten → FR+RR sollen > FL+RL sein (Korrektur)
      Pitch > 0 → Nase oben          → RL+RR sollen > FR+FL sein (Korrektur)
    """
    G  = "\033[32m"
    R  = "\033[31m"
    Y  = "\033[33m"
    NC = "\033[0m"
    B  = "\033[1m"

    print(f"{B}IMU-Diagnose aktiv. Befehle: t=takeoff  l=land  h=hover  e=estop  q=beenden  (+/-)Höhe{NC}")
    print(f"{'─'*80}")
    print(f"{'Modus':8s} {'Alt':>6s}  "
          f"{'Roll':>7s} {'Pitch':>7s} {'Yaw':>7s}  "
          f"{'FR(M0)':>7s} {'FL(M1)':>7s} {'RL(M2)':>7s} {'RR(M3)':>7s}  "
          f"{'Roll-Korr':>10s} {'Pitch-Korr':>10s}")
    print(f"{'─'*80}")

    last_print = 0.0
    while True:
        now = time.monotonic()
        if now - last_print >= 0.5:
            last_print = now
            s = state.snapshot()

            roll_deg  = math.degrees(s['roll'])
            pitch_deg = math.degrees(s['pitch'])
            yaw_deg   = math.degrees(s['yaw'])
            m = s['motors']   # [FR, FL, RL, RR]

            # Roll-Korrektur: wenn roll>0 (rechts unten) muss FR+RR > FL+RL
            right = m[0] + m[3]   # FR + RR
            left  = m[1] + m[2]   # FL + RL
            roll_diff = right - left   # positiv = rechts stärker
            if abs(roll_deg) < 1.0:
                roll_ok = f"{Y}~{NC}"       # nahe 0°, irrelevant
            elif roll_deg > 0 and roll_diff > 0:
                roll_ok = f"{G}✓ korr{NC}"  # rechts unten → rechts stärker ✓
            elif roll_deg < 0 and roll_diff < 0:
                roll_ok = f"{G}✓ korr{NC}"  # links unten  → links stärker ✓
            else:
                roll_ok = f"{R}✗ FALSCH{NC}" # Korrektur verstärkt den Fehler!

            # Pitch-Korrektur: wenn pitch>0 (Nase oben) muss RL+RR > FR+FL
            rear  = m[2] + m[3]   # RL + RR
            front = m[0] + m[1]   # FR + FL
            pitch_diff = rear - front   # positiv = hinten stärker
            if abs(pitch_deg) < 1.0:
                pitch_ok = f"{Y}~{NC}"
            elif pitch_deg > 0 and pitch_diff > 0:
                pitch_ok = f"{G}✓ korr{NC}"
            elif pitch_deg < 0 and pitch_diff < 0:
                pitch_ok = f"{G}✓ korr{NC}"
            else:
                pitch_ok = f"{R}✗ FALSCH{NC}"

            mode_col = G if s['mode'] in ("hover", "fly", "takeoff") else Y
            print(f"{mode_col}{s['mode']:8s}{NC} "
                  f"{s['altitude']*100:6.0f}cm  "
                  f"{roll_deg:+7.1f}° {pitch_deg:+7.1f}° {yaw_deg:+7.1f}°  "
                  f"{m[0]:7d} {m[1]:7d} {m[2]:7d} {m[3]:7d}  "
                  f"{roll_ok:>10s}(Δ{roll_diff:+d}) "
                  f"{pitch_ok:>10s}(Δ{pitch_diff:+d})",
                  flush=True)

        if sys.stdin in select.select([sys.stdin], [], [], 0.05)[0]:
            ch = sys.stdin.read(1)
            cl = ch.strip().lower()
            if cl == 't': send_cmd(conn, state, "takeoff")
            elif cl == 'l': send_cmd(conn, state, "land")
            elif cl == 'h': send_cmd(conn, state, "hover")
            elif cl == 'e': send_cmd(conn, state, "estop")
            elif ch == '+': send_cmd(conn, state, "move,0,0,25,0")
            elif ch == '-': send_cmd(conn, state, "move,0,0,-25,0")
            elif cl == 'q': break


# ─── Einfache Terminal-UI ─────────────────────────────────────────────────────

def simple_ui(state: DroneState, conn: UartConnection):
    print("Befehle: t=takeoff  l=land  h=hover  e=estop  m=move  q=beenden")
    last_print = 0.0
    while True:
        now = time.monotonic()
        if now - last_print > 1.0:
            s = state.snapshot()
            warn = " ⚠UNDERRUN" if s['underrun'] else ""
            lidar_s = "/".join(str(v) for v in s['lidar'][:4])
            print(f"\r[{s['mode']:8s}] Alt:{s['altitude']*100:5.0f}cm  "
                  f"Motors:{s['motors']}  Hz:{s['loop_hz']:>9,}  "
                  f"Lidar:{lidar_s}{warn}    ", end="", flush=True)
            last_print = now

        if sys.stdin in select.select([sys.stdin], [], [], 0.05)[0]:
            ch = sys.stdin.read(1).strip().lower()
            if ch == 't': send_cmd(conn, state, "takeoff")
            elif ch == 'l': send_cmd(conn, state, "land")
            elif ch == 'h': send_cmd(conn, state, "hover")
            elif ch == 'e': send_cmd(conn, state, "estop")
            elif ch == 'q': break
            elif ch == 'm':
                line = input("\nvx,vy,vz,yaw_rate: ")
                send_cmd(conn, state, f"move,{line}")


# ─── Curses-UI ────────────────────────────────────────────────────────────────

def curses_ui(state: DroneState, conn: UartConnection):
    import curses

    def _draw(stdscr):
        curses.curs_set(0)
        stdscr.nodelay(True)
        curses.start_color()
        curses.init_pair(1, curses.COLOR_GREEN,  curses.COLOR_BLACK)
        curses.init_pair(2, curses.COLOR_RED,    curses.COLOR_BLACK)
        curses.init_pair(3, curses.COLOR_YELLOW, curses.COLOR_BLACK)
        curses.init_pair(4, curses.COLOR_CYAN,   curses.COLOR_BLACK)
        curses.init_pair(5, curses.COLOR_WHITE,  curses.COLOR_BLACK)
        G, R, Y, C, W = (curses.color_pair(i) for i in range(1, 6))

        # Keyboard-State: persistent vx/vy/yaw bis Hover/Land/Estop
        kb_vx, kb_vy, kb_yaw = 0, 0, 0

        while True:
            stdscr.erase()
            H, W_scr = stdscr.getmaxyx()
            s = state.snapshot()

            def safe_addstr(y, x, text, attr=0):
                try:
                    if 0 <= y < H and 0 <= x < W_scr - 1:
                        stdscr.addstr(y, x, text[:W_scr - x - 1], attr)
                except curses.error:
                    pass

            # Titel
            title = "── UMT Flight Computer ──"
            safe_addstr(0, max(0, (W_scr - len(title)) // 2), title, C | curses.A_BOLD)

            # Verbindung
            conn_s = "● VERBUNDEN" if s['connected'] else "○ GETRENNT"
            safe_addstr(1, 0, conn_s, G if s['connected'] else R)

            # Modus
            mcol = {
                "idle": Y, "takeoff": G, "hover": G,
                "fly": G, "land": Y, "estop": R,
            }.get(s['mode'], Y)
            safe_addstr(2, 0, f"Modus:  ", W)
            safe_addstr(2, 8, f"{s['mode'].upper()}", mcol | curses.A_BOLD)

            # Höhe / Lage
            safe_addstr(3, 0, f"Höhe:   {s['altitude']*100:6.0f} cm  ({s['altitude']:.2f} m)")
            safe_addstr(4, 0, f"Roll:   {math.degrees(s['roll']):+6.1f}°")
            safe_addstr(5, 0, f"Pitch:  {math.degrees(s['pitch']):+6.1f}°")
            safe_addstr(6, 0, f"Yaw:    {math.degrees(s['yaw']):+6.1f}°")

            # Motoren
            safe_addstr(8, 0, "Motoren (0–800 RPM):", curses.A_BOLD)
            lbls = ["FR(M0)", "FL(M1)", "RL(M2)", "RR(M3)"]
            for i, (m, lbl) in enumerate(zip(s['motors'], lbls)):
                pct  = min(1.0, m / 900.0)
                fill = int(pct * 16)
                bar  = "█" * fill + "░" * (16 - fill)
                col  = G if m > 0 else Y
                safe_addstr(9 + i, 2, f"{lbl}: {m:3d} [{bar}]", col)

            # LiDAR-Kompass
            lf, lr, lb, ll, lm = s['lidar']
            safe_addstr(14, 0, "LiDAR (m):", curses.A_BOLD)
            def lcol(v): return R if v < 1.5 else (Y if v < 3.0 else G)
            safe_addstr(15, 6, f"↑ {lf:5.1f}", lcol(lf))
            safe_addstr(16, 0, f"← {ll:5.1f}", lcol(ll))
            safe_addstr(16, 12, f"{lr:5.1f} →", lcol(lr))
            safe_addstr(17, 6, f"↓ {lb:5.1f}", lcol(lb))
            safe_addstr(18, 0, f"min: {lm:.1f} m", lcol(lm))

            # Frequenz-Watchdog
            hz   = s['loop_hz']
            fcol = R if s['underrun'] or hz < 400_000 else G
            safe_addstr(20, 0, f"Hart-0: {hz:>10,} Hz", fcol)
            if s['underrun']:
                safe_addstr(20, 24, " ⚠ UNDERRUN", R | curses.A_BOLD)

            # Pos-Hold Debug
            ph = s['dbg_phold']
            phcol = G if ph[4] else Y
            safe_addstr(21, 0,
                f"PosHold: {'ON' if ph[4] else 'OFF'}  "
                f"py={ph[5]}cm ty={ph[6]}cm  "
                f"err={ph[2]:.2f}m  vel={ph[0]:.2f}m/s  ay={ph[1]:.2f}  tr={ph[3]:.3f}rad",
                phcol)

            # Steuerung
            safe_addstr(23, 0, "─" * min(W_scr - 1, 60))
            ctrl = "[T]akeoff [L]and [H]over [E]-Stop  [↑↓+/-]Höhe  [←→]Yaw  [WASD]Fly  [Q]uit"
            safe_addstr(24, 0, ctrl, C)

            stdscr.refresh()

            # Eingabe — kb_* trackt aktuelle Kommandos, damit Achsen nicht
            # gegenseitig überschrieben werden (z.B. W+↑ = vorwärts + steigen)
            try: key = stdscr.getch()
            except curses.error: key = -1

            if key in (ord('q'), ord('Q')): break
            elif key in (ord('t'), ord('T')): send_cmd(conn, state, "takeoff")
            elif key in (ord('l'), ord('L')):
                send_cmd(conn, state, "land")
                kb_vx = kb_vy = kb_yaw = 0
            elif key in (ord('h'), ord('H')):
                send_cmd(conn, state, "hover")
                kb_vx = kb_vy = kb_yaw = 0
            elif key in (ord('e'), ord('E')):
                send_cmd(conn, state, "estop")
                kb_vx = kb_vy = kb_yaw = 0
            # WASD: laterale Bewegung (persistent bis Hover/Land)
            elif key in (ord('w'), ord('W')): kb_vx =  50; send_cmd(conn, state, f"move,{kb_vx},{kb_vy},0,{kb_yaw}")
            elif key in (ord('s'), ord('S')): kb_vx = -50; send_cmd(conn, state, f"move,{kb_vx},{kb_vy},0,{kb_yaw}")
            elif key in (ord('a'), ord('A')): kb_vy = -50; send_cmd(conn, state, f"move,{kb_vx},{kb_vy},0,{kb_yaw}")
            elif key in (ord('d'), ord('D')): kb_vy =  50; send_cmd(conn, state, f"move,{kb_vx},{kb_vy},0,{kb_yaw}")
            # Pfeile: Höhe (diskret) und Yaw (persistent), preserviert vx/vy
            elif key == curses.KEY_UP:    send_cmd(conn, state, f"move,{kb_vx},{kb_vy},50,{kb_yaw}")
            elif key == curses.KEY_DOWN:  send_cmd(conn, state, f"move,{kb_vx},{kb_vy},-50,{kb_yaw}")
            elif key == curses.KEY_LEFT:  kb_yaw =  100; send_cmd(conn, state, f"move,{kb_vx},{kb_vy},0,{kb_yaw}")
            elif key == curses.KEY_RIGHT: kb_yaw = -100; send_cmd(conn, state, f"move,{kb_vx},{kb_vy},0,{kb_yaw}")
            elif key == ord('+'): send_cmd(conn, state, f"move,{kb_vx},{kb_vy},25,{kb_yaw}")
            elif key == ord('-'): send_cmd(conn, state, f"move,{kb_vx},{kb_vy},-25,{kb_yaw}")

            time.sleep(0.05)

    import curses as _c
    _c.wrapper(_draw)


# ─── Hauptprogramm ────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description="UMT Flight Bridge")
    conn_g = ap.add_mutually_exclusive_group(required=True)
    conn_g.add_argument("--tcp",      metavar="HOST:PORT",
                        help="QEMU TCP (z.B. localhost:5555)")
    conn_g.add_argument("--simulate", action="store_true",
                        help="Offline-Physik-Simulation ohne QEMU")
    ap.add_argument("--gz",   action="store_true",
                    help="Echte Gazebo-Sensoren via gz-topic lesen")
    ap.add_argument("--ui",   action="store_true",
                    help="Curses-Steuerungsoberfläche")
    ap.add_argument("--diag", action="store_true",
                    help="IMU-Diagnose: Lage + Motor-Korrektur-Richtung (500ms)")
    ap.add_argument("--log",  metavar="FILE",
                    help="UART-Frames bidirektional loggen (z.B. --log flight.log)")
    ap.add_argument("--ground-truth", action="store_true",
                    help="Gazebo Ground-Truth Pose lesen (/model/X3/pose)")
    ap.add_argument("--auto-takeoff", type=float, metavar="DELAY",
                    help="Nach DELAY Sekunden automatisch CMD:takeoff senden (Demo-Modus)")
    ap.add_argument("--pos-hold", metavar="WORLD",
                    help="Position-Hold via Gazebo-Pose aktivieren (WORLD = Gazebo-World-Name)")
    ap.add_argument("--no-gamepad", action="store_true",
                    help="Gamepad-Thread nicht starten (verhindert stuck-button E-Stop)")
    ap.add_argument("--no-lidar-estop", action="store_true",
                    help="Lidar-min nie <40cm melden (Demo-Modus, verhindert Tumble-E-Stop)")
    args = ap.parse_args()
    global _no_lidar_estop
    _no_lidar_estop = args.no_lidar_estop

    state = DroneState()
    sim   = None

    # ── UART-Logger ───────────────────────────────────────────────────────────
    global _uart_logger
    if args.log:
        _uart_logger = UartLogger(args.log)
        print(f"[Bridge] UART-Log → {args.log}")

    # ── Verbindung ────────────────────────────────────────────────────────────
    if args.tcp:
        parts = args.tcp.rsplit(":", 1)
        host  = parts[0] if len(parts) == 2 else "localhost"
        port  = int(parts[1]) if len(parts) == 2 else 5555
        conn  = UartConnection(host, port)
        conn.connect()
        state.connected = True
    else:
        conn = UartConnection()
        print("[Bridge] Simulations-Modus — kein QEMU")

    # ── Sensoren + Motor-Publisher ────────────────────────────────────────────
    if args.gz:
        print("[Bridge] Lese echte Gazebo-Sensoren (/umt/imu, /umt/baro, /umt/lidar)")
        gz_reader = GazeboSensorReader(state)
        gz_reader.start(ground_truth=args.ground_truth)
        print(f"[Bridge] Starte Motor-Publisher → {MOTOR_TOPIC}")
        motor_pub = GazeboMotorPublisher(state)
        motor_pub.start()
    else:
        sim = PhysicsSimulator(state)

    # ── Threads ───────────────────────────────────────────────────────────────
    if state.connected:
        threading.Thread(target=recv_loop, args=(conn, state), daemon=True).start()

    threading.Thread(target=sensor_loop, args=(conn, state, sim), daemon=True).start()

    # ── Gamepad (Xbox Controller, automatisch erkannt) ────────────────────────
    if not args.no_gamepad:
        gamepad = GamepadThread(state, conn)
        gamepad.start()
    else:
        print("[Bridge] Gamepad deaktiviert (--no-gamepad)", flush=True)

    # ── Auto-Takeoff (Demo-Modus) ─────────────────────────────────────────────
    if args.auto_takeoff is not None:
        def _auto_takeoff():
            time.sleep(args.auto_takeoff)
            print(f"\n[Bridge] auto-takeoff nach {args.auto_takeoff}s")
            send_cmd(conn, state, "takeoff")
        threading.Thread(target=_auto_takeoff, daemon=True).start()

    # ── Position-Hold (Outer Loop) ────────────────────────────────────────────
    if args.pos_hold:
        print(f"[Bridge] Position-Hold aktiv (world={args.pos_hold})")
        pos_hold = PositionHold(state, conn, args.pos_hold)
        pos_hold.start()

    # ── UI ────────────────────────────────────────────────────────────────────
    try:
        if args.diag:
            diag_ui(state, conn)
        elif args.ui:
            curses_ui(state, conn)
        else:
            simple_ui(state, conn)
    except KeyboardInterrupt:
        pass
    finally:
        conn.close()
        if _uart_logger:
            _uart_logger.close()


if __name__ == "__main__":
    main()
