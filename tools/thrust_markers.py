#!/usr/bin/env python3
"""
Thrust-Markers — visualisiert PID-Motor-Korrekturen als Balken über den Rotoren.

Jeder Rotor bekommt einen vertikalen Zylinder (body-frame +Z), dessen Länge
die Abweichung vom Hover-Baseline zeigt. Farbe ändert sich von blau (unter-
steuert) über grün (nominal) zu rot (übersteuert).

Quellen:
  - Kernel-Telemetrie über TCP (MOTOR:-Frames)
  - Gazebo-Pose über /model/X3/pose (Drohnen-Lage für korrekte Rotor-Positionen)

Ziel:
  - Publiziert gz.msgs.Marker an den /marker Service (@30 Hz)

Aufruf:
  python3 tools/thrust_markers.py --tcp localhost:5557
"""

import argparse
import math
import re
import socket
import threading
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.marker_pb2 import Marker
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.empty_pb2 import Empty
except ImportError as e:
    raise SystemExit(f"[markers] gz.transport13/msgs10 fehlt: {e}")


# ─── Kernel-Konstanten (match src/flight/controller_hart.rs) ─────────────────

HOVER_BASE = 656.0    # rad/s
MAX_DELTA  = 100.0    # ±100 rad/s Abweichung → volle Marker-Länge

# Rotor-Offsets im X3 Body-Frame (aus SDF, relativ zur base_link-Pose):
# Kernel-Reihenfolge: [m0=FR, m1=FL, m2=RL, m3=RR]
ROTOR_OFFSETS = [
    ( 0.13, -0.22, 0.05),   # m0 = FR
    ( 0.13,  0.22, 0.05),   # m1 = FL
    (-0.13,  0.20, 0.05),   # m2 = RL
    (-0.13, -0.20, 0.05),   # m3 = RR
]
ROTOR_LABELS = ["FR", "FL", "RL", "RR"]

# Marker-Geometrie
MARKER_NS         = "umt_thrust"
MARKER_MAX_LENGTH = 0.8   # m (bei MAX_DELTA)
MARKER_RADIUS     = 0.022 # m


# ─── Telemetrie-Parser ───────────────────────────────────────────────────────

class MotorTelemetry:
    """Liest MOTOR:-Frames vom Kernel-UART (TCP)."""

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.motors = [HOVER_BASE] * 4
        self._active = True
        self._re = re.compile(r"^MOTOR:(\d+),(\d+),(\d+),(\d+)")

    def start(self):
        t = threading.Thread(target=self._run, daemon=True)
        t.start()

    def _connect(self):
        while self._active:
            try:
                s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                s.settimeout(2.0)
                s.connect((self.host, self.port))
                s.settimeout(None)
                print(f"[markers] verbunden mit Kernel-UART {self.host}:{self.port}")
                return s
            except OSError:
                time.sleep(1.0)
        return None

    def _run(self):
        s = self._connect()
        if s is None:
            return
        buf = b""
        while self._active:
            try:
                chunk = s.recv(4096)
                if not chunk:
                    s = self._connect()
                    continue
                buf += chunk
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode("utf-8", errors="ignore").strip()
                    m = self._re.match(text)
                    if m:
                        self.motors = [float(m.group(i)) for i in (1, 2, 3, 4)]
            except OSError:
                s = self._connect()
                if s is None:
                    return


# ─── Pose-Subscriber ─────────────────────────────────────────────────────────

class DronePose:
    """Liest /world/{world}/dynamic_pose/info (Pose_V) und hält die Modell-Pose vor."""

    def __init__(self, world: str, model_name: str = "X3"):
        self.world = world
        self.model_name = model_name
        # Position + Quaternion (x,y,z,w)
        self.pos  = [0.0, 0.0, 0.0]
        self.quat = [0.0, 0.0, 0.0, 1.0]
        self._lock = threading.Lock()

    def start(self, node: Node):
        topic = f"/world/{self.world}/dynamic_pose/info"
        if not node.subscribe(Pose_V, topic, self._cb):
            raise SystemExit(f"[markers] subscribe {topic} fehlgeschlagen")
        print(f"[markers] abonniert {topic}")

    def _cb(self, msg: Pose_V):
        # Pose_V enthält eine Pose pro Link. Wir suchen die Model-Root-Pose
        # (name == model_name oder die erste Pose).
        for p in msg.pose:
            if p.name == self.model_name:
                with self._lock:
                    self.pos = [p.position.x, p.position.y, p.position.z]
                    self.quat = [p.orientation.x, p.orientation.y,
                                 p.orientation.z, p.orientation.w]
                return
        # Fallback: erste Pose (meist Base)
        if msg.pose:
            p = msg.pose[0]
            with self._lock:
                self.pos = [p.position.x, p.position.y, p.position.z]
                self.quat = [p.orientation.x, p.orientation.y,
                             p.orientation.z, p.orientation.w]

    def snapshot(self):
        with self._lock:
            return list(self.pos), list(self.quat)


# ─── Quaternion-Mathe (ohne numpy) ───────────────────────────────────────────

def quat_rotate(q, v):
    """Rotiere Vektor v=(x,y,z) mit Quaternion q=(x,y,z,w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # v' = v + 2 * q_vec × (q_vec × v + qw*v)
    tx = 2.0 * (qy*vz - qz*vy)
    ty = 2.0 * (qz*vx - qx*vz)
    tz = 2.0 * (qx*vy - qy*vx)
    return (
        vx + qw*tx + (qy*tz - qz*ty),
        vy + qw*ty + (qz*tx - qx*tz),
        vz + qw*tz + (qx*ty - qy*tx),
    )


# ─── Marker-Publisher ────────────────────────────────────────────────────────

def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def build_marker(marker_id: int, world: str, pos_world, quat, length: float,
                 color_rgba):
    """Erzeugt einen Zylinder-Marker, Mitte bei pos_world, Achse entlang body-Z."""
    m = Marker()
    m.ns = MARKER_NS
    m.id = marker_id
    m.action = Marker.ADD_MODIFY
    m.type = Marker.CYLINDER
    m.lifetime.sec = 0
    m.lifetime.nsec = 500_000_000   # 0.5 s — wird alle 33 ms neu publiziert
    m.pose.position.x = pos_world[0]
    m.pose.position.y = pos_world[1]
    m.pose.position.z = pos_world[2]
    m.pose.orientation.x = quat[0]
    m.pose.orientation.y = quat[1]
    m.pose.orientation.z = quat[2]
    m.pose.orientation.w = quat[3]
    # CYLINDER: scale.x/y = Durchmesser, scale.z = Länge
    m.scale.x = MARKER_RADIUS * 2.0
    m.scale.y = MARKER_RADIUS * 2.0
    m.scale.z = max(length, 0.001)
    r, g, b, a = color_rgba
    m.material.ambient.r  = r * 0.6
    m.material.ambient.g  = g * 0.6
    m.material.ambient.b  = b * 0.6
    m.material.ambient.a  = a
    m.material.diffuse.r  = r
    m.material.diffuse.g  = g
    m.material.diffuse.b  = b
    m.material.diffuse.a  = a
    m.material.emissive.r = r * 0.4
    m.material.emissive.g = g * 0.4
    m.material.emissive.b = b * 0.4
    m.material.emissive.a = a
    return m


def delta_to_color(delta: float):
    """delta in [-MAX_DELTA, +MAX_DELTA] → Farbverlauf blau→grün→rot."""
    x = clamp(delta / MAX_DELTA, -1.0, 1.0)
    if x >= 0:
        # grün (0) → rot (1)
        return (x, 1.0 - 0.3*x, 0.0, 0.95)
    else:
        # grün (0) → blau (-1)
        a = -x
        return (0.0, 1.0 - 0.3*a, a, 0.95)


def main():
    p = argparse.ArgumentParser(description="Visualize PID thrust corrections as markers")
    p.add_argument("--tcp",  default="localhost:5557", help="Kernel UART TCP host:port")
    p.add_argument("--rate", type=float, default=30.0, help="Marker update rate (Hz)")
    p.add_argument("--world", default="umt_slap_arena", help="Gazebo world name")
    p.add_argument("--model", default="X3", help="Gazebo model name")
    args = p.parse_args()

    host, port = args.tcp.split(":")
    port = int(port)

    # Kernel-Telemetrie
    telem = MotorTelemetry(host, port)
    telem.start()

    # Gazebo-Pose
    pose = DronePose(args.world, args.model)
    node = Node()
    pose.start(node)

    # Marker-Service
    service = "/marker"
    print(f"[markers] publiziere auf Service '{service}' @ {args.rate:.0f} Hz")

    dt = 1.0 / args.rate
    while True:
        t0 = time.monotonic()

        motors = telem.motors
        pos, quat = pose.snapshot()

        # Drohnen-Up-Vektor in Welt-Koordinaten
        body_z = quat_rotate(quat, (0.0, 0.0, 1.0))

        for i in range(4):
            delta = motors[i] - HOVER_BASE
            # Länge: Betrag skaliert, Minimum 0.02 für Sichtbarkeit
            length = clamp(abs(delta) / MAX_DELTA, 0.0, 1.0) * MARKER_MAX_LENGTH
            length = max(length, 0.03)

            # Rotor-Position in Welt-Frame
            rel = quat_rotate(quat, ROTOR_OFFSETS[i])
            # Zylinder-Mitte: Rotor-Pos + body_z * (length/2)
            half = length * 0.5
            center = (
                pos[0] + rel[0] + body_z[0] * half,
                pos[1] + rel[1] + body_z[1] * half,
                pos[2] + rel[2] + body_z[2] * half,
            )

            color = delta_to_color(delta)
            m = build_marker(i, args.model, center, quat, length, color)
            # Service-Aufruf mit 50 ms Timeout (req=Marker, rep=Empty)
            try:
                _ok, _rep = node.request(service, m, Marker, Empty, 50)
            except Exception:
                pass

        elapsed = time.monotonic() - t0
        rem = dt - elapsed
        if rem > 0:
            time.sleep(rem)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[markers] beendet")
