#!/usr/bin/env python3
"""
Rotor-Sticks — 4 weiße Stäbe entlang Drohnen-Body-Z über den Rotoren.

Zeigt Drohnen-Lage visuell ohne Text. Kippt die Drohne, kippen die Stäbe mit.

Quelle:  /world/{world}/dynamic_pose/info (Pose_V)
Ausgabe: /sensors/marker_array (Marker_V, Batch) — 1 Service-Call pro Tick.
"""

import argparse
import threading
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.marker_pb2 import Marker
    from gz.msgs10.marker_v_pb2 import Marker_V
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.boolean_pb2 import Boolean
except ImportError as e:
    raise SystemExit(f"[sticks] gz.transport13/msgs10 fehlt: {e}")


ROTOR_OFFSETS = [
    ( 0.13, -0.22, 0.20),   # FR  — z-Offset > Lidar-Kegelhöhe (16.7cm bei 25cm Abstand)
    ( 0.13,  0.22, 0.20),   # FL
    (-0.13,  0.20, 0.20),   # RL
    (-0.13, -0.20, 0.20),   # RR
]

STICK_LENGTH = 0.35
STICK_RADIUS = 0.006
NS           = "umt_sticks"
RATE_HZ      = 5.0    # War 30 Hz → blockierende service-calls überschwemmten gz-transport-Bus → IMU-Dropout → Watchdog-ESTOP
SERVICE      = "/sensors/marker_array"


def quat_rotate(q, v):
    qx, qy, qz, qw = q
    vx, vy, vz = v
    tx = 2.0 * (qy*vz - qz*vy)
    ty = 2.0 * (qz*vx - qx*vz)
    tz = 2.0 * (qx*vy - qy*vx)
    return (vx + qw*tx + (qy*tz - qz*ty),
            vy + qw*ty + (qz*tx - qx*tz),
            vz + qw*tz + (qx*ty - qy*tx))


class PoseTracker:
    def __init__(self, world: str, model: str = "X3"):
        self.world = world
        self.model = model
        self.pos  = [0.0, 0.0, 0.0]
        self.quat = [0.0, 0.0, 0.0, 1.0]
        self._lock = threading.Lock()
        self._debug_once = True
        self._last_seen = 0.0

    def start(self, node: Node):
        topic = f"/world/{self.world}/dynamic_pose/info"
        if not node.subscribe(Pose_V, topic, self._cb):
            raise SystemExit(f"[sticks] subscribe {topic} fehlgeschlagen")
        print(f"[sticks] abonniert {topic}", flush=True)

    def _cb(self, msg):
        if self._debug_once:
            names = [p.name for p in msg.pose][:10]
            print(f"[sticks] Pose-Namen: {names}", flush=True)
            self._debug_once = False
        for p in msg.pose:
            if p.name == self.model:
                with self._lock:
                    self.pos = [p.position.x, p.position.y, p.position.z]
                    self.quat = [p.orientation.x, p.orientation.y,
                                 p.orientation.z, p.orientation.w]
                    self._last_seen = time.monotonic()
                return

    def snapshot(self):
        with self._lock:
            return list(self.pos), list(self.quat), self._last_seen


def fill_stick(m: Marker, mid: int, center, quat):
    m.ns = NS
    m.id = mid
    m.action = Marker.ADD_MODIFY
    m.type = Marker.CYLINDER
    m.lifetime.sec = 0
    m.lifetime.nsec = 600_000_000  # 600ms: überbrückt 5Hz-Intervall (200ms) mit 3× Puffer
    m.pose.position.x = center[0]
    m.pose.position.y = center[1]
    m.pose.position.z = center[2]
    m.pose.orientation.x = quat[0]
    m.pose.orientation.y = quat[1]
    m.pose.orientation.z = quat[2]
    m.pose.orientation.w = quat[3]
    m.scale.x = STICK_RADIUS * 2.0
    m.scale.y = STICK_RADIUS * 2.0
    m.scale.z = STICK_LENGTH
    m.material.ambient.r  = 0.9
    m.material.ambient.g  = 0.95
    m.material.ambient.b  = 1.0
    m.material.ambient.a  = 1.0
    m.material.diffuse.r  = 1.0
    m.material.diffuse.g  = 1.0
    m.material.diffuse.b  = 1.0
    m.material.diffuse.a  = 1.0
    m.material.emissive.r = 0.85
    m.material.emissive.g = 0.9
    m.material.emissive.b = 1.0
    m.material.emissive.a = 1.0


def main():
    p = argparse.ArgumentParser(description="Render body-Z rotor sticks as markers")
    p.add_argument("--world", default="umt_slap_arena")
    p.add_argument("--model", default="X3")
    args = p.parse_args()

    tracker = PoseTracker(args.world, args.model)
    node = Node()
    tracker.start(node)

    print(f"[sticks] publiziere Batch → {SERVICE} @ {RATE_HZ:.0f} Hz", flush=True)
    dt = 1.0 / RATE_HZ
    half_len = STICK_LENGTH * 0.5
    tick = 0

    while True:
        t0 = time.monotonic()
        pos, quat, last_seen = tracker.snapshot()

        if last_seen == 0.0:
            # Noch keine Pose empfangen
            time.sleep(dt)
            continue

        body_z = quat_rotate(quat, (0.0, 0.0, 1.0))

        batch = Marker_V()
        for i, off in enumerate(ROTOR_OFFSETS):
            rel = quat_rotate(quat, off)
            center = (
                pos[0] + rel[0] + body_z[0] * half_len,
                pos[1] + rel[1] + body_z[1] * half_len,
                pos[2] + rel[2] + body_z[2] * half_len,
            )
            fill_stick(batch.marker.add(), i + 1, center, quat)

        try:
            node.request(SERVICE, batch, Marker_V, Boolean, 30)
        except Exception as e:
            if tick == 0:
                print(f"[sticks] request error: {e}", flush=True)

        tick += 1
        if tick % 60 == 0:
            age = time.monotonic() - last_seen
            print(f"[sticks] tick={tick} pos=({pos[0]:+.2f},{pos[1]:+.2f},{pos[2]:+.2f}) "
                  f"pose_age={age*1000:.0f}ms", flush=True)

        rem = dt - (time.monotonic() - t0)
        if rem > 0:
            time.sleep(rem)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[sticks] beendet")
