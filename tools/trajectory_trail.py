#!/usr/bin/env python3
"""
Trajectory-Trail — visualisiert die letzten ~2s der Drohnen-Position als
Farb-Faden (Spheres per /marker Service).

Warum: Ein sichtbarer Abdruck "wo war die Drohne wirklich" macht sofort
sichtbar, wie hart die Drohne vom Slap weggedrückt wird — und wie schnell
der Position-Hold sie zurückzieht. Farbe kodiert Abstand zum Ziel (grün=
auf Position, rot=weit weg).

Quelle:
  - Gazebo /world/{world}/dynamic_pose/info (Pose_V)

Aufruf:
  python3 tools/trajectory_trail.py --world umt_slap_arena
"""

import argparse
import math
import threading
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.marker_pb2 import Marker
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.msgs10.empty_pb2 import Empty
except ImportError as e:
    raise SystemExit(f"[trail] gz.transport13/msgs10 fehlt: {e}")


MARKER_NS     = "umt_trail"
MARKER_RADIUS = 0.05   # m
N_POINTS      = 40     # Anzahl Trail-Punkte
SAMPLE_HZ     = 20.0   # 40 Punkte / 20 Hz = 2s Fenster
TARGET_RANGE  = 0.5    # m — volle Rot-Sättigung bei diesem Abstand


class PoseTracker:
    def __init__(self, world: str, model: str = "X3"):
        self.world = world
        self.model = model
        self.pos = [0.0, 0.0, 0.0]
        self._lock = threading.Lock()
        self._valid = False

    def start(self, node: Node):
        topic = f"/world/{self.world}/dynamic_pose/info"
        if not node.subscribe(Pose_V, topic, self._cb):
            raise SystemExit(f"[trail] subscribe {topic} fehlgeschlagen")
        print(f"[trail] abonniert {topic}")

    def _cb(self, msg: Pose_V):
        for p in msg.pose:
            if p.name == self.model:
                with self._lock:
                    self.pos = [p.position.x, p.position.y, p.position.z]
                    self._valid = True
                return

    def snapshot(self):
        with self._lock:
            return list(self.pos), self._valid


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def build_sphere(mid: int, pos, color):
    m = Marker()
    m.ns = MARKER_NS
    m.id = mid
    m.action = Marker.ADD_MODIFY
    m.type = Marker.SPHERE
    m.lifetime.sec = 0
    m.lifetime.nsec = 300_000_000
    m.pose.position.x = pos[0]
    m.pose.position.y = pos[1]
    m.pose.position.z = pos[2]
    m.pose.orientation.w = 1.0
    m.scale.x = MARKER_RADIUS * 2.0
    m.scale.y = MARKER_RADIUS * 2.0
    m.scale.z = MARKER_RADIUS * 2.0
    r, g, b, a = color
    m.material.ambient.r = r * 0.5
    m.material.ambient.g = g * 0.5
    m.material.ambient.b = b * 0.5
    m.material.ambient.a = a
    m.material.diffuse.r = r
    m.material.diffuse.g = g
    m.material.diffuse.b = b
    m.material.diffuse.a = a
    m.material.emissive.r = r * 0.6
    m.material.emissive.g = g * 0.6
    m.material.emissive.b = b * 0.6
    m.material.emissive.a = a
    return m


def main():
    p = argparse.ArgumentParser(description="Render drone trajectory trail as markers")
    p.add_argument("--world", default="umt_slap_arena", help="Gazebo world name")
    p.add_argument("--model", default="X3", help="Gazebo model name")
    p.add_argument("--target-x", type=float, default=0.0, help="Hold-Target X (m)")
    p.add_argument("--target-y", type=float, default=0.0, help="Hold-Target Y (m)")
    args = p.parse_args()

    tracker = PoseTracker(args.world, args.model)
    node = Node()
    tracker.start(node)

    service = "/marker"
    print(f"[trail] publiziere auf Service '{service}' @ {SAMPLE_HZ:.0f} Hz")

    # Ring-Buffer für Trail-Punkte
    trail = []
    dt = 1.0 / SAMPLE_HZ

    while True:
        t0 = time.monotonic()
        pos, valid = tracker.snapshot()
        if valid:
            trail.append(pos)
            if len(trail) > N_POINTS:
                trail.pop(0)

            # Publiziere alle Punkte mit Fade (neueste = voll, älteste = leise)
            for idx, pt in enumerate(trail):
                # Abstand zum Target (horizontal)
                dx = pt[0] - args.target_x
                dy = pt[1] - args.target_y
                err = math.sqrt(dx * dx + dy * dy)
                x = clamp(err / TARGET_RANGE, 0.0, 1.0)
                # grün → rot
                r = x
                g = 1.0 - 0.4 * x
                b = 0.0
                # Alter: neueste volle Alpha, älteste fade
                age = idx / max(1, N_POINTS - 1)
                alpha = 0.15 + 0.8 * age
                try:
                    node.request(service, build_sphere(idx, pt, (r, g, b, alpha)),
                                 Marker, Empty, 50)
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
        print("\n[trail] beendet")
