#!/usr/bin/env python3
"""
Slap-Trigger (auto) — animierter seitlicher Kraft-Impuls.

Ablauf je Slap:
  1) Windup:  Magenta-Kugel fliegt aus Osten (–Y, 3 m entfernt) zur Drohne (0.6 s)
  2) Impact:  Kraft-Impuls (duration_s) parallel zur letzten Ball-Position
  3) Pass-through: Ball fliegt durch die Drohne nach Westen aus (0.4 s)

Aufruf (in run-slap-demo.sh):
  python3 tools/slap_trigger.py --delay 1 --interval 10 --magnitude 20
"""

import argparse
import os
import subprocess
import sys
import threading
import time

try:
    from gz.transport13 import Node
    from gz.msgs10.entity_wrench_pb2 import EntityWrench
    from gz.msgs10.entity_pb2 import Entity
    from gz.msgs10.pose_pb2 import Pose
    from gz.msgs10.boolean_pb2 import Boolean
except ImportError as e:
    raise SystemExit(f"[slap] gz.transport13/msgs10 fehlt: {e}")

SLAP_BALL_MODEL = "slap_ball"  # SDF-Modell in umt_world_slap.sdf
SLAP_BALL_HIDE_Z = -50.0        # Versteckposition unter dem Boden

# ─── Defaults ────────────────────────────────────────────────────────────────

DEFAULT_WORLD     = "umt_slap_arena"
DEFAULT_LINK      = "X3::X3/base_link"
DEFAULT_MAGNITUDE = 30.0
DEFAULT_DURATION  = 0.10
PUBLISH_RATE_HZ   = 1000

# Slap kommt aus Osten (–Y) → drückt nach Westen
SLAP_DIR = (0.0, -1.0, 0.0)

# Ball-Animation: Ball kommt aus +Y (gegen SLAP_DIR) und drückt nach -Y
BALL_START_DIST   = 3.0    # Start entgegen der Schlagrichtung
BALL_END_DIST     = 3.0    # Ende in Schlagrichtung
WINDUP_DURATION   = 0.25   # s — schneller Anflug für Impact-Feeling
PASSTHROUGH_DUR   = 0.25   # s — Durchflug
ANIM_RATE_HZ      = 40.0
BALL_RADIUS       = 0.15


class DronePose:
    """Pose-Reader via Subprocess. gz-transport Python-Bindung bricht request(),
    wenn im selben Prozess subscribe() auf einem Node läuft — daher externer
    Streamer."""
    def __init__(self, world: str, model: str = "X3"):
        self.world = world
        self.model = model
        self._lock = threading.Lock()
        self.pos = [0.0, 0.0, 1.0]
        self._proc = None

    def start(self, _node=None):
        streamer = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "_pose_streamer.py")
        self._proc = subprocess.Popen(
            [sys.executable, streamer, self.world, self.model],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
            bufsize=1)
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        for line in self._proc.stdout:
            parts = line.strip().split()
            if len(parts) >= 3:
                try:
                    with self._lock:
                        self.pos = [float(parts[0]), float(parts[1]),
                                    float(parts[2])]
                except ValueError:
                    pass

    def snapshot(self):
        with self._lock:
            return list(self.pos)


def build_pose(x, y, z) -> Pose:
    msg = Pose()
    msg.name = SLAP_BALL_MODEL
    msg.position.x = x
    msg.position.y = y
    msg.position.z = z
    msg.orientation.w = 1.0
    return msg


def build_wrench(link: str, fx, fy, fz) -> EntityWrench:
    msg = EntityWrench()
    msg.entity.name = link
    msg.entity.type = Entity.LINK
    msg.wrench.force.x = fx
    msg.wrench.force.y = fy
    msg.wrench.force.z = fz
    return msg


_ball_stats = {"ok": 0, "fail": 0}
_pose_service = None  # wird in main aus args.world gesetzt

def send_ball(node, x, y, z, _lifetime_s=None, timeout_ms=100):
    """Teleportiert slap_ball via /world/<world>/set_pose (Python in-process,
    kein Subprocess — bei 40Hz entstehen sonst Race-Conditions)."""
    try:
        result = node.request(_pose_service, build_pose(x, y, z),
                              Pose, Boolean, timeout_ms)
        # Python-Binding: (call_ok, reply_msg) oder nur (call_ok,)
        ok = bool(result[0]) if result else False
        _ball_stats["ok" if ok else "fail"] += 1
    except Exception as e:
        _ball_stats["fail"] += 1
        if _ball_stats["fail"] <= 3:
            print(f"[slap] pose err: {e}", flush=True)


def fire_slap(node, pub, link, pose, magnitude, duration_s):
    dt_anim = 1.0 / ANIM_RATE_HZ

    # Ball-Richtung: entgegen der Force-Richtung anfliegen, dann durch
    # SLAP_DIR ist die Kraftrichtung → Ball kommt aus -SLAP_DIR
    dx, dy, dz = -SLAP_DIR[0], -SLAP_DIR[1], -SLAP_DIR[2]

    # 1) Windup: Ball fliegt aus -SLAP_DIR zur Drohne
    steps = max(1, int(WINDUP_DURATION * ANIM_RATE_HZ))
    for i in range(steps + 1):
        t = i / steps
        dp = pose.snapshot()
        d = BALL_START_DIST * (1.0 - t) + BALL_RADIUS * t
        send_ball(node, dp[0] + dx * d, dp[1] + dy * d, dp[2] + dz * d)
        time.sleep(dt_anim)

    # 2) Impact: Ball an Drohne + Force-Impuls
    dp = pose.snapshot()
    send_ball(node, dp[0] + dx * BALL_RADIUS, dp[1] + dy * BALL_RADIUS, dp[2] + dz * BALL_RADIUS)
    fx = SLAP_DIR[0] * magnitude
    fy = SLAP_DIR[1] * magnitude
    fz = SLAP_DIR[2] * magnitude
    msg  = build_wrench(link, fx, fy, fz)
    zero = build_wrench(link, 0, 0, 0)
    dt_force = 1.0 / PUBLISH_RATE_HZ
    t_end = time.monotonic() + duration_s
    while time.monotonic() < t_end:
        pub.publish(msg)
        time.sleep(dt_force)
    pub.publish(zero)

    # 3) Pass-through: Ball fliegt in SLAP_DIR weiter
    steps = max(1, int(PASSTHROUGH_DUR * ANIM_RATE_HZ))
    for i in range(steps + 1):
        t = i / steps
        dp = pose.snapshot()
        d = BALL_RADIUS + (BALL_END_DIST + BALL_RADIUS) * t
        send_ball(node, dp[0] - dx * d, dp[1] - dy * d, dp[2] - dz * d)
        time.sleep(dt_anim)

    # 4) Ball verstecken
    send_ball(node, 0.0, 0.0, SLAP_BALL_HIDE_Z)


def main():
    p = argparse.ArgumentParser(description="Auto-Slap X3 from the side")
    p.add_argument("--world",     default=DEFAULT_WORLD)
    p.add_argument("--link",      default=DEFAULT_LINK)
    p.add_argument("--magnitude", type=float, default=DEFAULT_MAGNITUDE)
    p.add_argument("--duration",  type=float, default=DEFAULT_DURATION)
    p.add_argument("--delay",     type=float, default=1.0,
                   help="Wartezeit (s) nach Start bis zum ersten Slap")
    p.add_argument("--interval",  type=float, default=8.0,
                   help="Abstand zwischen Slaps (s). 0 = nur einmal")
    args = p.parse_args()

    global _pose_service
    _pose_service = f"/world/{args.world}/set_pose"

    node = Node()
    pub  = node.advertise(f"/world/{args.world}/wrench", EntityWrench)
    pose = DronePose(args.world)
    pose.start(node)

    # Ball sofort verstecken — er könnte in der SDF sichtbar spawnen
    send_ball(node, 0.0, 0.0, SLAP_BALL_HIDE_Z)

    print(f"[slap] warte {args.delay}s auf Hover...")
    time.sleep(args.delay)

    n = 0
    while True:
        n += 1
        dp = pose.snapshot()
        print(f"[slap] #{n}  {args.magnitude:.0f} N  {int(args.duration*1000)} ms  "
              f"pos=({dp[0]:.2f},{dp[1]:.2f},{dp[2]:.2f})  "
              f"marker ok/fail={_ball_stats['ok']}/{_ball_stats['fail']}")
        fire_slap(node, pub, args.link, pose, args.magnitude, args.duration)
        print(f"[slap] stats after #{n}: ok={_ball_stats['ok']} fail={_ball_stats['fail']}", flush=True)
        if args.interval <= 0:
            break
        # Windup+Passthrough haben schon ~1s verbraucht
        rem = args.interval - (WINDUP_DURATION + PASSTHROUGH_DUR)
        if rem > 0:
            time.sleep(rem)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[slap] beendet")
