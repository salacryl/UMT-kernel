#!/usr/bin/env python3
"""Streamt X3-Pose aus /world/<world>/dynamic_pose/info zeilenweise auf stdout.
Wird von slap_trigger.py als Subprocess gestartet, um den gz-transport
subscribe/request-Konflikt zu umgehen."""
import sys
import time

from gz.transport13 import Node
from gz.msgs10.pose_v_pb2 import Pose_V

world = sys.argv[1] if len(sys.argv) > 1 else "umt_slap_arena"
model = sys.argv[2] if len(sys.argv) > 2 else "X3"

node = Node()

def cb(msg):
    for p in msg.pose:
        if p.name == model:
            print(f"{p.position.x:.4f} {p.position.y:.4f} {p.position.z:.4f} "
                  f"{p.orientation.x:.4f} {p.orientation.y:.4f} "
                  f"{p.orientation.z:.4f} {p.orientation.w:.4f}",
                  flush=True)
            return

node.subscribe(Pose_V, f"/world/{world}/dynamic_pose/info", cb)
while True:
    time.sleep(1.0)
