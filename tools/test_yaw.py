#!/usr/bin/env python3
"""
UMT Yaw Stability Test
========================
Startet Gazebo + QEMU, hebt ab, kommandiert volle Yaw-Rotation und
überwacht ob die Drohne kippt (|pitch| oder |roll| > 30°).

Usage:
  python3 tools/test_yaw.py              # Gazebo muss laufen
  python3 tools/test_yaw.py --no-build   # kein rebuild
  python3 tools/test_yaw.py --yaw-rate 35  # custom yaw rate (×100)
"""

import argparse, math, os, signal, socket, subprocess, sys
import threading, time, re
from dataclasses import dataclass, field
from typing import List, Optional

QEMU_PORT   = 5558
BIOS_WAIT   = 4.0
SENSOR_HZ   = 100
KERNEL      = "target/riscv64gc-unknown-none-elf/release/hello_riscv"

GREEN  = "\033[32m"; RED = "\033[31m"; YELLOW = "\033[33m"
CYAN   = "\033[36m"; NC  = "\033[0m";  BOLD   = "\033[1m"

# ─── Telemetry ───────────────────────────────────────────────────────────────

@dataclass
class Telemetry:
    _lock: object = field(default_factory=threading.Lock)
    motors: list = field(default_factory=list)
    modes: list = field(default_factory=list)
    dbg_frames: list = field(default_factory=list)
    gt_samples: list = field(default_factory=list)
    imu_samples: list = field(default_factory=list)

    def record_motor(self, vals):
        with self._lock: self.motors.append((time.monotonic(), vals))
    def record_mode(self, mode):
        with self._lock: self.modes.append((time.monotonic(), mode))
    def record_dbg(self, vals):
        with self._lock: self.dbg_frames.append((time.monotonic(), vals))
    def record_gt(self, x, y, z, roll, pitch, yaw):
        with self._lock: self.gt_samples.append((time.monotonic(), x, y, z, roll, pitch, yaw))
    def record_imu(self, roll, pitch, yaw):
        with self._lock: self.imu_samples.append((time.monotonic(), roll, pitch, yaw))
    def last_mode(self):
        with self._lock: return self.modes[-1][1] if self.modes else None
    def last_motors(self):
        with self._lock: return self.motors[-1][1] if self.motors else None
    def any_mode(self, target):
        with self._lock: return any(m == target for _, m in self.modes)
    def motor_count(self):
        with self._lock: return len(self.motors)

# ─── QEMU ────────────────────────────────────────────────────────────────────

def start_qemu(port):
    return subprocess.Popen(
        ["qemu-system-riscv64", "-machine", "virt", "-smp", "5",
         "-bios", "default", "-kernel", KERNEL, "-nographic", "-monitor", "none",
         "-chardev", f"socket,id=uart0,host=127.0.0.1,port={port},server=on,wait=on",
         "-serial", "chardev:uart0"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, preexec_fn=os.setsid)

def tcp_connect(host, port, timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            s = socket.socket(); s.settimeout(1.0)
            s.connect((host, port)); s.settimeout(None); return s
        except OSError: time.sleep(0.05)
    raise TimeoutError(f"TCP {host}:{port} timeout")

# ─── Frame parsing ───────────────────────────────────────────────────────────

def parse_frame(line, telem):
    if line.startswith("MOTOR:"):
        try:
            vals = [int(x) for x in line[6:].split(",")]
            if len(vals) == 4: telem.record_motor(vals)
        except ValueError: pass
    elif line.startswith("MODE:"): telem.record_mode(line[5:].strip())
    elif line.startswith("DBG:"):
        try:
            vals = [int(x) for x in line[4:].split(",")]
            if len(vals) == 12: telem.record_dbg([v/100.0 for v in vals])
        except ValueError: pass

def recv_thread(sock_file, telem, stop):
    while not stop.is_set():
        try:
            raw = sock_file.readline()
            if not raw: break
            line = raw.rstrip(b"\r\n").decode("ascii", errors="replace")
            if line: parse_frame(line, telem)
        except OSError: break

def sensor_send_thread(sock, telem, stop, gz_state):
    interval = 1.0 / SENSOR_HZ
    while not stop.is_set():
        t0 = time.monotonic()
        try:
            if gz_state:
                with gz_state["lock"]:
                    r,p,y = gz_state["roll"],gz_state["pitch"],gz_state["yaw"]
                    ax,ay,az = gz_state["ax"],gz_state["ay"],gz_state["az"]
                    gx,gy,gzv = gz_state["gx"],gz_state["gy"],gz_state["gz"]
                    alt = gz_state["alt"]
                    lid = gz_state["lidar"]
                telem.record_imu(r, p, y)
                fp = lambda v: int(v * 10000)
                imu = f"IMU:{fp(r)},{fp(p)},{fp(y)},{fp(ax)},{fp(ay)},{fp(az)},{fp(gx)},{fp(gy)},{fp(gzv)}"
                baro = f"BARO:{int(alt*100)}"
                lidar_s = f"LIDAR:{','.join(str(int(v*100)) for v in lid)}"
            else:
                imu = "IMU:0,0,0,0,0,-98100,0,0,0"
                baro = "BARO:200"
                lidar_s = "LIDAR:1500,1500,1500,1500,1500"
            for frame in (imu, baro, lidar_s):
                sock.sendall((frame + "\r\n").encode())
        except OSError: break
        rem = interval - (time.monotonic() - t0)
        if rem > 0: time.sleep(rem)

# ─── Gazebo helpers ──────────────────────────────────────────────────────────

def _quat_to_euler(qx, qy, qz, qw):
    sinr = 2*(qw*qx+qy*qz); cosr = 1-2*(qx*qx+qy*qy)
    roll = math.atan2(sinr, cosr)
    sinp = 2*(qw*qy-qz*qx); pitch = math.asin(max(-1,min(1,sinp)))
    siny = 2*(qw*qz+qx*qy); cosy = 1-2*(qy*qy+qz*qz)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw

def _extract_struct_fields(lines, struct):
    result = {}; inside = False
    for line in lines:
        if f"{struct} {{" in line or f"{struct}{{" in line: inside = True
        if inside:
            for axis in ("x","y","z","w"):
                m = re.search(rf'\b{axis}\s*:\s*([\-\d\.eE+]+)', line)
                if m: result[axis] = float(m.group(1))
            if "}" in line and inside: inside = False
    return result

def _extract_field(lines, name):
    for line in lines:
        m = re.match(rf'^\s*{re.escape(name)}\s*:\s*(.+)$', line)
        if m: return m.group(1).strip()
    return None

P0 = 101325.0

def gz_topic_reader(topic, handler, stop):
    while not stop.is_set():
        try:
            proc = subprocess.Popen(["gz","topic","-e","-t",topic],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
            buf = []
            for line in proc.stdout:
                if stop.is_set(): break
                line = line.rstrip()
                if line == "":
                    if buf:
                        try: handler(buf)
                        except: pass
                        buf = []
                else: buf.append(line)
            proc.terminate(); proc.wait(timeout=2)
        except FileNotFoundError: return
        except: time.sleep(1.0) if not stop.is_set() else None

def start_gazebo_readers(gz_state, telem, stop):
    def on_imu(lines):
        orient = _extract_struct_fields(lines, "orientation")
        angvel = _extract_struct_fields(lines, "angular_velocity")
        linacc = _extract_struct_fields(lines, "linear_acceleration")
        if not orient or not angvel or not linacc: return
        qx,qy,qz,qw = (orient.get(k,0.0) for k in "xyzw")
        if qw==0: qw=1.0
        r,p,y = _quat_to_euler(qx,qy,qz,qw)
        with gz_state["lock"]:
            gz_state.update({"roll":r,"pitch":p,"yaw":y,
                "ax":linacc.get("x",0),"ay":linacc.get("y",0),"az":linacc.get("z",-9.81),
                "gx":angvel.get("x",0),"gy":angvel.get("y",0),"gz":angvel.get("z",0)})

    def on_baro(lines):
        val = _extract_field(lines, "pressure")
        if val is None: return
        try:
            alt = 44330.0 * (1.0 - (float(val)/P0)**0.1903)
            with gz_state["lock"]: gz_state["alt"] = max(0.0, alt)
        except ValueError: pass

    def on_pose(lines):
        pos = _extract_struct_fields(lines, "position")
        orient = _extract_struct_fields(lines, "orientation")
        if not pos or not orient: return
        qx,qy,qz,qw = (orient.get(k,0.0) for k in "xyzw")
        if qw==0: qw=1.0
        r,p,y = _quat_to_euler(qx,qy,qz,qw)
        telem.record_gt(pos.get("x",0),pos.get("y",0),pos.get("z",0),r,p,y)

    for topic, handler in [("/umt/imu",on_imu),("/umt/baro",on_baro),("/model/X3/pose",on_pose)]:
        threading.Thread(target=gz_topic_reader, args=(topic,handler,stop), daemon=True).start()

def start_motor_publisher(telem, stop):
    try:
        from gz.transport13 import Node
        from gz.msgs10.actuators_pb2 import Actuators
    except Exception as e:
        print(f"  [MotorPub] gz.transport13 nicht verfügbar: {e}"); return
    def _run():
        node = Node(); pub = node.advertise("/X3/gazebo/command/motor_speed", Actuators)
        time.sleep(0.3)
        while not stop.is_set():
            t0 = time.monotonic()
            motors = telem.last_motors(); mode = telem.last_mode()
            if motors and mode not in (None,"idle","estop"):
                fr,fl,rl,rr = [min(float(m),800.0) for m in motors]
                vels = [fr, rl, fl, rr]
            else: vels = [0.0]*4
            msg = Actuators(); msg.velocity.extend(vels); pub.publish(msg)
            rem = 0.02 - (time.monotonic()-t0)
            if rem > 0: time.sleep(rem)
    threading.Thread(target=_run, daemon=True).start()
    print(f"  [MotorPub] 50Hz → /X3/gazebo/command/motor_speed")

# ─── Yaw Test ────────────────────────────────────────────────────────────────

def run_yaw_test(sock, telem, yaw_rate_cmd, duration_s=45.0):
    """Takeoff, hover, then command yaw. Monitor tilt. Report stability."""

    def send(cmd):
        try: sock.sendall((cmd + "\r\n").encode())
        except OSError: pass

    def wait_mode(target, timeout=8.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if telem.any_mode(target): return True
            time.sleep(0.05)
        return False

    print(f"\n{BOLD}[1/4] Boot + Takeoff{NC}")
    time.sleep(BIOS_WAIT)
    send("CMD:takeoff")
    if not wait_mode("takeoff", 5.0) and not wait_mode("hover", 5.0):
        print(f"  {RED}Takeoff fehlgeschlagen{NC}")
        return False

    # Warte auf Hover
    print(f"  Warte auf Hover...")
    wait_mode("hover", timeout=15.0)
    time.sleep(3.0)  # Einschwingen
    print(f"  Mode: {telem.last_mode()}, Motors: {telem.last_motors()}")

    # Initiale Position/Yaw merken
    init_yaw = None
    with telem._lock:
        if telem.gt_samples:
            _, _, _, _, _, _, init_yaw = telem.gt_samples[-1]
    if init_yaw is None:
        with telem._lock:
            if telem.imu_samples:
                _, _, _, init_yaw = telem.imu_samples[-1]
    print(f"  Initaler Yaw: {math.degrees(init_yaw or 0):.1f}°")

    # ── Yaw kommandieren ─────────────────────────────────────────────────────
    print(f"\n{BOLD}[2/4] Yaw-Kommando: rate={yaw_rate_cmd} (×100 → {yaw_rate_cmd/100:.2f} rad/s = {math.degrees(yaw_rate_cmd/100):.0f}°/s){NC}")
    send(f"CMD:move,0,0,0,{yaw_rate_cmd}")
    time.sleep(0.2)  # CMD verarbeiten lassen

    # ── Überwachung ──────────────────────────────────────────────────────────
    print(f"\n{BOLD}[3/4] Stabilitäts-Überwachung ({duration_s:.0f}s){NC}")

    t_start = time.monotonic()
    max_pitch = 0.0
    max_roll = 0.0
    total_yaw_deg = 0.0
    prev_yaw = init_yaw
    samples = 0
    crash_time = None
    tilt_history = []  # (t, pitch_deg, roll_deg, yaw_deg)

    while time.monotonic() - t_start < duration_s:
        time.sleep(0.1)

        # Hol Ground Truth
        cur_r = cur_p = cur_y = None
        with telem._lock:
            if telem.gt_samples:
                _, _, _, _, cur_r, cur_p, cur_y = telem.gt_samples[-1]
            elif telem.imu_samples:
                _, imu_r, imu_p, imu_y = telem.imu_samples[-1]
                cur_r, cur_p, cur_y = imu_r, imu_p, imu_y

        if cur_r is None:
            continue

        p_deg = abs(math.degrees(cur_p))
        r_deg = abs(math.degrees(cur_r))
        y_deg = math.degrees(cur_y) if cur_y else 0

        max_pitch = max(max_pitch, p_deg)
        max_roll = max(max_roll, r_deg)

        # Yaw-Fortschritt tracken
        if prev_yaw is not None and cur_y is not None:
            dy = cur_y - prev_yaw
            if dy > math.pi: dy -= 2*math.pi
            if dy < -math.pi: dy += 2*math.pi
            total_yaw_deg += math.degrees(dy)
        prev_yaw = cur_y

        elapsed = time.monotonic() - t_start
        samples += 1
        tilt_history.append((elapsed, p_deg, r_deg, y_deg, total_yaw_deg))

        # Status alle 5s
        if samples % 50 == 0:
            print(f"  t={elapsed:5.1f}s  pitch={p_deg:5.1f}°  roll={r_deg:5.1f}°  "
                  f"yaw_total={total_yaw_deg:6.1f}°  motors={telem.last_motors()}")

        # Crash-Erkennung
        if (p_deg > 30.0 or r_deg > 30.0) and crash_time is None:
            crash_time = elapsed
            print(f"  {RED}CRASH bei t={elapsed:.1f}s  pitch={p_deg:.1f}°  roll={r_deg:.1f}°  "
                  f"yaw_total={total_yaw_deg:.1f}°{NC}")
            # Weiter aufzeichnen für 2s nach Crash
            time.sleep(2.0)
            break

        # E-Stop bei > 45°
        if p_deg > 45.0 or r_deg > 45.0:
            send("CMD:estop")
            break

    # ── Yaw stoppen ──────────────────────────────────────────────────────────
    send("CMD:hover")

    # ── Ergebnis ─────────────────────────────────────────────────────────────
    print(f"\n{BOLD}[4/4] Ergebnis{NC}")
    print(f"  Maximaler Pitch: {max_pitch:.1f}°")
    print(f"  Maximaler Roll:  {max_roll:.1f}°")
    print(f"  Total Yaw:       {total_yaw_deg:.1f}° ({total_yaw_deg/360:.1f} Umdrehungen)")
    print(f"  Samples:         {samples}")

    if crash_time:
        print(f"\n  {RED}{BOLD}CRASH nach {crash_time:.1f}s / {total_yaw_deg:.0f}° Yaw{NC}")

        # Zeige die letzten 10 Samples vor Crash
        print(f"\n  Letzte Samples vor Crash:")
        crash_idx = None
        for i, (t, p, r, y, ty) in enumerate(tilt_history):
            if t >= crash_time - 0.1:
                crash_idx = i
                break
        if crash_idx:
            start = max(0, crash_idx - 10)
            for t, p, r, y, ty in tilt_history[start:crash_idx+1]:
                print(f"    t={t:5.1f}s  pitch={p:6.2f}°  roll={r:6.2f}°  yaw={ty:7.1f}°")
    else:
        print(f"\n  {GREEN}{BOLD}STABIL — {duration_s:.0f}s Yaw ohne Crash{NC}")

    print(f"\n{'═'*60}")
    if crash_time is None:
        print(f"{GREEN}{BOLD}YAW-TEST BESTANDEN — Stabil über {total_yaw_deg:.0f}° Drehung{NC}")
    else:
        print(f"{RED}{BOLD}YAW-TEST FEHLGESCHLAGEN — Crash nach {crash_time:.1f}s ({total_yaw_deg:.0f}°){NC}")
    print(f"{'═'*60}\n")

    return crash_time is None


# ─── Main ────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description="UMT Yaw Stability Test")
    ap.add_argument("--no-build", action="store_true")
    ap.add_argument("--yaw-rate", type=int, default=35, help="Yaw rate command (×100)")
    ap.add_argument("--duration", type=float, default=45.0, help="Test duration in seconds")
    args = ap.parse_args()

    os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    if not args.no_build:
        print(f"{CYAN}Building --features qemu-uart,flight --release ...{NC}")
        r = subprocess.run(["cargo","build","--release","--features","qemu-uart,flight"],
            capture_output=True, text=True)
        if r.returncode != 0:
            print(f"{RED}Build failed:{NC}\n{r.stderr}"); sys.exit(1)

    if not os.path.isfile(KERNEL):
        print(f"{RED}Kernel nicht gefunden: {KERNEL}{NC}"); sys.exit(1)

    print(f"\n{CYAN}Starte QEMU (Port {QEMU_PORT}) ...{NC}")
    qemu = start_qemu(QEMU_PORT)

    try:
        sock = tcp_connect("127.0.0.1", QEMU_PORT)
        print(f"  Verbunden")

        telem = Telemetry()
        stop = threading.Event()

        # Gazebo
        gz_state = {
            "lock": threading.Lock(),
            "roll":0.0,"pitch":0.0,"yaw":0.0,
            "ax":0.0,"ay":0.0,"az":-9.81,
            "gx":0.0,"gy":0.0,"gz":0.0,
            "alt":0.0, "lidar":[100.0]*5,
        }
        print(f"\n{CYAN}Starte Gazebo-Reader + Motor-Publisher ...{NC}")
        start_gazebo_readers(gz_state, telem, stop)
        start_motor_publisher(telem, stop)
        time.sleep(1.0)

        # Threads
        sock_file = sock.makefile("rb")
        threading.Thread(target=recv_thread, args=(sock_file,telem,stop), daemon=True).start()
        threading.Thread(target=sensor_send_thread, args=(sock,telem,stop,gz_state), daemon=True).start()

        # Test
        ok = run_yaw_test(sock, telem, args.yaw_rate, args.duration)

        stop.set(); sock.close()
        sys.exit(0 if ok else 1)

    finally:
        try: os.killpg(os.getpgid(qemu.pid), signal.SIGTERM)
        except: qemu.kill()


if __name__ == "__main__":
    main()
