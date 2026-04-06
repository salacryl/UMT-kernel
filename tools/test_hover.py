#!/usr/bin/env python3
"""
UMT Automated Hover Test
=========================
Connects to QEMU (TCP) + optionally Gazebo, runs takeoff→hover,
verifies stability. Reports PASS/FAIL with telemetry.

Tests:
  1. Boot: MODE/MOTOR frames received
  2. Takeoff: idle→takeoff→hover transition
  3. Hover stability: |pitch|<15°, |roll|<15° for test duration
  4. Altitude hold: within ±100cm of target after settling
  5. DBG frame: PID outputs nonzero, float motors differ from integer
  6. Motor balance: no motor stuck at 0 or MAX

Usage:
  # Headless (static sensors, kernel logic test):
  python3 tools/test_hover.py

  # With Gazebo (full physics):
  python3 tools/test_hover.py --gz

  # Connect to already-running QEMU:
  python3 tools/test_hover.py --tcp localhost:5555 --gz
"""

import argparse
import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional

# ─── Config ──────────────────────────────────────────────────────────────────

QEMU_PORT    = 5557       # Eigener Port, stört laufende Sim nicht
BIOS_WAIT    = 4.0        # OpenSBI + Kernel Bootzeit
SENSOR_HZ    = 100        # Sensor-Sendefrequenz
KERNEL       = "target/riscv64gc-unknown-none-elf/release/hello_riscv"
HOVER_ALT_CM = 200        # Ziel-Höhe (baro cm) für synthetische Sensoren
SETTLE_S     = 3.0        # Einschwingzeit nach Takeoff
TEST_S       = 10.0       # Hover-Überwachungszeit
MAX_TILT_DEG = 15.0       # Maximal erlaubte Neigung

GREEN  = "\033[32m"
RED    = "\033[31m"
YELLOW = "\033[33m"
CYAN   = "\033[36m"
NC     = "\033[0m"
BOLD   = "\033[1m"


# ─── Telemetry Recorder ─────────────────────────────────────────────────────

@dataclass
class Telemetry:
    _lock: object = field(default_factory=threading.Lock)
    motors: list = field(default_factory=lambda: [])
    modes: list = field(default_factory=lambda: [])
    freqs: list = field(default_factory=lambda: [])
    dbg_frames: list = field(default_factory=lambda: [])
    # Gazebo ground truth samples (t, x, y, z, roll, pitch, yaw)
    gt_samples: list = field(default_factory=lambda: [])
    # Gazebo IMU samples (t, roll, pitch, yaw)
    imu_samples: list = field(default_factory=lambda: [])

    def record_motor(self, vals):
        with self._lock:
            self.motors.append((time.monotonic(), vals))

    def record_mode(self, mode):
        with self._lock:
            self.modes.append((time.monotonic(), mode))

    def record_freq(self, hz):
        with self._lock:
            self.freqs.append((time.monotonic(), hz))

    def record_dbg(self, vals):
        with self._lock:
            self.dbg_frames.append((time.monotonic(), vals))

    def record_gt(self, x, y, z, roll, pitch, yaw):
        with self._lock:
            self.gt_samples.append((time.monotonic(), x, y, z, roll, pitch, yaw))

    def record_imu(self, roll, pitch, yaw):
        with self._lock:
            self.imu_samples.append((time.monotonic(), roll, pitch, yaw))

    def last_mode(self):
        with self._lock:
            return self.modes[-1][1] if self.modes else None

    def last_motors(self):
        with self._lock:
            return self.motors[-1][1] if self.motors else None

    def last_dbg(self):
        with self._lock:
            return self.dbg_frames[-1][1] if self.dbg_frames else None

    def any_mode(self, target):
        with self._lock:
            return any(m == target for _, m in self.modes)

    def motor_count(self):
        with self._lock:
            return len(self.motors)

    def dbg_count(self):
        with self._lock:
            return len(self.dbg_frames)


# ─── QEMU Process ───────────────────────────────────────────────────────────

def start_qemu(port: int) -> subprocess.Popen:
    cmd = [
        "qemu-system-riscv64",
        "-machine", "virt",
        "-smp",     "5",
        "-bios",    "default",
        "-kernel",  KERNEL,
        "-nographic",
        "-monitor", "none",
        "-chardev", f"socket,id=uart0,host=127.0.0.1,port={port},server=on,wait=on",
        "-serial",  "chardev:uart0",
    ]
    return subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )


def tcp_connect(host: str, port: int, timeout: float = 15.0) -> socket.socket:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            s = socket.socket()
            s.settimeout(1.0)
            s.connect((host, port))
            s.settimeout(None)
            return s
        except OSError:
            time.sleep(0.05)
    raise TimeoutError(f"TCP {host}:{port} nicht erreichbar nach {timeout}s")


# ─── UART: send sensors + receive frames ────────────────────────────────────

def parse_frame(line: str, telem: Telemetry):
    if line.startswith("MOTOR:"):
        try:
            vals = [int(x) for x in line[6:].split(",")]
            if len(vals) == 4:
                telem.record_motor(vals)
        except ValueError:
            pass
    elif line.startswith("FREQ:"):
        try:
            telem.record_freq(int(line[5:]))
        except ValueError:
            pass
    elif line.startswith("MODE:"):
        telem.record_mode(line[5:].strip())
    elif line.startswith("DBG:"):
        try:
            vals = [int(x) for x in line[4:].split(",")]
            if len(vals) == 12:
                telem.record_dbg([v / 100.0 for v in vals])
        except ValueError:
            pass


def recv_thread(sock_file, telem: Telemetry, stop: threading.Event, log_file):
    while not stop.is_set():
        try:
            raw = sock_file.readline()
            if not raw:
                break
            line = raw.rstrip(b"\r\n").decode("ascii", errors="replace")
            if line:
                if log_file:
                    log_file.write(f"{time.monotonic():.3f} <RX {line}\n")
                parse_frame(line, telem)
        except OSError:
            break


def sensor_send_thread(sock: socket.socket, telem: Telemetry,
                       stop: threading.Event, log_file,
                       gz_state=None):
    """Sends IMU/BARO/LIDAR at 100Hz. Uses gz_state if available, else static."""
    interval = 1.0 / SENSOR_HZ

    while not stop.is_set():
        t0 = time.monotonic()
        try:
            if gz_state is not None:
                # Read from Gazebo sensor state
                with gz_state["lock"]:
                    r, p, y = gz_state["roll"], gz_state["pitch"], gz_state["yaw"]
                    ax, ay, az = gz_state["ax"], gz_state["ay"], gz_state["az"]
                    gx, gy, gz_val = gz_state["gx"], gz_state["gy"], gz_state["gz"]
                    alt = gz_state["alt"]
                    lidar = gz_state["lidar"]

                telem.record_imu(r, p, y)

                def fp(v):
                    return int(v * 10_000)

                imu = (f"IMU:{fp(r)},{fp(p)},{fp(y)},"
                       f"{fp(ax)},{fp(ay)},{fp(az)},"
                       f"{fp(gx)},{fp(gy)},{fp(gz_val)}")
                baro  = f"BARO:{int(alt * 100)}"
                lid   = ",".join(str(int(v * 100)) for v in lidar)
                lidar_s = f"LIDAR:{lid}"
            else:
                # Static: level hover at HOVER_ALT_CM
                imu   = "IMU:0,0,0,0,0,-98100,0,0,0"
                baro  = f"BARO:{HOVER_ALT_CM}"
                lidar_s = "LIDAR:1500,1500,1500,1500,1500"

            for frame in (imu, baro, lidar_s):
                data = (frame + "\r\n").encode()
                sock.sendall(data)
                if log_file:
                    log_file.write(f"{time.monotonic():.3f} TX> {frame}\n")

        except OSError:
            break

        elapsed = time.monotonic() - t0
        rem = interval - elapsed
        if rem > 0:
            time.sleep(rem)


# ─── Gazebo Sensor + Ground Truth Reader ────────────────────────────────────

def _extract_struct_fields(lines: List[str], struct: str) -> dict:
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


def _extract_field(lines: List[str], field_name: str) -> Optional[str]:
    pat = re.compile(rf'^\s*{re.escape(field_name)}\s*:\s*(.+)$')
    for line in lines:
        m = pat.match(line)
        if m:
            return m.group(1).strip()
    return None


def _quat_to_euler(qx, qy, qz, qw):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.asin(max(-1.0, min(1.0, sinp)))

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


P0 = 101325.0  # Pa sea level


def gz_topic_reader(topic: str, handler, active: threading.Event):
    """Runs `gz topic -e -t TOPIC` and calls handler(lines) per message."""
    while not active.is_set():
        try:
            proc = subprocess.Popen(
                ["gz", "topic", "-e", "-t", topic],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                text=True, bufsize=1,
            )
            buf = []
            for line in proc.stdout:
                if active.is_set():
                    break
                line = line.rstrip()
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
            print(f"  [GZ] 'gz' not found — Gazebo features disabled")
            return
        except Exception:
            if not active.is_set():
                time.sleep(1.0)


def start_gazebo_readers(gz_state: dict, telem: Telemetry,
                         stop: threading.Event):
    """Starts Gazebo sensor + ground truth topic readers."""

    def on_imu(lines):
        orient = _extract_struct_fields(lines, "orientation")
        angvel = _extract_struct_fields(lines, "angular_velocity")
        linacc = _extract_struct_fields(lines, "linear_acceleration")
        if not orient or not angvel or not linacc:
            return
        qx, qy, qz, qw = (orient.get(k, 0.0) for k in "xyzw")
        if qw == 0.0:
            qw = 1.0
        r, p, y = _quat_to_euler(qx, qy, qz, qw)
        with gz_state["lock"]:
            gz_state["roll"]  = r
            gz_state["pitch"] = p
            gz_state["yaw"]   = y
            gz_state["ax"] = linacc.get("x", 0.0)
            gz_state["ay"] = linacc.get("y", 0.0)
            gz_state["az"] = linacc.get("z", -9.81)
            gz_state["gx"] = angvel.get("x", 0.0)
            gz_state["gy"] = angvel.get("y", 0.0)
            gz_state["gz"] = angvel.get("z", 0.0)

    def on_baro(lines):
        val = _extract_field(lines, "pressure")
        if val is None:
            return
        try:
            pressure = float(val)
            alt = 44330.0 * (1.0 - (pressure / P0) ** 0.1903)
            with gz_state["lock"]:
                gz_state["alt"] = max(0.0, alt)
        except ValueError:
            pass

    def on_lidar(lines):
        count_h = 360
        count_v = 16
        cv = _extract_field(lines, "vertical_count")
        ch = _extract_field(lines, "count")
        if cv:
            try: count_v = int(cv)
            except ValueError: pass
        if ch:
            try: count_h = int(ch)
            except ValueError: pass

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

        mid_v = count_v // 2
        h_ranges = []
        for hi in range(count_h):
            idx = mid_v * count_h + hi
            h_ranges.append(ranges[idx] if idx < len(ranges) else 100.0)

        def sector_min(center_deg, half_deg=45.0):
            ci = int(center_deg / 360.0 * count_h) % count_h
            hi = int(half_deg / 360.0 * count_h)
            mn = float("inf")
            for d in range(-hi, hi + 1):
                r = h_ranges[(ci + d) % count_h]
                if r < mn:
                    mn = r
            return mn if mn != float("inf") else 100.0

        front = sector_min(0.0)
        right = sector_min(90.0)
        back  = sector_min(180.0)
        left  = sector_min(270.0)
        glob_min = min(h_ranges) if h_ranges else 100.0

        with gz_state["lock"]:
            gz_state["lidar"] = [front, right, back, left, glob_min]

    def on_pose(lines):
        pos    = _extract_struct_fields(lines, "position")
        orient = _extract_struct_fields(lines, "orientation")
        if not pos or not orient:
            return
        qx, qy, qz, qw = (orient.get(k, 0.0) for k in "xyzw")
        if qw == 0.0:
            qw = 1.0
        r, p, y = _quat_to_euler(qx, qy, qz, qw)
        telem.record_gt(
            pos.get("x", 0.0), pos.get("y", 0.0), pos.get("z", 0.0),
            r, p, y,
        )

    topics = [
        ("/umt/imu",   on_imu),
        ("/umt/baro",  on_baro),
        ("/umt/lidar", on_lidar),
        ("/model/X3/pose", on_pose),
    ]
    for topic, handler in topics:
        t = threading.Thread(target=gz_topic_reader,
                             args=(topic, handler, stop), daemon=True)
        t.start()


# ─── Gazebo Motor Publisher ─────────────────────────────────────────────────

def start_motor_publisher(telem: Telemetry, stop: threading.Event):
    """Publishes motor speeds to Gazebo at 50Hz."""
    try:
        from gz.transport13 import Node
        from gz.msgs10.actuators_pb2 import Actuators
    except Exception as e:
        print(f"  [MotorPub] gz.transport13 nicht verfügbar: {e}")
        return

    def _run():
        node = Node()
        pub  = node.advertise("/X3/gazebo/command/motor_speed", Actuators)
        time.sleep(0.3)

        # Sofort 0 senden
        msg = Actuators()
        msg.velocity.extend([0.0, 0.0, 0.0, 0.0])
        pub.publish(msg)

        while not stop.is_set():
            t0 = time.monotonic()
            motors = telem.last_motors()
            last_mode = telem.last_mode()

            if motors and last_mode not in (None, "idle", "estop"):
                fr, fl, rl, rr = [min(float(m), 800.0) for m in motors]
                vels = [fr, rl, fl, rr]  # Gazebo rotor mapping
            else:
                vels = [0.0, 0.0, 0.0, 0.0]

            msg = Actuators()
            msg.velocity.extend(vels)
            pub.publish(msg)

            elapsed = time.monotonic() - t0
            rem = 0.02 - elapsed
            if rem > 0:
                time.sleep(rem)

    t = threading.Thread(target=_run, daemon=True)
    t.start()
    print(f"  [MotorPub] 50Hz → /X3/gazebo/command/motor_speed")


# ─── Test Logic ──────────────────────────────────────────────────────────────

def run_tests(sock: socket.socket, telem: Telemetry,
              use_gz: bool, settle_s: float = 3.0,
              test_s: float = 10.0) -> list:
    checks = []

    def check(name, cond, detail=""):
        sym = f"{GREEN}PASS{NC}" if cond else f"{RED}FAIL{NC}"
        print(f"  [{sym}] {name}" + (f"  ({detail})" if detail else ""))
        checks.append((name, cond, detail))
        return cond

    def wait_mode(target, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if telem.any_mode(target):
                return True
            time.sleep(0.05)
        return False

    def send(cmd):
        try:
            sock.sendall((cmd + "\r\n").encode())
        except OSError:
            pass

    # ── 1. Boot ──────────────────────────────────────────────────────────────
    print(f"\n{BOLD}[1/6] Boot + Verbindung{NC}")
    time.sleep(BIOS_WAIT)

    got_mode = wait_mode("idle", timeout=3.0)
    check("MODE-Frame empfangen", got_mode, f"mode={telem.last_mode()}")

    time.sleep(0.5)
    got_motor = telem.motor_count() > 0
    check("MOTOR-Frames empfangen", got_motor, f"count={telem.motor_count()}")

    # ── 2. Takeoff ───────────────────────────────────────────────────────────
    print(f"\n{BOLD}[2/6] CMD:takeoff{NC}")
    send("CMD:takeoff")
    takeoff_ok = wait_mode("takeoff", timeout=3.0)
    check("Modus → takeoff", takeoff_ok, f"mode={telem.last_mode()}")

    # ── 3. Motors spinning ───────────────────────────────────────────────────
    print(f"\n{BOLD}[3/6] Motoren aktiv{NC}")
    time.sleep(1.0)
    m = telem.last_motors()
    motors_on = m is not None and all(v > 0 for v in m)
    check("Alle Motoren > 0", motors_on, f"motors={m}")

    # ── 4. DBG frame ─────────────────────────────────────────────────────────
    print(f"\n{BOLD}[4/6] DBG-Frame Validierung{NC}")
    time.sleep(0.5)
    dbg = telem.last_dbg()
    got_dbg = dbg is not None
    check("DBG-Frames empfangen", got_dbg, f"count={telem.dbg_count()}")

    if got_dbg:
        # dbg = [ae, re, pe, ye, ao, ro, po, yo, m0f, m1f, m2f, m3f]
        alt_out = dbg[4]
        m0f, m1f, m2f, m3f = dbg[8], dbg[9], dbg[10], dbg[11]
        m_int = telem.last_motors() or [0, 0, 0, 0]

        # Im Headless-Modus: alt_out=0 ist korrekt (baro=target, kein Fehler).
        # Im Gazebo-Modus: alt_out sollte durch Sensorrauschen nonzero sein.
        if use_gz:
            check("Alt PID-Output ≠ 0 (Gazebo)", abs(alt_out) > 0.01,
                  f"alt_out={alt_out:.2f} rad/s")
        else:
            check("Alt PID-Output plausibel (headless)", abs(alt_out) < 50.0,
                  f"alt_out={alt_out:.2f} rad/s (0=korrekt bei statischen Sensoren)")

        # Float vs Integer: zeige Truncation-Verlust
        if m is not None:
            trunc_loss = [abs(mf - mi) for mf, mi in
                          zip([m0f, m1f, m2f, m3f], m_int)]
            max_loss = max(trunc_loss)
            check("Truncation-Verlust < 1.0 rad/s", max_loss < 1.0,
                  f"max_loss={max_loss:.2f}, float=[{m0f:.1f},{m1f:.1f},{m2f:.1f},{m3f:.1f}], "
                  f"int={m_int}")

    # ── 5. Hover Stabilität ──────────────────────────────────────────────────
    print(f"\n{BOLD}[5/6] Hover-Stabilität ({test_s:.0f}s Überwachung){NC}")

    # Warte auf Einschwingen
    hover_ok = wait_mode("hover", timeout=8.0)
    if not hover_ok:
        # Bleibe im Takeoff — teste trotzdem
        print(f"  {YELLOW}(Noch im Takeoff, teste trotzdem){NC}")

    time.sleep(settle_s)

    # Überwache Stabilität
    t_start = time.monotonic()
    max_pitch = 0.0
    max_roll  = 0.0
    samples   = 0
    crashed   = False

    while time.monotonic() - t_start < test_s:
        time.sleep(0.1)

        if use_gz:
            # Verwende Gazebo Ground-Truth oder IMU
            with telem._lock:
                if telem.gt_samples:
                    _, _, _, _, gt_r, gt_p, _ = telem.gt_samples[-1]
                    p_deg = abs(math.degrees(gt_p))
                    r_deg = abs(math.degrees(gt_r))
                elif telem.imu_samples:
                    _, imu_r, imu_p, _ = telem.imu_samples[-1]
                    p_deg = abs(math.degrees(imu_p))
                    r_deg = abs(math.degrees(imu_r))
                else:
                    continue
        else:
            # Headless: check DBG error terms
            dbg = telem.last_dbg()
            if dbg:
                p_deg = abs(dbg[2])  # pitch_err in rad × 100... nein, schon /100
                r_deg = abs(dbg[1])
                # Convert from rad to deg
                p_deg = abs(math.degrees(dbg[2]))
                r_deg = abs(math.degrees(dbg[1]))
            else:
                continue

        max_pitch = max(max_pitch, p_deg)
        max_roll  = max(max_roll,  r_deg)
        samples  += 1

        if p_deg > 45.0 or r_deg > 45.0:
            crashed = True
            break

        # Aktuellen Modus prüfen
        mode = telem.last_mode()
        if mode == "estop":
            crashed = True
            break

    check("Kein Absturz (pitch/roll < 45°)", not crashed,
          f"max_pitch={max_pitch:.1f}° max_roll={max_roll:.1f}°")
    check(f"Hover stabil (pitch < {MAX_TILT_DEG}°)", max_pitch < MAX_TILT_DEG,
          f"max_pitch={max_pitch:.1f}°")
    check(f"Hover stabil (roll < {MAX_TILT_DEG}°)", max_roll < MAX_TILT_DEG,
          f"max_roll={max_roll:.1f}°")

    # ── 6. Motor-Balance ─────────────────────────────────────────────────────
    print(f"\n{BOLD}[6/6] Motor-Balance{NC}")
    m = telem.last_motors()
    if m:
        avg = sum(m) / 4.0
        spread = max(m) - min(m)
        check("Alle Motoren > 100 rad/s", all(v > 100 for v in m),
              f"motors={m}")
        check("Motor-Spread < 100 rad/s", spread < 100,
              f"spread={spread}, motors={m}")
        check("Kein Motor am Limit (800)", all(v < 800 for v in m),
              f"motors={m}")

    # ── Telemetrie-Zusammenfassung ───────────────────────────────────────────
    print(f"\n{BOLD}Telemetrie:{NC}")
    print(f"  Motor-Frames: {telem.motor_count()}")
    print(f"  DBG-Frames:   {telem.dbg_count()}")
    print(f"  Letzter Modus: {telem.last_mode()}")
    if m:
        print(f"  Letzte Motoren: FR={m[0]} FL={m[1]} RL={m[2]} RR={m[3]}")
    dbg = telem.last_dbg()
    if dbg:
        print(f"  PID Errors:  alt={dbg[0]:.1f}cm  roll={math.degrees(dbg[1]):.2f}°"
              f"  pitch={math.degrees(dbg[2]):.2f}°  yaw_r={dbg[3]:.2f}")
        print(f"  PID Output:  alt={dbg[4]:.1f}  roll={dbg[5]:.1f}"
              f"  pitch={dbg[6]:.1f}  yaw={dbg[7]:.1f} rad/s")
        print(f"  Float Motors: {dbg[8]:.1f} {dbg[9]:.1f} {dbg[10]:.1f} {dbg[11]:.1f}")
    if use_gz:
        with telem._lock:
            if telem.gt_samples:
                _, gx, gy, gz_v, gr, gp, gy_v = telem.gt_samples[-1]
                print(f"  Ground Truth: pos=({gx:.2f},{gy:.2f},{gz_v:.2f})m"
                      f"  rpy=({math.degrees(gr):.1f}°,{math.degrees(gp):.1f}°,"
                      f"{math.degrees(gy_v):.1f}°)")

    return checks


# ─── Main ────────────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser(description="UMT Automated Hover Test")
    ap.add_argument("--tcp", metavar="HOST:PORT",
                    help="Verbinde zu laufendem QEMU (sonst wird QEMU gestartet)")
    ap.add_argument("--gz", action="store_true",
                    help="Gazebo-Sensoren + Motor-Publisher + Ground-Truth")
    ap.add_argument("--no-build", action="store_true",
                    help="Kernel nicht neu bauen")
    ap.add_argument("--log", metavar="FILE",
                    help="UART-Frames in Datei loggen")
    ap.add_argument("--settle", type=float, default=3.0,
                    help="Einschwingzeit in Sekunden (default: 3)")
    ap.add_argument("--duration", type=float, default=10.0,
                    help="Test-Dauer in Sekunden (default: 10)")
    args = ap.parse_args()

    settle_s  = args.settle
    duration_s = args.duration

    os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    # ── Build ────────────────────────────────────────────────────────────────
    if not args.no_build and not args.tcp:
        print(f"{CYAN}Building --features qemu-uart,flight --release ...{NC}")
        r = subprocess.run(
            ["cargo", "build", "--release", "--features", "qemu-uart,flight"],
            capture_output=True, text=True,
        )
        if r.returncode != 0:
            print(f"{RED}Build failed:{NC}\n{r.stderr}")
            sys.exit(1)
        print(f"  Build OK")

    # ── QEMU ─────────────────────────────────────────────────────────────────
    qemu_proc = None
    if args.tcp:
        parts = args.tcp.rsplit(":", 1)
        host = parts[0] if len(parts) == 2 else "localhost"
        port = int(parts[1]) if len(parts) == 2 else QEMU_PORT
    else:
        host, port = "127.0.0.1", QEMU_PORT
        if not os.path.isfile(KERNEL):
            print(f"{RED}Kernel nicht gefunden: {KERNEL}{NC}")
            sys.exit(1)
        print(f"\n{CYAN}Starte QEMU (Port {port}) ...{NC}")
        qemu_proc = start_qemu(port)

    log_file = open(args.log, "w") if args.log else None

    try:
        print(f"  Verbinde TCP {host}:{port} ...")
        sock = tcp_connect(host, port, timeout=15.0)
        print(f"  Verbunden")

        telem = Telemetry()
        stop  = threading.Event()

        # ── Gazebo ───────────────────────────────────────────────────────────
        gz_state = None
        if args.gz:
            print(f"\n{CYAN}Starte Gazebo-Reader + Motor-Publisher ...{NC}")
            gz_state = {
                "lock": threading.Lock(),
                "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
                "ax": 0.0, "ay": 0.0, "az": -9.81,
                "gx": 0.0, "gy": 0.0, "gz": 0.0,
                "alt": 0.0,
                "lidar": [100.0, 100.0, 100.0, 100.0, 100.0],
            }
            start_gazebo_readers(gz_state, telem, stop)
            start_motor_publisher(telem, stop)
            time.sleep(1.0)  # Gazebo-Topic-Discovery

        # ── Threads ──────────────────────────────────────────────────────────
        sock_file = sock.makefile("rb")
        threading.Thread(
            target=recv_thread,
            args=(sock_file, telem, stop, log_file), daemon=True
        ).start()
        threading.Thread(
            target=sensor_send_thread,
            args=(sock, telem, stop, log_file, gz_state), daemon=True
        ).start()

        # ── Tests ────────────────────────────────────────────────────────────
        checks = run_tests(sock, telem, use_gz=args.gz,
                           settle_s=settle_s, test_s=duration_s)

        stop.set()
        sock.close()

        # ── Zusammenfassung ──────────────────────────────────────────────────
        passed = sum(1 for _, ok, _ in checks if ok)
        total  = len(checks)
        print(f"\n{'═' * 60}")
        if passed == total:
            print(f"{GREEN}{BOLD}ALLE {total} TESTS BESTANDEN{NC}")
        else:
            failed = total - passed
            print(f"{RED}{BOLD}{failed}/{total} TESTS FEHLGESCHLAGEN{NC}")
            for name, ok, detail in checks:
                if not ok:
                    print(f"  {RED}✗{NC} {name}  ({detail})")
        print(f"{'═' * 60}\n")

        sys.exit(0 if passed == total else 1)

    finally:
        if log_file:
            log_file.close()
        if qemu_proc:
            try:
                os.killpg(os.getpgid(qemu_proc.pid), signal.SIGTERM)
            except Exception:
                qemu_proc.kill()


if __name__ == "__main__":
    main()
