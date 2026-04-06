#!/usr/bin/env python3
"""
IMU-Korrektur-Diagnose
======================
Startet QEMU, bringt die Drohne in Hover, kippt dann gezielt roll/pitch
und misst ob die Motorkorrektur in die richtige Richtung geht.

Erwartetes Verhalten (X-Konfiguration):
  Roll > 0 (rechts unten)  → FR(M0)+RR(M3) > FL(M1)+RL(M2)   rechts stärker
  Roll < 0 (links unten)   → FL(M1)+RL(M2) > FR(M0)+RR(M3)   links stärker
  Pitch > 0 (Nase oben)    → RL(M2)+RR(M3) > FR(M0)+FL(M1)   hinten stärker
  Pitch < 0 (Nase unten)   → FR(M0)+FL(M1) > RL(M2)+RR(M3)   vorne stärker

IMU-Protokoll: IMU:roll,pitch,yaw,ax,ay,az,gx,gy,gz  (× 10_000)
"""

import socket, subprocess, threading, time, os, signal, sys

QEMU_PORT  = 5557
KERNEL     = "target/riscv64gc-unknown-none-elf/release/hello_riscv"
TIMER_HZ   = 10_000_000  # QEMU virt

G  = "\033[32m"; R = "\033[31m"; Y = "\033[33m"; NC = "\033[0m"; B = "\033[1m"

# ─── QEMU ─────────────────────────────────────────────────────────────────────

def start_qemu():
    return subprocess.Popen(
        ["qemu-system-riscv64", "-machine", "virt", "-smp", "5",
         "-bios", "default", "-kernel", KERNEL, "-nographic", "-monitor", "none",
         "-chardev", f"socket,id=u,host=127.0.0.1,port={QEMU_PORT},server=on,wait=on",
         "-serial", "chardev:u"],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )

def connect(timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            s = socket.socket(); s.settimeout(1.0)
            s.connect(("127.0.0.1", QEMU_PORT)); s.settimeout(None)
            return s
        except OSError:
            time.sleep(0.05)
    raise TimeoutError("QEMU nicht erreichbar")

# ─── Empfang ──────────────────────────────────────────────────────────────────

class State:
    def __init__(self):
        self._lock  = threading.Lock()
        self.motors = [0, 0, 0, 0]
        self.mode   = "?"
        self.freq   = 0

    def update_motor(self, vals):
        with self._lock: self.motors = vals[:]

    def update_mode(self, m):
        with self._lock: self.mode = m

    def update_freq(self, hz):
        with self._lock: self.freq = hz

    def snap(self):
        with self._lock:
            return self.motors[:], self.mode, self.freq

def recv_loop(sock, state, stop):
    f = sock.makefile("rb")
    while not stop.is_set():
        try:
            line = f.readline()
            if not line: break
            s = line.rstrip(b"\r\n").decode("ascii", errors="replace")
            if s.startswith("MOTOR:"):
                vals = [int(x) for x in s[6:].split(",")]
                if len(vals) == 4: state.update_motor(vals)
            elif s.startswith("MODE:"):
                state.update_mode(s[5:].strip())
            elif s.startswith("FREQ:"):
                try: state.update_freq(int(s[5:]))
                except ValueError: pass
        except OSError: break

# ─── Sensor-Sender ────────────────────────────────────────────────────────────

def send_sensors(sock, roll_fp=0, pitch_fp=0, baro_cm=200, stop=None):
    """Sendet IMU/BARO @ 100 Hz. stop = threading.Event zum Beenden."""
    imu_base = f"IMU:{roll_fp},{pitch_fp},0,0,0,-98100,0,0,0"
    baro     = f"BARO:{baro_cm}"
    lidar    = "LIDAR:1500,1500,1500,1500,1500"
    interval = 0.01
    while stop is None or not stop.is_set():
        t0 = time.monotonic()
        try:
            for frame in (imu_base, baro, lidar):
                sock.sendall((frame + "\r\n").encode())
        except OSError: break
        rem = interval - (time.monotonic() - t0)
        if rem > 0: time.sleep(rem)

def wait_mode(state, target, timeout=5.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        _, mode, _ = state.snap()
        if mode == target: return True
        time.sleep(0.05)
    return False

def avg_motors(state, samples=20, interval=0.05):
    """Mittelt Motorwerte über mehrere Messungen."""
    acc = [0, 0, 0, 0]
    for _ in range(samples):
        m, _, _ = state.snap()
        for i in range(4): acc[i] += m[i]
        time.sleep(interval)
    return [x / samples for x in acc]

# ─── Einzelner Korrektur-Test ─────────────────────────────────────────────────

def test_correction(sock, state, label, roll_fp, pitch_fp,
                    expect_right_gt_left, expect_rear_gt_front,
                    results):
    """
    Sendet für 1s die gegebene IMU-Neigung, misst dann Motorwerte
    und prüft ob Differenz in die erwartete Richtung geht.
    """
    stop = threading.Event()
    t = threading.Thread(target=send_sensors,
                         args=(sock, roll_fp, pitch_fp, 200, stop), daemon=True)
    t.start()
    time.sleep(0.8)                     # PID einschwingen lassen
    m = avg_motors(state, samples=10, interval=0.02)
    stop.set(); t.join(timeout=0.5)

    fr, fl, rl, rr = m
    right = fr + rr
    left  = fl + rl
    rear  = rl + rr
    front = fr + fl

    roll_diff  = right - left    # positiv = rechts stärker
    pitch_diff = rear  - front   # positiv = hinten stärker

    roll_ok  = (roll_diff  > 5) == expect_right_gt_left  if abs(roll_fp)  > 100 else True
    pitch_ok = (pitch_diff > 5) == expect_rear_gt_front  if abs(pitch_fp) > 100 else True
    ok = roll_ok and pitch_ok

    sym = f"{G}✓{NC}" if ok else f"{R}✗{NC}"
    roll_sym  = f"{G}✓{NC}" if roll_ok  else f"{R}✗{NC}"
    pitch_sym = f"{G}✓{NC}" if pitch_ok else f"{R}✗{NC}"

    roll_deg  = roll_fp  / 10000 * 57.3
    pitch_deg = pitch_fp / 10000 * 57.3

    print(f"  {sym} {label:30s}  "
          f"roll={roll_deg:+5.1f}°  pitch={pitch_deg:+5.1f}°  "
          f"FR={fr:5.0f} FL={fl:5.0f} RL={rl:5.0f} RR={rr:5.0f}  "
          f"Δroll={roll_diff:+6.0f}{roll_sym}  Δpitch={pitch_diff:+6.0f}{pitch_sym}")

    results.append((label, ok))
    return ok

# ─── Hauptprogramm ────────────────────────────────────────────────────────────

def main():
    os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    print(f"{B}Baue Kernel...{NC}")
    r = subprocess.run(
        ["cargo", "build", "--release", "--features", "qemu-uart,flight"],
        capture_output=True, text=True)
    if r.returncode != 0:
        print(f"{R}Build fehlgeschlagen:{NC}\n{r.stderr}"); sys.exit(1)
    print(f"  {G}✓{NC} Build OK\n")

    print(f"{B}Starte QEMU (Port {QEMU_PORT})...{NC}")
    qemu = start_qemu()
    try:
        sock  = connect()
        print(f"  {G}✓{NC} Verbunden (PID {qemu.pid})\n")

        state = State()
        stop  = threading.Event()
        threading.Thread(target=recv_loop, args=(sock, state, stop), daemon=True).start()

        # ── Phase 1: Boot + Hover ──────────────────────────────────────────────
        print(f"{B}[1/3] Boot und Hover{NC}")
        # Level-Sensoren bis Hover
        sensor_stop = threading.Event()
        threading.Thread(target=send_sensors,
                         args=(sock, 0, 0, 200, sensor_stop), daemon=True).start()
        time.sleep(4.5)  # Boot-Zeit

        sock.sendall(b"CMD:takeoff\r\n")
        if not wait_mode(state, "hover", timeout=6.0):
            _, mode, _ = state.snap()
            print(f"  {R}✗ Kein Hover (mode={mode}){NC}"); sys.exit(1)
        sensor_stop.set()

        _, _, hz = state.snap()
        print(f"  {G}✓{NC} Hover erreicht,  Hz={hz:,}")

        # Baseline: Level-Motoren messen
        sensor_stop2 = threading.Event()
        threading.Thread(target=send_sensors,
                         args=(sock, 0, 0, 200, sensor_stop2), daemon=True).start()
        time.sleep(0.5)
        base = avg_motors(state, samples=20)
        sensor_stop2.set()
        print(f"  Baseline (level): FR={base[0]:.0f}  FL={base[1]:.0f}  "
              f"RL={base[2]:.0f}  RR={base[3]:.0f}\n")

        # ── Phase 2: Roll-Tests ────────────────────────────────────────────────
        print(f"{B}[2/3] Roll-Korrekturtests{NC}")
        print(f"  {'Test':30s}  {'IMU':>12s}  {'Motorwerte':>40s}  {'Differenzen'}")
        print(f"  {'─'*110}")
        results = []

        # Roll +5.7° (rechts unten) → rechte Motoren stärker
        test_correction(sock, state, "Roll +5.7° (rechts unten)",
                        roll_fp=1000, pitch_fp=0,
                        expect_right_gt_left=True,
                        expect_rear_gt_front=False,
                        results=results)

        # Roll -5.7° (links unten) → linke Motoren stärker
        test_correction(sock, state, "Roll -5.7° (links unten)",
                        roll_fp=-1000, pitch_fp=0,
                        expect_right_gt_left=False,
                        expect_rear_gt_front=False,
                        results=results)

        # Roll +11.5° (stark rechts) → deutlicher Unterschied
        test_correction(sock, state, "Roll +11.5° (stark rechts)",
                        roll_fp=2000, pitch_fp=0,
                        expect_right_gt_left=True,
                        expect_rear_gt_front=False,
                        results=results)

        # ── Phase 3: Pitch-Tests ──────────────────────────────────────────────
        print(f"\n{B}[3/3] Pitch-Korrekturtests{NC}")
        print(f"  {'Test':30s}  {'IMU':>12s}  {'Motorwerte':>40s}  {'Differenzen'}")
        print(f"  {'─'*110}")

        # Pitch +5.7° (Nase oben) → hintere Motoren stärker
        test_correction(sock, state, "Pitch +5.7° (Nase oben)",
                        roll_fp=0, pitch_fp=1000,
                        expect_right_gt_left=False,
                        expect_rear_gt_front=True,
                        results=results)

        # Pitch -5.7° (Nase unten) → vordere Motoren stärker
        test_correction(sock, state, "Pitch -5.7° (Nase unten)",
                        roll_fp=0, pitch_fp=-1000,
                        expect_right_gt_left=False,
                        expect_rear_gt_front=False,
                        results=results)

        # Kombiniert: Roll+ Pitch+
        test_correction(sock, state, "Roll+5.7° + Pitch+5.7°",
                        roll_fp=1000, pitch_fp=1000,
                        expect_right_gt_left=True,
                        expect_rear_gt_front=True,
                        results=results)

        # ── Zusammenfassung ───────────────────────────────────────────────────
        stop.set()
        passed = sum(1 for _, ok in results if ok)
        total  = len(results)
        print(f"\n{'═'*60}")
        if passed == total:
            print(f"{G}{B}ALLE {total} KORREKTURTESTS BESTANDEN{NC}")
        else:
            print(f"{R}{B}{total-passed}/{total} TESTS FEHLGESCHLAGEN{NC}")
            print(f"\n{Y}Bedeutung:{NC}")
            print("  Δroll  > 0 aber ✗ → FR+RR < FL+RL bei positiver Neigung rechts")
            print("  Δpitch > 0 aber ✗ → RL+RR < FR+FL bei positiver Neigung vorne")
            print("  → Motor-Mixing-Vorzeichen oder IMU-Achsen-Richtung prüfen")
        print(f"{'═'*60}\n")

        sys.exit(0 if passed == total else 1)

    finally:
        try: os.killpg(os.getpgid(qemu.pid), signal.SIGTERM)
        except Exception: qemu.kill()

if __name__ == "__main__":
    main()
