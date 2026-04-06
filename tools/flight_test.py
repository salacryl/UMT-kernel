#!/usr/bin/env python3
"""
UMT Flight Computer Headless Test
==================================
Startet QEMU (kein Gazebo), simuliert Sensordaten, testet automatisch:
  - Hart-0 loop_counter (Hz > 0)
  - CMD-Verarbeitung (takeoff → mode wechsel)
  - PID Motorausgabe (motoren > 0 im Flugmodus)
  - Watchdog (FREQ-Frame empfangen)

Verwendung:
  python3 tools/flight_test.py              # bauen + testen
  python3 tools/flight_test.py --no-build   # kein rebuild
  python3 tools/flight_test.py --verbose    # alle empfangenen Frames
"""

import argparse
import socket
import subprocess
import sys
import threading
import time
import os
import signal

QEMU_PORT   = 5556   # separater Port, um laufende Sim nicht zu stören
BIOS_WAIT   = 4.0    # Sekunden warten bis OpenSBI + Kernel gebootet
SENSOR_HZ   = 100    # Simulations-Sensorrate
KERNEL      = "target/riscv64gc-unknown-none-elf/release/hello_riscv"

GREEN  = "\033[32m"
RED    = "\033[31m"
YELLOW = "\033[33m"
CYAN   = "\033[36m"
NC     = "\033[0m"
BOLD   = "\033[1m"


# ─── Ergebnis-Tracking ────────────────────────────────────────────────────────

class Results:
    def __init__(self):
        self._lock  = threading.Lock()
        self.frames: dict[str, list] = {}   # frame_type → list of values
        self.errors: list[str] = []

    def record(self, frame_type: str, value):
        with self._lock:
            self.frames.setdefault(frame_type, []).append(value)

    def last(self, frame_type: str, default=None):
        with self._lock:
            lst = self.frames.get(frame_type, [])
            return lst[-1] if lst else default

    def count(self, frame_type: str) -> int:
        with self._lock:
            return len(self.frames.get(frame_type, []))


# ─── QEMU-Prozess ─────────────────────────────────────────────────────────────

def start_qemu() -> subprocess.Popen:
    cmd = [
        "qemu-system-riscv64",
        "-machine", "virt",
        "-smp",     "5",
        "-bios",    "default",
        "-kernel",  KERNEL,
        "-nographic",
        "-monitor", "none",
        "-chardev", f"socket,id=uart0,host=127.0.0.1,port={QEMU_PORT},server=on,wait=on",
        "-serial",  "chardev:uart0",
    ]
    return subprocess.Popen(
        cmd,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        preexec_fn=os.setsid,
    )


def wait_and_connect(timeout=15.0) -> socket.socket:
    """Wartet bis QEMU bereit ist UND verbindet in einem Schritt.
    Kein Probe-Connect, da QEMU nur eine Verbindung gleichzeitig akzeptiert."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            s = socket.socket()
            s.settimeout(1.0)
            s.connect(("127.0.0.1", QEMU_PORT))
            s.settimeout(None)
            return s
        except OSError:
            time.sleep(0.05)
    raise TimeoutError(f"QEMU Port {QEMU_PORT} nicht erreichbar nach {timeout}s")


# ─── UART-Thread: sendet Sensordaten + empfängt Kernel-Frames ────────────────

def uart_worker(sock: socket.socket, results: Results,
                stop_event: threading.Event, verbose: bool):
    """
    Sendet simulierte IMU/BARO/LIDAR-Daten an den Kernel.
    Empfängt und parsed MOTOR/FREQ/MODE/WARN-Frames.
    """
    file = sock.makefile("rb")
    recv_thread = threading.Thread(
        target=_recv_worker, args=(file, results, stop_event, verbose), daemon=True
    )
    recv_thread.start()

    interval = 1.0 / SENSOR_HZ
    # Feste Sensorwerte: ruhig schwebend
    imu   = "IMU:0,0,0,0,0,-98100,0,0,0"
    baro  = "BARO:200"       # 200 cm = 2 m (Hoverhöhe)
    lidar = "LIDAR:1500,1500,1500,1500,1500"

    while not stop_event.is_set():
        t0 = time.monotonic()
        try:
            for frame in (imu, baro, lidar):
                sock.sendall((frame + "\r\n").encode())
        except OSError:
            break
        elapsed = time.monotonic() - t0
        rem = interval - elapsed
        if rem > 0:
            time.sleep(rem)


def _recv_worker(file, results: Results,
                 stop_event: threading.Event, verbose: bool):
    while not stop_event.is_set():
        try:
            raw = file.readline()
            if not raw:
                break
            line = raw.rstrip(b"\r\n").decode("ascii", errors="replace")
            if not line:
                continue
            if verbose:
                print(f"  {CYAN}← {line}{NC}")
            _parse_frame(line, results)
        except OSError:
            break


def _parse_frame(line: str, results: Results):
    if line.startswith("MOTOR:"):
        try:
            vals = [int(x) for x in line[6:].split(",")]
            if len(vals) == 4:
                results.record("MOTOR", vals)
        except ValueError:
            pass
    elif line.startswith("FREQ:"):
        try:
            results.record("FREQ", int(line[5:]))
        except ValueError:
            pass
    elif line.startswith("MODE:"):
        results.record("MODE", line[5:].strip())
    elif line == "WARN:UNDERRUN":
        results.record("WARN", "UNDERRUN")


# ─── Test-Sequenz ─────────────────────────────────────────────────────────────

def run_tests(sock: socket.socket, results: Results,
              stop_event: threading.Event, verbose: bool) -> list[tuple[str,bool,str]]:
    """
    Führt Tests in Sequenz aus. Gibt Liste von (name, passed, detail) zurück.
    """
    checks = []

    def check(name: str, cond: bool, detail: str = ""):
        sym  = f"{GREEN}✓{NC}" if cond else f"{RED}✗{NC}"
        print(f"  {sym} {name}" + (f"  ({detail})" if detail else ""))
        checks.append((name, cond, detail))
        return cond

    def wait_for(frame_type: str, pred, timeout=5.0) -> bool:
        """True wenn pred für IRGENDEIN bisher empfangenes Frame gilt."""
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            with results._lock:
                if any(pred(v) for v in results.frames.get(frame_type, [])):
                    return True
            time.sleep(0.05)
        return False

    def send(cmd: str):
        try:
            sock.sendall((cmd + "\r\n").encode())
        except OSError:
            pass

    # ── 1. Verbindung + Boot ──────────────────────────────────────────────────
    print(f"\n{BOLD}[1/5] Boot + Verbindung{NC}")
    time.sleep(BIOS_WAIT)   # OpenSBI + Kernel-Startup abwarten

    got_mode = wait_for("MODE", lambda v: True, timeout=3.0)
    check("MODE-Frame empfangen (Hart 4 läuft)", got_mode,
          f"empfangen: {results.last('MODE', 'keins')}")

    got_motor = wait_for("MOTOR", lambda v: True, timeout=2.0)
    check("MOTOR-Frame empfangen (Hart 4 sendet)", got_motor,
          f"frames: {results.count('MOTOR')}")

    # ── 2. Hart-0 Loop-Frequenz ───────────────────────────────────────────────
    print(f"\n{BOLD}[2/5] Hart-0 Loop-Frequenz{NC}")
    # FREQ kommt alle 1 s
    got_freq = wait_for("FREQ", lambda v: True, timeout=3.0)
    hz = results.last("FREQ", 0)
    check("FREQ-Frame empfangen", got_freq)
    check("Hz > 0  (loop_counter inkrementiert)", hz > 0, f"hz={hz:,}")
    check("Hz ≥ 100k  (mind. 100 kHz Loop)", hz >= 100_000, f"hz={hz:,}")

    # ── 3. Modus-Wechsel (CMD:takeoff) ───────────────────────────────────────
    print(f"\n{BOLD}[3/5] CMD:takeoff → MODE:takeoff{NC}")
    send("CMD:takeoff")
    mode_changed = wait_for("MODE", lambda v: v == "takeoff", timeout=3.0)
    cur_mode = results.last("MODE", "?")
    check("Modus wechselt auf 'takeoff'", mode_changed, f"aktuell: {cur_mode}")

    # ── 4. Motoren drehen (PID aktiv) ─────────────────────────────────────────
    print(f"\n{BOLD}[4/5] Motorausgabe (PID läuft){NC}")
    motors_on = wait_for("MOTOR", lambda v: any(m > 0 for m in v), timeout=4.0)
    last_m = results.last("MOTOR", [0,0,0,0])
    check("Motoren > 0 nach Takeoff", motors_on, f"motors={last_m}")

    if motors_on:
        # Nach ~1s sollte der PID sich um 720 rad/s einpendeln
        time.sleep(1.5)
        m = results.last("MOTOR", [0,0,0,0])
        near_hover = all(600 <= x <= 900 for x in m)
        check("Motoren im Hover-Bereich (600–900)", near_hover,
              f"motors={m}")

    # ── 5. CMD:hover + CMD:land ───────────────────────────────────────────────
    print(f"\n{BOLD}[5/5] CMD:hover → CMD:land{NC}")
    send("CMD:hover")
    hover_ok = wait_for("MODE", lambda v: v == "hover", timeout=3.0)
    check("Modus wechselt auf 'hover'", hover_ok,
          f"aktuell: {results.last('MODE','?')}")

    send("CMD:land")
    land_ok = wait_for("MODE", lambda v: v in ("land", "idle"), timeout=5.0)
    check("Land/Idle nach CMD:land", land_ok,
          f"aktuell: {results.last('MODE','?')}")

    return checks


# ─── Hauptprogramm ────────────────────────────────────────────────────────────

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-build", action="store_true")
    ap.add_argument("--verbose",  action="store_true")
    args = ap.parse_args()

    os.chdir(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

    # ── Build ─────────────────────────────────────────────────────────────────
    if not args.no_build:
        print(f"{CYAN}Building --features qemu-uart,flight --release ...{NC}")
        r = subprocess.run(
            ["cargo", "build", "--release", "--features", "qemu-uart,flight"],
            capture_output=True, text=True
        )
        if r.returncode != 0:
            print(f"{RED}Build failed:{NC}\n{r.stderr}")
            sys.exit(1)
        compiled = "Compiling" in r.stderr
        print(f"  {'Neu kompiliert' if compiled else 'Bereits aktuell'}: {KERNEL}")

    if not os.path.isfile(KERNEL):
        print(f"{RED}Kernel nicht gefunden: {KERNEL}{NC}")
        sys.exit(1)

    # ── QEMU starten ──────────────────────────────────────────────────────────
    print(f"\n{CYAN}Starte QEMU (Port {QEMU_PORT}, 5 Harts) ...{NC}")
    qemu = start_qemu()

    try:
        try:
            sock = wait_and_connect(timeout=10.0)
        except TimeoutError as e:
            print(f"{RED}{e}{NC}")
            qemu.kill()
            sys.exit(1)
        print(f"  QEMU verbunden (PID {qemu.pid})")

        results    = Results()
        stop_event = threading.Event()

        sensor_t = threading.Thread(
            target=uart_worker,
            args=(sock, results, stop_event, args.verbose),
            daemon=True,
        )
        sensor_t.start()

        # ── Tests ausführen ───────────────────────────────────────────────────
        checks = run_tests(sock, results, stop_event, args.verbose)

        stop_event.set()
        sock.close()

        # ── Zusammenfassung ───────────────────────────────────────────────────
        passed = sum(1 for _, ok, _ in checks if ok)
        total  = len(checks)
        print(f"\n{'═'*50}")
        if passed == total:
            print(f"{GREEN}{BOLD}ALLE {total} TESTS BESTANDEN{NC}")
        else:
            print(f"{RED}{BOLD}{total - passed}/{total} TESTS FEHLGESCHLAGEN{NC}")
        print(f"{'═'*50}\n")

        sys.exit(0 if passed == total else 1)

    finally:
        try:
            os.killpg(os.getpgid(qemu.pid), signal.SIGTERM)
        except Exception:
            qemu.kill()


if __name__ == "__main__":
    main()
