#!/usr/bin/env python3
"""
uart_metrics.py — Liest UMT Binär-Frames von UART und pusht zu Prometheus Pushgateway.

Frame-Format (26 Bytes):
    [0xFE 0xED]  Magic (2 B)
    ts           u32 LE  rdtime-Zähler
    dt           u32 LE  Ticks seit letztem Emit
    dloops       u32 LE  Loop-Iterationen im Intervall
    traps        u32 LE  Trap-Zähler gesamt
    recovered    u32 LE  Fault-Recovery-Zähler gesamt
    fsreads      u32 LE  FS-Lesezugriffe gesamt

Verwendung:
    python3 uart_metrics.py [PORT] [GATEWAY_URL]

Umgebungsvariablen:
    UMT_PORT       (Standard: /dev/ttyUSB0)
    UMT_GATEWAY    (Standard: http://localhost:9091)
    UMT_BAUD       (Standard: 115200)
    UMT_RDTIME_HZ  (Standard: 4000000 für VF2)
"""

import os
import sys
import struct
import serial
import urllib.request
import urllib.error

PORT      = sys.argv[1] if len(sys.argv) > 1 else os.getenv("UMT_PORT",    "/dev/ttyUSB0")
GATEWAY   = sys.argv[2] if len(sys.argv) > 2 else os.getenv("UMT_GATEWAY", "http://localhost:9091")
BAUD      = int(os.getenv("UMT_BAUD",      "115200"))
RDTIME_HZ = int(os.getenv("UMT_RDTIME_HZ", "4000000"))

PUSH_URL   = f"{GATEWAY}/metrics/job/umt"
MAGIC      = bytes([0xFE, 0xED])
FRAME_SIZE = 26   # 2 magic + 6 × u32
PAYLOAD    = FRAME_SIZE - 2  # 24 bytes of data


class CrlfSerial:
    """
    Wrapper um serial.Serial, der CRLF-Expansion transparent rückgängig macht.

    SBI legacy putchar fügt vor jedem 0x0A (LF) ein 0x0D (CR) ein.
    Das korrumpiert Binär-Frames, die 0x0A-Bytes enthalten.
    Diese Klasse filtert eingefügte 0x0D heraus.
    """

    def __init__(self, ser: serial.Serial):
        self._ser = ser
        self._pending: int | None = None

    def read_byte(self) -> int | None:
        b = self._next_raw()
        if b is None:
            return None
        if b != 0x0D:
            return b
        # 0x0D gelesen — nachfolgendes Byte prüfen
        nxt = self._next_raw()
        if nxt is None:
            return b          # 0x0D am Ende des Streams → als Datenbyte durchlassen
        if nxt == 0x0A:
            return 0x0A       # CRLF → LF (eingefügtes CR entfernen)
        self._pending = nxt   # kein LF → echtes 0x0D, nächstes Byte merken
        return b

    def _next_raw(self) -> int | None:
        if self._pending is not None:
            val = self._pending
            self._pending = None
            return val
        raw = self._ser.read(1)
        return raw[0] if raw else None


def parse_frame(data: bytes) -> dict:
    ts, dt, dloops, traps, recovered, fsreads = struct.unpack_from("<6I", data)
    loop_hz = (dloops * RDTIME_HZ / dt) if dt > 0 else 0.0
    return dict(ts=ts, dt=dt, dloops=dloops, traps=traps,
                recovered=recovered, fsreads=fsreads, loop_hz=loop_hz)


def build_payload(m: dict) -> str:
    return "\n".join([
        "# HELP umt_loop_hz Main-Loop Iterationen pro Sekunde",
        "# TYPE umt_loop_hz gauge",
        f"umt_loop_hz {m['loop_hz']:.1f}",
        "# HELP umt_traps_total Traps gesamt",
        "# TYPE umt_traps_total counter",
        f"umt_traps_total {m['traps']}",
        "# HELP umt_recovered_total Page-Fault-Recoveries gesamt",
        "# TYPE umt_recovered_total counter",
        f"umt_recovered_total {m['recovered']}",
        "# HELP umt_fsreads_total Filesystem-Lesezugriffe gesamt",
        "# TYPE umt_fsreads_total counter",
        f"umt_fsreads_total {m['fsreads']}",
        "# HELP umt_rdtime_ticks Monotoner Timer-Zähler",
        "# TYPE umt_rdtime_ticks counter",
        f"umt_rdtime_ticks {m['ts']}",
    ]) + "\n"


def push(payload: str):
    req = urllib.request.Request(
        PUSH_URL, data=payload.encode(), method="POST",
        headers={"Content-Type": "text/plain; version=0.0.4"})
    try:
        urllib.request.urlopen(req, timeout=3)
    except urllib.error.URLError as e:
        print(f"[WARN] Pushgateway: {e}", flush=True)


def read_frame(cser: CrlfSerial) -> bytes | None:
    """Synchronisiert auf Magic-Bytes und liest einen Frame (CRLF-transparent)."""
    buf = bytearray()
    while True:
        b = cser.read_byte()
        if b is None:
            return None
        buf.append(b)
        if len(buf) >= 2 and buf[-2:] == MAGIC:
            payload = bytearray()
            while len(payload) < PAYLOAD:
                byte = cser.read_byte()
                if byte is None:
                    return None
                payload.append(byte)
            return bytes(payload)
        if len(buf) > 64:
            buf = buf[-2:]


def main():
    print(f"UMT Metrics Forwarder (binary)", flush=True)
    print(f"  Port:      {PORT} @ {BAUD}", flush=True)
    print(f"  Gateway:   {PUSH_URL}", flush=True)
    print(f"  rdtime Hz: {RDTIME_HZ:,}", flush=True)
    print(flush=True)

    with serial.Serial(PORT, BAUD, timeout=2) as ser:
        cser = CrlfSerial(ser)
        while True:
            try:
                data = read_frame(cser)
            except serial.SerialException as e:
                print(f"[ERR] {e}", flush=True)
                break
            if data is None:
                continue

            m = parse_frame(data)
            print(f"loop_hz={m['loop_hz']:>12.0f}  ts={m['ts']:>12}  dloops={m['dloops']:>10}", flush=True)
            push(build_payload(m))


if __name__ == "__main__":
    main()
