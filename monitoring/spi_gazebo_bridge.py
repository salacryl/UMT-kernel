#!/usr/bin/env python3
"""
UMT SPI ↔ Gazebo/ROS2 Bridge
===============================
Liest SPI-Transaktions-Frames vom UMT-Kernel und sendet Sensor-Antworten zurück.
Unterstützt drei Verbindungsarten:

  --tcp HOST:PORT    QEMU Gazebo-Modus (./run-qemu.sh --gazebo)  ← empfohlen
  --port /dev/ttyX   Echter UART (VisionFive2 Hardware)
  --simulate         Offline-Test ohne Board/QEMU

Protokoll (ASCII, zeilenweise):
  Kernel → Host:
    SPI:CS:1\\r\\n          CS assert
    SPI:TX:AABBCC\\r\\n     Hex-kodierte TX-Bytes
    SPI:CS:0\\r\\n          CS deassert

  Host → Kernel (nur wenn Kernel mit --features qemu-uart gebaut):
    SPI:RX:DDEEFF\\r\\n     Hex-kodierte Sensor-Antwort

Vollständiger Ablauf mit QEMU:
  Terminal 1:  ./run-qemu.sh --gazebo
  Terminal 2:  python3 monitoring/spi_gazebo_bridge.py --tcp localhost:5555 [--ros2]

ROS2 Topics:
  Publish:   /umt/spi/tx  (std_msgs/UInt8MultiArray)
             /umt/spi/cs  (std_msgs/Bool)
  Subscribe: /umt/spi/rx  (std_msgs/UInt8MultiArray) → wird als SPI:RX: zurückgesendet
"""

import argparse
import sys
import time
import threading
from typing import Optional, List


# ─── Protokoll-Parser ─────────────────────────────────────────────────────────

class SpiFrame:
    """Repräsentiert einen geparsten SPI-Frame vom UMT-Kernel."""

    def __init__(self, kind: str, data: Optional[bytes] = None):
        self.kind = kind   # 'CS_ASSERT', 'CS_DEASSERT', 'TX'
        self.data = data   # Bytes bei TX-Frames, None bei CS-Frames
        self.timestamp = time.monotonic()

    def __repr__(self):
        if self.data:
            return f"SpiFrame({self.kind}, {self.data.hex().upper()})"
        return f"SpiFrame({self.kind})"


def parse_line(line: str) -> Optional[SpiFrame]:
    """Parst eine UART-Zeile in einen SpiFrame."""
    line = line.strip()

    if line == "SPI:CS:1":
        return SpiFrame("CS_ASSERT")
    if line == "SPI:CS:0":
        return SpiFrame("CS_DEASSERT")
    if line.startswith("SPI:TX:"):
        hex_str = line[7:]
        try:
            data = bytes.fromhex(hex_str)
            return SpiFrame("TX", data)
        except ValueError:
            print(f"[WARN] Ungültige Hex-Daten: {hex_str!r}", file=sys.stderr)
            return None

    return None  # Kein SPI-Frame (andere Kernel-Ausgabe)


# ─── Transaktions-Assembler ───────────────────────────────────────────────────

class SpiTransaction:
    """Fasst alle Frames einer CS-Assertion zusammen."""

    def __init__(self):
        self.tx_bytes: List[bytes] = []
        self.start_time: float = time.monotonic()

    def add_tx(self, data: bytes):
        self.tx_bytes.append(data)

    def all_tx(self) -> bytes:
        result = bytearray()
        for chunk in self.tx_bytes:
            result.extend(chunk)
        return bytes(result)

    def duration_ms(self) -> float:
        return (time.monotonic() - self.start_time) * 1000


# ─── Sensor-Simulator ─────────────────────────────────────────────────────────

class SensorSimulator:
    """
    Simulierter SPI-Slave für Tests ohne echte Hardware.

    Versteht einfache Sensor-Kommandos (z.B. SPI-Flash-Protokoll):
    - 0x9F → Read JEDEC ID: [0xEF, 0x40, 0x18]
    - 0x03 → Read Data (mit Adresse): gibt Testdaten zurück
    - Alles andere: Echo (Loopback)
    """

    JEDEC_ID = bytes([0xEF, 0x40, 0x18])  # Winbond W25Q128

    def respond(self, tx: bytes) -> bytes:
        if not tx:
            return b""

        cmd = tx[0]

        if cmd == 0x9F:  # JEDEC Read ID
            return self.JEDEC_ID[:len(tx) - 1]

        if cmd == 0x03 and len(tx) >= 4:  # Read Data
            # Adresse: tx[1:4], Daten: einfaches Muster
            addr = (tx[1] << 16) | (tx[2] << 8) | tx[3]
            data_len = len(tx) - 4
            return bytes([(addr + i) & 0xFF for i in range(data_len)])

        if cmd == 0x05:  # Read Status Register
            return bytes([0x00])  # WEL=0, BUSY=0

        # Fallback: Loopback
        return tx


# ─── UART Leser ───────────────────────────────────────────────────────────────

class TcpReader:
    """Verbindet sich mit QEMU's TCP-UART (./run-qemu.sh --gazebo)."""

    def __init__(self, host: str, port: int):
        import socket
        print(f"[TCP] Verbinde mit {host}:{port}...")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.connect((host, port))
        self.sock.settimeout(2.0)
        self._buf = b""
        print(f"[TCP] Verbunden ✓")

    def readline(self) -> Optional[str]:
        try:
            while b"\n" not in self._buf:
                chunk = self.sock.recv(256)
                if not chunk:
                    return None
                self._buf += chunk
            line, self._buf = self._buf.split(b"\n", 1)
            return line.rstrip(b"\r").decode("ascii", errors="replace")
        except TimeoutError:
            return None
        except Exception as e:
            print(f"[TCP] Fehler: {e}", file=sys.stderr)
            return None

    def write(self, data: bytes):
        try:
            self.sock.sendall(data)
        except Exception as e:
            print(f"[TCP] Schreibfehler: {e}", file=sys.stderr)

    def close(self):
        self.sock.close()


class UartReader:
    """Liest Zeilen von einem seriellen Port (VisionFive2 Hardware)."""

    def __init__(self, port: str, baud: int):
        import serial
        self.ser = serial.Serial(port, baud, timeout=1.0)

    def readline(self) -> Optional[str]:
        try:
            line = self.ser.readline()
            if line:
                return line.decode("ascii", errors="replace").strip()
        except Exception as e:
            print(f"[UART] Fehler: {e}", file=sys.stderr)
        return None

    def write(self, data: bytes):
        self.ser.write(data)

    def close(self):
        self.ser.close()


class SimulatedReader:
    """Simulierter UART für Tests ohne Hardware."""

    DEMO_FRAMES = [
        "SPI:CS:1",
        "SPI:TX:9F000000",  # Read JEDEC ID
        "SPI:CS:0",
        "SPI:CS:1",
        "SPI:TX:0300001000",  # Read 1 Byte ab Adresse 0x001000
        "SPI:CS:0",
    ]

    def __init__(self):
        self._frames = iter(self.DEMO_FRAMES)

    def readline(self) -> Optional[str]:
        try:
            line = next(self._frames)
            time.sleep(0.05)
            return line
        except StopIteration:
            return None

    def write(self, data: bytes):
        pass  # Simuliert: RX wird nicht zurückgesendet

    def close(self):
        pass


# ─── ROS2 Publisher (optional) ────────────────────────────────────────────────

class Ros2Publisher:
    """Publiziert SPI-Daten auf ROS2-Topics (nur wenn rclpy verfügbar)."""

    def __init__(self):
        try:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import Bool, UInt8MultiArray

            rclpy.init()
            self.node = Node("umt_spi_bridge")
            self.pub_cs = self.node.create_publisher(Bool, "/umt/spi/cs", 10)
            self.pub_tx = self.node.create_publisher(UInt8MultiArray, "/umt/spi/tx", 10)
            self.rx_data: Optional[bytes] = None

            def rx_callback(msg):
                self.rx_data = bytes(msg.data)

            self.sub_rx = self.node.create_subscription(
                UInt8MultiArray, "/umt/spi/rx", rx_callback, 10
            )
            self._rclpy = rclpy
            self._Bool = Bool
            self._UInt8MultiArray = UInt8MultiArray
            self.available = True
            print("[ROS2] Node gestartet: umt_spi_bridge")
        except ImportError:
            self.available = False
            print("[INFO] rclpy nicht gefunden — ROS2 deaktiviert")

    def publish_cs(self, active: bool):
        if not self.available:
            return
        msg = self._Bool()
        msg.data = active
        self.pub_cs.publish(msg)

    def publish_tx(self, data: bytes):
        if not self.available:
            return
        msg = self._UInt8MultiArray()
        msg.data = list(data)
        self.pub_tx.publish(msg)

    def spin_once(self):
        if self.available:
            self._rclpy.spin_once(self.node, timeout_sec=0)

    def shutdown(self):
        if self.available:
            self.node.destroy_node()
            self._rclpy.shutdown()


# ─── Bridge Main Loop ─────────────────────────────────────────────────────────

class SpiBridge:
    def __init__(self, reader, ros2: bool = False, simulate_sensor: bool = True):
        self.reader = reader
        self.simulator = SensorSimulator() if simulate_sensor else None
        self.ros2 = Ros2Publisher() if ros2 else None
        self.current_tx: Optional[SpiTransaction] = None
        self.transaction_count = 0

    def run(self):
        print("[Bridge] Warte auf SPI-Frames vom UMT-Kernel...")
        print("[Bridge] Protokoll: SPI:CS:1, SPI:TX:HEX, SPI:CS:0")
        print("[Bridge] Strg+C zum Beenden")
        print()

        try:
            while True:
                line = self.reader.readline()

                if self.ros2:
                    self.ros2.spin_once()

                if line is None:
                    continue

                # Nicht-SPI-Zeilen durchleiten (Kernel-Debug-Output)
                if not line.startswith("SPI:"):
                    print(f"[KERN] {line}")
                    continue

                frame = parse_line(line)
                if frame is None:
                    continue

                self._handle_frame(frame)

        except KeyboardInterrupt:
            print("\n[Bridge] Beendet.")
        finally:
            self.reader.close()
            if self.ros2:
                self.ros2.shutdown()

    def _handle_frame(self, frame: SpiFrame):
        if frame.kind == "CS_ASSERT":
            self.current_tx = SpiTransaction()
            print(f"[SPI] ── CS assert ──────────────────")
            if self.ros2:
                self.ros2.publish_cs(True)

        elif frame.kind == "TX":
            if self.current_tx is None:
                print(f"[WARN] TX ohne CS assert: {frame.data.hex().upper()}")
                return
            self.current_tx.add_tx(frame.data)
            print(f"[SPI] TX: {frame.data.hex().upper()}")

        elif frame.kind == "CS_DEASSERT":
            if self.current_tx is None:
                print(f"[WARN] CS deassert ohne vorherigen CS assert")
                return

            all_tx = self.current_tx.all_tx()
            duration = self.current_tx.duration_ms()
            self.transaction_count += 1

            print(f"[SPI] ── CS deassert ─ #{self.transaction_count} ─ {duration:.2f} ms")
            print(f"[SPI] Gesamt TX: {all_tx.hex().upper()} ({len(all_tx)} Bytes)")

            # Sensor-Simulation + RX zurücksenden
            if self.simulator and all_tx:
                rx = self.simulator.respond(all_tx)
                if rx:
                    print(f"[SIM] → RX: {rx.hex().upper()}")
                    # RX-Frame an Kernel zurückschicken (Kernel liest SPI:RX: Zeile)
                    frame = f"SPI:RX:{rx.hex().upper()}\r\n".encode()
                    self.reader.write(frame)

            # ROS2
            if self.ros2:
                self.ros2.publish_tx(all_tx)
                self.ros2.publish_cs(False)

            print()
            self.current_tx = None


# ─── Gazebo-spezifische Anbindung ─────────────────────────────────────────────

def gazebo_demo():
    """
    Zeigt wie der Bridge-Output in Gazebo eingebunden werden kann.

    In einer vollständigen Integration würde man:
    1. Ein Gazebo-Plugin schreiben, das auf /umt/spi/tx subscribt
    2. Das Plugin simuliert den Sensor und publiziert auf /umt/spi/rx
    3. Der Kernel liest die Antwort über UART

    Beispiel-Gazebo-Plugin (C++, konzeptuell):
    ```cpp
    // In einem GazeboROS2Plugin:
    sub_ = node_->create_subscription<std_msgs::msg::UInt8MultiArray>(
        "/umt/spi/tx", 10,
        [this](const std_msgs::msg::UInt8MultiArray::SharedPtr msg) {
            // SPI-Kommando interpretieren und Sensor-Modell abfragen
            auto response = sensor_model_.process(msg->data);
            // Antwort zurücksenden
            auto rx_msg = std_msgs::msg::UInt8MultiArray();
            rx_msg.data = response;
            pub_rx_->publish(rx_msg);
        }
    );
    ```
    """
    print("Gazebo-Integration: Siehe Kommentare in spi_gazebo_bridge.py")


# ─── Entry Point ──────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(
        description="UMT SPI ↔ Gazebo/ROS2 Bridge",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument("--tcp",         metavar="HOST:PORT",
                        help="TCP-Verbindung zu QEMU (z.B. localhost:5555) — für ./run-qemu.sh --gazebo")
    parser.add_argument("--port", "-p",  default="/dev/ttyUSB0",
                        help="Serieller UART-Port für VisionFive2 (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", "-b",  type=int, default=115200,
                        help="Baudrate (default: 115200)")
    parser.add_argument("--ros2",        action="store_true",
                        help="ROS2-Integration aktivieren (erfordert rclpy)")
    parser.add_argument("--simulate",    action="store_true",
                        help="Offline-Simulation ohne Board/QEMU")
    parser.add_argument("--no-sensor",   action="store_true",
                        help="Sensor-Simulator deaktivieren")
    args = parser.parse_args()

    if args.simulate:
        print("[INFO] Simulierter Modus (kein Board/QEMU nötig)")
        reader = SimulatedReader()
    elif args.tcp:
        # TCP-Modus: QEMU --gazebo
        parts = args.tcp.rsplit(":", 1)
        if len(parts) != 2:
            print(f"[ERROR] --tcp erwartet HOST:PORT, bekam: {args.tcp!r}", file=sys.stderr)
            sys.exit(1)
        host, port = parts[0], int(parts[1])
        reader = None
        for attempt in range(20):
            try:
                reader = TcpReader(host, port)
                break
            except Exception as e:
                print(f"[TCP] Verbindungsversuch {attempt + 1}/20: {e}")
                time.sleep(0.3)
        if reader is None:
            print(f"[ERROR] TCP-Verbindung zu {host}:{port} fehlgeschlagen.", file=sys.stderr)
            print(f"[HINT]  Läuft QEMU? QEMU-Log: /tmp/umt-qemu.log")
            sys.exit(1)
    else:
        try:
            reader = UartReader(args.port, args.baud)
            print(f"[INFO] UART: {args.port} @ {args.baud} baud")
        except Exception as e:
            print(f"[ERROR] UART-Port öffnen fehlgeschlagen: {e}", file=sys.stderr)
            print(f"[HINT]  Für QEMU: --tcp localhost:5555  |  Für Offline: --simulate")
            sys.exit(1)

    bridge = SpiBridge(
        reader,
        ros2=args.ros2,
        simulate_sensor=not args.no_sensor
    )
    bridge.run()


if __name__ == "__main__":
    main()
