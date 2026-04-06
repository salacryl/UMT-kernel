# UMT — Ursus maritimus Tyrannus Kernel

“The reasonable man adapts himself to the world: the unreasonable one persists in trying to adapt the world to himself. Therefore all progress depends on the unreasonable man.” - George Bernard Shaw

A bare-metal RISC-V S-Mode kernel written in Rust.  
No scheduler. No OS abstractions. Deterministic by construction.

---

## What Is This?

UMT is a minimal runtime kernel for RISC-V that runs directly under OpenSBI in Supervisor Mode.
It was built to answer one question:

> *How fast and how deterministically can embedded software run when you remove every abstraction that isn't strictly necessary?*

The answer, measured on real hardware (StarFive VisionFive 2) and in QEMU: **~29–30 million loop iterations per second**, completely unaffected by concurrent load on other harts.

### Design Philosophy

- **No scheduler** — a single deterministic main loop controls everything
- **No preemption, no time-slicing, no implicit context switches**
- **All subsystems are optional** — compiled in via Cargo feature flags, or not at all
- **Cubs instead of threads** — cooperative execution units registered in the main loop
- **Explicit over implicit** — nothing happens unless the main loop calls it

Everything that a conventional OS would handle in the background (scheduling, priority queues, interrupt dispatch) is either eliminated or made explicit and measurable.

---

## What Makes It Special?

### Multi-Hart Flight Computer Demo

UMT includes a complete multi-hart flight computer demonstrating real-time pos-hold PD control:

| Hart | Role |
|------|------|
| Hart 0 | Main loop — ticks all Cubs at ~29 MHz |
| Hart 2 | Sensor hart — reads IMU/BARO/LIDAR/POSE over UART |
| Hart 3 | Controller hart — PD position hold, emits MOTOR commands |
| Hart 4 | Actuator hart — sends MOTOR frames, reports loop frequency |
| Hart 1 | Free (metrics) or load-demo (simulated concurrent services) |

### Determinism Under Load Demo

The `--compare` mode of the Software-in-the-Loop simulation runs the kernel twice:

1. **Run 1 — Baseline**: Hart 1 idle. PID loop running on Harts 2–4.
2. **Run 2 — Full Load**: Hart 1 continuously running CRC-32 + Prometheus histogram + FNV-1a hashing in a tight loop — simulating concurrent telemetry serialisation, metric aggregation, and structured logging.

**Result: Hart-0 frequency is identical in both runs. Two flat lines at 29 MHz.**

No OS needed to achieve isolation. No priority inversion. No jitter. The hardware harts are physically independent — UMT simply doesn't add anything on top to break that.

### Software-in-the-Loop (SIL) Simulation

`tools/slap_sim.py` replaces the physical drone and Gazebo with a Python physics integrator (F=ma, torques, 50 Hz), while the real RISC-V kernel runs in QEMU and controls everything. The kernel receives realistic IMU/BARO/LIDAR/POSE data, computes motor commands, and the Python side integrates the resulting forces.

A 30 N × 100 ms lateral slap is applied in flight. The PD controller recovers within ~5 s with no human intervention — running at native RISC-V speed inside QEMU.

---
## Status
- ✓ v0.1: Simulated hover + slap recovery (Good Friday 2026)
- ✓ Running on VisionFive2 real hardware (Sv39, 16/16 self-tests)
- → Hardware drone prototype: coming soon
---
## Simulation:
![preview](https://github.com/user-attachments/assets/da1ebd13-3afc-49d0-8dea-87eb9150c5dd)
![preview](https://github.com/user-attachments/assets/0ea6e75b-a2bc-4b3d-b75d-05c4df456762)
![preview](https://github.com/user-attachments/assets/e31b14f2-3eb2-430f-a6e0-acc10a94fda7)

## Dependencies

### Rust toolchain

```bash
# Install Rust (if not already installed)
curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | sh

# Add the RISC-V bare-metal target
rustup target add riscv64gc-unknown-none-elf
```

### QEMU

```bash
# Debian/Ubuntu
sudo apt install qemu-system-riscv64

# Arch Linux
sudo pacman -S qemu-system-riscv

# macOS (Homebrew)
brew install qemu
```

### Python (for the simulation only)

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install matplotlib numpy
```

---

## Quick Start

### 1. Build the kernel

```bash
# Full build (all modules enabled by default)
cargo build --release

# Minimal kernel — no modules
cargo build --release --no-default-features

# Flight computer + SIL simulation
cargo build --release --features qemu-uart,flight
```

### 2. Run in QEMU

```bash
# Normal boot
./run-qemu.sh

# Self-diagnosis mode (runs all built-in tests at boot)
./run-qemu.sh --self-test
```

Exit QEMU: `Ctrl+A`, then `X`

### 3. Run the Slap Simulation (Software-in-the-Loop)

```bash
# Build the flight kernel
cargo build --release --features qemu-uart,flight

# Run live simulation with animated drone view
source .venv/bin/activate
python3 tools/slap_sim.py
```

The simulation:
- Starts QEMU with the kernel automatically
- Sends synthetic IMU/BARO/LIDAR/POSE data at 50 Hz
- Applies a 30 N lateral impulse after stable hover
- Shows a live animated view of the drone with Hz trace

### 4. Determinism Comparison Demo

```bash
# Build both kernels (baseline + load-demo)
./tools/build_compare.sh

# Run the two-run comparison
python3 tools/slap_sim.py --compare
```

This runs the full 22 s flight twice — once clean, once with Hart 1 saturated — and displays an overlay chart showing that Hart-0 frequency is identical in both runs.

---

## Feature Flags

| Feature | What it enables |
|---------|----------------|
| `trap-handling` | Trap vector, exception handler, TestTrapHandler for self-test |
| `paging` | Sv39 virtual memory |
| `fault-recovery` | Fault isolation and recovery primitives |
| `fs` | Flat filesystem (raw image at 0x82000000) |
| `cubs` | Cub registry + built-in Cubs |
| `metrics` | Loop counters on Hart 1 via binary UART frames |
| `mem` | DTB memory detection |
| `gpio-spi` | GPIO bit-bang SPI driver |
| `qemu-uart` | NS16550A UART-RX for QEMU (do not use on VisionFive 2) |
| `flight` | Multi-hart flight computer (requires `gpio-spi`) |
| `load-demo` | Hart 1 runs continuous CPU-bound workload for determinism demo |

All features are enabled by default. Build with `--no-default-features` for a minimal kernel.

---

## Self-Test Framework

The built-in test framework is always compiled. Activate it at runtime without recompiling:

```bash
./run-qemu.sh --self-test
```

Or manually:

```bash
echo -n "DIAG" > /tmp/boot_param.bin
qemu-system-riscv64 -machine virt -bios default \
  -kernel target/riscv64gc-unknown-none-elf/release/hello_riscv \
  -device loader,file=/tmp/boot_param.bin,addr=0x80300000,force-raw=on \
  -nographic
```

The kernel checks address `0x80300000` for the magic value `0x47414944` ("DIAG") at boot. If present, `TestTrapHandler` is installed (catches traps silently) and all test suites run.

---

## Hardware Target: StarFive VisionFive 2

The kernel runs on real RISC-V hardware. For VisionFive 2:
- Do **not** use the `qemu-uart` feature (different UART register stride)
- Use `vf2-boot.img` for SD card boot (see `run-qemu.sh` for the QEMU equivalent)
- The `monitoring/` directory contains a Prometheus + Pushgateway stack for live metric visualisation

---

## License

MIT — see [LICENSE](LICENSE).
