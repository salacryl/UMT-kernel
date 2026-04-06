#!/bin/bash
# Build both kernels needed for the determinism comparison demo.
#
#   hello_riscv_clean  — PID only, minimal load
#   hello_riscv_load   — PID + Hart 1 running telemetry/logging/Prometheus sim
#
# Usage:  ./tools/build_compare.sh

set -e
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
OUT="${ROOT}/target/riscv64gc-unknown-none-elf/release"

echo "[build] Run 1: PID baseline (no extra load)"
(cd "$ROOT" && cargo build --release --features qemu-uart,flight --quiet)
cp "${OUT}/hello_riscv" "${OUT}/hello_riscv_clean"
echo "        → hello_riscv_clean"

echo "[build] Run 2: full load  (telemetry + logging + Prometheus on Hart 1)"
(cd "$ROOT" && cargo build --release --features qemu-uart,flight,load-demo --quiet)
cp "${OUT}/hello_riscv" "${OUT}/hello_riscv_load"
echo "        → hello_riscv_load"

echo ""
echo "Done. Run the comparison demo:"
echo "  python3 tools/slap_sim.py --compare"
