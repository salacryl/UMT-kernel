#!/bin/bash
# UMT End-to-End Test Runner
# ===========================
# 1. Alte QEMU-Instanzen beenden
# 2. Kernel bauen
# 3. Hover-Test ausführen (startet QEMU automatisch)
# 4. Ergebnis zurückgeben
#
# Verwendung:
#   ./tools/run_test.sh                  # Headless (ohne Gazebo)
#   ./tools/run_test.sh --gz             # Mit Gazebo (muss separat laufen)
#   ./tools/run_test.sh --gz --log       # Mit UART-Log
#   ./tools/run_test.sh --verbose        # Alle UART-Frames zeigen

set -e

GREEN='\033[0;32m'
RED='\033[0;31m'
CYAN='\033[0;36m'
YELLOW='\033[1;33m'
BOLD='\033[1m'
NC='\033[0m'

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
PROJECT_DIR="$(dirname "$SCRIPT_DIR")"
cd "$PROJECT_DIR"

# ── Argumente durchreichen ────────────────────────────────────────────────
TEST_ARGS=()
LOG_FLAG=""

for arg in "$@"; do
    case "$arg" in
        --log)
            LOG_FLAG="--log logs/test_$(date +%Y%m%d_%H%M%S).log"
            mkdir -p logs
            ;;
        *)
            TEST_ARGS+=("$arg")
            ;;
    esac
done

# ── Alte QEMU-Instanzen auf Test-Port beenden ────────────────────────────
echo -e "${CYAN}${BOLD}UMT End-to-End Test${NC}"
echo -e "${CYAN}═══════════════════════════════════════════════════${NC}"

# Port 5557 (Test-Port) prüfen
if lsof -i :5557 -t &>/dev/null; then
    echo -e "${YELLOW}Beende alte QEMU-Instanz auf Port 5557...${NC}"
    lsof -i :5557 -t | xargs kill -9 2>/dev/null || true
    sleep 0.5
fi

# ── Build ─────────────────────────────────────────────────────────────────
echo -e "\n${CYAN}[1/3] Kernel bauen...${NC}"
cargo build --release --features qemu-uart,flight 2>&1 | tail -3
echo -e "${GREEN}Build OK${NC}"

# ── Test ausführen ────────────────────────────────────────────────────────
echo -e "\n${CYAN}[2/3] Hover-Test starten...${NC}"

python3 tools/test_hover.py --no-build ${LOG_FLAG} "${TEST_ARGS[@]}"
EXIT_CODE=$?

# ── Ergebnis ──────────────────────────────────────────────────────────────
echo -e "\n${CYAN}[3/3] Aufräumen...${NC}"

# QEMU auf Test-Port beenden (falls noch aktiv)
if lsof -i :5557 -t &>/dev/null; then
    lsof -i :5557 -t | xargs kill -9 2>/dev/null || true
fi

if [ -n "$LOG_FLAG" ]; then
    LOG_FILE=$(echo "$LOG_FLAG" | awk '{print $2}')
    echo -e "  UART-Log: ${GREEN}${LOG_FILE}${NC}"
fi

exit $EXIT_CODE
