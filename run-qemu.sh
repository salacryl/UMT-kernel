#!/bin/bash
# QEMU Start-Skript für UMT Kernel

GREEN='\033[0;32m'
BLUE='\033[0;34m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m'

MODE="normal"
BUILD_TYPE="release"
FS_IMAGE=""
GAZEBO_PORT=5555

while [[ $# -gt 0 ]]; do
    case $1 in
        --self-test|-t)
            MODE="self-test"
            shift ;;
        --debug|-d)
            BUILD_TYPE="dev"
            shift ;;
        --fs)
            FS_IMAGE="$2"
            shift 2 ;;
        --gazebo)
            MODE="gazebo"
            shift ;;
        --gazebo-port)
            GAZEBO_PORT="$2"
            shift 2 ;;
        --help|-h)
            echo "UMT Kernel QEMU Runner"
            echo ""
            echo "Usage: $0 [OPTIONS]"
            echo ""
            echo "Options:"
            echo "  -t, --self-test        Self-Diagnosis Modus"
            echo "  -d, --debug            Debug-Build"
            echo "  --fs FILE              Filesystem-Image laden (Standard: umt-fs.img)"
            echo "  --gazebo               Flight-Computer + Gazebo-Bridge (UART via TCP Port 5555)"
            echo "  --gazebo-port PORT     TCP-Port für Gazebo-Bridge (Standard: 5555)"
            echo "  -h, --help             Diese Hilfe"
            echo ""
            echo "Beispiele:"
            echo "  $0                         # Normaler Boot"
            echo "  $0 --self-test             # Self-Diagnosis"
            echo "  $0 --gazebo                # Flight-Computer auf TCP:5555, Bridge verbinden mit:"
            echo "                             #   python3 monitoring/flight_bridge.py --tcp localhost:5555 --ui"
            echo ""
            echo "FS-Image erstellen:"
            echo "  python3 tools/mkfs-umt.py umt-fs.img fs_root/"
            echo ""
            echo "Exit QEMU: Ctrl+C (Gazebo-Modus) oder Ctrl+A, X (normal)"
            exit 0 ;;
        *)
            echo "Unbekannte Option: $1"
            exit 1 ;;
    esac
done

# ── Build ─────────────────────────────────────────────────────────────────
if [ "$MODE" = "self-test" ]; then
    echo -e "${BLUE}Building kernel (SELF-DIAGNOSIS)...${NC}"
    BUILD_FEATURES=""
elif [ "$MODE" = "gazebo" ]; then
    echo -e "${BLUE}Building kernel (FLIGHT-COMPUTER + GAZEBO-BRIDGE)...${NC}"
    BUILD_FEATURES="--features qemu-uart,flight"
else
    echo -e "${BLUE}Building kernel (NORMAL)...${NC}"
    BUILD_FEATURES=""
fi

if [ "$BUILD_TYPE" = "dev" ]; then
    cargo build $BUILD_FEATURES || { echo -e "${RED}Build failed!${NC}"; exit 1; }
    KERNEL_PATH="target/riscv64gc-unknown-none-elf/debug/hello_riscv"
else
    cargo build --release $BUILD_FEATURES || { echo -e "${RED}Build failed!${NC}"; exit 1; }
    KERNEL_PATH="target/riscv64gc-unknown-none-elf/release/hello_riscv"
fi
echo -e "${GREEN}✓ Build erfolgreich${NC}"
echo ""

# ── Filesystem-Image ──────────────────────────────────────────────────────
# Standard: umt-fs.img automatisch bauen wenn fs_root/ vorhanden
if [ -z "$FS_IMAGE" ] && [ -d "fs_root" ]; then
    FS_IMAGE="umt-fs.img"
    if [ ! -f "$FS_IMAGE" ] || [ "fs_root" -nt "$FS_IMAGE" ]; then
        echo -e "${BLUE}Erstelle Filesystem-Image aus fs_root/...${NC}"
        python3 tools/mkfs-umt.py "$FS_IMAGE" fs_root/ \
            || { echo -e "${YELLOW}⚠ FS-Image konnte nicht erstellt werden${NC}"; FS_IMAGE=""; }
        echo ""
    fi
fi

# ── QEMU-Argumente zusammenstellen ────────────────────────────────────────
QEMU_EXTRA_ARGS=""

# Self-Diagnosis Boot-Parameter
if [ "$MODE" = "self-test" ]; then
    BOOT_PARAM_FILE=$(mktemp)
    echo -n "DIAG" > "$BOOT_PARAM_FILE"
    QEMU_EXTRA_ARGS="$QEMU_EXTRA_ARGS -device loader,file=$BOOT_PARAM_FILE,addr=0x80300000,force-raw=on"
    echo -e "${YELLOW}Boot-Parameter: SELF-DIAGNOSIS aktiv (0x80300000 = 'DIAG')${NC}"
fi

# Filesystem-Image
if [ -n "$FS_IMAGE" ] && [ -f "$FS_IMAGE" ]; then
    QEMU_EXTRA_ARGS="$QEMU_EXTRA_ARGS -device loader,file=$FS_IMAGE,addr=0x82000000,force-raw=on"
    echo -e "${YELLOW}Filesystem: $FS_IMAGE → 0x82000000${NC}"
else
    echo -e "${YELLOW}Kein Filesystem-Image${NC}"
fi

echo ""

if [ "$MODE" = "gazebo" ]; then
    echo -e "${YELLOW}Flight-Computer + Gazebo-Bridge Modus:${NC}"
    echo -e "  UART → TCP-Socket auf Port ${GREEN}${GAZEBO_PORT}${NC}"
    echo -e "  Harts: Hart 0=State Machine, Hart 2=Sensor, Hart 3=PID, Hart 4=Actuator"
    echo -e ""
    echo -e "  In zweitem Terminal verbinden:"
    echo -e "    ${GREEN}python3 monitoring/flight_bridge.py --tcp localhost:${GAZEBO_PORT} --ui${NC}"
    echo -e "  Oder ohne Curses-UI:"
    echo -e "    ${GREEN}python3 monitoring/flight_bridge.py --tcp localhost:${GAZEBO_PORT}${NC}"
    echo ""
    echo -e "${YELLOW}Warte auf Bridge-Verbindung... (QEMU blockiert bis Client verbunden)${NC}"
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo ""

    # ── QEMU: UART via TCP-Socket ──────────────────────────────────────
    # -chardev socket: TCP-Server auf Port $GAZEBO_PORT, wartet auf Client
    # -serial chardev:gazebo: UART0 → TCP-Socket (statt stdio)
    # Kein -nographic nötig: Kernel-Output geht über TCP, QEMU-Monitor deaktiviert
    # Flight-Computer: 5 Harts (Hart 0-4)
    #   Hart 0: State Machine (main loop)
    #   Hart 1: reserviert (Metriken, deaktiviert im Gazebo-Modus)
    #   Hart 2: Sensor-Akquisition
    #   Hart 3: PID Flight Controller + Watchdog
    #   Hart 4: Aktuator-Output
    qemu-system-riscv64 \
        -machine virt \
        -smp 5 \
        -bios default \
        -kernel "$KERNEL_PATH" \
        -nographic \
        -chardev socket,id=gazebo,host=0.0.0.0,port=${GAZEBO_PORT},server=on,wait=on \
        -serial chardev:gazebo \
        $QEMU_EXTRA_ARGS
else
    echo -e "${YELLOW}Starte QEMU... (Ctrl+A, X zum Beenden)${NC}"
    echo ""
    echo "═══════════════════════════════════════════════════════════════"
    echo ""

    # ── QEMU: Normal/Self-Test ─────────────────────────────────────────
    qemu-system-riscv64 \
        -machine virt \
        -smp 2 \
        -bios default \
        -kernel "$KERNEL_PATH" \
        -nographic \
        -serial mon:stdio \
        $QEMU_EXTRA_ARGS
fi

QEMU_EXIT=$?

echo ""
echo "═══════════════════════════════════════════════════════════════"
echo -e "${GREEN}QEMU beendet${NC}"

# ── Aufräumen ─────────────────────────────────────────────────────────────
[ -n "$BOOT_PARAM_FILE" ] && rm -f "$BOOT_PARAM_FILE"

exit $QEMU_EXIT
