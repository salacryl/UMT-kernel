//! Flight-State-Machine Cub — läuft auf Hart 0 im Main-Loop
//!
//! # Invariante (KRITISCH)
//! `tick()` DARF MAXIMAL O(1) kosten:
//!   ✓ AtomicLoad / AtomicStore  (~3 Zyklen)
//!   ✓ Arithmetik ohne Sprünge unbekannter Länge
//!   ✗ UART / SBI-Calls
//!   ✗ Loops
//!   ✗ Locks
//!
//! Hart 0 verarbeitet ausschließlich CMDs und setzt den Flugmodus.
//! Sensordaten und Motorausgabe obliegen Hart 2 / Hart 3 / Hart 4.

use crate::cub::Cub;
use crate::flight::shared::{
    FLIGHT,
    MODE_IDLE, MODE_TAKEOFF, MODE_HOVER, MODE_FLY, MODE_LAND, MODE_ESTOP,
    CMD_NONE, CMD_TAKEOFF, CMD_LAND, CMD_HOVER, CMD_MOVE, CMD_ESTOP, CMD_HOLD,
};
use core::sync::atomic::Ordering;

// ─── Konstanten ───────────────────────────────────────────────────────────────

/// Ziel-Hover-Höhe beim Takeoff (cm)
const TAKEOFF_ALT_CM: i32 = 200; // 2 Meter

/// Minimaler Sicherheitsabstand für Hindernisse (cm). Darunter → E-Stop.
const LIDAR_ESTOP_CM: i32 = 40;

// ─── Tick ─────────────────────────────────────────────────────────────────────

/// O(1) Flight-State-Machine.
/// Aufgerufen vom Hart-0-Main-Loop bei jeder Iteration.
/// Gibt `true` zurück wenn ein CMD verarbeitet wurde.
fn tick() -> bool {
    // Loop-Zähler inkrementieren (für 400-kHz-Watchdog auf Hart 3)
    FLIGHT.tick_loop();

    // ── LiDAR Obstacle-Avoidance (O(1): 1 atomic load) ──────────────────────
    // Prüft nur lidar_min, da dies das globale Minimum aller Richtungen ist.
    let mode = FLIGHT.get_mode();
    if mode != MODE_IDLE && mode != MODE_ESTOP {
        if FLIGHT.lidar_min.load(Ordering::Relaxed) < LIDAR_ESTOP_CM {
            for m in &FLIGHT.motors { m.store(0, Ordering::Relaxed); }
            FLIGHT.set_mode(MODE_ESTOP);
            return false;
        }
    }

    // ── Automatische Zustandsübergänge (jeden Tick, unabhängig von CMDs) ────────
    // BUGFIX: Zuvor liefen diese nur beim CMD-Tick → Drohne blieb ewig in TAKEOFF.
    let mode = FLIGHT.get_mode();
    match mode {
        MODE_TAKEOFF => {
            let alt = FLIGHT.baro_alt_cm.load(Ordering::Relaxed);
            let tgt = FLIGHT.target[0].load(Ordering::Relaxed);
            // Bei >90% der Ziel-Höhe in HOVER wechseln
            if alt >= tgt * 9 / 10 {
                FLIGHT.set_mode(MODE_HOVER);
            }
        }
        MODE_LAND => {
            let baro = FLIGHT.baro_alt_cm.load(Ordering::Relaxed);
            if baro <= 10 {
                // Gelandet — Motoren werden beim nächsten PID-Tick durch !active gestoppt
                FLIGHT.set_mode(MODE_IDLE);
            } else {
                // Sanfter Abstieg: Ziel = 60 cm unter aktueller Baro-Höhe.
                // PID regelt auf diesen Wert → ~0.5 m/s Sinkrate, kein freier Fall.
                // Lidar übernimmt Hindernisschutz über ESTOP-Pfad (< 40 cm).
                let tgt = (baro - 60).max(0);
                FLIGHT.target[0].store(tgt, Ordering::Relaxed);
            }
        }
        _ => {}
    }

    // CMD konsumieren (Load-Acquire → CMD-Argumente sichtbar)
    let cmd = FLIGHT.take_cmd();
    if cmd == CMD_NONE { return false; } // häufigster Fall: ~3 Zyklen, fertig

    let mode = FLIGHT.get_mode();

    match cmd {
        CMD_TAKEOFF => {
            if mode == MODE_IDLE {
                FLIGHT.target[0].store(TAKEOFF_ALT_CM, Ordering::Relaxed);
                FLIGHT.target[1].store(0, Ordering::Relaxed); // vx=0
                FLIGHT.target[2].store(0, Ordering::Relaxed); // vy=0
                FLIGHT.set_mode(MODE_TAKEOFF);
            }
        }
        CMD_HOVER => {
            if mode == MODE_TAKEOFF || mode == MODE_FLY {
                // Translation stoppen, aktuelle Höhe halten
                FLIGHT.target[1].store(0, Ordering::Relaxed);
                FLIGHT.target[2].store(0, Ordering::Relaxed);
                FLIGHT.set_mode(MODE_HOVER);
            }
        }
        CMD_MOVE => {
            if mode == MODE_HOVER || mode == MODE_FLY {
                // vx, vy (cmd_args[0], [1]): Geschwindigkeit in cm/s
                let vx = FLIGHT.cmd_args[0].load(Ordering::Relaxed);
                let vy = FLIGHT.cmd_args[1].load(Ordering::Relaxed);
                FLIGHT.target[1].store(vx, Ordering::Relaxed);
                FLIGHT.target[2].store(vy, Ordering::Relaxed);

                // vz (cmd_args[2]): Höhen-Offset in cm — direkt auf target[0] addieren
                let vz = FLIGHT.cmd_args[2].load(Ordering::Relaxed);
                if vz != 0 {
                    let cur = FLIGHT.target[0].load(Ordering::Relaxed);
                    // Clamp: 50 cm Minimum (kein Landen per Move), 1000 cm Maximum
                    let new_alt = (cur + vz).max(50).min(1_000);
                    FLIGHT.target[0].store(new_alt, Ordering::Relaxed);
                }
                // vz=0: Target beibehalten → Höhe wird gehalten wo sie kommandiert wurde

                // yaw_rate (cmd_args[3]): Ziel-Gierrate × 100
                let yaw_rate = FLIGHT.cmd_args[3].load(Ordering::Relaxed);
                FLIGHT.target[3].store(yaw_rate, Ordering::Relaxed);
                FLIGHT.set_mode(MODE_FLY);
            }
        }
        CMD_LAND => {
            if mode == MODE_HOVER || mode == MODE_FLY || mode == MODE_TAKEOFF {
                // Translation stoppen, Ziel-Höhe wird pro Tick gesenkt (baro - 20)
                FLIGHT.target[1].store(0, Ordering::Relaxed);
                FLIGHT.target[2].store(0, Ordering::Relaxed);
                FLIGHT.set_mode(MODE_LAND);
            }
        }
        CMD_ESTOP => {
            for m in &FLIGHT.motors { m.store(0, Ordering::Relaxed); }
            FLIGHT.set_mode(MODE_ESTOP);
        }
        CMD_HOLD => {
            let on = FLIGHT.cmd_args[0].load(Ordering::Relaxed);
            if on != 0 {
                // Aktuelle Pose als Ziel latchen
                let x = FLIGHT.pose_x_cm.load(Ordering::Relaxed);
                let y = FLIGHT.pose_y_cm.load(Ordering::Relaxed);
                FLIGHT.target_x_cm.store(x, Ordering::Relaxed);
                FLIGHT.target_y_cm.store(y, Ordering::Relaxed);
                FLIGHT.pos_hold_on.store(1, Ordering::Release);
            } else {
                FLIGHT.pos_hold_on.store(0, Ordering::Release);
            }
        }
        _ => { return false; }
    }

    true
}

// ─── Cub-Instanz ─────────────────────────────────────────────────────────────

pub static FLIGHT_CUB: Cub = Cub::new("flight", tick);
