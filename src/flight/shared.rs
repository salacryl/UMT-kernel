//! Shared Memory zwischen allen Flight-Harts
//!
//! # Invariante
//! Der Hart-0-Main-Loop MUSS ≥ 400 000 Hz laufen.
//! Jede Funktion die aus tick() aufgerufen wird, DARF:
//!   ✓ AtomicLoad / AtomicStore (Relaxed, ~3 Zyklen)
//!   ✓ O(1) Arithmetik
//! Sie DARF NICHT:
//!   ✗ UART / SBI-Calls
//!   ✗ Loops unbekannter Länge
//!   ✗ Locks / Spinlocks
//!
//! # Cache-Alignment
//! Jede Gruppe liegt auf einer eigenen 64-Byte Cache-Line,
//! um False Sharing zwischen Harts zu vermeiden.
//!
//! # Fixed-Point Encoding
//! Winkel/Beschleunigung als i32 × 10_000 (4 Dezimalstellen):
//!   1.0 rad  → 10_000
//!   9.81 m/s² → 98_100
//! Höhe als i32 in cm.
//! Motor-RPM als u32, Bereich 0–800.

use core::sync::atomic::{AtomicI32, AtomicU32, AtomicU64, AtomicU8, Ordering};

// ─── Flugmodi ─────────────────────────────────────────────────────────────────

pub const MODE_IDLE:    u8 = 0;
pub const MODE_TAKEOFF: u8 = 1;
pub const MODE_HOVER:   u8 = 2;
pub const MODE_FLY:     u8 = 3;
pub const MODE_LAND:    u8 = 4;
pub const MODE_ESTOP:   u8 = 5; // Emergency stop

// ─── CMD-Codes (Hart 2 → Hart 0, über pending_cmd) ───────────────────────────

pub const CMD_NONE:    u8 = 0;
pub const CMD_TAKEOFF: u8 = 1;
pub const CMD_LAND:    u8 = 2;
pub const CMD_HOVER:   u8 = 3;
pub const CMD_MOVE:    u8 = 4; // args: vx, vy, vz, yaw_rate (cm/s, ×100)
pub const CMD_ESTOP:   u8 = 5;
pub const CMD_HOLD:    u8 = 6; // args: on(0/1) — latch aktuelle Pose als Ziel

// ─── Fixed-Point Hilfsfunktionen ──────────────────────────────────────────────

/// Lädt einen i32-Atomikwert und konvertiert zu f32 (÷10_000).
#[inline(always)]
pub fn load_fp(a: &AtomicI32) -> f32 {
    a.load(Ordering::Relaxed) as f32 / 10_000.0
}

/// Speichert f32 als i32-Atomikwert (×10_000).
#[inline(always)]
pub fn store_fp(a: &AtomicI32, v: f32) {
    a.store((v * 10_000.0) as i32, Ordering::Relaxed);
}

// ─── FlightShared ─────────────────────────────────────────────────────────────

/// Geteilter Zustand aller Flight-Harts.
///
/// Layout: 4 Cache-Lines à 64 Byte, je einer Schreiber-Gruppe.
#[repr(C, align(64))]
pub struct FlightShared {
    // ── Cache-Line 0: IMU-Daten (Schreiber: Hart 2, Leser: Hart 3) ──────────
    /// Roll, Pitch, Yaw in rad × 10_000
    pub imu_rpy:   [AtomicI32; 3],
    /// Lineare Beschleunigung ax,ay,az in m/s² × 10_000
    pub imu_acc:   [AtomicI32; 3],
    /// Winkelgeschwindigkeit gx,gy,gz in rad/s × 10_000
    pub imu_gyro:  [AtomicI32; 3],
    /// Sensor-Sequenznummer (inkrementiert von Hart 2 nach jedem IMU-Frame)
    pub sensor_seq: AtomicU32,
    _pad0: [u8; 64 - 10 * 4],

    // ── Cache-Line 1: Barometer + Motoren (Schreiber: Hart 2 bzw. Hart 3) ───
    /// Höhe über Grund in cm
    pub baro_alt_cm: AtomicI32,
    /// Motor-Solldrehzahlen 0–800 RPM (Schreiber: Hart 3, Leser: Hart 4)
    pub motors: [AtomicU32; 4],
    _pad1: [u8; 64 - 5 * 4],

    // ── Cache-Line 2: Flugmodus + Zielwerte (Schreiber: Hart 0) ─────────────
    /// Aktueller Flugmodus (MODE_*)
    pub mode: AtomicU8,
    _pad2a: [u8; 3],
    /// Zielwerte: [0]=alt_cm, [1]=vx cm/s, [2]=vy cm/s, [3]=yaw_rate ×100
    pub target: [AtomicI32; 4],
    _pad2: [u8; 64 - 1 - 3 - 4 * 4],

    // ── Cache-Line 3: CMD-Kanal (Schreiber: Hart 2, Leser: Hart 0) ──────────
    /// Ausstehender Befehl (CMD_*). Hart 2 setzt, Hart 0 konsumiert (→ CMD_NONE).
    /// Store-Release / Load-Acquire für korrekte Sichtbarkeit.
    pub pending_cmd:  AtomicU8,
    _pad3a: [u8; 3],
    /// CMD-Argumente (Bedeutung je nach CMD)
    pub cmd_args:     [AtomicI32; 4],
    _pad3: [u8; 64 - 1 - 3 - 4 * 4],

    // ── Cache-Line 4: Loop-Zähler (Schreiber: Hart 0, Leser: Hart 3) ────────
    /// Hart-0-Main-Loop-Iterationen seit Boot. Für Frequenzmessung.
    pub loop_counter: AtomicU64,
    /// Letzte gemessene Frequenz in Hz (Schreiber: Hart 3)
    pub measured_hz:  AtomicU32,
    /// Wird auf 1 gesetzt wenn measured_hz < 400_000 (Schreiber: Hart 3)
    pub freq_underrun: AtomicU8,
    _pad4: [u8; 64 - 8 - 4 - 1],

    // ── Cache-Line 5: LiDAR-Hindernisabstände (Schreiber: Hart 2) ────────────
    /// Kürzeste Distanz je Himmelsrichtung in cm. 10_000 = kein Hindernis.
    /// Schreiber: Hart 2 (via LIDAR:-Frame), Leser: Hart 0 (Obstacle-Avoidance)
    pub lidar_front: AtomicI32,
    pub lidar_right: AtomicI32,
    pub lidar_back:  AtomicI32,
    pub lidar_left:  AtomicI32,
    /// Globales Minimum über alle Richtungen (schnelle Kollisionserkennung)
    pub lidar_min:   AtomicI32,
    _pad5: [u8; 64 - 5 * 4],

    // ── Cache-Line 7: Welt-Pose + Pos-Hold (Schreiber: Hart 2) ──────────────
    /// Welt-Pose aus Host-Telemetrie (GPS/VIO/Ground-Truth).
    /// Schreiber: Hart 2 via POSE:-Frame. Leser: Hart 3 Pos-Hold.
    pub pose_x_cm:    AtomicI32,   // Welt-X in cm
    pub pose_y_cm:    AtomicI32,   // Welt-Y in cm
    pub pose_yaw_fp:  AtomicI32,   // Yaw in rad × 10_000
    /// Pos-Hold-Ziel (gelatcht beim CMD_HOLD-Aktivieren)
    pub target_x_cm:  AtomicI32,
    pub target_y_cm:  AtomicI32,
    /// Pos-Hold aktiv? 0=aus, 1=an. Bei 1 überschreibt Pos-Hold die vx/vy-Targets.
    pub pos_hold_on:  AtomicU8,
    /// DEBUG: # UART-Bytes von Hart 2 empfangen
    pub dbg_rx_bytes: AtomicU32,
    /// DEBUG: # Zeilen parsed
    pub dbg_rx_lines: AtomicU32,
    _pad7: [u8; 64 - 5 * 4 - 1 - 8],
    // target_yaw_fp: stattdessen cmd_args[3] verwenden (beim CMD_HOLD-Latchen)

    // ── Cache-Line 6: Debug-Daten (Schreiber: Hart 3, Leser: Hart 4) ────────
    /// PID-Fehlerterme × 100: [alt_cm, roll_rad, pitch_rad, yaw_rate_rad_s]
    pub dbg_err:  [AtomicI32; 4],
    /// PID-Ausgaben × 100 (rad/s): [alt, roll, pitch, yaw]
    pub dbg_out:  [AtomicI32; 4],
    /// Rohe Motorwerte × 100 (Float vor Integer-Truncation)
    pub dbg_mraw: [AtomicI32; 4],
    /// Pos-Hold Debug × 100: [vel_world_y, ay_cmd, err_wy, tr]
    pub dbg_poshold: [AtomicI32; 4],
    _pad6: [u8; 64 - 16 * 4],
}

// Compile-Zeit-Prüfung: Struktur darf 6 × 64 = 384 Bytes nicht überschreiten
const _: () = assert!(
    core::mem::size_of::<FlightShared>() <= 640,
    "FlightShared übersteigt 10 Cache-Lines"
);

impl FlightShared {
    pub const fn new() -> Self {
        Self {
            imu_rpy:   [AtomicI32::new(0), AtomicI32::new(0), AtomicI32::new(0)],
            imu_acc:   [AtomicI32::new(0), AtomicI32::new(0), AtomicI32::new(-98_100)],
            imu_gyro:  [AtomicI32::new(0), AtomicI32::new(0), AtomicI32::new(0)],
            sensor_seq: AtomicU32::new(0),
            _pad0:     [0; 64 - 10 * 4],

            baro_alt_cm: AtomicI32::new(0),
            motors:      [AtomicU32::new(0), AtomicU32::new(0),
                          AtomicU32::new(0), AtomicU32::new(0)],
            _pad1:       [0; 64 - 5 * 4],

            mode:    AtomicU8::new(MODE_IDLE),
            _pad2a:  [0; 3],
            target:  [AtomicI32::new(0), AtomicI32::new(0),
                      AtomicI32::new(0), AtomicI32::new(0)],
            _pad2:   [0; 64 - 1 - 3 - 4 * 4],

            pending_cmd: AtomicU8::new(CMD_NONE),
            _pad3a:      [0; 3],
            cmd_args:    [AtomicI32::new(0), AtomicI32::new(0),
                          AtomicI32::new(0), AtomicI32::new(0)],
            _pad3:       [0; 64 - 1 - 3 - 4 * 4],

            loop_counter:  AtomicU64::new(0),
            measured_hz:   AtomicU32::new(0),
            freq_underrun: AtomicU8::new(0),
            _pad4:         [0; 64 - 8 - 4 - 1],

            lidar_front: AtomicI32::new(10_000),
            lidar_right: AtomicI32::new(10_000),
            lidar_back:  AtomicI32::new(10_000),
            lidar_left:  AtomicI32::new(10_000),
            lidar_min:   AtomicI32::new(10_000),
            _pad5:       [0; 64 - 5 * 4],

            pose_x_cm:   AtomicI32::new(0),
            pose_y_cm:   AtomicI32::new(0),
            pose_yaw_fp: AtomicI32::new(0),
            target_x_cm: AtomicI32::new(0),
            target_y_cm: AtomicI32::new(0),
            pos_hold_on: AtomicU8::new(0),
            dbg_rx_bytes: AtomicU32::new(0),
            dbg_rx_lines: AtomicU32::new(0),
            _pad7:       [0; 64 - 5 * 4 - 1 - 8],

            dbg_err:  [AtomicI32::new(0), AtomicI32::new(0),
                       AtomicI32::new(0), AtomicI32::new(0)],
            dbg_out:  [AtomicI32::new(0), AtomicI32::new(0),
                       AtomicI32::new(0), AtomicI32::new(0)],
            dbg_mraw: [AtomicI32::new(0), AtomicI32::new(0),
                       AtomicI32::new(0), AtomicI32::new(0)],
            dbg_poshold: [AtomicI32::new(0), AtomicI32::new(0),
                          AtomicI32::new(0), AtomicI32::new(0)],
            _pad6:    [0; 64 - 16 * 4],
        }
    }

    // ── Hart-0-Hilfsmethoden (MÜSSEN O(1) bleiben) ───────────────────────────

    /// Konsumiert einen ausstehenden CMD atomar. O(1), ~6 Zyklen.
    #[inline(always)]
    pub fn take_cmd(&self) -> u8 {
        // Load-Acquire: stellt sicher dass cmd_args vorher sichtbar sind
        let cmd = self.pending_cmd.load(Ordering::Acquire);
        if cmd != CMD_NONE {
            self.pending_cmd.store(CMD_NONE, Ordering::Release);
        }
        cmd
    }

    /// Setzt Flugmodus. O(1).
    #[inline(always)]
    pub fn set_mode(&self, mode: u8) {
        self.mode.store(mode, Ordering::Relaxed);
    }

    /// Liest Flugmodus. O(1).
    #[inline(always)]
    pub fn get_mode(&self) -> u8 {
        self.mode.load(Ordering::Relaxed)
    }

    /// Inkrementiert Loop-Zähler. O(1), ~5 Zyklen.
    #[inline(always)]
    pub fn tick_loop(&self) {
        self.loop_counter.fetch_add(1, Ordering::Relaxed);
    }
}

/// Globale Instanz — von allen Harts gemeinsam genutzt.
pub static FLIGHT: FlightShared = FlightShared::new();
