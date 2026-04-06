//! Hart 3 — PID Flight Controller + 400 kHz Watchdog
//!
//! PID läuft sensor-getriggert: Hart 3 pollt sensor_seq und rechnet sofort
//! wenn neue IMU-Daten vorliegen (~50 Hz Sensor-Rate).
//!
//! # Velocity-Estimator
//! Ohne GPS/Optical-Flow wird die Horizontalgeschwindigkeit aus der Neigung
//! geschätzt: a_horiz ≈ g × sin(θ) ≈ g × θ. Integration ergibt v_est.
//! Exponentieller Drag-Abfall verhindert Drift des Schätzers.
//!
//! Bei Yaw-Drehung wird v_est in den neuen Body-Frame rotiert, damit die
//! Bremsung in der richtigen Richtung wirkt.
//!
//! # Gains-Herleitung (Gazebo X3)
//!
//! Roll/Pitch haben UNTERSCHIEDLICHE Gains — abgeleitet aus Plant-Physik.
//! X3-Arme asymmetrisch: Roll-Arm=0.22m, Pitch-Arm=0.13m.
//! Gazebo IMU liefert Body-Frame-Winkel direkt (ZYX intrinsic Euler),
//! daher kein Cross-Coupling zwischen Achsen bei Yaw-Rotation.
//!
//! Roll  (arm=0.22m, Ixx=0.03):  Plant=0.329 → Kp=100, Kd=25, ζ=0.72
//! Pitch (arm=0.13m, Iyy=0.07):  Plant=0.0834 → Kp=400, Kd=96, ζ≈0.69
//! Yaw   (Izz≈0.04):             Plant=0.0673, Kp=40
//! Alt   (m=1.5):                 Plant=0.0299, Kp=0.25, Kd=0.4 → ζ=0.69
//!
//! # Motor-Mischung (X-Konfiguration, ENU)
//! ```text
//!    M1(FL,CW) --- M0(FR,CCW)
//!        |     X     |
//!    M2(RL,CCW) --- M3(RR,CW)
//! ```

use core::arch::global_asm;
use core::sync::atomic::Ordering;
use super::shared::{FLIGHT, MODE_HOVER, MODE_TAKEOFF, MODE_FLY, MODE_LAND, load_fp};
use libm;
use super::pid::Pid;

// ─── Stack ────────────────────────────────────────────────────────────────────

global_asm!(
    ".section .text._hart3_start,\"ax\",@progbits",
    ".globl _hart3_start",
    "_hart3_start:",
    "  li   t0, 0x80430000",
    "  mv   sp, t0",
    "  la   t0, hart3_main",
    "  jr   t0",
);

// ─── Konstanten ──────────────────────────────────────────────────────────────

#[cfg(feature = "qemu-uart")]
const TIMER_HZ: u64 = 10_000_000;
#[cfg(not(feature = "qemu-uart"))]
const TIMER_HZ: u64 = 4_000_000;

const WATCHDOG_INTERVAL_TICKS: u64 = TIMER_HZ / 5;
const MIN_LOOP_HZ: u32 = 400_000;

const HOVER_BASE: f32 = 656.0;
const MAX_RPM: f32 = 800.0;

/// Yaw-Mischung kompensiert asymmetrische Roll-Arme (Front=0.22m, Rear=0.20m).
/// Ohne Kompensation: Yaw erzeugt parasitären Roll-Torque → Achse verschoben.
/// front × 0.22 = rear × 0.20 → front = 10/11 ≈ 0.909
const YAW_FRONT: f32 = 10.0 / 11.0;  // 0.909
const YAW_REAR:  f32 = 1.0;

/// Stick-Befehl → Neigungswinkel: 0.0015 rad/(cm/s)
/// Full-Stick (100 cm/s) → 8.6° Tilt, Terminal-Vel ≈ 1.5 m/s
const VEL_TO_ANGLE: f32 = 0.0015;

/// Position-Hold PD-Gains: gewünschte Beschleunigung in m/s².
/// a_cmd = KP_A·err_m − KD_A·v_mps. Mit wn≈1.22, ζ≈0.90:
///   wn² = KP_A = 1.5 m/s²/m    (weiche Rückstellung, bleibt unter MAX_TILT)
///   2ζwn = KD_A = 2.2 /s        (fast kritisch gedämpft — α=0.05-Filter glättet KD-Signal)
/// KD=2.2 mit α=0.15 ist stabil (Gegensatz zu α=0.15+KD=2.5 → Instabilität).
/// Schneller Filter (τ≈0.11s) erlaubt zügige KD-Reaktion nach Impact.
/// bei 50cm Fehler + 1 m/s Geschw. → a_cmd=0.75-2.2=-1.45 → tilt=8.5° (weit unter 25°).
/// Tilt wird physik-basiert aus a_cmd/g abgeleitet, auf MAX_TILT begrenzt.
const POS_KP_A: f32  = 1.5;
const POS_KD_A: f32  = 2.2;
const MAX_TILT: f32  = 0.44;  // rad ≈ 25°

/// Brems-Gain: Gegentilt pro m/s geschätzter Geschwindigkeit.
/// 0.1 rad/(m/s) → bei 2 m/s → 11.5° Gegentilt.
/// Zeitkonstante Bremsung: τ = 1/(g × VEL_BRAKE) ≈ 1.0 s.
const VEL_BRAKE: f32 = 0.1;

/// Drag-Koeffizient für Velocity-Estimator (verhindert Drift).
/// 0.3 /s → Schätzung zerfällt mit τ ≈ 3.3 s ohne Neigung.
const VEL_DRAG: f32 = 0.3;

const G: f32 = 9.81;

#[inline(always)]
fn rdtime() -> u64 {
    let t: u64;
    unsafe { core::arch::asm!("rdtime {}", out(reg) t, options(nomem, nostack)); }
    t
}

// ─── Velocity-Estimator ──────────────────────────────────────────────────────

struct VelEstimator {
    vx: f32,       // geschätzte Vorwärts-Geschwindigkeit (m/s, Body-Frame)
    vy: f32,       // geschätzte Seitwärts-Geschwindigkeit (m/s, Body-Frame)
    prev_yaw: f32, // vorheriger Yaw-Winkel für Frame-Rotation
}

impl VelEstimator {
    const fn new() -> Self {
        Self { vx: 0.0, vy: 0.0, prev_yaw: 0.0 }
    }

    /// Update: integriert Neigung als Beschleunigung, rotiert bei Yaw-Änderung.
    /// Bei Yaw-Drehung: Drag massiv erhöht → Phantom-Velocity zerfällt in <0.3s.
    fn update(&mut self, pitch_body: f32, roll_body: f32, yaw: f32, yaw_rate: f32, dt: f32) {
        // Yaw-Rotation: Body-Frame-Geschwindigkeit in neuen Frame transformieren
        let d_yaw = yaw - self.prev_yaw;
        let d_yaw = if d_yaw > core::f32::consts::PI { d_yaw - 2.0 * core::f32::consts::PI }
                    else if d_yaw < -core::f32::consts::PI { d_yaw + 2.0 * core::f32::consts::PI }
                    else { d_yaw };
        self.prev_yaw = yaw;

        if libm::fabsf(d_yaw) > 0.001 {
            let c = libm::cosf(d_yaw);
            let s = libm::sinf(d_yaw);
            let vx_new =  self.vx * c + self.vy * s;
            let vy_new = -self.vx * s + self.vy * c;
            self.vx = vx_new;
            self.vy = vy_new;
        }

        // Beschleunigung aus Neigung: a ≈ g × sin(θ) ≈ g × θ
        self.vx += G * pitch_body * dt;
        self.vy += G * roll_body * dt;

        // Drag: bei Yaw-Drehung massiv erhöht (τ≈0.25s statt 3.3s).
        // Verhindert Phantom-Velocity-Aufbau aus Yaw-Torque-Störungen.
        let yaw_abs = libm::fabsf(yaw_rate);
        let drag = VEL_DRAG + yaw_abs * 10.0;
        let decay = (1.0 - drag * dt).max(0.0);
        self.vx *= decay;
        self.vy *= decay;
    }

    fn reset(&mut self) {
        self.vx = 0.0;
        self.vy = 0.0;
    }
}

// ─── Einstiegspunkt ──────────────────────────────────────────────────────────

#[no_mangle]
extern "C" fn hart3_main(_hartid: usize, _opaque: usize) -> ! {
    let mut alt_pid   = Pid::new(0.25, 0.005, 0.4);
    let mut roll_pid  = Pid::new(100.0, 0.5, 25.0);
    let mut pitch_pid = Pid::new(400.0, 2.0, 96.0);   // asymmetrisch: schwächerer Plant (arm=0.13m, Iyy=0.07)
    let mut yaw_pid   = Pid::new(40.0, 0.1, 0.0);

    let mut vel_est = VelEstimator::new();

    // Pos-Hold: Welt-Geschwindigkeit aus Pose-Differenzen (nicht aus Tilt,
    // damit externe Impacts korrekt gedämpft werden).
    let mut prev_pose_x_cm: i32 = 0;
    let mut prev_pose_y_cm: i32 = 0;
    let mut vel_world_x_mps: f32 = 0.0;  // Welt-Geschwindigkeit Filter (m/s)
    let mut vel_world_y_mps: f32 = 0.0;
    let mut pose_init = false;

    let mut last_seq: u32 = FLIGHT.sensor_seq.load(Ordering::Relaxed);
    let mut last_pid_time  = rdtime();
    let mut last_watchdog  = rdtime();
    let mut last_loop_cnt: u64 = FLIGHT.loop_counter.load(Ordering::Relaxed);
    let mut prev_active    = false;

    loop {
        let now = rdtime();

        let seq = FLIGHT.sensor_seq.load(Ordering::Acquire);
        if seq != last_seq {
            last_seq = seq;
            let dt = (now.wrapping_sub(last_pid_time)) as f32 / TIMER_HZ as f32;
            last_pid_time = now;

            // Welt-Geschwindigkeit aus Pose-Differenzen (Low-Pass α=0.3)
            let px = FLIGHT.pose_x_cm.load(Ordering::Relaxed);
            let py = FLIGHT.pose_y_cm.load(Ordering::Relaxed);
            if pose_init && dt > 1e-4 {
                let vx_raw = (px - prev_pose_x_cm) as f32 / 100.0 / dt;
                let vy_raw = (py - prev_pose_y_cm) as f32 / 100.0 / dt;
                // α=0.15: τ≈0.11s → schnelle Geschwindigkeitsschätzung (3× schneller als α=0.05).
                // Stabil mit KD=2.2. (α=0.15+KD=2.5 war instabil in Gazebo.)
                const A: f32 = 0.15;
                vel_world_x_mps = A * vx_raw + (1.0 - A) * vel_world_x_mps;
                vel_world_y_mps = A * vy_raw + (1.0 - A) * vel_world_y_mps;
            } else {
                pose_init = true;
            }
            prev_pose_x_cm = px;
            prev_pose_y_cm = py;

            run_pid(dt, &mut alt_pid, &mut roll_pid, &mut pitch_pid, &mut yaw_pid,
                    &mut prev_active, &mut vel_est,
                    vel_world_x_mps, vel_world_y_mps);
        }

        if now.wrapping_sub(last_watchdog) >= WATCHDOG_INTERVAL_TICKS {
            let dt_ticks = now.wrapping_sub(last_watchdog);
            last_watchdog = now;

            let cur_cnt = FLIGHT.loop_counter.load(Ordering::Relaxed);
            let delta   = cur_cnt.wrapping_sub(last_loop_cnt);
            last_loop_cnt = cur_cnt;

            let dt_s = dt_ticks as f32 / TIMER_HZ as f32;
            let hz = if dt_s > 0.0 { (delta as f32 / dt_s) as u32 } else { 0 };

            FLIGHT.measured_hz.store(hz, Ordering::Relaxed);
            FLIGHT.freq_underrun.store(
                if hz < MIN_LOOP_HZ { 1 } else { 0 },
                Ordering::Relaxed,
            );
        }
    }
}

// ─── PID-Logik ────────────────────────────────────────────────────────────────

fn run_pid(
    dt: f32,
    alt_pid:   &mut Pid,
    roll_pid:  &mut Pid,
    pitch_pid: &mut Pid,
    yaw_pid:   &mut Pid,
    prev_active: &mut bool,
    vel: &mut VelEstimator,
    vel_world_x: f32,   // m/s aus Pose-Diff (Welt-Frame)
    vel_world_y: f32,   // m/s aus Pose-Diff (Welt-Frame)
) {
    let mode = FLIGHT.mode.load(Ordering::Relaxed);
    let active = matches!(mode, MODE_HOVER | MODE_TAKEOFF | MODE_FLY | MODE_LAND);

    if !active {
        for m in &FLIGHT.motors { m.store(0, Ordering::Relaxed); }
        for d in &FLIGHT.dbg_err  { d.store(0, Ordering::Relaxed); }
        for d in &FLIGHT.dbg_out  { d.store(0, Ordering::Relaxed); }
        for d in &FLIGHT.dbg_mraw { d.store(0, Ordering::Relaxed); }
        alt_pid.reset();
        roll_pid.reset();
        pitch_pid.reset();
        yaw_pid.reset();
        vel.reset();
        *prev_active = false;
        return;
    }

    // ── Ist-Werte ───────────────────────────────────────────────────────
    let roll  = load_fp(&FLIGHT.imu_rpy[0]);
    let pitch = load_fp(&FLIGHT.imu_rpy[1]);
    let yaw   = load_fp(&FLIGHT.imu_rpy[2]);
    let yaw_rate = load_fp(&FLIGHT.imu_gyro[2]);
    let baro_alt = FLIGHT.baro_alt_cm.load(Ordering::Relaxed) as f32;

    // ── Sollwerte ───────────────────────────────────────────────────────
    let target_alt      = FLIGHT.target[0].load(Ordering::Relaxed) as f32;
    let vx_cmd          = FLIGHT.target[1].load(Ordering::Relaxed) as f32;
    let vy_cmd          = FLIGHT.target[2].load(Ordering::Relaxed) as f32;
    let target_yaw_rate = FLIGHT.target[3].load(Ordering::Relaxed) as f32 / 100.0;

    // ── Euler-Winkel sind intrinsic ZYX: roll/pitch sind Body-Frame.
    // KEINE Rotation nötig — Gazebo IMU liefert Body-Frame-Winkel direkt.
    let roll_body  = roll;
    let pitch_body = pitch;

    // Gyro-Raten sind BEREITS im Body-Frame (IMU ist starr am Airframe).
    // NICHT rotieren — Rotation würde D-Term auf falsche Achse lenken!
    let roll_rate_body  = load_fp(&FLIGHT.imu_gyro[0]);
    let pitch_rate_body = load_fp(&FLIGHT.imu_gyro[1]);

    // ── Velocity-Estimator ──────────────────────────────────────────────
    // Bei aktiver Yaw-Drehung: Estimator komplett zurücksetzen.
    // Yaw-Torque-Störungen erzeugen sonst Phantom-Velocity → Kippen.
    if libm::fabsf(yaw_rate) > 0.05 {
        vel.reset();
        vel.prev_yaw = yaw;
    } else {
        vel.update(pitch_body, roll_body, yaw, yaw_rate, dt);
    }

    // ── Sollwinkel: Pos-Hold (Kernel-seitig) oder Stick-Befehl ─────────
    let (target_pitch, target_roll) = if FLIGHT.pos_hold_on.load(Ordering::Relaxed) != 0 {
        // Pos-Hold: PD in physikalischen Einheiten, direkt auf Tilt abgebildet.
        // a_cmd = KP·err_m − KD·v_mps. tilt = a_cmd / g, geclampt auf MAX_TILT.
        // Nutzt ECHTE Welt-Geschwindigkeit (Pose-Differenz), kein VEL_BRAKE.
        let pose_x = FLIGHT.pose_x_cm  .load(Ordering::Relaxed) as f32;
        let pose_y = FLIGHT.pose_y_cm  .load(Ordering::Relaxed) as f32;
        let tx     = FLIGHT.target_x_cm.load(Ordering::Relaxed) as f32;
        let ty     = FLIGHT.target_y_cm.load(Ordering::Relaxed) as f32;
        let err_wx_m = (tx - pose_x) * 0.01;  // cm → m
        let err_wy_m = (ty - pose_y) * 0.01;
        // Welt (ENU) → Body (FRU, vy>0 = rechts)
        let c = libm::cosf(yaw);
        let s = libm::sinf(yaw);
        let err_bx =  c * err_wx_m + s * err_wy_m;
        let err_by =  s * err_wx_m - c * err_wy_m;
        let vel_bx =  c * vel_world_x + s * vel_world_y;
        let vel_by =  s * vel_world_x - c * vel_world_y;
        // Gewünschte Beschleunigung (m/s²) → Tilt (rad): tilt = a/g
        let ax_cmd = POS_KP_A * err_bx - POS_KD_A * vel_bx;
        let ay_cmd = POS_KP_A * err_by - POS_KD_A * vel_by;
        let tp = (ax_cmd / G).max(-MAX_TILT).min(MAX_TILT);
        let tr = (ay_cmd / G).max(-MAX_TILT).min(MAX_TILT);
        // Pos-Hold Debug (für PDBG:-Frame in Hart 4)
        FLIGHT.dbg_poshold[0].store((vel_world_y * 100.0) as i32, Ordering::Relaxed);
        FLIGHT.dbg_poshold[1].store((ay_cmd      * 100.0) as i32, Ordering::Relaxed);
        FLIGHT.dbg_poshold[2].store((err_wy_m    * 100.0) as i32, Ordering::Relaxed);
        FLIGHT.dbg_poshold[3].store((tr          * 100.0) as i32, Ordering::Relaxed);
        (tp, tr)
    } else {
        // Normaler Move-Pfad: Stick-Befehl gibt Zielwinkel vor, Velocity-Feedback
        // bremst aktiv. Terminal-Vel = vx_cmd × VEL_TO_ANGLE / VEL_BRAKE.
        let tp = vx_cmd * VEL_TO_ANGLE - VEL_BRAKE * vel.vx;
        let tr = vy_cmd * VEL_TO_ANGLE - VEL_BRAKE * vel.vy;
        (tp, tr)
    };

    // ── Fehler ──────────────────────────────────────────────────────────
    let alt_err      = target_alt - baro_alt;
    let roll_err     = target_roll  - roll_body;
    let pitch_err    = target_pitch - pitch_body;
    let yaw_rate_err = target_yaw_rate - yaw_rate;

    let roll_d  = -roll_rate_body;
    let pitch_d = -pitch_rate_body;

    // ── Warm-Start ──────────────────────────────────────────────────────
    if !*prev_active {
        alt_pid.warm_start(alt_err);
        roll_pid.warm_start(roll_err);
        pitch_pid.warm_start(pitch_err);
        yaw_pid.warm_start(yaw_rate_err);
        vel.prev_yaw = yaw;
    }
    *prev_active = true;

    // ── PID ─────────────────────────────────────────────────────────────
    let alt_out   = alt_pid  .update(alt_err, dt);
    let roll_out  = roll_pid .update_with_rate(roll_err,  roll_d,  dt);
    let pitch_out = pitch_pid.update_with_rate(pitch_err, pitch_d, dt);
    let yaw_out   = yaw_pid  .update(yaw_rate_err, dt);

    // ── Motor-Mischung ──────────────────────────────────────────────────
    // YAW_FRONT/YAW_REAR kompensieren asymmetrische Roll-Arme (0.22 vs 0.20 m),
    // damit Yaw keinen parasitären Roll-Torque erzeugt.
    let tilt_sq = pitch_body * pitch_body + roll_body * roll_body;
    let base = HOVER_BASE * (1.0 + tilt_sq * 0.5) + alt_out;
    let yaw_f = yaw_out * YAW_FRONT;  // Front-Motoren: reduziert (arm=0.22)
    let yaw_r = yaw_out * YAW_REAR;   // Rear-Motoren:  voll (arm=0.20)

    let m0f = (base - pitch_out - roll_out - yaw_f).max(0.0).min(MAX_RPM);  // FR
    let m1f = (base - pitch_out + roll_out + yaw_f).max(0.0).min(MAX_RPM);  // FL
    let m2f = (base + pitch_out + roll_out - yaw_r).max(0.0).min(MAX_RPM);  // RL
    let m3f = (base + pitch_out - roll_out + yaw_r).max(0.0).min(MAX_RPM);  // RR

    FLIGHT.motors[0].store(m0f as u32, Ordering::Relaxed);
    FLIGHT.motors[1].store(m1f as u32, Ordering::Relaxed);
    FLIGHT.motors[2].store(m2f as u32, Ordering::Relaxed);
    FLIGHT.motors[3].store(m3f as u32, Ordering::Relaxed);

    // ── Debug ───────────────────────────────────────────────────────────
    FLIGHT.dbg_err[0].store((alt_err      * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_err[1].store((roll_err     * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_err[2].store((pitch_err    * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_err[3].store((yaw_rate_err * 100.0) as i32, Ordering::Relaxed);

    FLIGHT.dbg_out[0].store((alt_out   * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_out[1].store((roll_out  * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_out[2].store((pitch_out * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_out[3].store((yaw_out   * 100.0) as i32, Ordering::Relaxed);

    FLIGHT.dbg_mraw[0].store((m0f * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_mraw[1].store((m1f * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_mraw[2].store((m2f * 100.0) as i32, Ordering::Relaxed);
    FLIGHT.dbg_mraw[3].store((m3f * 100.0) as i32, Ordering::Relaxed);
}
