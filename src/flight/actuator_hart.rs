//! Hart 4 — Actuator Output
//!
//! Liest Motorwerte aus FLIGHT.motors[] und sendet sie als ASCII-Frames über UART
//! an den Gazebo-Bridge. Gibt auch Frequenz- und Modus-Info aus.
//!
//! # Protokoll (Kernel → Gazebo-Bridge)
//! ```text
//! MOTOR:m0,m1,m2,m3\r\n    Drehzahl 0–800 RPM
//! FREQ:hz\r\n               Gemessene Hart-0-Schleifenfrequenz (Hz)
//! MODE:idle\r\n             Aktueller Flugmodus (bei Änderung)
//! WARN:UNDERRUN\r\n         Wenn measured_hz < 400_000
//! ```
//!
//! Nur Hart 4 schreibt UART. Kein anderer Hart darf im Flugbetrieb UART TX nutzen.

use core::arch::global_asm;
use core::sync::atomic::Ordering;
use super::shared::{
    FLIGHT, MODE_IDLE, MODE_TAKEOFF, MODE_HOVER, MODE_FLY, MODE_LAND, MODE_ESTOP,
};

// ─── Stack ────────────────────────────────────────────────────────────────────

// Hart-4-Stack-Top: 0x80440000  (Bereich 64 KiB: [0x80430000, 0x80440000))
global_asm!(
    ".section .text._hart4_start,\"ax\",@progbits",
    ".globl _hart4_start",
    "_hart4_start:",
    "  li   t0, 0x80440000",
    "  mv   sp, t0",
    "  la   t0, hart4_main",
    "  jr   t0",
);

// ─── Timer ────────────────────────────────────────────────────────────────────

#[cfg(feature = "qemu-uart")]
const TIMER_HZ: u64 = 10_000_000;
#[cfg(not(feature = "qemu-uart"))]
const TIMER_HZ: u64 = 4_000_000;

/// Motor-Frame alle 20 ms (50 Hz)
const MOTOR_INTERVAL_TICKS: u64 = TIMER_HZ / 50;
/// Freq/Mode-Frame alle 1 s
const STATUS_INTERVAL_TICKS: u64 = TIMER_HZ;
/// Mindest-Hauptloop-Frequenz
const MIN_LOOP_HZ: u32 = 400_000;

#[inline(always)]
fn rdtime() -> u64 {
    let t: u64;
    unsafe { core::arch::asm!("rdtime {}", out(reg) t, options(nomem, nostack)); }
    t
}

// ─── Rust-Einstiegspunkt ──────────────────────────────────────────────────────

#[no_mangle]
extern "C" fn hart4_main(_hartid: usize, _opaque: usize) -> ! {
    let mut last_motor    = rdtime();
    let mut last_status   = rdtime();
    let mut last_mode: u8 = 0xFF; // Ungültiger Startwert → sofort ausgeben
    let mut last_loop_cnt = FLIGHT.loop_counter.load(Ordering::Relaxed);
    let mut last_hz_ts    = rdtime();

    loop {
        let now = rdtime();

        // ── MOTOR-Frame ──────────────────────────────────────────────────────
        if now.wrapping_sub(last_motor) >= MOTOR_INTERVAL_TICKS {
            last_motor = now;
            emit_motor_frame();
            emit_dbg_frame();
        }

        // ── STATUS-Frames (Freq + Mode) ──────────────────────────────────────
        if now.wrapping_sub(last_status) >= STATUS_INTERVAL_TICKS {
            let dt_ticks = now.wrapping_sub(last_hz_ts);
            last_status  = now;
            last_hz_ts   = now;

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

            emit_freq_frame();
            emit_mode_frame(FLIGHT.mode.load(Ordering::Relaxed)); // Periodisch → Bridge nach Reconnect
            emit_pdbg_frame();
        }

        // ── Modus: sofort bei Änderung ───────────────────────────────────────
        let mode = FLIGHT.mode.load(Ordering::Relaxed);
        if mode != last_mode {
            last_mode = mode;
            emit_mode_frame(mode);
        }
    }
}

// ─── Frame-Ausgabe ────────────────────────────────────────────────────────────

fn emit_motor_frame() {
    let m0 = FLIGHT.motors[0].load(Ordering::Relaxed);
    let m1 = FLIGHT.motors[1].load(Ordering::Relaxed);
    let m2 = FLIGHT.motors[2].load(Ordering::Relaxed);
    let m3 = FLIGHT.motors[3].load(Ordering::Relaxed);

    puts("MOTOR:");
    put_u32(m0); putc(b',');
    put_u32(m1); putc(b',');
    put_u32(m2); putc(b',');
    put_u32(m3);
    putc(b'\r'); putc(b'\n');
}

fn emit_dbg_frame() {
    // DBG:ae,re,pe,ye,ao,ro,po,yo,m0f,m1f,m2f,m3f  (alle ×100)
    puts("DBG:");
    for (i, d) in FLIGHT.dbg_err.iter().enumerate() {
        if i > 0 { putc(b','); }
        put_i32(d.load(Ordering::Relaxed));
    }
    for d in &FLIGHT.dbg_out {
        putc(b',');
        put_i32(d.load(Ordering::Relaxed));
    }
    for d in &FLIGHT.dbg_mraw {
        putc(b',');
        put_i32(d.load(Ordering::Relaxed));
    }
    putc(b'\r'); putc(b'\n');
}

fn emit_pdbg_frame() {
    // PDBG: vel_wy×100, ay_cmd×100, err_wy×100, tr×100, ph_on, pose_y_cm, target_y_cm
    let ph = FLIGHT.pos_hold_on.load(Ordering::Relaxed);
    let py = FLIGHT.pose_y_cm  .load(Ordering::Relaxed);
    let ty = FLIGHT.target_y_cm.load(Ordering::Relaxed);
    puts("PDBG:");
    put_i32(FLIGHT.dbg_poshold[0].load(Ordering::Relaxed)); putc(b',');
    put_i32(FLIGHT.dbg_poshold[1].load(Ordering::Relaxed)); putc(b',');
    put_i32(FLIGHT.dbg_poshold[2].load(Ordering::Relaxed)); putc(b',');
    put_i32(FLIGHT.dbg_poshold[3].load(Ordering::Relaxed)); putc(b',');
    put_u32(ph as u32); putc(b',');
    put_i32(py); putc(b',');
    put_i32(ty);
    putc(b'\r'); putc(b'\n');
}

fn emit_freq_frame() {
    let hz = FLIGHT.measured_hz.load(Ordering::Relaxed);
    let underrun = FLIGHT.freq_underrun.load(Ordering::Relaxed);

    puts("FREQ:");
    put_u32(hz);
    putc(b'\r'); putc(b'\n');

    if underrun != 0 {
        puts("WARN:UNDERRUN\r\n");
    }

    // LiDAR-Status ausgeben (für Diagnose auf der Bridge-Seite)
    let lf = FLIGHT.lidar_front.load(Ordering::Relaxed);
    let lr = FLIGHT.lidar_right.load(Ordering::Relaxed);
    let lb = FLIGHT.lidar_back .load(Ordering::Relaxed);
    let ll = FLIGHT.lidar_left .load(Ordering::Relaxed);
    let lm = FLIGHT.lidar_min  .load(Ordering::Relaxed);
    // DEBUG: RX-Zähler
    puts("RXDBG:");
    put_u32(FLIGHT.dbg_rx_bytes.load(Ordering::Relaxed));
    putc(b',');
    put_u32(FLIGHT.dbg_rx_lines.load(Ordering::Relaxed));
    putc(b'\r'); putc(b'\n');

    puts("LIDAR_STATUS:");
    put_i32(lf); putc(b',');
    put_i32(lr); putc(b',');
    put_i32(lb); putc(b',');
    put_i32(ll); putc(b',');
    put_i32(lm);
    putc(b'\r'); putc(b'\n');
}

fn emit_mode_frame(mode: u8) {
    puts("MODE:");
    match mode {
        MODE_IDLE    => puts("idle"),
        MODE_TAKEOFF => puts("takeoff"),
        MODE_HOVER   => puts("hover"),
        MODE_FLY     => puts("fly"),
        MODE_LAND    => puts("land"),
        MODE_ESTOP   => puts("estop"),
        _            => puts("unknown"),
    }
    putc(b'\r'); putc(b'\n');
}

// ─── UART-Ausgabe ─────────────────────────────────────────────────────────────

/// Direktes UART-TX — kein SBI, kein Locking.
/// Nur Hart 4 darf diese Funktion aufrufen.
#[inline(always)]
fn putc(c: u8) {
    #[cfg(feature = "qemu-uart")]
    crate::spi::uart_rx::putc(c);
    #[cfg(not(feature = "qemu-uart"))]
    unsafe {
        // Fallback: SBI Legacy Console (VF2 ohne qemu-uart)
        core::arch::asm!(
            "ecall",
            in("a0") c as usize,
            in("a7") 1usize,
        );
    }
}

fn puts(s: &str) {
    for b in s.bytes() { putc(b); }
}

/// Gibt u32 dezimal aus.
fn put_u32(mut n: u32) {
    if n == 0 { putc(b'0'); return; }
    let mut buf = [0u8; 10];
    let mut i = 0;
    while n > 0 {
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
        i += 1;
    }
    for &d in buf[..i].iter().rev() { putc(d); }
}

/// Gibt i32 dezimal aus (mit optionalem Minus).
fn put_i32(n: i32) {
    if n < 0 { putc(b'-'); put_u32((-n) as u32); }
    else      { put_u32(n as u32); }
}
