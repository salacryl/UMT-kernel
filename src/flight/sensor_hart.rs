//! Hart 2 — Sensor-Akquisition & CMD-Empfang
//!
//! Liest UART-Frames vom Gazebo-Bridge und schreibt sie in FLIGHT-Atomics.
//! Parst ebenfalls CMD:-Frames und setzt `FLIGHT.pending_cmd`.
//!
//! # Protokoll (Gazebo-Bridge → Kernel)
//! ```text
//! IMU:roll,pitch,yaw,ax,ay,az,gx,gy,gz\r\n   (Werte als i32 × 10_000)
//! BARO:alt_cm\r\n                             (i32, cm)
//! CMD:takeoff\r\n
//! CMD:land\r\n
//! CMD:hover\r\n
//! CMD:estop\r\n
//! CMD:move,vx,vy,vz,yaw_rate\r\n             (vx/vy/vz in cm/s, yaw_rate × 100)
//! ```
//!
//! Hart 2 schreibt ausschließlich, Hart 0/3 lesen ausschließlich.
//! Kein UART-TX auf Hart 2.

use core::arch::global_asm;
use core::sync::atomic::Ordering;
use super::shared::{
    FLIGHT,
    CMD_NONE, CMD_TAKEOFF, CMD_LAND, CMD_HOVER, CMD_MOVE, CMD_ESTOP, CMD_HOLD,
};

/// Kein-Hindernis-Sentinel (100 m in cm)
const LIDAR_NO_OBSTACLE: i32 = 10_000;

// ─── Stack-Größe: 64 KiB ─────────────────────────────────────────────────────

/// Hart-2-Stack-Top (exklusiv): 0x80420000
/// Bereich: [0x80410000, 0x80420000) — 64 KiB
const HART2_STACK_TOP: usize = 0x80420000;

// ─── Entry Point ─────────────────────────────────────────────────────────────

global_asm!(
    ".section .text._hart2_start,\"ax\",@progbits",
    ".globl _hart2_start",
    "_hart2_start:",
    "  li   t0, 0x80420000",
    "  mv   sp, t0",
    "  la   t0, hart2_main",
    "  jr   t0",
);

// ─── Timer-Hilfsfunktion ──────────────────────────────────────────────────────

#[inline(always)]
fn rdtime() -> u64 {
    let t: u64;
    unsafe { core::arch::asm!("rdtime {}", out(reg) t, options(nomem, nostack)); }
    t
}

// ─── Rust-Einstiegspunkt ──────────────────────────────────────────────────────

#[no_mangle]
extern "C" fn hart2_main(_hartid: usize, _opaque: usize) -> ! {
    loop {
        #[cfg(feature = "qemu-uart")]
        {
            let mut line_buf = [0u8; 128];
            if let Some(len) = crate::spi::uart_rx::readline(&mut line_buf, 50) {
                FLIGHT.dbg_rx_bytes.fetch_add(len as u32, Ordering::Relaxed);
                FLIGHT.dbg_rx_lines.fetch_add(1, Ordering::Relaxed);
                parse_line(&line_buf[..len]);
            }
        }
        #[cfg(not(feature = "qemu-uart"))]
        {
            // VF2: echter SPI-Sensor — Platzhalter, Daten über anderen Kanal
            core::hint::spin_loop();
        }
    }
}

// ─── Frame-Parser ─────────────────────────────────────────────────────────────

fn parse_line(line: &[u8]) {
    if starts_with(line, b"IMU:") {
        parse_imu(&line[4..]);
    } else if starts_with(line, b"BARO:") {
        parse_baro(&line[5..]);
    } else if starts_with(line, b"LIDAR:") {
        parse_lidar(&line[6..]);
    } else if starts_with(line, b"POSE:") {
        parse_pose(&line[5..]);
    } else if starts_with(line, b"CMD:") {
        parse_cmd(&line[4..]);
    }
    // Unbekannte Frames ignorieren
}

fn parse_imu(data: &[u8]) {
    // Format: roll,pitch,yaw,ax,ay,az,gx,gy,gz  (9 × i32, durch Komma getrennt)
    let mut vals = [0i32; 9];
    if parse_csv_i32(data, &mut vals) < 9 { return; }
    for (i, v) in vals[..3].iter().enumerate() {
        FLIGHT.imu_rpy[i].store(*v, Ordering::Relaxed);
    }
    for (i, v) in vals[3..6].iter().enumerate() {
        FLIGHT.imu_acc[i].store(*v, Ordering::Relaxed);
    }
    for (i, v) in vals[6..9].iter().enumerate() {
        FLIGHT.imu_gyro[i].store(*v, Ordering::Relaxed);
    }
    // Sequenznummer inkrementieren → Hart 3 erkennt neue Daten
    FLIGHT.sensor_seq.fetch_add(1, Ordering::Release);
}

fn parse_baro(data: &[u8]) {
    if let Some(v) = parse_i32(data) {
        FLIGHT.baro_alt_cm.store(v, Ordering::Relaxed);
    }
}

fn parse_cmd(data: &[u8]) {
    // Bereits ein CMD ausstehend? Nicht überschreiben (Hart 0 muss erst konsumieren).
    if FLIGHT.pending_cmd.load(Ordering::Acquire) != CMD_NONE {
        return;
    }

    if eq(data, b"takeoff") {
        FLIGHT.pending_cmd.store(CMD_TAKEOFF, Ordering::Release);
    } else if eq(data, b"land") {
        FLIGHT.pending_cmd.store(CMD_LAND, Ordering::Release);
    } else if eq(data, b"hover") {
        FLIGHT.pending_cmd.store(CMD_HOVER, Ordering::Release);
    } else if eq(data, b"estop") {
        FLIGHT.pending_cmd.store(CMD_ESTOP, Ordering::Release);
    } else if starts_with(data, b"move,") {
        parse_cmd_move(&data[5..]);
    } else if starts_with(data, b"hold,") {
        parse_cmd_hold(&data[5..]);
    }
}

fn parse_cmd_hold(data: &[u8]) {
    // Format: on (0/1)
    let mut vals = [0i32; 1];
    if parse_csv_i32(data, &mut vals) < 1 { return; }
    FLIGHT.cmd_args[0].store(vals[0], Ordering::Relaxed);
    FLIGHT.pending_cmd.store(CMD_HOLD, Ordering::Release);
}

fn parse_pose(data: &[u8]) {
    // Format: x_cm,y_cm,yaw_fp  (3 × i32, yaw als rad × 10_000)
    let mut vals = [0i32; 3];
    if parse_csv_i32(data, &mut vals) < 3 { return; }
    FLIGHT.pose_x_cm  .store(vals[0], Ordering::Relaxed);
    FLIGHT.pose_y_cm  .store(vals[1], Ordering::Relaxed);
    FLIGHT.pose_yaw_fp.store(vals[2], Ordering::Relaxed);
}

fn parse_lidar(data: &[u8]) {
    // Format: front_cm,right_cm,back_cm,left_cm,min_cm  (5 × i32)
    let mut vals = [LIDAR_NO_OBSTACLE; 5];
    if parse_csv_i32(data, &mut vals) < 5 { return; }
    FLIGHT.lidar_front.store(vals[0], Ordering::Relaxed);
    FLIGHT.lidar_right.store(vals[1], Ordering::Relaxed);
    FLIGHT.lidar_back .store(vals[2], Ordering::Relaxed);
    FLIGHT.lidar_left .store(vals[3], Ordering::Relaxed);
    FLIGHT.lidar_min  .store(vals[4], Ordering::Relaxed);
}

fn parse_cmd_move(data: &[u8]) {
    // Format: vx,vy,vz,yaw_rate  (4 × i32)
    let mut vals = [0i32; 4];
    if parse_csv_i32(data, &mut vals) < 4 { return; }
    for (i, v) in vals.iter().enumerate() {
        FLIGHT.cmd_args[i].store(*v, Ordering::Relaxed);
    }
    // Fence sicherstellen dass args vor cmd sichtbar sind
    FLIGHT.pending_cmd.store(CMD_MOVE, Ordering::Release);
}

// ─── Parse-Hilfsfunktionen ────────────────────────────────────────────────────

/// Parst kommagetrennte i32-Werte. Gibt Anzahl geparster Werte zurück.
fn parse_csv_i32(data: &[u8], out: &mut [i32]) -> usize {
    let mut idx = 0;
    let mut pos = 0;
    while idx < out.len() && pos < data.len() {
        let start = pos;
        while pos < data.len() && data[pos] != b',' { pos += 1; }
        if let Some(v) = parse_i32(&data[start..pos]) {
            out[idx] = v;
            idx += 1;
        } else {
            break;
        }
        if pos < data.len() { pos += 1; } // Komma überspringen
    }
    idx
}

/// Parst einen i32-Wert (optionales Vorzeichen, Dezimalziffern).
fn parse_i32(s: &[u8]) -> Option<i32> {
    let (s, neg) = if s.first() == Some(&b'-') { (&s[1..], true) } else { (s, false) };
    if s.is_empty() { return None; }
    let mut n: i32 = 0;
    for &b in s {
        if b < b'0' || b > b'9' { return None; }
        n = n.wrapping_mul(10).wrapping_add((b - b'0') as i32);
    }
    Some(if neg { -n } else { n })
}

#[inline(always)]
fn starts_with(s: &[u8], prefix: &[u8]) -> bool {
    s.len() >= prefix.len() && &s[..prefix.len()] == prefix
}

#[inline(always)]
fn eq(a: &[u8], b: &[u8]) -> bool {
    a.len() == b.len() && a == b
}
