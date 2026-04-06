//! Hart 1 — Metrics emission on a dedicated core.
//!
//! Hart 0 runs the compute loop at maximum throughput.
//! Hart 1 reads shared counters and emits binary frames via UART.
//!
//! With `load-demo` feature: Hart 1 additionally runs a continuous
//! CPU-bound workload that simulates concurrent telemetry serialization,
//! Prometheus metric aggregation, and structured logging.  This saturates
//! Hart 1 while Hart 0 continues at its native ~29 MHz — demonstrating
//! deterministic isolation between harts.

use core::arch::global_asm;
use crate::metrics::{self, Counter};

/// Emit interval: ~1 s at 4 MHz rdtime (VisionFive 2), ~1 s at 10 MHz (QEMU)
#[cfg(not(feature = "load-demo"))]
const EMIT_INTERVAL: usize = 4_000_000;
/// Under load-demo we emit more often so the Hz trace stays dense
#[cfg(feature = "load-demo")]
const EMIT_INTERVAL: usize = 1_000_000;

const MAGIC0: u8 = 0xFE;
const MAGIC1: u8 = 0xED;

// ── Entry point (assembly) ────────────────────────────────────────────────────
//
// SBI HSM calls _hart1_start with a0=hartid, a1=opaque.
// We set sp and jump to hart1_main (a0, a1 preserved).

global_asm!(
    ".section .text._hart1_start,\"ax\",@progbits",
    ".globl _hart1_start",
    "_hart1_start:",
    "  la t0, 0x80410000",   // Hart-1 stack (64 KiB above Hart-0 stack)
    "  mv sp, t0",
    "  la t0, hart1_main",
    "  jr t0",
);

// ── Load-demo: continuous CPU-bound workload ──────────────────────────────────

/// Prevents the compiler from optimising away the load work.
#[cfg(feature = "load-demo")]
static mut LOAD_SINK: u32 = 0;

/// Simulates three concurrent background services on Hart 1:
///
/// 1. **Telemetry serialiser** — CRC-32 over 256 "sensor bytes"
///    (models per-frame checksum before UART/network transmission)
///
/// 2. **Prometheus scraper** — histogram update over 64 samples
///    (min / max / sum / count; models metric aggregation)
///
/// 3. **Structured logger** — FNV-1a hash of a log line
///    (models log-entry integrity check before ring-buffer write)
///
/// All three fit inside L1 cache and stress the integer pipeline,
/// representative of real embedded telemetry stacks.
#[cfg(feature = "load-demo")]
#[inline(never)]
fn simulate_concurrent_services() {
    // ── 1) Telemetry: CRC-32 over 256 bytes ──────────────────────────────
    let mut crc: u32 = 0xFFFF_FFFF;
    for i in 0u32..256 {
        crc ^= i;
        for _ in 0..8 {
            crc = if crc & 1 != 0 { (crc >> 1) ^ 0xEDB8_8320 } else { crc >> 1 };
        }
    }

    // ── 2) Prometheus: histogram over 64 samples ──────────────────────────
    let mut sum: u64 = 0;
    let mut min: u32 = u32::MAX;
    let mut max: u32 = 0;
    for i in 0u32..64 {
        let v = crc.wrapping_add(i.wrapping_mul(0x9E37_79B9));
        sum = sum.wrapping_add(v as u64);
        if v < min { min = v; }
        if v > max { max = v; }
    }

    // ── 3) Logger: FNV-1a hash of a structured log line ──────────────────
    const LOG_LINE: &[u8] =
        b"INFO  umt::flight::controller ts=000000000 hz=29000000 y_cm=0 z_cm=200\n";
    let mut h: u32 = 0x811C_9DC5;   // FNV offset basis
    for b in LOG_LINE {
        h ^= *b as u32;
        h = h.wrapping_mul(0x0100_0193);   // FNV prime
    }

    // Prevent the optimiser from eliding the computation
    unsafe {
        core::ptr::write_volatile(
            &mut LOAD_SINK,
            crc ^ (sum as u32) ^ h ^ min ^ max,
        );
    }
}

// ── Rust entry point ──────────────────────────────────────────────────────────

/// Called from `_hart1_start`; runs until reset.
#[no_mangle]
extern "C" fn hart1_main(_hartid: usize, _opaque: usize) -> ! {
    // When load-demo + flight is active: pure CPU computation, NO UART output.
    // Binary metric frames would corrupt the flight controller's serial protocol.
    // Hart 1 just saturates the integer pipeline — Hart 0 must not notice.
    #[cfg(all(feature = "load-demo", feature = "flight"))]
    loop {
        simulate_concurrent_services();
    }

    // Normal metrics path: emit binary frames on UART (only without flight).
    #[cfg(not(all(feature = "load-demo", feature = "flight")))]
    {
        let mut last_emit:  usize = 0;
        let mut last_loops: usize = 0;

        loop {
            #[cfg(feature = "load-demo")]
            simulate_concurrent_services();

            let now = metrics::rdtime();
            if now.wrapping_sub(last_emit) < EMIT_INTERVAL {
                continue;
            }

            let dt        = now.wrapping_sub(last_emit);
            let loops     = metrics::get(Counter::LoopTicks);
            let traps     = metrics::get(Counter::Traps);
            let recovered = metrics::get(Counter::Recovered);
            let fsreads   = metrics::get(Counter::FsReads);

            emit_frame(
                now as u32,
                dt as u32,
                loops.wrapping_sub(last_loops) as u32,
                traps as u32,
                recovered as u32,
                fsreads as u32,
            );

            last_emit  = now;
            last_loops = loops;
        }
    }
}

// ── Frame output ──────────────────────────────────────────────────────────────

#[inline(always)]
fn put_u32(v: u32) {
    crate::sbi_putchar((v         & 0xFF) as u8);
    crate::sbi_putchar(((v >>  8) & 0xFF) as u8);
    crate::sbi_putchar(((v >> 16) & 0xFF) as u8);
    crate::sbi_putchar(((v >> 24) & 0xFF) as u8);
}

fn emit_frame(ts: u32, dt: u32, dloops: u32, traps: u32, recovered: u32, fsreads: u32) {
    crate::sbi_putchar(MAGIC0);
    crate::sbi_putchar(MAGIC1);
    put_u32(ts);
    put_u32(dt);
    put_u32(dloops);
    put_u32(traps);
    put_u32(recovered);
    put_u32(fsreads);
}
