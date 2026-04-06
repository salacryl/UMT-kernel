//! Metriken — atomare Zähler + UART-Export
//!
//! Zähler werden von überall im Kernel inkrementiert (Trap-Handler,
//! Fault-Recovery, FS-Zugriffe).  Der MetricsCub liest sie periodisch
//! und gibt eine Zeile über SBI-UART aus:
//!
//! ```text
//! METRICS ts=123456789 traps=3 recovered=0 fsreads=2
//! ```

use core::sync::atomic::{AtomicUsize, Ordering};

// ─── Zähler-Enum ──────────────────────────────────────────────────────────

#[derive(Clone, Copy)]
pub enum Counter {
    /// Jeder Trap-Eintritt (Exceptions + Interrupts)
    Traps       = 0,
    /// Page-fault-recoveries ("kein Signal ist fatal")
    Recovered   = 1,
    /// fs::Fs::open()-Aufrufe
    FsReads     = 2,
    /// Main-Loop-Iterationen (nicht-atomisch — single-threaded, kein Preempt)
    LoopTicks   = 3,
}

// Trap/fault/fs counters: atomar (aus Trap-Handlern heraus erreichbar)
const N_ATOMIC: usize = 3;
static COUNTERS: [AtomicUsize; N_ATOMIC] = [
    AtomicUsize::new(0),
    AtomicUsize::new(0),
    AtomicUsize::new(0),
];

// LoopTicks: plain usize — amoadd.d kostet ~20-40 Cycles, ld/add/sd ~3 Cycles
static mut LOOP_TICKS: usize = 0;

// ─── Public API ───────────────────────────────────────────────────────────

#[inline(always)]
pub fn inc(c: Counter) {
    match c {
        Counter::LoopTicks => unsafe {
            let v = core::ptr::read_volatile(&LOOP_TICKS).wrapping_add(1);
            core::ptr::write_volatile(&mut LOOP_TICKS, v);
        },
        _ => { COUNTERS[c as usize].fetch_add(1, Ordering::Relaxed); }
    }
}

#[inline(always)]
pub fn get(c: Counter) -> usize {
    match c {
        Counter::LoopTicks => unsafe { core::ptr::read_volatile(&LOOP_TICKS) },
        _ => COUNTERS[c as usize].load(Ordering::Relaxed),
    }
}

// ─── rdtime ───────────────────────────────────────────────────────────────

/// Liest den RISC-V `time` CSR (Monoton-Zähler).
/// Frequenz: 10 MHz auf QEMU virt, 4 MHz auf VisionFive 2.
#[inline(always)]
pub fn rdtime() -> usize {
    let t: usize;
    unsafe { core::arch::asm!("rdtime {}", out(reg) t) }
    t
}
