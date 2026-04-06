//! MetricsCub — Binär-Frame-Ausgabe über UART.
//!
//! # Frame-Format (26 Bytes)
//!
//! ```text
//! [0xFE 0xED]          2 B  Magic
//! [ts]                 4 B  u32 LE  rdtime-Zähler
//! [dt]                 4 B  u32 LE  Ticks seit letztem Emit
//! [dloops]             4 B  u32 LE  Loop-Iterationen im Intervall
//! [traps]              4 B  u32 LE  Trap-Zähler gesamt
//! [recovered]          4 B  u32 LE  Fault-Recovery-Zähler gesamt
//! [fsreads]            4 B  u32 LE  FS-Lesezugriffe gesamt
//! ```
//!
//! 26 SBI-Ecalls statt ~130 ASCII → 5× weniger Overhead.
//!
//! # Intervall
//! - VisionFive 2: `EMIT_INTERVAL = 4_000_000`  (~1 s bei 4 MHz)

use crate::metrics::{self, Counter};

const EMIT_INTERVAL:     usize = 4_000_000;
const RDTIME_SAMPLE_RATE: usize = 1_000;

// Frame-Magic
const MAGIC0: u8 = 0xFE;
const MAGIC1: u8 = 0xED;

struct State {
    last_emit:      usize,
    last_traps:     usize,
    last_recovered: usize,
    last_fsreads:   usize,
    last_loops:     usize,
    sample_counter: usize,
}

static mut STATE: State = State {
    last_emit:      0,
    last_traps:     0,
    last_recovered: 0,
    last_fsreads:   0,
    last_loops:     0,
    sample_counter: 0,
};

fn tick() -> bool {
    let s = unsafe { &mut STATE };

    s.sample_counter += 1;
    if s.sample_counter < RDTIME_SAMPLE_RATE {
        return true;
    }
    s.sample_counter = 0;

    let now = metrics::rdtime();
    if now.wrapping_sub(s.last_emit) < EMIT_INTERVAL {
        return true;
    }

    let dt        = now.wrapping_sub(s.last_emit);
    let traps     = metrics::get(Counter::Traps);
    let recovered = metrics::get(Counter::Recovered);
    let fsreads   = metrics::get(Counter::FsReads);
    let loops     = metrics::get(Counter::LoopTicks);

    emit(now as u32, dt as u32,
         loops.wrapping_sub(s.last_loops) as u32,
         traps as u32, recovered as u32, fsreads as u32);

    s.last_emit      = now;
    s.last_loops     = loops;
    s.last_traps     = traps;
    s.last_recovered = recovered;
    s.last_fsreads   = fsreads;

    true
}

#[inline(always)]
fn put_u32(v: u32) {
    crate::sbi_putchar((v        & 0xFF) as u8);
    crate::sbi_putchar(((v >> 8) & 0xFF) as u8);
    crate::sbi_putchar(((v >> 16)& 0xFF) as u8);
    crate::sbi_putchar(((v >> 24)& 0xFF) as u8);
}

fn emit(ts: u32, dt: u32, dloops: u32, traps: u32, recovered: u32, fsreads: u32) {
    crate::sbi_putchar(MAGIC0);
    crate::sbi_putchar(MAGIC1);
    put_u32(ts);
    put_u32(dt);
    put_u32(dloops);
    put_u32(traps);
    put_u32(recovered);
    put_u32(fsreads);
}

pub static METRICS_CUB: crate::cub::Cub = crate::cub::Cub::new("metrics", tick);
