//! Page fault recovery — "kein Signal ist fatal"
//!
//! When a page fault occurs the kernel does **not** halt.  Instead:
//!
//! 1. The trap handler records the fault details here.
//! 2. The faulting instruction is skipped (`sepc += 4`).
//! 3. Execution resumes in the calling Cub.
//! 4. The Cub calls [`take`] to check whether a fault occurred and degrades
//!    gracefully (e.g. returns an error, uses a cached value, marks a
//!    subsystem as unavailable).
//!
//! # Example
//!
//! ```rust,ignore
//! // risky read from a potentially unmapped address
//! let raw = unsafe { core::ptr::read_volatile(ptr as *const u32) };
//!
//! if let Some(fault) = fault::take() {
//!     // memory was unavailable — degrade
//!     log_degraded(fault.va);
//!     return Err(MemError::Unavailable);
//! }
//! // success path
//! process(raw);
//! ```
//!
//! # Thread safety
//!
//! UMT is single-hart and cooperative: the trap handler is the only writer and
//! runs atomically with respect to Cub code.  An [`AtomicBool`] flag guards
//! the pending state; the record itself is overwritten only while the flag is
//! `false` (from the caller's perspective) or from the trap handler.

use core::sync::atomic::{AtomicBool, Ordering};

/// Kind of fault
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FaultKind {
    /// Load page fault (scause = 13)
    Load,
    /// Store / AMO page fault (scause = 15)
    Store,
    /// Instruction page fault (scause = 12)
    Instruction,
    /// Load access fault — bus error, unimplemented memory (scause = 5)
    AccessLoad,
    /// Store / AMO access fault — bus error, unimplemented memory (scause = 7)
    AccessStore,
}

/// Details of a single page fault
#[derive(Debug, Clone, Copy)]
pub struct FaultRecord {
    /// What triggered the fault
    pub kind: FaultKind,
    /// Faulting virtual address (`stval`)
    pub va: usize,
    /// Program counter at the time of the fault (`sepc`)
    pub pc: usize,
}

// ─── Global state ─────────────────────────────────────────────────────────
//
// Single-hart design: one pending-flag + one record slot.
// The AtomicBool ensures the flag write in the trap handler is visible to
// cooperative Cub code even if the compiler would otherwise reorder.

static FAULT_PENDING: AtomicBool = AtomicBool::new(false);

// Safety: written only from the trap handler (single-hart, no preemption of
// Cub code while trap handler runs), read only after FAULT_PENDING is true.
static mut FAULT_RECORD: FaultRecord = FaultRecord {
    kind: FaultKind::Load,
    va: 0,
    pc: 0,
};

// ─── Public API ───────────────────────────────────────────────────────────

/// Record a page fault.
///
/// Called exclusively from the trap handler.  If a previous fault has not
/// yet been consumed, it is silently overwritten.
pub fn record(kind: FaultKind, va: usize, pc: usize) {
    #[cfg(feature = "metrics")]
    crate::metrics::inc(crate::metrics::Counter::Recovered);
    // Write the record before setting the flag.
    unsafe {
        FAULT_RECORD = FaultRecord { kind, va, pc };
    }
    FAULT_PENDING.store(true, Ordering::Release);
}

/// Take (consume) the last fault record.
///
/// Returns `Some(record)` if a page fault has occurred since the last call
/// to `take()` or [`clear`].  Returns `None` if no fault is pending.
///
/// Clears the pending flag so the same fault is not reported twice.
pub fn take() -> Option<FaultRecord> {
    if FAULT_PENDING.swap(false, Ordering::Acquire) {
        // Safe: written before the flag was set, and the flag is now false
        // so no concurrent writer can touch the record.
        Some(unsafe { FAULT_RECORD })
    } else {
        None
    }
}

/// Check whether a fault is pending without consuming it.
#[inline]
pub fn has_fault() -> bool {
    FAULT_PENDING.load(Ordering::Acquire)
}

/// Discard any pending fault without inspecting it.
#[inline]
pub fn clear() {
    FAULT_PENDING.store(false, Ordering::Relaxed);
}
