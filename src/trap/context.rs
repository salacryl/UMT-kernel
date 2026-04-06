//! Trap context for saving and restoring register state
//!
//! The TrapContext struct must match the exact layout expected by the
//! assembly trap handler in asm.S. Any changes here must be reflected there.

use super::csr::Scause;

/// Register context saved during a trap
///
/// This structure is laid out in memory exactly as the assembly code expects.
/// The order and size of fields must not be changed without updating asm.S.
///
/// Layout: 33 × 8 bytes = 264 bytes total
/// - Registers x1-x31 (31 registers, x0 is always zero)
/// - CSRs: sepc, sstatus
#[repr(C, align(8))]
#[derive(Debug, Clone, Copy)]
pub struct TrapContext {
    // ─── General Purpose Registers (x1-x31) ───
    pub ra: usize,   // x1 - return address
    pub sp: usize,   // x2 - stack pointer
    pub gp: usize,   // x3 - global pointer
    pub tp: usize,   // x4 - thread pointer
    pub t0: usize,   // x5 - temporary
    pub t1: usize,   // x6 - temporary
    pub t2: usize,   // x7 - temporary
    pub s0: usize,   // x8 - saved register / frame pointer
    pub s1: usize,   // x9 - saved register
    pub a0: usize,   // x10 - argument/return value
    pub a1: usize,   // x11 - argument/return value
    pub a2: usize,   // x12 - argument
    pub a3: usize,   // x13 - argument
    pub a4: usize,   // x14 - argument
    pub a5: usize,   // x15 - argument
    pub a6: usize,   // x16 - argument
    pub a7: usize,   // x17 - argument
    pub s2: usize,   // x18 - saved register
    pub s3: usize,   // x19 - saved register
    pub s4: usize,   // x20 - saved register
    pub s5: usize,   // x21 - saved register
    pub s6: usize,   // x22 - saved register
    pub s7: usize,   // x23 - saved register
    pub s8: usize,   // x24 - saved register
    pub s9: usize,   // x25 - saved register
    pub s10: usize,  // x26 - saved register
    pub s11: usize,  // x27 - saved register
    pub t3: usize,   // x28 - temporary
    pub t4: usize,   // x29 - temporary
    pub t5: usize,   // x30 - temporary
    pub t6: usize,   // x31 - temporary

    // ─── CSRs (Control and Status Registers) ───
    pub sepc: usize,     // Supervisor exception program counter
    pub sstatus: usize,  // Supervisor status register
}

impl TrapContext {
    /// Create a zeroed trap context
    ///
    /// This is useful for initializing trap context arrays at compile time.
    pub const fn zero() -> Self {
        Self {
            ra: 0,
            sp: 0,
            gp: 0,
            tp: 0,
            t0: 0,
            t1: 0,
            t2: 0,
            s0: 0,
            s1: 0,
            a0: 0,
            a1: 0,
            a2: 0,
            a3: 0,
            a4: 0,
            a5: 0,
            a6: 0,
            a7: 0,
            s2: 0,
            s3: 0,
            s4: 0,
            s5: 0,
            s6: 0,
            s7: 0,
            s8: 0,
            s9: 0,
            s10: 0,
            s11: 0,
            t3: 0,
            t4: 0,
            t5: 0,
            t6: 0,
            sepc: 0,
            sstatus: 0,
        }
    }

    /// Get the decoded scause value
    ///
    /// Note: scause is read from CSR, not stored in context
    pub fn scause(&self) -> Scause {
        Scause::read()
    }

    /// Get the raw scause code
    pub fn scause_code(&self) -> usize {
        self.scause().code
    }

    /// Check if this trap was an interrupt
    pub fn is_interrupt(&self) -> bool {
        self.scause().is_interrupt
    }

    /// Check if this trap was an exception
    pub fn is_exception(&self) -> bool {
        !self.scause().is_interrupt
    }
}

// Compile-time assertions to verify layout
const _: () = {
    assert!(core::mem::size_of::<TrapContext>() == 33 * 8);
    assert!(core::mem::align_of::<TrapContext>() == 8);
};

// Verify field offsets match assembly expectations
const _: () = {
    use core::mem::offset_of;

    // Verify GPR offsets (must match assembly code)
    assert!(offset_of!(TrapContext, ra) == 0 * 8);
    assert!(offset_of!(TrapContext, sp) == 1 * 8);
    assert!(offset_of!(TrapContext, gp) == 2 * 8);
    assert!(offset_of!(TrapContext, tp) == 3 * 8);
    assert!(offset_of!(TrapContext, t0) == 4 * 8);
    assert!(offset_of!(TrapContext, t1) == 5 * 8);
    assert!(offset_of!(TrapContext, t2) == 6 * 8);
    assert!(offset_of!(TrapContext, s0) == 7 * 8);
    assert!(offset_of!(TrapContext, s1) == 8 * 8);
    assert!(offset_of!(TrapContext, a0) == 9 * 8);
    assert!(offset_of!(TrapContext, a1) == 10 * 8);
    assert!(offset_of!(TrapContext, a2) == 11 * 8);
    assert!(offset_of!(TrapContext, a3) == 12 * 8);
    assert!(offset_of!(TrapContext, a4) == 13 * 8);
    assert!(offset_of!(TrapContext, a5) == 14 * 8);
    assert!(offset_of!(TrapContext, a6) == 15 * 8);
    assert!(offset_of!(TrapContext, a7) == 16 * 8);
    assert!(offset_of!(TrapContext, s2) == 17 * 8);
    assert!(offset_of!(TrapContext, s3) == 18 * 8);
    assert!(offset_of!(TrapContext, s4) == 19 * 8);
    assert!(offset_of!(TrapContext, s5) == 20 * 8);
    assert!(offset_of!(TrapContext, s6) == 21 * 8);
    assert!(offset_of!(TrapContext, s7) == 22 * 8);
    assert!(offset_of!(TrapContext, s8) == 23 * 8);
    assert!(offset_of!(TrapContext, s9) == 24 * 8);
    assert!(offset_of!(TrapContext, s10) == 25 * 8);
    assert!(offset_of!(TrapContext, s11) == 26 * 8);
    assert!(offset_of!(TrapContext, t3) == 27 * 8);
    assert!(offset_of!(TrapContext, t4) == 28 * 8);
    assert!(offset_of!(TrapContext, t5) == 29 * 8);
    assert!(offset_of!(TrapContext, t6) == 30 * 8);

    // Verify CSR offsets
    assert!(offset_of!(TrapContext, sepc) == 31 * 8);
    assert!(offset_of!(TrapContext, sstatus) == 32 * 8);
};
