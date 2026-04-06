//! RISC-V Supervisor-Mode CSR (Control and Status Register) abstractions
//!
//! This module provides safe wrappers around RISC-V CSR instructions for
//! supervisor mode trap handling.

use core::arch::asm;

// ─────────────────────────────────────────────
// CSR Read Operations
// ─────────────────────────────────────────────

/// Read the `scause` CSR (Supervisor Cause Register)
///
/// Contains the cause of the most recent exception or interrupt.
#[inline(always)]
pub fn read_scause() -> usize {
    let val: usize;
    unsafe {
        asm!("csrr {}, scause", out(reg) val, options(nomem, nostack));
    }
    val
}

/// Read the `sepc` CSR (Supervisor Exception Program Counter)
///
/// Points to the instruction where the exception occurred.
#[inline(always)]
pub fn read_sepc() -> usize {
    let val: usize;
    unsafe {
        asm!("csrr {}, sepc", out(reg) val, options(nomem, nostack));
    }
    val
}

/// Read the `stval` CSR (Supervisor Trap Value)
///
/// Contains additional information about the trap (e.g., faulting address).
#[inline(always)]
pub fn read_stval() -> usize {
    let val: usize;
    unsafe {
        asm!("csrr {}, stval", out(reg) val, options(nomem, nostack));
    }
    val
}

/// Read the `sstatus` CSR (Supervisor Status Register)
///
/// Contains various supervisor-mode control bits.
#[inline(always)]
pub fn read_sstatus() -> usize {
    let val: usize;
    unsafe {
        asm!("csrr {}, sstatus", out(reg) val, options(nomem, nostack));
    }
    val
}

/// Read the `sscratch` CSR (Supervisor Scratch Register)
///
/// Used to save/restore context pointer during traps.
#[inline(always)]
pub fn read_sscratch() -> usize {
    let val: usize;
    unsafe {
        asm!("csrr {}, sscratch", out(reg) val, options(nomem, nostack));
    }
    val
}

// ─────────────────────────────────────────────
// CSR Write Operations
// ─────────────────────────────────────────────

/// Write to the `stvec` CSR (Supervisor Trap Vector Base Address)
///
/// Sets the trap handler address. Must be aligned to 4 bytes.
///
/// # Safety
/// - The address must point to valid trap handler code
/// - The address must be properly aligned (4-byte for Direct mode)
#[inline(always)]
pub unsafe fn write_stvec(addr: usize) {
    asm!("csrw stvec, {}", in(reg) addr, options(nomem, nostack));
}

/// Write to the `sepc` CSR
///
/// # Safety
/// - Only call from trap handler context
/// - The address must point to valid executable code
#[inline(always)]
pub unsafe fn write_sepc(val: usize) {
    asm!("csrw sepc, {}", in(reg) val, options(nomem, nostack));
}

/// Write to the `sstatus` CSR
///
/// # Safety
/// - Modifying status bits can change privilege level and interrupt state
#[inline(always)]
pub unsafe fn write_sstatus(val: usize) {
    asm!("csrw sstatus, {}", in(reg) val, options(nomem, nostack));
}

/// Write to the `sscratch` CSR
///
/// # Safety
/// - Value should point to valid TrapContext or kernel stack
#[inline(always)]
pub unsafe fn write_sscratch(val: usize) {
    asm!("csrw sscratch, {}", in(reg) val, options(nomem, nostack));
}

// ─────────────────────────────────────────────
// CSR Bit Manipulation
// ─────────────────────────────────────────────

/// Clear the SIE bit in `sstatus` (disable supervisor interrupts)
///
/// # Safety
/// - Disabling interrupts can affect system responsiveness
#[inline(always)]
pub unsafe fn disable_interrupts() {
    asm!("csrci sstatus, 0x2", options(nomem, nostack));
}

/// Set the SIE bit in `sstatus` (enable supervisor interrupts)
///
/// # Safety
/// - Enabling interrupts may cause immediate trap if interrupts are pending
#[inline(always)]
pub unsafe fn enable_interrupts() {
    asm!("csrsi sstatus, 0x2", options(nomem, nostack));
}

// ─────────────────────────────────────────────
// Scause Decoding
// ─────────────────────────────────────────────

/// Decoded supervisor cause register
#[derive(Debug, Clone, Copy)]
pub struct Scause {
    /// True if this was an interrupt, false if exception
    pub is_interrupt: bool,
    /// Exception/interrupt code
    pub code: usize,
}

impl Scause {
    /// Decode raw `scause` value
    pub fn from_raw(val: usize) -> Self {
        Self {
            is_interrupt: (val >> 63) != 0,
            code: val & 0x7FFF_FFFF_FFFF_FFFF,
        }
    }

    /// Read and decode current `scause`
    pub fn read() -> Self {
        Self::from_raw(read_scause())
    }
}

// ─────────────────────────────────────────────
// Exception Codes (scause when is_interrupt=false)
// ─────────────────────────────────────────────

pub const INSTRUCTION_ADDRESS_MISALIGNED: usize = 0;
pub const INSTRUCTION_ACCESS_FAULT: usize = 1;
pub const ILLEGAL_INSTRUCTION: usize = 2;
pub const BREAKPOINT: usize = 3;
pub const LOAD_ADDRESS_MISALIGNED: usize = 4;
pub const LOAD_ACCESS_FAULT: usize = 5;
pub const STORE_AMO_ADDRESS_MISALIGNED: usize = 6;
pub const STORE_AMO_ACCESS_FAULT: usize = 7;
pub const ECALL_FROM_UMODE: usize = 8;
pub const ECALL_FROM_SMODE: usize = 9;
pub const INSTRUCTION_PAGE_FAULT: usize = 12;
pub const LOAD_PAGE_FAULT: usize = 13;
pub const STORE_AMO_PAGE_FAULT: usize = 15;

// ─────────────────────────────────────────────
// Interrupt Codes (scause when is_interrupt=true)
// ─────────────────────────────────────────────

pub const SUPERVISOR_SOFTWARE_INTERRUPT: usize = 1;
pub const SUPERVISOR_TIMER_INTERRUPT: usize = 5;
pub const SUPERVISOR_EXTERNAL_INTERRUPT: usize = 9;
