//! Sv39 paging support (optional module, enabled via `paging` Cargo feature)
//!
//! # Overview
//!
//! This module implements Sv39 three-level page tables for RISC-V S-Mode.
//! Sv39 provides a 39-bit virtual address space (512 GB) divided into:
//!
//! - **Gigapages** (1 GB) — single root-table entry
//! - **Megapages** (2 MB) — two levels
//! - **4 KB pages**       — three full levels
//!
//! # Enabling paging
//!
//! ```rust,ignore
//! use crate::paging::{self, sv39::{self, flags, PageTable}};
//!
//! // (1) Build a page table
//! let mut root = PageTable::new();
//! sv39::map_gigapage(&mut root, 0x80000000, 0x80000000, flags::KERNEL_RWX);
//!
//! // (2) Enable — identity-mapped region must cover all executing code/data
//! unsafe { paging::enable(&root); }
//!
//! // ... run with paging ...
//!
//! // (3) Disable (back to Bare mode)
//! unsafe { paging::disable(); }
//! ```

pub mod sv39;

use sv39::PageTable;

/// Enable Sv39 paging using `root` as the level-2 page table.
///
/// # Safety
///
/// The root table **must** provide a valid identity mapping that covers:
/// - All currently executing code (`.text` section, trap vector)
/// - The stack
/// - Any data accessed immediately after this call
///
/// Failure to map any of the above will cause an immediate page-fault trap.
pub unsafe fn enable(root: &PageTable) {
    let satp = sv39::make_satp(root as *const _ as usize);
    core::arch::asm!(
        "csrw satp, {satp}",
        "sfence.vma zero, zero", // flush TLB after switching mode
        satp = in(reg) satp,
        options(nostack),
    );
}

/// Disable paging: set `satp` to 0 (Bare mode — no address translation).
///
/// # Safety
///
/// After this call all addresses are treated as physical addresses.
/// The code executing immediately after must be accessible at its current
/// physical address (true whenever identity mapping was in use).
pub unsafe fn disable() {
    core::arch::asm!(
        "csrw satp, zero",
        "sfence.vma zero, zero",
        options(nostack),
    );
}

/// Read the current `satp` CSR value.
#[inline]
pub fn read_satp() -> usize {
    let val: usize;
    unsafe {
        core::arch::asm!("csrr {val}, satp", val = out(reg) val);
    }
    val
}
