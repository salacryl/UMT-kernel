//! Sv39 three-level page table implementation
//!
//! Virtual address layout (39 bit):
//!   [38:30] VPN[2]  9 bit  →  indexes level-2 (root) table  (1 GB per entry)
//!   [29:21] VPN[1]  9 bit  →  indexes level-1 table          (2 MB per entry)
//!   [20:12] VPN[0]  9 bit  →  indexes level-0 table          (4 KB per entry)
//!   [11:0]  offset 12 bit
//!
//! Page Table Entry (64 bit):
//!   [63:54] reserved
//!   [53:10] PPN (physical page number = PA >> 12)
//!   [9:8]   RSW (reserved for software)
//!   [7]     D  dirty
//!   [6]     A  accessed
//!   [5]     G  global
//!   [4]     U  user-accessible
//!   [3]     X  execute
//!   [2]     W  write
//!   [1]     R  read
//!   [0]     V  valid
//!
//! A PTE is a *leaf* when R|W|X ≠ 0; otherwise it is a *branch* (pointer to the
//! next-level table).  Leaf PTEs at level 2 map 1 GB (gigapage), at level 1 map
//! 2 MB (megapage), and at level 0 map 4 KB.

pub const PAGE_SIZE: usize = 4096;
pub const ENTRIES: usize = 512;

// ─── PTE flag constants ────────────────────────────────────────────────────

pub mod flags {
    pub const V: u64 = 1 << 0; // valid
    pub const R: u64 = 1 << 1; // read
    pub const W: u64 = 1 << 2; // write
    pub const X: u64 = 1 << 3; // execute
    pub const U: u64 = 1 << 4; // user
    pub const G: u64 = 1 << 5; // global
    pub const A: u64 = 1 << 6; // accessed
    pub const D: u64 = 1 << 7; // dirty

    /// Kernel read/write/execute (A+D pre-set to avoid access-fault on QEMU)
    pub const KERNEL_RWX: u64 = V | R | W | X | A | D;
    /// Kernel read/write only
    pub const KERNEL_RW: u64 = V | R | W | A | D;
    /// Kernel read/execute (code)
    pub const KERNEL_RX: u64 = V | R | X | A | D;
}

// ─── Page Table Entry ─────────────────────────────────────────────────────

/// A single 64-bit Sv39 page table entry.
#[derive(Clone, Copy, PartialEq, Eq)]
#[repr(transparent)]
pub struct Pte(pub u64);

impl Pte {
    pub const EMPTY: Self = Pte(0);

    /// Build a *leaf* PTE mapping physical address `pa`.
    /// `extra_flags` should contain R/W/X bits (but not V — that is added here).
    #[inline]
    pub const fn leaf(pa: usize, extra_flags: u64) -> Self {
        Pte(((pa as u64) >> 12 << 10) | extra_flags | flags::V)
    }

    /// Build a *branch* PTE pointing to the next-level page table at `table_pa`.
    #[inline]
    pub const fn branch(table_pa: usize) -> Self {
        // Branch: V=1, R=W=X=0
        Pte(((table_pa as u64) >> 12 << 10) | flags::V)
    }

    /// Is the V bit set?
    #[inline]
    pub fn is_valid(self) -> bool {
        self.0 & flags::V != 0
    }

    /// Is this a leaf (R|W|X ≠ 0)?
    #[inline]
    pub fn is_leaf(self) -> bool {
        self.0 & (flags::R | flags::W | flags::X) != 0
    }

    /// Physical address this PTE points to: PPN × PAGE_SIZE.
    #[inline]
    pub fn pa(self) -> usize {
        ((self.0 >> 10) as usize) << 12
    }

    #[inline]
    pub fn raw(self) -> u64 {
        self.0
    }
}

// ─── Page Table ───────────────────────────────────────────────────────────

/// A 4 KB page table containing 512 PTEs.
///
/// Must be 4 KB aligned so the hardware can index it directly.
#[derive(Clone, Copy)]
#[repr(C, align(4096))]
pub struct PageTable {
    pub entries: [Pte; ENTRIES],
}

impl PageTable {
    /// Create an empty (all-invalid) page table.
    pub const fn new() -> Self {
        PageTable { entries: [Pte::EMPTY; ENTRIES] }
    }

    /// Zero all entries (make all mappings invalid).
    pub fn zero(&mut self) {
        for e in self.entries.iter_mut() {
            *e = Pte::EMPTY;
        }
    }
}

// ─── VA decomposition helpers ─────────────────────────────────────────────

#[inline]
pub fn vpn2(va: usize) -> usize {
    (va >> 30) & 0x1FF
}
#[inline]
pub fn vpn1(va: usize) -> usize {
    (va >> 21) & 0x1FF
}
#[inline]
pub fn vpn0(va: usize) -> usize {
    (va >> 12) & 0x1FF
}

// ─── Mapping helpers ──────────────────────────────────────────────────────

/// Map a **1 GB gigapage**: VA `[va, va+1G)` → PA `[pa, pa+1G)`.
///
/// `pa` must be 1 GB aligned (lower 30 bits zero).
/// Only the root (level-2) table is needed.
pub fn map_gigapage(root: &mut PageTable, va: usize, pa: usize, flags: u64) {
    root.entries[vpn2(va)] = Pte::leaf(pa, flags);
}

/// Map a **2 MB megapage**: VA `[va, va+2M)` → PA `[pa, pa+2M)`.
///
/// `pa` must be 2 MB aligned.  `l1` must be a zeroed level-1 page table.
pub fn map_megapage(
    root: &mut PageTable,
    l1: &mut PageTable,
    va: usize,
    pa: usize,
    flags: u64,
) {
    root.entries[vpn2(va)] = Pte::branch(l1 as *const _ as usize);
    l1.entries[vpn1(va)] = Pte::leaf(pa, flags);
}

/// Map a single **4 KB page**: VA `[va, va+4K)` → PA `[pa, pa+4K)`.
///
/// `l1` and `l0` must be zeroed level-1 and level-0 page tables respectively.
pub fn map_page(
    root: &mut PageTable,
    l1: &mut PageTable,
    l0: &mut PageTable,
    va: usize,
    pa: usize,
    flags: u64,
) {
    root.entries[vpn2(va)] = Pte::branch(l1 as *const _ as usize);
    l1.entries[vpn1(va)] = Pte::branch(l0 as *const _ as usize);
    l0.entries[vpn0(va)] = Pte::leaf(pa, flags);
}

// ─── Page table walk ──────────────────────────────────────────────────────

/// Walk all three levels and translate `va` to a physical address.
///
/// Supports gigapages, megapages, and 4 KB pages.
/// Returns `None` if any PTE along the path is invalid.
pub fn translate(root: &PageTable, va: usize) -> Option<usize> {
    let l2 = root.entries[vpn2(va)];
    if !l2.is_valid() {
        return None;
    }
    if l2.is_leaf() {
        // Gigapage: 30-bit page offset
        return Some(l2.pa() | (va & 0x3FFF_FFFF));
    }

    let l1_table = unsafe { &*(l2.pa() as *const PageTable) };
    let l1 = l1_table.entries[vpn1(va)];
    if !l1.is_valid() {
        return None;
    }
    if l1.is_leaf() {
        // Megapage: 21-bit page offset
        return Some(l1.pa() | (va & 0x1F_FFFF));
    }

    let l0_table = unsafe { &*(l1.pa() as *const PageTable) };
    let l0 = l0_table.entries[vpn0(va)];
    if !l0.is_valid() {
        return None;
    }
    // 4 KB page: 12-bit offset
    Some(l0.pa() | (va & 0xFFF))
}

// ─── satp helpers ─────────────────────────────────────────────────────────

/// Build the `satp` CSR value for Sv39 (MODE=8) with ASID=0 and the given
/// root page table physical address.
#[inline]
pub fn make_satp(root_pa: usize) -> usize {
    (8usize << 60) | (root_pa >> 12)
}
