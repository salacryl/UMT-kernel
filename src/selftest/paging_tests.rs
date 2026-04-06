//! Self-tests for the Sv39 paging module
//!
//! Test suite overview:
//!
//! 1. **PTE Flags**              — leaf / branch / empty PTE construction & flag checks
//! 2. **VA Decomposition**       — VPN[2]/[1]/[0] field extraction
//! 3. **Gigapage Mapping**       — 1 GB identity map, table walk, unmapped address
//! 4. **Megapage Mapping**       — 2 MB two-level map, table walk
//! 5. **4 KB Page Mapping**      — full three-level map, adjacent page unmapped
//! 6. **Enable / Disable Sv39**  — actually switches paging on/off and verifies satp
//! 7. **Page Fault Recovery**    — live load page fault with paging active (requires fault-recovery)
//! 8. **Non-identity 4KB**       — translate() with VA ≠ PA (software walk only)
//! 9. **make_satp encoding**     — MODE=8 and PPN field layout
//! 10.**Store Fault Recovery**   — live store page fault with paging active (requires fault-recovery)

use super::{TestCase, TestResult};
use crate::paging::sv39::{self, flags, PageTable, Pte};
use crate::paging;

// ─── Static frame pool ────────────────────────────────────────────────────
//
// Eight 4 KB page tables (32 KB total) in .bss — zeroed by the ELF loader.
// They live inside the kernel binary so they are always covered by the
// gigapage identity map used in test_enable_disable.

#[repr(C, align(4096))]
struct FramePool {
    frames: [PageTable; 12],
}

static mut POOL: FramePool = FramePool { frames: [PageTable::new(); 12] };

/// Return a zeroed frame from the pool (sequential index, tests own one each).
fn frame(idx: usize) -> &'static mut PageTable {
    unsafe {
        let t = &mut POOL.frames[idx];
        t.zero();
        t
    }
}

// ─── Test 1: PTE flags & construction ────────────────────────────────────

fn test_pte_flags() -> TestResult {
    // Leaf PTE
    let pte = Pte::leaf(0x80200000, flags::KERNEL_RWX);
    if !pte.is_valid() {
        return TestResult::Fail("leaf PTE: V bit not set");
    }
    if !pte.is_leaf() {
        return TestResult::Fail("leaf PTE: not detected as leaf");
    }
    if pte.pa() != 0x80200000 {
        return TestResult::Fail("leaf PTE: physical address wrong");
    }

    // Branch PTE
    let branch = Pte::branch(0x80210000);
    if !branch.is_valid() {
        return TestResult::Fail("branch PTE: V bit not set");
    }
    if branch.is_leaf() {
        return TestResult::Fail("branch PTE: incorrectly detected as leaf");
    }
    if branch.pa() != 0x80210000 {
        return TestResult::Fail("branch PTE: physical address wrong");
    }

    // Empty PTE must be invalid
    if Pte::EMPTY.is_valid() {
        return TestResult::Fail("EMPTY PTE: should be invalid");
    }

    // Flags round-trip: R and X set, W not set
    let rx = Pte::leaf(0x80000000, flags::KERNEL_RX);
    if rx.raw() & flags::W != 0 {
        return TestResult::Fail("KERNEL_RX PTE: W bit should not be set");
    }
    if rx.raw() & flags::R == 0 {
        return TestResult::Fail("KERNEL_RX PTE: R bit missing");
    }

    TestResult::Pass
}

// ─── Test 2: Virtual address decomposition ───────────────────────────────

fn test_vpn_decompose() -> TestResult {
    // 0x80200000 → VPN[2]=2, VPN[1]=1, VPN[0]=0
    //   0x80200000 >> 30 = 2
    //   0x80200000 >> 21 & 0x1FF = 1025 & 511 = 1
    //   0x80200000 >> 12 & 0x1FF = 524800 & 511 = 0
    if sv39::vpn2(0x80200000) != 2 {
        return TestResult::Fail("VPN[2] wrong for 0x80200000");
    }
    if sv39::vpn1(0x80200000) != 1 {
        return TestResult::Fail("VPN[1] wrong for 0x80200000");
    }
    if sv39::vpn0(0x80200000) != 0 {
        return TestResult::Fail("VPN[0] wrong for 0x80200000");
    }

    // Offset bits must not bleed into VPN fields
    if sv39::vpn0(0x80200ABC) != 0 {
        return TestResult::Fail("VPN[0]: page-offset bits interfere");
    }

    // Next page: VPN[0] = 1
    if sv39::vpn0(0x80201000) != 1 {
        return TestResult::Fail("VPN[0] wrong for 0x80201000 (page 1)");
    }

    // Different 1 GB region: VPN[2] = 1 for 0x40000000
    if sv39::vpn2(0x40000000) != 1 {
        return TestResult::Fail("VPN[2] wrong for 0x40000000");
    }

    TestResult::Pass
}

// ─── Test 3: Gigapage mapping ─────────────────────────────────────────────

fn test_gigapage() -> TestResult {
    let root = frame(0);

    // Identity-map 0x80000000–0xBFFFFFFF (1 GB)
    sv39::map_gigapage(root, 0x80000000, 0x80000000, flags::KERNEL_RWX);

    // Inspect raw entry
    let entry = root.entries[sv39::vpn2(0x80000000)]; // VPN[2]=2
    if !entry.is_valid() {
        return TestResult::Fail("gigapage: entry not valid");
    }
    if !entry.is_leaf() {
        return TestResult::Fail("gigapage: entry not a leaf");
    }
    if entry.pa() != 0x80000000 {
        return TestResult::Fail("gigapage: entry PA wrong");
    }

    // Page table walk — base address
    match sv39::translate(root, 0x80200000) {
        Some(pa) if pa == 0x80200000 => {}
        _ => return TestResult::Fail("gigapage: translate(0x80200000) wrong"),
    }

    // Page table walk — with page offset
    match sv39::translate(root, 0x80200ABC) {
        Some(pa) if pa == 0x80200ABC => {}
        _ => return TestResult::Fail("gigapage: translate with offset wrong"),
    }

    // End of gigapage region
    match sv39::translate(root, 0xBFFFFFFF) {
        Some(pa) if pa == 0xBFFFFFFF => {}
        _ => return TestResult::Fail("gigapage: translate end of region wrong"),
    }

    // Different 1 GB region must be unmapped
    if sv39::translate(root, 0x40000000).is_some() {
        return TestResult::Fail("gigapage: unmapped address should not translate");
    }

    TestResult::Pass
}

// ─── Test 4: Megapage mapping ─────────────────────────────────────────────

fn test_megapage() -> TestResult {
    let root = frame(1);
    let l1 = frame(2);

    // Identity-map 0x80200000–0x803FFFFF (2 MB)
    sv39::map_megapage(root, l1, 0x80200000, 0x80200000, flags::KERNEL_RWX);

    // Root entry must be a branch
    let re = root.entries[sv39::vpn2(0x80200000)];
    if !re.is_valid() || re.is_leaf() {
        return TestResult::Fail("megapage: root entry should be branch");
    }

    // L1 entry must be a leaf
    let le = l1.entries[sv39::vpn1(0x80200000)];
    if !le.is_valid() || !le.is_leaf() {
        return TestResult::Fail("megapage: l1 entry should be leaf");
    }

    // Walk — base address
    match sv39::translate(root, 0x80200000) {
        Some(pa) if pa == 0x80200000 => {}
        _ => return TestResult::Fail("megapage: translate base wrong"),
    }

    // Walk — with offset
    match sv39::translate(root, 0x80200FFF) {
        Some(pa) if pa == 0x80200FFF => {}
        _ => return TestResult::Fail("megapage: translate with offset wrong"),
    }

    // Different megapage (0x80000000) should be unmapped
    if sv39::translate(root, 0x80000000).is_some() {
        return TestResult::Fail("megapage: adjacent 2 MB region should be unmapped");
    }

    TestResult::Pass
}

// ─── Test 5: 4 KB page mapping ────────────────────────────────────────────

fn test_4k_page() -> TestResult {
    let root = frame(3);
    let l1 = frame(4);
    let l0 = frame(5);

    // Map single 4 KB page: 0x80200000 → 0x80200000
    sv39::map_page(root, l1, l0, 0x80200000, 0x80200000, flags::KERNEL_RWX);

    // Walk — exact base
    match sv39::translate(root, 0x80200000) {
        Some(pa) if pa == 0x80200000 => {}
        _ => return TestResult::Fail("4K page: translate base wrong"),
    }

    // Walk — with byte offset
    match sv39::translate(root, 0x80200ABC) {
        Some(pa) if pa == 0x80200ABC => {}
        _ => return TestResult::Fail("4K page: translate with offset wrong"),
    }

    // Last byte of the page
    match sv39::translate(root, 0x80200FFF) {
        Some(pa) if pa == 0x80200FFF => {}
        _ => return TestResult::Fail("4K page: translate last byte wrong"),
    }

    // The adjacent page (0x80201000) must be unmapped
    if sv39::translate(root, 0x80201000).is_some() {
        return TestResult::Fail("4K page: adjacent page should not translate");
    }

    TestResult::Pass
}

// ─── Test 6: Enable / disable Sv39 paging ────────────────────────────────
//
// Strategy:
//   1. Build a gigapage identity map covering the entire kernel region
//      (0x80000000 – 0xBFFFFFFF).  This covers code, data, stack, trap vector,
//      and the frame pool itself (all in .bss near 0x80200000).
//   2. Enable Sv39 — execution continues at VA == PA (identity map).
//   3. Read satp to confirm MODE=8.
//   4. Disable paging — back to Bare mode.
//   5. Confirm satp == 0.

fn test_enable_disable() -> TestResult {
    let root = frame(6);

    // Build identity map for the 1 GB region containing the kernel
    sv39::map_gigapage(root, 0x80000000, 0x80000000, flags::KERNEL_RWX);

    // Sanity-check before enabling
    if sv39::translate(root, 0x80200000) != Some(0x80200000) {
        return TestResult::Fail("pre-enable: translation sanity check failed");
    }

    // ── Enable Sv39 ───────────────────────────────────────────────────────
    // All code/stack/trap-vector reside in 0x80000000–0xBFFFFFFF → mapped.
    unsafe { paging::enable(root); }

    // If we reach here we survived the mode switch.
    let satp_on = paging::read_satp();

    // ── Disable paging ────────────────────────────────────────────────────
    unsafe { paging::disable(); }

    // Verify MODE was Sv39 (bits 63:60 == 8)
    if (satp_on >> 60) & 0xF != 8 {
        return TestResult::Fail("satp MODE was not 8 (Sv39) while paging active");
    }

    // Verify paging is now off (satp == 0 means Bare mode)
    if paging::read_satp() != 0 {
        return TestResult::Fail("satp not 0 after disable (paging still active?)");
    }

    TestResult::Pass
}

// ─── Test 7 (requires fault-recovery): real page fault with paging active ─
//
// Strategy:
//   1. Enable Sv39 with only 0x80000000–0xBFFFFFFF mapped (identity).
//   2. Load from 0x4000_0000 (VPN[2]=1 — unmapped) → Load page fault.
//   3. TestTrapHandler records the fault and skips the instruction.
//   4. Verify fault::take() returns (Load, va=0x4000_0000).
//   5. Disable paging.

#[cfg(feature = "fault-recovery")]
fn test_page_fault_recovery() -> TestResult {
    use crate::fault;

    let root = frame(7);
    sv39::map_gigapage(root, 0x80000000, 0x80000000, flags::KERNEL_RWX);

    unsafe { paging::enable(root); }
    fault::clear(); // discard any fault from the enable itself

    // Access an unmapped virtual address → Load page fault
    unsafe {
        core::arch::asm!(
            "ld {tmp}, 0({addr})",
            tmp = out(reg) _,
            addr = in(reg) 0x4000_0000usize,
            options(nostack),
        );
    }

    unsafe { paging::disable(); }

    // The TestTrapHandler (installed in self-diagnosis mode) should have
    // recorded a Load page fault with stval == 0x4000_0000.
    match fault::take() {
        None => TestResult::Fail("no fault recorded after accessing unmapped VA"),
        Some(r) => {
            if r.kind != crate::fault::FaultKind::Load {
                return TestResult::Fail("fault kind wrong (expected Load)");
            }
            if r.va != 0x4000_0000 {
                return TestResult::Fail("fault VA wrong (expected 0x40000000)");
            }
            TestResult::Pass
        }
    }
}

// ─── Test 8: Non-identity 4 KB mapping ───────────────────────────────────
//
// Map PA 0x80210000 → VA 0x00001000 (VA ≠ PA).
// Verifies that translate() actually uses the PTE's PA, not the VA itself.

fn test_nonidentity_4k() -> TestResult {
    let root = frame(8);
    let l1   = frame(9);
    let l0   = frame(10);

    // VA 0x00001000: vpn2=0, vpn1=0, vpn0=1
    sv39::map_page(root, l1, l0, 0x00001000, 0x80210000, flags::KERNEL_RWX);

    // Base address of the mapped page
    match sv39::translate(root, 0x00001000) {
        Some(pa) if pa == 0x80210000 => {}
        _ => return TestResult::Fail("non-identity: translate(VA base) wrong"),
    }

    // With byte offset
    match sv39::translate(root, 0x00001ABC) {
        Some(pa) if pa == 0x80210ABC => {}
        _ => return TestResult::Fail("non-identity: translate(VA+offset) wrong"),
    }

    // Last byte of the page
    match sv39::translate(root, 0x00001FFF) {
        Some(pa) if pa == 0x80210FFF => {}
        _ => return TestResult::Fail("non-identity: translate(VA last byte) wrong"),
    }

    // Adjacent page (VA 0x00002000) must be unmapped
    if sv39::translate(root, 0x00002000).is_some() {
        return TestResult::Fail("non-identity: adjacent VA should not translate");
    }

    // The physical address itself is NOT a mapped VA in this table
    if sv39::translate(root, 0x80210000).is_some() {
        return TestResult::Fail("non-identity: PA used as VA should not translate");
    }

    TestResult::Pass
}

// ─── Test 9: make_satp encoding ──────────────────────────────────────────

fn test_make_satp() -> TestResult {
    // PA 0x80200000 → PPN = 0x80200, MODE = 8
    let satp = sv39::make_satp(0x80200000);

    if (satp >> 60) & 0xF != 8 {
        return TestResult::Fail("make_satp: MODE field is not 8 (Sv39)");
    }
    if satp & 0x000F_FFFF_FFFF_FFFF != 0x80200 {
        return TestResult::Fail("make_satp: PPN field wrong for 0x80200000");
    }

    // PA 0x80210000 → PPN = 0x80210
    let satp2 = sv39::make_satp(0x80210000);
    if satp2 & 0x000F_FFFF_FFFF_FFFF != 0x80210 {
        return TestResult::Fail("make_satp: PPN field wrong for 0x80210000");
    }

    // ASID must be zero (bits 59:44)
    if (satp >> 44) & 0xFFFF != 0 {
        return TestResult::Fail("make_satp: ASID field should be 0");
    }

    TestResult::Pass
}

// ─── Test 10 (requires fault-recovery): store page fault with paging active
//
// Mirror of test 7 but triggers a Store/AMO page fault (scause = 15) instead
// of a load fault (scause = 13), exercising the Store branch of the trap handler.

#[cfg(feature = "fault-recovery")]
fn test_store_page_fault_recovery() -> TestResult {
    use crate::fault;

    let root = frame(11);
    sv39::map_gigapage(root, 0x80000000, 0x80000000, flags::KERNEL_RWX);

    unsafe { paging::enable(root); }
    fault::clear(); // discard any fault from the enable itself

    // Store to an unmapped virtual address → Store/AMO page fault
    unsafe {
        core::arch::asm!(
            "sd {val}, 0({addr})",
            val  = in(reg) 0x42usize,
            addr = in(reg) 0x4000_0000usize,
            options(nostack),
        );
    }

    unsafe { paging::disable(); }

    match fault::take() {
        None => TestResult::Fail("no fault recorded after store to unmapped VA"),
        Some(r) => {
            if r.kind != crate::fault::FaultKind::Store {
                return TestResult::Fail("fault kind wrong (expected Store)");
            }
            if r.va != 0x4000_0000 {
                return TestResult::Fail("fault VA wrong (expected 0x40000000)");
            }
            TestResult::Pass
        }
    }
}

// ─── Test case exports ────────────────────────────────────────────────────

pub static TEST_PTE_FLAGS: TestCase =
    TestCase::new("Paging/Sv39", "PTE Flags & Construction", test_pte_flags);

pub static TEST_VPN_DECOMPOSE: TestCase =
    TestCase::new("Paging/Sv39", "Virtual Address Decomposition", test_vpn_decompose);

pub static TEST_GIGAPAGE: TestCase =
    TestCase::new("Paging/Sv39", "Gigapage Mapping (1 GB)", test_gigapage);

pub static TEST_MEGAPAGE: TestCase =
    TestCase::new("Paging/Sv39", "Megapage Mapping (2 MB)", test_megapage);

pub static TEST_4K_PAGE: TestCase =
    TestCase::new("Paging/Sv39", "4 KB Page Mapping", test_4k_page);

pub static TEST_ENABLE_DISABLE: TestCase =
    TestCase::new("Paging/Sv39", "Enable / Disable Sv39 Paging", test_enable_disable);

#[cfg(feature = "fault-recovery")]
pub static TEST_PAGE_FAULT_RECOVERY: TestCase =
    TestCase::new("Paging/Sv39", "Page Fault Recovery (live)", test_page_fault_recovery);

pub static TEST_NONIDENTITY_4K: TestCase =
    TestCase::new("Paging/Sv39", "Non-identity 4 KB Mapping (VA ≠ PA)", test_nonidentity_4k);

pub static TEST_MAKE_SATP: TestCase =
    TestCase::new("Paging/Sv39", "make_satp Encoding (MODE + PPN)", test_make_satp);

#[cfg(feature = "fault-recovery")]
pub static TEST_STORE_PAGE_FAULT_RECOVERY: TestCase =
    TestCase::new("Paging/Sv39", "Store Page Fault Recovery (live)", test_store_page_fault_recovery);
