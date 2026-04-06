//! Trap handling tests
//!
//! These tests verify that the trap handling system correctly catches
//! and handles various exceptions and interrupts.
//!
//! NOTE: These tests rely on the TestTrapHandler being installed,
//! which happens automatically in self-diagnosis mode.

use super::{TestCase, TestResult};

// ═════════════════════════════════════════════════
// Individual Tests
// ═════════════════════════════════════════════════
//
// NOTE: The TestTrapHandler is already installed by main.rs when
// in self-diagnosis mode, so we don't need to install it here.

/// Test: Illegal Instruction trap
fn test_illegal_instruction() -> TestResult {
    // TestTrapHandler is already installed, just trigger the trap
    unsafe {
        // Execute an illegal instruction (undefined opcode)
        core::arch::asm!(
            ".word 0x00000000",  // Illegal instruction
            options(nomem, nostack)
        );
    }

    // If we get here, the trap was handled successfully
    TestResult::Pass
}

/// Test: Breakpoint trap
fn test_breakpoint() -> TestResult {
    unsafe {
        // Execute ebreak instruction
        core::arch::asm!("ebreak", options(nomem, nostack));
    }

    // If we get here, the trap was handled successfully
    TestResult::Pass
}

/// Test: Load address misaligned
fn test_load_misaligned() -> TestResult {
    // Note: Some RISC-V implementations support misaligned access in hardware
    // If this test passes, it means either:
    // 1. A trap occurred and was handled
    // 2. The hardware supports misaligned access

    unsafe {
        // Attempt to load a 64-bit value from misaligned address
        let misaligned_addr: usize = 0x80200001; // Odd address

        core::arch::asm!(
            "ld {tmp}, 0({addr})",
            tmp = out(reg) _,
            addr = in(reg) misaligned_addr,
            options(nomem)
        );
    }

    // If we get here, either trap was handled or platform supports misaligned access
    TestResult::Pass
}

/// Test: Store address misaligned
fn test_store_misaligned() -> TestResult {
    unsafe {
        // Attempt to store a 64-bit value to misaligned address
        let misaligned_addr: usize = 0x80200003; // Not 8-byte aligned
        let value: usize = 0x1234567890ABCDEF;

        core::arch::asm!(
            "sd {val}, 0({addr})",
            val = in(reg) value,
            addr = in(reg) misaligned_addr,
            options(nomem)
        );
    }

    // If we get here, either trap was handled or platform supports misaligned access
    TestResult::Pass
}

/// Test: Context preservation across trap
///
/// This test verifies that all registers are correctly saved and restored
fn test_context_preservation() -> TestResult {
    // Test values for registers
    const TEST_VAL_A0: usize = 0x1111111111111111;
    const TEST_VAL_A1: usize = 0x2222222222222222;
    const TEST_VAL_A2: usize = 0x3333333333333333;
    const TEST_VAL_T0: usize = 0x4444444444444444;
    const TEST_VAL_T1: usize = 0x5555555555555555;

    let mut result_a0: usize;
    let mut result_a1: usize;
    let mut result_a2: usize;
    let mut result_t0: usize;
    let mut result_t1: usize;

    unsafe {
        core::arch::asm!(
            // Load test values into registers
            "li a0, {val_a0}",
            "li a1, {val_a1}",
            "li a2, {val_a2}",
            "li t0, {val_t0}",
            "li t1, {val_t1}",

            // Trigger breakpoint (will trap and return)
            "ebreak",

            // Save results
            "mv {out_a0}, a0",
            "mv {out_a1}, a1",
            "mv {out_a2}, a2",
            "mv {out_t0}, t0",
            "mv {out_t1}, t1",

            val_a0 = const TEST_VAL_A0,
            val_a1 = const TEST_VAL_A1,
            val_a2 = const TEST_VAL_A2,
            val_t0 = const TEST_VAL_T0,
            val_t1 = const TEST_VAL_T1,
            out_a0 = out(reg) result_a0,
            out_a1 = out(reg) result_a1,
            out_a2 = out(reg) result_a2,
            out_t0 = out(reg) result_t0,
            out_t1 = out(reg) result_t1,
        );
    }

    // Verify registers were preserved
    if result_a0 != TEST_VAL_A0 {
        return TestResult::Fail("a0 not preserved");
    }
    if result_a1 != TEST_VAL_A1 {
        return TestResult::Fail("a1 not preserved");
    }
    if result_a2 != TEST_VAL_A2 {
        return TestResult::Fail("a2 not preserved");
    }
    if result_t0 != TEST_VAL_T0 {
        return TestResult::Fail("t0 not preserved");
    }
    if result_t1 != TEST_VAL_T1 {
        return TestResult::Fail("t1 not preserved");
    }

    TestResult::Pass
}

// ═════════════════════════════════════════════════
// Test Case Exports
// ═════════════════════════════════════════════════

pub static TEST_ILLEGAL_INSTRUCTION: TestCase =
    TestCase::new("Trap Handling", "Illegal Instruction", test_illegal_instruction);

pub static TEST_BREAKPOINT: TestCase =
    TestCase::new("Trap Handling", "Breakpoint", test_breakpoint);

pub static TEST_LOAD_MISALIGNED: TestCase =
    TestCase::new("Trap Handling", "Load Misaligned", test_load_misaligned);

pub static TEST_STORE_MISALIGNED: TestCase =
    TestCase::new("Trap Handling", "Store Misaligned", test_store_misaligned);

pub static TEST_CONTEXT_PRESERVATION: TestCase =
    TestCase::new("Trap Handling", "Context Preservation", test_context_preservation);
