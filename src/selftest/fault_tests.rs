//! Self-tests for the fault-recovery module
//!
//! These tests verify the "kein Signal ist fatal" contract:
//! page faults are recorded and the kernel continues running.
//!
//! Test suite:
//!
//! 1. **record / take**   — basic write-then-read round-trip
//! 2. **has_fault**       — flag reflects pending state
//! 3. **clear**           — discard without consuming
//! 4. **overwrite**       — second fault overwrites first (no lost-wakeup)

use super::{TestCase, TestResult};
use crate::fault::{self, FaultKind};

// ─── Test 1: record → take round-trip ────────────────────────────────────

fn test_record_take() -> TestResult {
    fault::clear();

    fault::record(FaultKind::Load, 0xDEAD_0000, 0x8020_0100);

    match fault::take() {
        None => TestResult::Fail("take() returned None after record()"),
        Some(r) => {
            if r.kind != FaultKind::Load {
                return TestResult::Fail("take(): kind wrong (expected Load)");
            }
            if r.va != 0xDEAD_0000 {
                return TestResult::Fail("take(): va wrong");
            }
            if r.pc != 0x8020_0100 {
                return TestResult::Fail("take(): pc wrong");
            }
            // Consuming take() must clear the pending flag
            if fault::take().is_some() {
                return TestResult::Fail("second take() should return None");
            }
            TestResult::Pass
        }
    }
}

// ─── Test 2: has_fault reflects pending state ─────────────────────────────

fn test_has_fault() -> TestResult {
    fault::clear();

    if fault::has_fault() {
        return TestResult::Fail("has_fault() true before any record");
    }

    fault::record(FaultKind::Store, 0x1234, 0x5678);

    if !fault::has_fault() {
        return TestResult::Fail("has_fault() false after record()");
    }

    let _ = fault::take();

    if fault::has_fault() {
        return TestResult::Fail("has_fault() true after take()");
    }

    TestResult::Pass
}

// ─── Test 3: clear discards without consuming ─────────────────────────────

fn test_clear() -> TestResult {
    fault::record(FaultKind::Instruction, 0xABCD, 0xEF01);

    if !fault::has_fault() {
        return TestResult::Fail("has_fault() false after record (pre-clear)");
    }

    fault::clear();

    if fault::has_fault() {
        return TestResult::Fail("has_fault() true after clear()");
    }

    if fault::take().is_some() {
        return TestResult::Fail("take() should return None after clear()");
    }

    TestResult::Pass
}

// ─── Test 4: second fault overwrites first ────────────────────────────────

fn test_overwrite() -> TestResult {
    fault::clear();

    fault::record(FaultKind::Load, 0x1111, 0xAAAA);
    fault::record(FaultKind::Store, 0x2222, 0xBBBB); // overwrites

    match fault::take() {
        None => TestResult::Fail("take() returned None after two records"),
        Some(r) => {
            if r.kind != FaultKind::Store {
                return TestResult::Fail("overwrite: kind should be Store (second fault)");
            }
            if r.va != 0x2222 {
                return TestResult::Fail("overwrite: va should be 0x2222 (second fault)");
            }
            TestResult::Pass
        }
    }
}

// ─── Test case exports ────────────────────────────────────────────────────

pub static TEST_RECORD_TAKE: TestCase =
    TestCase::new("Fault Recovery", "record / take round-trip", test_record_take);

pub static TEST_HAS_FAULT: TestCase =
    TestCase::new("Fault Recovery", "has_fault flag", test_has_fault);

pub static TEST_CLEAR: TestCase =
    TestCase::new("Fault Recovery", "clear discards record", test_clear);

pub static TEST_OVERWRITE: TestCase =
    TestCase::new("Fault Recovery", "overwrite pending fault", test_overwrite);
