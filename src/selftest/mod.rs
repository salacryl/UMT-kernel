//! Self-diagnosis and testing framework
//!
//! This module provides a framework for testing kernel modules during boot.
//! Tests can be run in "self-diagnosis mode" to verify functionality.
//!
//! # Architecture
//!
//! - Each module (trap, paging, timer, etc.) can provide a test suite
//! - Tests are run sequentially during boot
//! - Results are printed via SBI console
//! - Failed tests can optionally halt the system
//!
//! # Usage
//!
//! ```rust,ignore
//! use selftest::*;
//!
//! fn my_test() -> TestResult {
//!     // Test logic
//!     if condition {
//!         TestResult::Pass
//!     } else {
//!         TestResult::Fail("reason")
//!     }
//! }
//!
//! register_test!("Module", "Test Name", my_test);
//! ```

#[cfg(feature = "trap-handling")]
pub mod trap_tests;

#[cfg(feature = "paging")]
pub mod paging_tests;

#[cfg(feature = "fault-recovery")]
pub mod fault_tests;

#[cfg(feature = "mem")]
pub mod mem_tests;

#[cfg(feature = "gpio-spi")]
pub mod spi_tests;

use crate::sbi_puts;

/// Result of a test case
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TestResult {
    /// Test passed
    Pass,
    /// Test failed with reason
    Fail(&'static str),
    /// Test skipped (e.g., feature not enabled)
    Skip(&'static str),
}

/// A test case
pub struct TestCase {
    /// Module name (e.g., "Trap Handling", "Paging")
    pub module: &'static str,
    /// Test name (e.g., "Illegal Instruction", "Page Fault")
    pub name: &'static str,
    /// Test function
    pub func: fn() -> TestResult,
}

impl TestCase {
    /// Create a new test case
    pub const fn new(module: &'static str, name: &'static str, func: fn() -> TestResult) -> Self {
        Self { module, name, func }
    }

    /// Run this test case
    pub fn run(&self) -> TestResult {
        (self.func)()
    }
}

/// Test statistics
#[derive(Debug, Default)]
pub struct TestStats {
    pub total: usize,
    pub passed: usize,
    pub failed: usize,
    pub skipped: usize,
}

impl TestStats {
    /// Record a test result
    pub fn record(&mut self, result: TestResult) {
        self.total += 1;
        match result {
            TestResult::Pass => self.passed += 1,
            TestResult::Fail(_) => self.failed += 1,
            TestResult::Skip(_) => self.skipped += 1,
        }
    }

    /// Check if all tests passed
    pub fn all_passed(&self) -> bool {
        self.failed == 0 && self.passed > 0
    }
}

/// Test registry
pub struct TestRegistry {
    tests: &'static [&'static TestCase],
}

impl TestRegistry {
    /// Create a new test registry
    pub const fn new(tests: &'static [&'static TestCase]) -> Self {
        Self { tests }
    }

    /// Run all registered tests
    pub fn run_all(&self, halt_on_failure: bool) -> TestStats {
        let mut stats = TestStats::default();

        sbi_puts("\n");
        sbi_puts("╔═══════════════════════════════════════════════════════════════╗\n");
        sbi_puts("║         UMT Kernel Self-Diagnosis Mode                       ║\n");
        sbi_puts("╚═══════════════════════════════════════════════════════════════╝\n");
        sbi_puts("\n");

        for test in self.tests {
            // Print test header
            sbi_puts("[");
            sbi_puts(test.module);
            sbi_puts("] ");
            sbi_puts(test.name);
            sbi_puts(" ... ");

            // Run test
            let result = test.run();
            stats.record(result);

            // Print result
            match result {
                TestResult::Pass => {
                    sbi_puts("✓ PASS\n");
                }
                TestResult::Fail(reason) => {
                    sbi_puts("✗ FAIL: ");
                    sbi_puts(reason);
                    sbi_puts("\n");

                    if halt_on_failure {
                        sbi_puts("\n[FATAL] Test failed, halting system\n");
                        loop {
                            unsafe {
                                core::arch::asm!("wfi");
                            }
                        }
                    }
                }
                TestResult::Skip(reason) => {
                    sbi_puts("⊘ SKIP: ");
                    sbi_puts(reason);
                    sbi_puts("\n");
                }
            }
        }

        // Print summary
        sbi_puts("\n");
        sbi_puts("─────────────────────────────────────────────────────────────────\n");
        sbi_puts("Test Summary:\n");
        sbi_puts("  Total:   ");
        print_number(stats.total);
        sbi_puts("\n");
        sbi_puts("  Passed:  ");
        print_number(stats.passed);
        sbi_puts("\n");
        sbi_puts("  Failed:  ");
        print_number(stats.failed);
        sbi_puts("\n");
        sbi_puts("  Skipped: ");
        print_number(stats.skipped);
        sbi_puts("\n");
        sbi_puts("─────────────────────────────────────────────────────────────────\n");

        if stats.all_passed() {
            sbi_puts("✓ All tests passed!\n");
        } else if stats.failed > 0 {
            sbi_puts("✗ Some tests failed\n");
        }

        sbi_puts("\n");

        stats
    }
}

/// Print a number (decimal)
fn print_number(n: usize) {
    if n == 0 {
        sbi_puts("0");
        return;
    }

    let mut digits = [0u8; 20];
    let mut idx = 0;
    let mut num = n;

    while num > 0 {
        digits[idx] = (num % 10) as u8 + b'0';
        num /= 10;
        idx += 1;
    }

    // Print in reverse order
    for i in (0..idx).rev() {
        let ch = digits[i];
        unsafe {
            core::arch::asm!(
                "ecall",
                in("a0") ch as usize,
                in("a7") 1usize, // SBI_CONSOLE_PUTCHAR
            );
        }
    }
}

/// Macro to create a test case
#[macro_export]
macro_rules! test_case {
    ($module:expr, $name:expr, $func:expr) => {
        $crate::selftest::TestCase::new($module, $name, $func)
    };
}

/// Get all registered tests
pub fn get_all_tests() -> &'static [&'static TestCase] {
    &ALL_TESTS
}

/// Global test registry
static ALL_TESTS: &[&TestCase] = &[
    #[cfg(feature = "trap-handling")]
    &trap_tests::TEST_ILLEGAL_INSTRUCTION,
    #[cfg(feature = "trap-handling")]
    &trap_tests::TEST_BREAKPOINT,
    #[cfg(feature = "trap-handling")]
    &trap_tests::TEST_LOAD_MISALIGNED,
    #[cfg(feature = "trap-handling")]
    &trap_tests::TEST_STORE_MISALIGNED,
    #[cfg(feature = "trap-handling")]
    &trap_tests::TEST_CONTEXT_PRESERVATION,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_PTE_FLAGS,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_VPN_DECOMPOSE,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_GIGAPAGE,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_MEGAPAGE,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_4K_PAGE,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_ENABLE_DISABLE,
    #[cfg(all(feature = "paging", feature = "fault-recovery"))]
    &paging_tests::TEST_PAGE_FAULT_RECOVERY,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_NONIDENTITY_4K,
    #[cfg(feature = "paging")]
    &paging_tests::TEST_MAKE_SATP,
    #[cfg(all(feature = "paging", feature = "fault-recovery"))]
    &paging_tests::TEST_STORE_PAGE_FAULT_RECOVERY,
    #[cfg(feature = "mem")]
    &mem_tests::TEST_DTB_RAM,
    #[cfg(all(feature = "mem", feature = "fault-recovery"))]
    &mem_tests::TEST_BANK_PROBE,
    #[cfg(feature = "fault-recovery")]
    &fault_tests::TEST_RECORD_TAKE,
    #[cfg(feature = "fault-recovery")]
    &fault_tests::TEST_HAS_FAULT,
    #[cfg(feature = "fault-recovery")]
    &fault_tests::TEST_CLEAR,
    #[cfg(feature = "fault-recovery")]
    &fault_tests::TEST_OVERWRITE,
    // SPI Tests
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_MODE_FLAGS,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_LOOPBACK_RW,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_LOOPBACK_WRITE,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_LOOPBACK_MISMATCH,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_LOOPBACK_COUNTER,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_BB_MODE0,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_BB_CS,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_BB_MODE2,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_BB_LSB,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_BB_FAST,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_BB_MULTI,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_GAZEBO_NOCRASH,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_GAZEBO_RX_ZERO,
    #[cfg(feature = "gpio-spi")]
    &spi_tests::TEST_GAZEBO_MISMATCH,
];
