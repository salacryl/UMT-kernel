//! Self-tests für Speichererkennung und Bank-Gesundheit.
//!
//! 1. **DTB RAM Detection** — parst FDT, prüft ob Base + Größe plausibel sind
//! 2. **Bank Probe**        — schreibt/liest Testmuster auf jeder freien Page

use super::{TestCase, TestResult};
use crate::mem::DtbError;

// ─── Test 1: DTB RAM-Erkennung ────────────────────────────────────────────

fn test_dtb_ram() -> TestResult {
    let dtb_pa = unsafe { crate::DTB_PA };

    match crate::mem::dtb_memory_detail(dtb_pa) {
        Err(DtbError::NoDtb) => {
            TestResult::Skip("dtb_pa == 0 (kein DTB von OpenSBI uebergeben)")
        }
        Err(DtbError::BadMagic(got)) => {
            // Magic ausgeben damit man den Grund sieht
            crate::sbi_puts("(dtb_pa=0x");
            crate::sbi_put_hex(dtb_pa);
            crate::sbi_puts(" magic=0x");
            crate::sbi_put_hex(got as usize);
            crate::sbi_puts(") ");
            TestResult::Fail("FDT-Magic ungueltig — DTB-Adresse falsch?")
        }
        Err(DtbError::NoMemoryNode) => {
            crate::sbi_puts("(dtb_pa=0x");
            crate::sbi_put_hex(dtb_pa);
            crate::sbi_puts(" totalsize=0x");
            // totalsize ist das zweite u32 im FDT-Header (BE)
            let total = u32::from_be(unsafe {
                ((dtb_pa + 4) as *const u32).read_volatile()
            });
            crate::sbi_put_hex(total as usize);
            crate::sbi_puts(") ");
            TestResult::Fail("kein /memory-Knoten im DTB")
        }
        Ok(info) => {
            if info.base < 0x4000_0000 {
                return TestResult::Fail("RAM-Basisadresse implausibel");
            }
            if info.size < 4 * 1024 * 1024 {
                return TestResult::Fail("RAM-Groesse < 4 MB — implausibel");
            }
            crate::sbi_puts("(");
            crate::sbi_put_dec(info.size >> 20);
            crate::sbi_puts(" MB @ 0x");
            crate::sbi_put_hex(info.base);
            crate::sbi_puts(") ");
            TestResult::Pass
        }
    }
}

// ─── Test 2: Bank-Probe ───────────────────────────────────────────────────

#[cfg(feature = "fault-recovery")]
fn test_bank_probe() -> TestResult {
    let dtb_pa = unsafe { crate::DTB_PA };

    let end = match crate::mem::dtb_memory(dtb_pa) {
        None    => return TestResult::Skip("kein DTB — RAM-Ende unbekannt"),
        Some(i) => i.base + i.size,
    };

    let start = crate::mem::PROBE_START;
    if start >= end {
        return TestResult::Skip("PROBE_START >= RAM-Ende");
    }

    let (good, bad) = crate::mem::probe_pages(start, end);

    crate::sbi_puts("(");
    crate::sbi_put_dec(good);
    crate::sbi_puts(" Pages OK");
    if bad > 0 {
        crate::sbi_puts(", ");
        crate::sbi_put_dec(bad);
        crate::sbi_puts(" defekt");
    }
    crate::sbi_puts(") ");

    if bad > 0 { TestResult::Fail("defekte Pages gefunden") } else { TestResult::Pass }
}

// ─── Test-Exporte ─────────────────────────────────────────────────────────

pub static TEST_DTB_RAM: TestCase =
    TestCase::new("Memory", "DTB RAM Detection", test_dtb_ram);

#[cfg(feature = "fault-recovery")]
pub static TEST_BANK_PROBE: TestCase =
    TestCase::new("Memory", "Bank Probe (write/read pattern)", test_bank_probe);
