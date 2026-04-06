
#![no_std]
#![no_main]
#![allow(dead_code)]
#![allow(static_mut_refs)]

use core::panic::PanicInfo;

#[cfg(feature = "trap-handling")]
mod trap;

#[cfg(feature = "paging")]
mod paging;

#[cfg(feature = "fault-recovery")]
mod fault;

#[cfg(feature = "fs")]
mod fs;

#[cfg(feature = "cubs")]
mod cub;

#[cfg(feature = "cubs")]
mod cubs;

// Self-test framework is always compiled, only execution is runtime-controlled
mod selftest;

#[cfg(feature = "metrics")]
mod metrics;

#[cfg(feature = "metrics")]
mod hart1;

#[cfg(feature = "mem")]
mod mem;

#[cfg(feature = "gpio-spi")]
mod spi;

#[cfg(feature = "flight")]
mod flight;

// ─── DTB-Adresse (global, einmal beim Boot gesetzt) ───────────────────────

/// Physikalische Adresse des FDT, von OpenSBI in a1 übergeben.
pub static mut DTB_PA: usize = 0;

// ─── Globales Filesystem ──────────────────────────────────────────────────

#[cfg(feature = "fs")]
static mut FILESYSTEM: Option<fs::Fs> = None;

/// Zugriff auf das gemountete Filesystem (aus Cubs heraus nutzbar).
#[cfg(feature = "fs")]
pub fn get_fs() -> Option<&'static fs::Fs> {
    unsafe { FILESYSTEM.as_ref() }
}

// ─── Cub-Registry ─────────────────────────────────────────────────────────

// hello-cub läuft einmalig während der Initialisierung (kein periodischer Cub)
// metrics-cub läuft auf Hart 1 (siehe hart1.rs)
// flight-cub läuft auf Hart 0 — O(1) State Machine (niemals UART aufrufen!)
#[cfg(all(feature = "cubs", not(feature = "flight")))]
static ALL_CUBS: &[&cub::Cub] = &[];

#[cfg(all(feature = "cubs", feature = "flight"))]
static ALL_CUBS: &[&cub::Cub] = &[&cubs::flight_cub::FLIGHT_CUB];

// ─── Entry Point ──────────────────────────────────────────────────────────

/// Entry point.
/// OpenSBI ruft uns mit a0 = hartid, a1 = dtb_pa auf.
#[no_mangle]
#[link_section = ".text.init"]
pub extern "C" fn _start() -> ! {
    unsafe {
        core::arch::asm!(
            "la sp, 0x80400000",  // Set stack pointer (above BSS)
            "j {rust_main}",       // Jump to rust_main (preserves a0, a1)
            rust_main = sym rust_main,
            options(noreturn)
        );
    }
}

/// Boot parameter area (safe RAM nach dem Kernel, via QEMU loader oder boot.scr geschrieben)
///
/// Layout (jeweils 4 Bytes, little-endian):
///   +0x00  u32  Self-Diagnosis magic (0x47414944 = "DIAG")
///   +0x04  u32  DTB-Adresse (optional; 0 = nicht gesetzt)
const BOOT_PARAM_ADDR: usize = 0x80300000;

/// Magic value for self-diagnosis mode: "DIAG" in ASCII (little-endian)
const SELF_DIAGNOSIS_MAGIC: u32 = 0x47414944;

fn check_boot_param_self_diagnosis() -> bool {
    unsafe {
        let ptr = BOOT_PARAM_ADDR as *const u32;
        let value = core::ptr::read_volatile(ptr);
        value == SELF_DIAGNOSIS_MAGIC
    }
}

// ─── Hauptfunktion ────────────────────────────────────────────────────────

#[no_mangle]
extern "C" fn rust_main(
    hartid: usize,
    dtb_pa: usize,
) -> ! {
    // DTB-Adresse: boot.scr schreibt sie nach BOOT_PARAM_ADDR+4 (u32, LE).
    // Falls nicht gesetzt (0), fällt es auf den a1-Wert von OpenSBI/U-Boot zurück.
    let stored_dtb = unsafe {
        core::ptr::read_volatile((BOOT_PARAM_ADDR + 4) as *const u32) as usize
    };
    unsafe { DTB_PA = if stored_dtb != 0 { stored_dtb } else { dtb_pa }; }
    sbi_puts("\n");
    sbi_puts("═══════════════════════════════════════════════════════════════\n");
    sbi_puts("  UMT Kernel - RISC-V S-Mode Minimal Runtime\n");
    sbi_puts("═══════════════════════════════════════════════════════════════\n");
    sbi_puts("\n");

    // ── RAM-Erkennung ─────────────────────────────────────────────────────
    #[cfg(feature = "mem")]
    match mem::dtb_memory(dtb_pa) {
        Some(info) => {
            sbi_puts("  RAM: ");
            sbi_put_dec(info.size >> 20);
            sbi_puts(" MB  (0x");
            sbi_put_hex(info.base);
            sbi_puts(" - 0x");
            sbi_put_hex(info.base + info.size);
            sbi_puts(")\n");
        }
        None => {
            sbi_puts("  RAM: unbekannt (kein DTB)\n");
        }
    }
    sbi_puts("\n");

    let self_diagnosis = check_boot_param_self_diagnosis();

    if self_diagnosis {
        sbi_puts("Boot mode: SELF-DIAGNOSIS\n");
    } else {
        sbi_puts("Boot mode: NORMAL\n");
    }
    sbi_puts("\n");

    // ── Trap-Handler installieren ─────────────────────────────────────────
    #[cfg(feature = "trap-handling")]
    {
        if self_diagnosis {
            static mut TEST_TRAP_MGR: trap::TrapManager<trap::TestTrapHandler> =
                trap::TrapManager::new(trap::TestTrapHandler);
            unsafe { TEST_TRAP_MGR.install_for_hart(hartid); }
            sbi_puts("✓ Test trap handler installiert (hart ");
            sbi_put_hex(hartid);
            sbi_puts(")\n");
        } else {
            static mut TRAP_MGR: trap::TrapManager<trap::DefaultTrapHandler> =
                trap::TrapManager::new(trap::DefaultTrapHandler);
            unsafe { TRAP_MGR.install_for_hart(hartid); }
            sbi_puts("✓ Trap handler installiert (hart ");
            sbi_put_hex(hartid);
            sbi_puts(")\n");
        }
    }

    // ── Filesystem mounten ────────────────────────────────────────────────
    #[cfg(feature = "fs")]
    {
        match fs::Fs::mount() {
            Some(f) => {
                sbi_puts("✓ Filesystem gemountet: ");
                sbi_put_dec(f.file_count());
                sbi_puts(" Datei(en) an 0x82000000\n");
                unsafe { FILESYSTEM = Some(f); }
            }
            None => {
                sbi_puts("  Kein Filesystem an 0x82000000\n");
            }
        }
    }

    sbi_puts("\n");

    // ── Self-Tests ausführen ──────────────────────────────────────────────
    if self_diagnosis {
        let registry = selftest::TestRegistry::new(selftest::get_all_tests());
        let stats = registry.run_all(false);
        if stats.failed > 0 {
            sbi_puts("\n⚠ WARNING: Some tests failed!\n");
        }
    } else {
        sbi_puts("✓ Kernel initialisiert\n");
        sbi_puts("\n");
    }

    // ── Hello-Cub einmalig ausführen (nur ohne Flight-Computer) ─────────────
    #[cfg(all(feature = "cubs", not(feature = "flight")))]
    (cubs::hello::HELLO_CUB.tick)();

    // ── SPI-Demo (nur ohne Flight-Computer, würde UART-Kanal stören) ─────────
    #[cfg(all(feature = "cubs", feature = "gpio-spi", feature = "qemu-uart", not(feature = "flight")))]
    cubs::spi_demo::run();

    // ── Metriken-Hart starten (nicht im UART/Flight-Modus) ────────────────────
    #[cfg(all(feature = "metrics", not(feature = "qemu-uart"), not(feature = "flight")))]
    {
        extern "C" { fn _hart1_start(); }
        let mut started = false;
        let mut h = 1usize;
        while h < 8 {
            if sbi_hart_start(h, _hart1_start as usize, 0) == 0 {
                sbi_puts("✓ Hart ");
                sbi_put_dec(h);
                sbi_puts(" gestartet (Metriken)\n\n");
                started = true;
                break;
            }
            h += 1;
        }
        if !started {
            sbi_puts("⚠ Kein freier Hart — kein Metriken-Output\n\n");
        }
    }

    // ── Flight-Harts starten (Sensor, Controller, Actuator) ──────────────────
    // Startet von Hart 0 und überspringt den Boot-Hart (hartid).
    #[cfg(feature = "flight")]
    {
        extern "C" {
            fn _hart2_start();
            fn _hart3_start();
            fn _hart4_start();
        }
        start_flight_hart(0, hartid, _hart2_start as usize, "Sensor");
        start_flight_hart(0, hartid, _hart3_start as usize, "Controller");
        start_flight_hart(0, hartid, _hart4_start as usize, "Actuator");
    }

    // ── Load-demo: Hart 1 als CPU-Last-Simulator (kein UART-Output) ──────────
    // Hart 1 simuliert parallele Dienste (Telemetrie, Logging, Prometheus).
    // KEIN UART-Output — würde den Flight-Protokoll-Stream korrumpieren.
    // Hart 1 ist bei Flight frei: Sensor=Hart2, Controller=Hart3, Actuator=Hart4.
    #[cfg(feature = "load-demo")]
    {
        extern "C" { fn _hart1_start(); }
        if sbi_hart_start(1, _hart1_start as usize, 0) == 0 {
            sbi_puts("* Hart 1 started (load-demo: telemetry+logging+Prometheus sim)\n");
        } else {
            sbi_puts("! Hart 1 start failed — load-demo inactive\n");
        }
    }

    // ── Main Loop ─────────────────────────────────────────────────────────
    sbi_puts("Entering main loop");
    #[cfg(feature = "cubs")]
    {
        sbi_puts(" (");
        sbi_put_dec(ALL_CUBS.len());
        sbi_puts(" Cub(s))");
    }
    sbi_puts("...\n\n");

    #[cfg(feature = "cubs")]
    let registry = cub::CubRegistry::new(ALL_CUBS);

    loop {
        #[cfg(feature = "cubs")]
        registry.tick_all();
        #[cfg(feature = "metrics")]
        metrics::inc(metrics::Counter::LoopTicks);
        // No WFI — spin at full hardware speed.
        // Each Cub gates its own work via rdtime.
    }
}

// ─── SBI Console ──────────────────────────────────────────────────────────

const SBI_CONSOLE_PUTCHAR: usize = 1;

#[inline(always)]
pub fn sbi_putchar(ch: u8) {
    unsafe {
        core::arch::asm!(
            "ecall",
            inlateout("a0") ch as usize => _,  // a0 = Rückgabewert (ignoriert)
            in("a7") SBI_CONSOLE_PUTCHAR,
            lateout("a1") _,                   // OpenSBI schreibt a1 als zweiten Rückgabewert
        );
    }
}

#[no_mangle]
pub fn sbi_puts(s: &str) {
    for b in s.bytes() {
        sbi_putchar(b);
    }
}

#[no_mangle]
pub fn sbi_put_hex(val: usize) {
    const HEX_CHARS: &[u8; 16] = b"0123456789abcdef";
    for i in (0..16).rev() {
        let nibble = (val >> (i * 4)) & 0xf;
        sbi_putchar(HEX_CHARS[nibble]);
    }
}

pub fn sbi_put_dec(mut n: usize) {
    if n == 0 {
        sbi_putchar(b'0');
        return;
    }
    let mut buf = [0u8; 20];
    let mut i = 0;
    while n > 0 {
        buf[i] = b'0' + (n % 10) as u8;
        n /= 10;
        i += 1;
    }
    for &d in buf[..i].iter().rev() {
        sbi_putchar(d);
    }
}

// ─── SBI HSM ──────────────────────────────────────────────────────────────

/// Startet einen weiteren Hart via SBI HSM Extension (EID 0x48534D, FID 0).
/// Gibt 0 bei Erfolg zurück, negativen Fehlercode sonst.
#[cfg(any(feature = "metrics", feature = "flight"))]
fn sbi_hart_start(hartid: usize, start_addr: usize, opaque: usize) -> isize {
    let error: isize;
    unsafe {
        core::arch::asm!(
            "ecall",
            inlateout("a0") hartid as isize => error,
            in("a1") start_addr,
            in("a2") opaque,
            in("a6") 0usize,          // FID 0 = hart_start
            in("a7") 0x48534D_usize,  // EID HSM
            lateout("a1") _,
            options(nostack),
        );
    }
    error
}

// ─── Flight Hart Startup ──────────────────────────────────────────────────

/// Startet einen Flight-Hart via SBI HSM.
/// Sucht ab `from_hart` aufwärts den ersten freien Hart, überspringt `skip_hart` (Boot-Hart).
#[cfg(feature = "flight")]
fn start_flight_hart(from_hart: usize, skip_hart: usize, start_addr: usize, name: &str) {
    let mut h = from_hart;
    while h < 8 {
        if h != skip_hart && sbi_hart_start(h, start_addr, 0) == 0 {
            sbi_puts("✓ Hart ");
            sbi_put_dec(h);
            sbi_puts(" gestartet (");
            sbi_puts(name);
            sbi_puts(")\n");
            return;
        }
        h += 1;
    }
    sbi_puts("⚠ Kein freier Hart für ");
    sbi_puts(name);
    sbi_puts("\n");
}

// ─── Panic Handler ────────────────────────────────────────────────────────

#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    sbi_puts("Kernel panic!\n");
    loop {}
}
