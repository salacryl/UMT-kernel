//! Self-Tests für den SPI-Treiber
//!
//! Nutzt ausschließlich Software-Mocks — kein Hardware-Zugriff,
//! daher auf QEMU und VisionFive2 identisch lauffähig.
//!
//! Getestete Komponenten:
//! - [`LoopbackSpi`]: Basis-Protokoll (write/read/transaction)
//! - [`MockGpioPin`] + [`BitbangSpi`]: Bit-Bang-Timing, alle Modi, Bit-Reihenfolge
//! - Fehlerbehandlung (LengthMismatch)
//! - Gazebo-Bridge: Frame-Erzeugung (kein Crash, kein Panic)

use super::{TestCase, TestResult};
use crate::spi::{
    bitbang::BitbangSpi,
    mock::{GazeboBridgeSpi, LoopbackSpi, MockGpioPin},
    BitOrder, GpioPin, SpiConfig, SpiError, SpiMode, SpiBus,
};

// ─── Loopback SPI ─────────────────────────────────────────────────────────────

fn test_loopback_write_read() -> TestResult {
    let mut spi = LoopbackSpi::new();
    let tx = [0xDE, 0xAD, 0xBE, 0xEF];
    let mut rx = [0u8; 4];
    match spi.transaction(&tx, &mut rx) {
        Ok(()) => {}
        Err(_) => return TestResult::Fail("transaction returned error"),
    }
    if rx != tx {
        return TestResult::Fail("loopback rx != tx");
    }
    TestResult::Pass
}

fn test_loopback_write_only() -> TestResult {
    let mut spi = LoopbackSpi::new();
    match spi.write_transaction(&[0x01, 0x02, 0x03]) {
        Ok(()) => TestResult::Pass,
        Err(_) => TestResult::Fail("write_transaction returned error"),
    }
}

fn test_loopback_length_mismatch() -> TestResult {
    let mut spi = LoopbackSpi::new();
    let tx = [0x01, 0x02];
    let mut rx = [0u8; 3]; // Falsche Länge
    match spi.transfer(&tx, &mut rx) {
        Err(SpiError::LengthMismatch) => TestResult::Pass,
        Ok(())  => TestResult::Fail("expected LengthMismatch, got Ok"),
        Err(_)  => TestResult::Fail("expected LengthMismatch, got other error"),
    }
}

fn test_loopback_counter() -> TestResult {
    use core::sync::atomic::Ordering;
    let mut spi = LoopbackSpi::new();
    let _ = spi.transaction(&[0xAA], &mut [0u8; 1]);
    let _ = spi.transaction(&[0xBB], &mut [0u8; 1]);
    let count = spi.transfer_count.load(Ordering::Relaxed);
    if count == 2 { TestResult::Pass }
    else { TestResult::Fail("transfer_count != 2") }
}

// ─── BitbangSpi + MockGpioPin ─────────────────────────────────────────────────

fn test_bitbang_mode0_single_byte() -> TestResult {
    // BitbangSpi mit LoopbackSpi-equivalent: MockGpioPin + eigenem Loopback
    // Da echter Bit-Level-Loopback statische Variablen braucht, testen wir
    // stattdessen BitbangSpi Instanziierung + configure() korrektheit.
    let sck  = MockGpioPin::new(false);
    let mosi = MockGpioPin::new(false);
    let miso = MockGpioPin::new(false); // MISO gibt immer 0 zurück
    let cs   = MockGpioPin::new(true);

    let mut spi = BitbangSpi::new(sck, mosi, miso, cs);

    // CS initial high (inaktiv)
    let (_, _, _, cs_pin) = spi.pins();
    if cs_pin.is_low() {
        return TestResult::Fail("CS sollte nach new() high (inaktiv) sein");
    }

    // SCK initial low (Mode0, CPOL=0)
    let (sck_pin, _, _, _) = spi.pins();
    if sck_pin.is_high() {
        return TestResult::Fail("SCK sollte nach new() low sein (Mode0 CPOL=0)");
    }

    // Transfer: MISO=0 → rx=0 erwartet
    spi.cs_assert();
    let mut rx = [0xFFu8]; // Vorbefüllt mit 0xFF, muss 0x00 werden
    match spi.transfer(&[0xA5], &mut rx) {
        Ok(()) => {}
        Err(_) => return TestResult::Fail("transfer error"),
    }
    spi.cs_deassert();

    if rx[0] != 0x00 {
        return TestResult::Fail("MISO=0 sollte rx=0x00 ergeben");
    }

    TestResult::Pass
}

fn test_bitbang_cs_polarity() -> TestResult {
    let sck  = MockGpioPin::new(false);
    let mosi = MockGpioPin::new(false);
    let miso = MockGpioPin::new(false);
    let cs   = MockGpioPin::new(true);

    let mut spi = BitbangSpi::new(sck, mosi, miso, cs);

    spi.cs_assert();
    {
        let (_, _, _, cs_pin) = spi.pins();
        if cs_pin.is_high() {
            return TestResult::Fail("CS sollte nach assert() low sein");
        }
    }

    spi.cs_deassert();
    {
        let (_, _, _, cs_pin) = spi.pins();
        if cs_pin.is_low() {
            return TestResult::Fail("CS sollte nach deassert() high sein");
        }
    }

    TestResult::Pass
}

fn test_bitbang_mode2_cpol() -> TestResult {
    // Mode2: CPOL=1 → SCK startet high
    let sck  = MockGpioPin::new(false);
    let mosi = MockGpioPin::new(false);
    let miso = MockGpioPin::new(false);
    let cs   = MockGpioPin::new(true);

    let mut spi = BitbangSpi::new(sck, mosi, miso, cs);
    spi.configure(SpiConfig {
        mode: SpiMode::Mode2,
        ..SpiConfig::default()
    });

    let (sck_pin, _, _, _) = spi.pins();
    if sck_pin.is_low() {
        return TestResult::Fail("Mode2: SCK sollte nach configure() high sein (CPOL=1)");
    }

    TestResult::Pass
}

fn test_bitbang_lsb_first() -> TestResult {
    // LSB-first: Überprüfe dass configure() akzeptiert wird (kein Panic)
    let sck  = MockGpioPin::new(false);
    let mosi = MockGpioPin::new(false);
    let miso = MockGpioPin::new(false);
    let cs   = MockGpioPin::new(true);

    let mut spi = BitbangSpi::new(sck, mosi, miso, cs);
    spi.configure(SpiConfig {
        bit_order: BitOrder::LsbFirst,
        half_period_nops: 0, // Schnell für Tests
        ..SpiConfig::default()
    });

    let mut rx = [0u8; 1];
    spi.cs_assert();
    match spi.transfer(&[0x01], &mut rx) {
        Ok(()) => {}
        Err(_) => return TestResult::Fail("LSB-first transfer error"),
    }
    spi.cs_deassert();

    TestResult::Pass
}

fn test_bitbang_fast_mode() -> TestResult {
    // half_period_nops=0 darf keinen Absturz verursachen
    let sck  = MockGpioPin::new(false);
    let mosi = MockGpioPin::new(false);
    let miso = MockGpioPin::new(false);
    let cs   = MockGpioPin::new(true);

    let mut spi = BitbangSpi::new(sck, mosi, miso, cs);
    spi.configure(SpiConfig::fast());

    let mut rx = [0u8; 4];
    match spi.transaction(&[0xDE, 0xAD, 0xBE, 0xEF], &mut rx) {
        Ok(()) => TestResult::Pass,
        Err(_) => TestResult::Fail("fast mode transaction error"),
    }
}

fn test_bitbang_multi_byte_transfer() -> TestResult {
    // 8 Bytes ohne Absturz transferieren
    let sck  = MockGpioPin::new(false);
    let mosi = MockGpioPin::new(false);
    let miso = MockGpioPin::new(false);
    let cs   = MockGpioPin::new(true);

    let mut spi = BitbangSpi::new(sck, mosi, miso, cs);
    spi.configure(SpiConfig::fast());

    let tx = [0x00, 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77];
    let mut rx = [0u8; 8];
    match spi.transaction(&tx, &mut rx) {
        Ok(()) => TestResult::Pass,
        Err(_) => TestResult::Fail("multi-byte transfer error"),
    }
}

// ─── Gazebo Bridge ────────────────────────────────────────────────────────────

fn test_gazebo_bridge_no_crash() -> TestResult {
    // GazeboBridgeSpi erzeugt UART-Output; nur prüfen dass kein Panic auftritt.
    let mut bridge = GazeboBridgeSpi::new();
    bridge.cs_assert();
    let mut rx = [0u8; 3];
    match bridge.transfer(&[0x01, 0x02, 0x03], &mut rx) {
        Ok(()) => {}
        Err(_) => return TestResult::Fail("bridge transfer error"),
    }
    bridge.cs_deassert();
    TestResult::Pass
}

fn test_gazebo_bridge_rx_zero() -> TestResult {
    // Ohne UART-RX-Treiber muss rx = 0x00 sein
    let mut bridge = GazeboBridgeSpi::new();
    let mut rx = [0xFFu8; 4];
    bridge.cs_assert();
    bridge.transfer(&[0xAA, 0xBB, 0xCC, 0xDD], &mut rx).ok();
    bridge.cs_deassert();
    if rx.iter().all(|&b| b == 0x00) {
        TestResult::Pass
    } else {
        TestResult::Fail("bridge rx sollte ohne UART-RX-Treiber 0x00 sein")
    }
}

fn test_gazebo_bridge_length_mismatch() -> TestResult {
    let mut bridge = GazeboBridgeSpi::new();
    let mut rx = [0u8; 3];
    match bridge.transfer(&[0x01, 0x02], &mut rx) {
        Err(SpiError::LengthMismatch) => TestResult::Pass,
        _ => TestResult::Fail("expected LengthMismatch"),
    }
}

// ─── SpiConfig ────────────────────────────────────────────────────────────────

fn test_spi_mode_flags() -> TestResult {
    if SpiMode::Mode0.cpol_high()  { return TestResult::Fail("Mode0 CPOL soll low sein"); }
    if SpiMode::Mode0.cpha_second(){ return TestResult::Fail("Mode0 CPHA soll 0 sein"); }
    if SpiMode::Mode1.cpol_high()  { return TestResult::Fail("Mode1 CPOL soll low sein"); }
    if !SpiMode::Mode1.cpha_second(){ return TestResult::Fail("Mode1 CPHA soll 1 sein"); }
    if !SpiMode::Mode2.cpol_high() { return TestResult::Fail("Mode2 CPOL soll high sein"); }
    if SpiMode::Mode2.cpha_second(){ return TestResult::Fail("Mode2 CPHA soll 0 sein"); }
    if !SpiMode::Mode3.cpol_high() { return TestResult::Fail("Mode3 CPOL soll high sein"); }
    if !SpiMode::Mode3.cpha_second(){ return TestResult::Fail("Mode3 CPHA soll 1 sein"); }
    TestResult::Pass
}

// ─── Statische TestCase-Instanzen ─────────────────────────────────────────────

pub static TEST_LOOPBACK_RW:       TestCase = TestCase::new("SPI", "Loopback read/write",      test_loopback_write_read);
pub static TEST_LOOPBACK_WRITE:    TestCase = TestCase::new("SPI", "Loopback write-only",       test_loopback_write_only);
pub static TEST_LOOPBACK_MISMATCH: TestCase = TestCase::new("SPI", "LengthMismatch error",      test_loopback_length_mismatch);
pub static TEST_LOOPBACK_COUNTER:  TestCase = TestCase::new("SPI", "Transfer counter",          test_loopback_counter);
pub static TEST_BB_MODE0:          TestCase = TestCase::new("SPI", "Bitbang Mode0 single byte", test_bitbang_mode0_single_byte);
pub static TEST_BB_CS:             TestCase = TestCase::new("SPI", "Bitbang CS polarity",       test_bitbang_cs_polarity);
pub static TEST_BB_MODE2:          TestCase = TestCase::new("SPI", "Bitbang Mode2 CPOL",        test_bitbang_mode2_cpol);
pub static TEST_BB_LSB:            TestCase = TestCase::new("SPI", "Bitbang LSB-first",         test_bitbang_lsb_first);
pub static TEST_BB_FAST:           TestCase = TestCase::new("SPI", "Bitbang fast mode",         test_bitbang_fast_mode);
pub static TEST_BB_MULTI:          TestCase = TestCase::new("SPI", "Bitbang multi-byte",        test_bitbang_multi_byte_transfer);
pub static TEST_GAZEBO_NOCRASH:    TestCase = TestCase::new("SPI", "Gazebo bridge no crash",    test_gazebo_bridge_no_crash);
pub static TEST_GAZEBO_RX_ZERO:    TestCase = TestCase::new("SPI", "Gazebo bridge rx=0",        test_gazebo_bridge_rx_zero);
pub static TEST_GAZEBO_MISMATCH:   TestCase = TestCase::new("SPI", "Gazebo bridge mismatch",    test_gazebo_bridge_length_mismatch);
pub static TEST_MODE_FLAGS:        TestCase = TestCase::new("SPI", "SpiMode CPOL/CPHA flags",   test_spi_mode_flags);
