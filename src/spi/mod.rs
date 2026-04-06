//! SPI-Treiber — Bit-Bang SPI über GPIO
//!
//! Trait-basierte, vollständig optionale Implementierung für VisionFive2
//! und QEMU/Gazebo-Simulation. Kein Hardware-Zugriff ohne Feature-Flag nötig.
//!
//! # Architektur
//!
//! ```text
//!  SpiBus (Trait)
//!   ├── BitbangSpi<SCK, MOSI, MISO, CS>   — Bit-Bang über GpioPin
//!   ├── LoopbackSpi                         — QEMU / Self-Test Loopback
//!   └── GazeboBridgeSpi                    — UART-Bridge für Gazebo/ROS
//!
//!  GpioPin (Trait)
//!   ├── Vf2GpioPin   — JH7110 GPIO (VisionFive2, MMIO)
//!   └── MockGpioPin  — Software-Mock (QEMU / Tests)
//! ```
//!
//! # Verwendung auf Hardware (VisionFive2)
//!
//! ```rust,ignore
//! use spi::{bitbang::BitbangSpi, vf2::Vf2GpioPin, SpiBus};
//!
//! let mut bus = BitbangSpi::new(
//!     Vf2GpioPin::new(2),   // SCK
//!     Vf2GpioPin::new(3),   // MOSI
//!     Vf2GpioPin::new(4),   // MISO
//!     Vf2GpioPin::new(5),   // CS
//! );
//! bus.transaction(&[0x9F], &mut [0u8; 3]).ok(); // Read ID
//! ```
//!
//! # Verwendung in QEMU / Self-Tests
//!
//! ```rust,ignore
//! use spi::{mock::LoopbackSpi, SpiBus};
//!
//! let mut bus = LoopbackSpi::new();
//! let mut rx = [0u8; 3];
//! bus.transaction(&[0x01, 0x02, 0x03], &mut rx).ok();
//! // rx == [0x01, 0x02, 0x03] (Loopback)
//! ```

pub mod bitbang;
pub mod mock;
pub mod vf2;

#[cfg(feature = "qemu-uart")]
pub mod uart_rx;

// ─── SPI Modus ────────────────────────────────────────────────────────────────

/// SPI-Übertragungsmodus (CPOL/CPHA-Kombination)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpiMode {
    /// CPOL=0, CPHA=0 — Clock idle low, Sample auf steigender Flanke
    Mode0,
    /// CPOL=0, CPHA=1 — Clock idle low, Sample auf fallender Flanke
    Mode1,
    /// CPOL=1, CPHA=0 — Clock idle high, Sample auf fallender Flanke
    Mode2,
    /// CPOL=1, CPHA=1 — Clock idle high, Sample auf steigender Flanke
    Mode3,
}

impl SpiMode {
    /// Clock-Ruhezustand (CPOL): true = high, false = low
    #[inline]
    pub fn cpol_high(self) -> bool {
        matches!(self, SpiMode::Mode2 | SpiMode::Mode3)
    }

    /// Zweite-Flanke samplen (CPHA): true = CPHA=1, false = CPHA=0
    #[inline]
    pub fn cpha_second(self) -> bool {
        matches!(self, SpiMode::Mode1 | SpiMode::Mode3)
    }
}

// ─── Bit-Reihenfolge ──────────────────────────────────────────────────────────

/// Bit-Reihenfolge bei der Übertragung
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BitOrder {
    /// MSB zuerst (Standard)
    MsbFirst,
    /// LSB zuerst
    LsbFirst,
}

// ─── SPI Konfiguration ────────────────────────────────────────────────────────

/// SPI-Bus-Konfiguration
#[derive(Debug, Clone, Copy)]
pub struct SpiConfig {
    pub mode: SpiMode,
    pub bit_order: BitOrder,
    /// Wartezyklen pro Clock-Halbperiode (Busyloop via `nop`)
    /// 0 = maximale Geschwindigkeit (kein Delay)
    pub half_period_nops: usize,
}

impl SpiConfig {
    pub const fn default() -> Self {
        Self {
            mode: SpiMode::Mode0,
            bit_order: BitOrder::MsbFirst,
            half_period_nops: 10,
        }
    }

    pub const fn fast() -> Self {
        Self { half_period_nops: 0, ..Self::default() }
    }
}

// ─── SPI Fehler ───────────────────────────────────────────────────────────────

/// SPI-Fehler
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SpiError {
    /// `tx`- und `rx`-Buffer haben unterschiedliche Längen
    LengthMismatch,
    /// Hardware-Timeout
    Timeout,
    /// Allgemeiner Hardware-Fehler
    Hardware,
}

// ─── GPIO-Pin Trait ───────────────────────────────────────────────────────────

/// Richtung eines GPIO-Pins
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PinDirection {
    Output,
    Input,
}

/// Trait für einen einzelnen, digitalen GPIO-Pin
///
/// Implementierungen:
/// - [`vf2::Vf2GpioPin`] — JH7110-GPIO (VisionFive2 Hardware, MMIO)
/// - [`mock::MockGpioPin`] — Software-Mock (QEMU, Self-Tests)
pub trait GpioPin {
    /// Setzt den Ausgangspegel (true = high / 1, false = low / 0)
    fn set(&self, high: bool);

    /// Liest den aktuellen Eingangspegel
    fn get(&self) -> bool;

    /// Setzt die Richtung (Output/Input)
    fn set_direction(&self, dir: PinDirection);

    // Convenience helpers
    #[inline] fn set_high(&self) { self.set(true);  }
    #[inline] fn set_low(&self)  { self.set(false); }
    #[inline] fn is_high(&self)  -> bool { self.get() }
    #[inline] fn is_low(&self)   -> bool { !self.get() }
}

// ─── SPI-Bus Trait ────────────────────────────────────────────────────────────

/// Trait für einen SPI-Bus (Master)
///
/// Implementierungen:
/// - [`bitbang::BitbangSpi`] — generisches Bit-Bang über [`GpioPin`]
/// - [`mock::LoopbackSpi`]   — QEMU-Loopback (MOSI = MISO)
/// - [`mock::GazeboBridgeSpi`] — UART-Bridge für Gazebo/ROS-Simulation
pub trait SpiBus {
    type Error;

    /// Konfiguriert den Bus (Modus, Bit-Reihenfolge, Takt)
    fn configure(&mut self, config: SpiConfig);

    /// Aktiviert Chip-Select (low-active)
    fn cs_assert(&mut self);

    /// Deaktiviert Chip-Select
    fn cs_deassert(&mut self);

    /// Vollduplex-Transfer: sendet `tx[]`, empfängt in `rx[]`
    ///
    /// `tx` und `rx` müssen gleich lang sein.
    fn transfer(&mut self, tx: &[u8], rx: &mut [u8]) -> Result<(), Self::Error>;

    /// Nur senden (verwirft empfangene Bytes)
    fn write(&mut self, tx: &[u8]) -> Result<(), Self::Error> {
        let mut dummy = [0u8; 1];
        for &b in tx {
            self.transfer(core::slice::from_ref(&b), &mut dummy)?;
        }
        Ok(())
    }

    /// Nur empfangen (sendet 0xFF als Dummy-Bytes)
    fn read(&mut self, rx: &mut [u8]) -> Result<(), Self::Error> {
        for r in rx.iter_mut() {
            let mut buf = [0u8; 1];
            self.transfer(&[0xFF], &mut buf)?;
            *r = buf[0];
        }
        Ok(())
    }

    /// Transfer mit automatischer CS-Steuerung
    fn transaction(&mut self, tx: &[u8], rx: &mut [u8]) -> Result<(), Self::Error> {
        self.cs_assert();
        let result = self.transfer(tx, rx);
        self.cs_deassert();
        result
    }

    /// Write-Transaktion mit automatischer CS-Steuerung
    fn write_transaction(&mut self, tx: &[u8]) -> Result<(), Self::Error> {
        self.cs_assert();
        let result = self.write(tx);
        self.cs_deassert();
        result
    }
}
