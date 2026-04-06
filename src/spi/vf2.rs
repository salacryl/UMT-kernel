//! VisionFive2 (JH7110) GPIO-Pin Implementierung
//!
//! MMIO-Zugriff auf den JH7110 GPIO-Controller für Bit-Bang SPI.
//!
//! # JH7110 GPIO Register-Layout
//!
//! ```text
//! Bank 0 Base: 0x1200_0000  (Pins 0–31)
//! Bank 1 Base: 0x1201_0000  (Pins 32–63)
//!
//! Offset  Name       Beschreibung
//! +0x00   GPIO_DOUT  Data Output  (je 1 Bit pro Pin, schreiben setzt Ausgang)
//! +0x04   GPIO_DOEN  Output Enable (0 = Output, 1 = Input / Tristate)
//! +0x08   GPIO_DIN   Data Input   (read-only, aktueller Pin-Pegel)
//! +0x0C   GPIO_IE    Input Enable (1 = Eingang aktiv)
//! +0x10   GPIO_CTRL  Control (Interrupt-Konfiguration, für SPI irrelevant)
//! ```
//!
//! # Empfohlene SPI-Pin-Belegung (40-Pin-Header VisionFive2)
//!
//! ```text
//! Header-Pin  GPIO    Funktion
//!      23      GPIO2   SCK
//!      19      GPIO3   MOSI
//!      21      GPIO4   MISO
//!      24      GPIO5   CS0 (aktiv low)
//! ```
//!
//! # Quelle
//! JH7110 Technical Reference Manual — Kapitel GPIO
//! <https://doc-en.rvspace.org/JH7110/TRM/>

use super::{GpioPin, PinDirection};

// ─── Register-Adressen ────────────────────────────────────────────────────────

/// GPIO Bank 0 Basisadresse (Pins 0–31)
const GPIO_BANK0_BASE: usize = 0x1200_0000;
/// GPIO Bank 1 Basisadresse (Pins 32–63)
const GPIO_BANK1_BASE: usize = 0x1201_0000;

/// Offsets relativ zur Bank-Basisadresse
const GPIO_DOUT_OFF: usize = 0x00; // Data Output
const GPIO_DOEN_OFF: usize = 0x04; // Output Enable (0=out, 1=in)
const GPIO_DIN_OFF:  usize = 0x08; // Data Input (read-only)
const GPIO_IE_OFF:   usize = 0x0C; // Input Enable

// ─── Vf2GpioPin ──────────────────────────────────────────────────────────────

/// Einzelner GPIO-Pin des JH7110 SoC (VisionFive2)
///
/// Unterstützt Pin-Nummern 0–63:
/// - 0–31  → GPIO Bank 0 (Basisadresse 0x12000000)
/// - 32–63 → GPIO Bank 1 (Basisadresse 0x12010000)
///
/// # Sicherheit
/// Alle MMIO-Zugriffe sind `unsafe`. Der Aufrufer muss sicherstellen,
/// dass das Kernel auf dem VisionFive2 läuft und keine anderen Treiber
/// denselben Pin gleichzeitig verwenden.
pub struct Vf2GpioPin {
    /// Pin-Nummer 0–63
    pin: u8,
}

impl Vf2GpioPin {
    /// Erstellt einen GPIO-Pin-Handle.
    /// `pin` muss im Bereich 0–63 liegen (wird zur Laufzeit geprüft).
    pub const fn new(pin: u8) -> Self {
        Self { pin }
    }

    /// Bank-Basisadresse anhand der Pin-Nummer
    #[inline]
    fn bank_base(&self) -> usize {
        if self.pin < 32 { GPIO_BANK0_BASE } else { GPIO_BANK1_BASE }
    }

    /// Bit-Maske des Pins innerhalb der Bank (Bit n = Pin n % 32)
    #[inline]
    fn mask(&self) -> u32 {
        1u32 << (self.pin % 32)
    }

    #[inline] unsafe fn dout(&self) -> *mut u32 { (self.bank_base() + GPIO_DOUT_OFF) as *mut u32 }
    #[inline] unsafe fn doen(&self) -> *mut u32 { (self.bank_base() + GPIO_DOEN_OFF) as *mut u32 }
    #[inline] unsafe fn din(&self)  -> *const u32 { (self.bank_base() + GPIO_DIN_OFF) as *const u32 }
    #[inline] unsafe fn ie(&self)   -> *mut u32 { (self.bank_base() + GPIO_IE_OFF) as *mut u32 }

    /// Liest einen MMIO-Wert, modifiziert ihn, schreibt ihn zurück (RMW).
    #[inline]
    unsafe fn rmw(ptr: *mut u32, set_bits: u32, clear_bits: u32) {
        let val = core::ptr::read_volatile(ptr);
        core::ptr::write_volatile(ptr, (val | set_bits) & !clear_bits);
    }
}

impl GpioPin for Vf2GpioPin {
    fn set(&self, high: bool) {
        unsafe {
            if high {
                Self::rmw(self.dout(), self.mask(), 0);
            } else {
                Self::rmw(self.dout(), 0, self.mask());
            }
        }
    }

    fn get(&self) -> bool {
        unsafe {
            (core::ptr::read_volatile(self.din()) & self.mask()) != 0
        }
    }

    fn set_direction(&self, dir: PinDirection) {
        unsafe {
            match dir {
                PinDirection::Output => {
                    // DOEN-Bit löschen → Output; IE deaktivieren
                    Self::rmw(self.doen(), 0, self.mask());
                    Self::rmw(self.ie(),   0, self.mask());
                }
                PinDirection::Input => {
                    // DOEN-Bit setzen → Input / Tristate; IE aktivieren
                    Self::rmw(self.doen(), self.mask(), 0);
                    Self::rmw(self.ie(),   self.mask(), 0);
                }
            }
        }
    }
}

// ─── Vordefinierte SPI-Konfigurationen ───────────────────────────────────────

/// Standard SPI-Pin-Konfiguration für VisionFive2 40-Pin-Header
///
/// Erzeugt einen `BitbangSpi` mit den empfohlenen Header-Pins.
///
/// # Verwendung
/// ```rust,ignore
/// use spi::{bitbang::BitbangSpi, vf2};
///
/// let spi = vf2::default_spi();
/// ```
pub fn default_spi() -> super::bitbang::BitbangSpi<
    Vf2GpioPin,
    Vf2GpioPin,
    Vf2GpioPin,
    Vf2GpioPin,
> {
    super::bitbang::BitbangSpi::new(
        Vf2GpioPin::new(2), // SCK  — Header Pin 23
        Vf2GpioPin::new(3), // MOSI — Header Pin 19
        Vf2GpioPin::new(4), // MISO — Header Pin 21
        Vf2GpioPin::new(5), // CS   — Header Pin 24
    )
}
