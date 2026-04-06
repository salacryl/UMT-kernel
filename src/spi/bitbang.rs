//! Bit-Bang SPI — generische Implementierung über `GpioPin`
//!
//! Funktioniert mit jedem Typ, der [`GpioPin`] implementiert:
//! - [`super::vf2::Vf2GpioPin`] für echte VisionFive2-Hardware
//! - [`super::mock::MockGpioPin`] für QEMU-Tests
//!
//! # Unterstützte Modi
//! - SPI Mode 0 (CPOL=0, CPHA=0) ← Default
//! - SPI Mode 1 (CPOL=0, CPHA=1)
//! - SPI Mode 2 (CPOL=1, CPHA=0)
//! - SPI Mode 3 (CPOL=1, CPHA=1)
//! - MSB-first und LSB-first

use super::{BitOrder, GpioPin, PinDirection, SpiBus, SpiConfig, SpiError};

/// Bit-Bang SPI Master
///
/// Generic über vier GPIO-Pin-Typen (SCK, MOSI, MISO, CS).
/// Alle vier können unterschiedliche Typen haben (z.B. Mock-Mix mit echter Hardware).
///
/// # Pin-Belegung (Beispiel VisionFive2 40-Pin Header)
/// ```text
/// GPIO2 → SCK
/// GPIO3 → MOSI
/// GPIO4 → MISO
/// GPIO5 → CS (active low)
/// ```
///
/// # Beispiel
/// ```rust,ignore
/// let mut spi = BitbangSpi::new(
///     Vf2GpioPin::new(2),  // SCK
///     Vf2GpioPin::new(3),  // MOSI
///     Vf2GpioPin::new(4),  // MISO
///     Vf2GpioPin::new(5),  // CS
/// );
/// spi.transaction(&[0x9F], &mut [0u8; 3]).ok();
/// ```
pub struct BitbangSpi<SCK, MOSI, MISO, CS>
where
    SCK:  GpioPin,
    MOSI: GpioPin,
    MISO: GpioPin,
    CS:   GpioPin,
{
    sck:  SCK,
    mosi: MOSI,
    miso: MISO,
    cs:   CS,
    config: SpiConfig,
}

impl<SCK, MOSI, MISO, CS> BitbangSpi<SCK, MOSI, MISO, CS>
where
    SCK:  GpioPin,
    MOSI: GpioPin,
    MISO: GpioPin,
    CS:   GpioPin,
{
    /// Erstellt einen neuen Bit-Bang SPI Bus und setzt Pin-Richtungen.
    ///
    /// Initialer Zustand:
    /// - CS = high (inaktiv)
    /// - SCK = CPOL-Idle-Pegel (Mode0/1 → low, Mode2/3 → high)
    /// - MOSI = low
    pub fn new(sck: SCK, mosi: MOSI, miso: MISO, cs: CS) -> Self {
        let config = SpiConfig::default();

        sck.set_direction(PinDirection::Output);
        mosi.set_direction(PinDirection::Output);
        miso.set_direction(PinDirection::Input);
        cs.set_direction(PinDirection::Output);

        sck.set(config.mode.cpol_high());
        cs.set(true);   // CS inaktiv (high)
        mosi.set(false);

        Self { sck, mosi, miso, cs, config }
    }

    /// Zugriff auf rohe GPIO-Pins (für Tests / Diagnose).
    pub fn pins(&self) -> (&SCK, &MOSI, &MISO, &CS) {
        (&self.sck, &self.mosi, &self.miso, &self.cs)
    }

    /// Gibt die aktuelle Konfiguration zurück.
    pub fn config(&self) -> &SpiConfig {
        &self.config
    }

    #[inline(always)]
    fn delay(&self) {
        for _ in 0..self.config.half_period_nops {
            unsafe { core::arch::asm!("nop", options(nomem, nostack)); }
        }
    }

    /// Überträgt ein einzelnes Byte (Vollduplex).
    /// Gibt das gleichzeitig empfangene Byte zurück.
    fn transfer_byte(&self, byte: u8) -> u8 {
        let cpol_idle  = self.config.mode.cpol_high();
        let cpha_second = self.config.mode.cpha_second();
        let msb_first  = self.config.bit_order == BitOrder::MsbFirst;

        let mut rx_byte = 0u8;

        for bit_idx in 0..8u8 {
            // Bit aus TX-Byte extrahieren
            let tx_bit = if msb_first {
                (byte >> (7 - bit_idx)) & 1 != 0
            } else {
                (byte >> bit_idx) & 1 != 0
            };

            let rx_bit = if cpha_second {
                // CPHA=1: Bit anlegen → erste Flanke → zweite Flanke (Sample)
                self.mosi.set(tx_bit);
                self.delay();
                self.sck.set(!cpol_idle); // erste Flanke (Shift)
                self.delay();
                let bit = self.miso.get(); // Sample auf zweiter Flanke
                self.sck.set(cpol_idle);
                bit
            } else {
                // CPHA=0: Bit anlegen → erste Flanke (Sample) → zweite Flanke
                self.mosi.set(tx_bit);
                self.delay();
                self.sck.set(!cpol_idle); // erste Flanke
                let bit = self.miso.get(); // Sample
                self.delay();
                self.sck.set(cpol_idle);  // zurück zu Idle
                bit
            };

            // Empfangenes Bit einsammeln
            if msb_first {
                rx_byte = (rx_byte << 1) | (rx_bit as u8);
            } else {
                rx_byte |= (rx_bit as u8) << bit_idx;
            }
        }

        // MOSI nach Transfer auf Low (optionaler Clean-State)
        self.mosi.set(false);

        rx_byte
    }
}

impl<SCK, MOSI, MISO, CS> SpiBus for BitbangSpi<SCK, MOSI, MISO, CS>
where
    SCK:  GpioPin,
    MOSI: GpioPin,
    MISO: GpioPin,
    CS:   GpioPin,
{
    type Error = SpiError;

    fn configure(&mut self, config: SpiConfig) {
        self.config = config;
        // SCK auf neuen CPOL-Idle-Pegel setzen
        self.sck.set(config.mode.cpol_high());
    }

    fn cs_assert(&mut self) {
        self.cs.set(false); // CS low-active
    }

    fn cs_deassert(&mut self) {
        self.cs.set(true);
    }

    fn transfer(&mut self, tx: &[u8], rx: &mut [u8]) -> Result<(), Self::Error> {
        if tx.len() != rx.len() {
            return Err(SpiError::LengthMismatch);
        }
        for (t, r) in tx.iter().zip(rx.iter_mut()) {
            *r = self.transfer_byte(*t);
        }
        Ok(())
    }
}
