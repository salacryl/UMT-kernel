//! Mock- und Simulations-Implementierungen für SPI
//!
//! Geeignet für:
//! - **QEMU Self-Tests**: [`MockGpioPin`] + [`super::bitbang::BitbangSpi`]
//!   testet die Bit-Bang-Logik ohne Hardware
//! - **Protokoll-Tests**: [`LoopbackSpi`] — MOSI-Daten erscheinen als MISO
//! - **Gazebo-Simulation**: [`GazeboBridgeSpi`] sendet SPI-Frames über UART
//!   an ein Host-seitiges Python-Skript (`monitoring/spi_gazebo_bridge.py`)
//!
//! # Gazebo-Bridge Protokoll (UART, ASCII, zeilenweise)
//!
//! ```text
//! Kernel → Host:
//!   SPI:CS:1\r\n          CS assert  (Transaktion beginnt)
//!   SPI:TX:AABBCC\r\n     Hex-kodierte TX-Bytes
//!   SPI:CS:0\r\n          CS deassert (Transaktion Ende)
//!
//! Host → Kernel (optional, für simulierte Sensor-Antworten):
//!   SPI:RX:DDEEFF\r\n     Hex-kodierte RX-Bytes vom simulierten Slave
//! ```
//!
//! Das Bridge-Skript verbindet UART mit ROS2/Gazebo-Topics:
//! - Publish: `/umt/spi/tx`  (sensor_msgs/ByteMultiArray)
//! - Subscribe: `/umt/spi/rx` für simulierte Sensor-Antworten

use core::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use super::{GpioPin, PinDirection, SpiBus, SpiConfig, SpiError};

// ─── MockGpioPin ─────────────────────────────────────────────────────────────

/// Software-simulierter GPIO-Pin (kein MMIO, kein Hardware-Zugriff)
///
/// Geeignet für QEMU-Tests mit [`super::bitbang::BitbangSpi`].
///
/// # Loopback-Kopplung
///
/// MISO kann mit MOSI verknüpft werden, damit der Bit-Bang-SPI-Code
/// vollständig exerciert wird ohne echte Hardware:
///
/// ```rust,ignore
/// static MOSI_STATE: AtomicBool = AtomicBool::new(false);
/// let mosi = MockGpioPin::new(false);
/// let miso = MockGpioPin::new_loopback(&MOSI_STATE);
/// // Wenn mosi.set(true) aufgerufen wird, liest miso.get() → true
/// ```
pub struct MockGpioPin {
    state: AtomicBool,
    /// Optionaler Zeiger auf eine andere `AtomicBool` (Loopback-Quelle).
    /// `None` = eigenständiger Pin, `Some(ptr)` = liest von dort.
    loopback_src: Option<*const AtomicBool>,
}

// SAFETY: Nur innerhalb eines kooperativen Einzel-Hart-Kernels verwendet.
unsafe impl Sync for MockGpioPin {}
unsafe impl Send for MockGpioPin {}

impl MockGpioPin {
    /// Erstellt einen eigenständigen Mock-Pin mit gegebenem Initialzustand.
    pub const fn new(initial: bool) -> Self {
        Self {
            state: AtomicBool::new(initial),
            loopback_src: None,
        }
    }

    /// Erstellt einen Pin, dessen `get()` den Zustand von `src` liest.
    /// Damit kann MISO den Zustand von MOSI spiegeln (Loopback).
    ///
    /// # Sicherheit
    /// `src` muss für die gesamte Lebensdauer des `MockGpioPin` gültig sein.
    pub const fn new_loopback(src: *const AtomicBool) -> Self {
        Self {
            state: AtomicBool::new(false),
            loopback_src: Some(src),
        }
    }

    /// Liest den internen Zustand direkt (für Test-Assertions).
    pub fn state(&self) -> bool {
        self.state.load(Ordering::Relaxed)
    }

    /// Setzt den Eingangspegel manuell (simuliert externen Slave-Output).
    pub fn inject(&self, high: bool) {
        self.state.store(high, Ordering::Relaxed);
    }
}

impl GpioPin for MockGpioPin {
    fn set(&self, high: bool) {
        self.state.store(high, Ordering::Relaxed);
    }

    fn get(&self) -> bool {
        match self.loopback_src {
            Some(src) => unsafe { (*src).load(Ordering::Relaxed) },
            None      => self.state.load(Ordering::Relaxed),
        }
    }

    fn set_direction(&self, _dir: PinDirection) {
        // Mock: Richtung hat keinen Effekt
    }
}

// ─── LoopbackSpi ─────────────────────────────────────────────────────────────

/// Einfacher Loopback-SPI-Bus für QEMU-Tests
///
/// Gibt TX-Bytes unverändert als RX zurück. Kein GPIO-Zugriff.
/// Ideal zum Testen von SPI-Protokoll-Schichten ohne Hardware.
pub struct LoopbackSpi {
    config: SpiConfig,
    /// Letztes gesendetes Byte (zugänglich für Test-Assertions).
    pub last_tx: AtomicU8,
    /// Zähler für empfangene Transaktionen (nützlich in Tests).
    pub transfer_count: AtomicU8,
}

impl LoopbackSpi {
    pub const fn new() -> Self {
        Self {
            config: SpiConfig::default(),
            last_tx: AtomicU8::new(0),
            transfer_count: AtomicU8::new(0),
        }
    }
}

impl SpiBus for LoopbackSpi {
    type Error = SpiError;

    fn configure(&mut self, config: SpiConfig) {
        self.config = config;
    }

    fn cs_assert(&mut self) {}
    fn cs_deassert(&mut self) {}

    fn transfer(&mut self, tx: &[u8], rx: &mut [u8]) -> Result<(), Self::Error> {
        if tx.len() != rx.len() {
            return Err(SpiError::LengthMismatch);
        }
        for (t, r) in tx.iter().zip(rx.iter_mut()) {
            self.last_tx.store(*t, Ordering::Relaxed);
            *r = *t; // Loopback: MOSI = MISO
        }
        self.transfer_count.fetch_add(1, Ordering::Relaxed);
        Ok(())
    }
}

// ─── GazeboBridgeSpi ─────────────────────────────────────────────────────────

/// SPI ↔ Gazebo UART-Bridge (bidirektional mit Feature `qemu-uart`)
///
/// Kodiert SPI-Transaktionen als ASCII-Frames und sendet sie über UART
/// an ein Host-seitiges Python-Skript (`monitoring/spi_gazebo_bridge.py`).
///
/// # Protokoll
///
/// ```text
/// Kernel → Host:
///   SPI:CS:1\r\n          — CS assert
///   SPI:TX:AABBCC\r\n     — TX-Bytes als Hex
///   SPI:CS:0\r\n          — CS deassert
///
/// Host → Kernel:
///   SPI:RX:DDEEFF\r\n     — RX-Bytes als Hex (Sensor-Antwort aus Gazebo)
/// ```
///
/// # RX-Verhalten
///
/// - **Mit `qemu-uart`**: UART-RX-Polling aktiv → echte Gazebo-Antworten werden gelesen
/// - **Ohne `qemu-uart`**: RX gibt immer `0x00` zurück (nur TX, kein Roundtrip)
///
/// # Timeout
///
/// Wenn der Host nicht innerhalb von `rx_timeout_loops` Iterationen antwortet,
/// wird `SpiError::Timeout` zurückgegeben.
pub struct GazeboBridgeSpi {
    config: SpiConfig,
    /// Timeout pro Zeichen in Millisekunden (rdtime-basiert, zuverlässig auf QEMU)
    pub rx_timeout_ms: u64,
}

impl GazeboBridgeSpi {
    pub const fn new() -> Self {
        Self {
            config: SpiConfig::default(),
            rx_timeout_ms: 3000, // 3 Sekunden — großzügig für TCP-Latenz + Bridge-Verarbeitung
        }
    }

    fn putc(c: u8) {
        // Direkt über UART MMIO oder SBI — beide landen am selben UART
        #[cfg(feature = "qemu-uart")]
        super::uart_rx::putc(c);
        #[cfg(not(feature = "qemu-uart"))]
        unsafe {
            core::arch::asm!(
                "ecall",
                in("a0") c as usize,
                in("a7") 1usize,
            );
        }
    }

    fn puts(s: &str) {
        for b in s.bytes() { Self::putc(b); }
    }

    fn put_hex_byte(b: u8) {
        const H: &[u8; 16] = b"0123456789ABCDEF";
        Self::putc(H[(b >> 4) as usize]);
        Self::putc(H[(b & 0xF) as usize]);
    }

    fn send_frame_tx(data: &[u8]) {
        Self::puts("SPI:TX:");
        for &b in data { Self::put_hex_byte(b); }
        Self::putc(b'\r');
        Self::putc(b'\n');
    }

    fn send_frame_cs(active: bool) {
        if active { Self::puts("SPI:CS:1\r\n"); }
        else       { Self::puts("SPI:CS:0\r\n"); }
    }

    /// Wartet auf eine "SPI:RX:HHHHH\r\n"-Zeile vom Host und parst die Hex-Bytes.
    ///
    /// Gibt `Ok(n)` = Anzahl empfangener Bytes zurück.
    /// Ignoriert alle Zeilen, die nicht mit "SPI:RX:" beginnen (Kernel-Output-Echo).
    ///
    /// Nur mit Feature `qemu-uart` funktional; ohne Feature immer `Ok(0)`.
    #[cfg(feature = "qemu-uart")]
    fn recv_rx_frame(&self, rx: &mut [u8]) -> Result<usize, SpiError> {
        let mut line_buf = [0u8; 128];
        loop {
            // Zeile lesen (Timeout pro Zeichen)
            let len = super::uart_rx::readline(&mut line_buf, self.rx_timeout_ms)
                .ok_or(SpiError::Timeout)?;

            let line = &line_buf[..len];

            // Nur "SPI:RX:" Zeilen verarbeiten; andere Zeilen ignorieren
            const PREFIX: &[u8] = b"SPI:RX:";
            if len < PREFIX.len() || &line[..PREFIX.len()] != PREFIX {
                continue; // Nicht unser Frame — überspringen
            }

            let hex = &line[PREFIX.len()..];
            let n = super::uart_rx::parse_hex(hex, rx)
                .ok_or(SpiError::Hardware)?;
            return Ok(n);
        }
    }

    #[cfg(not(feature = "qemu-uart"))]
    fn recv_rx_frame(&self, _rx: &mut [u8]) -> Result<usize, SpiError> {
        Ok(0) // Kein UART-RX: immer 0 Bytes empfangen
    }
}

impl SpiBus for GazeboBridgeSpi {
    type Error = SpiError;

    fn configure(&mut self, config: SpiConfig) {
        self.config = config;
    }

    fn cs_assert(&mut self) {
        Self::send_frame_cs(true);
    }

    fn cs_deassert(&mut self) {
        Self::send_frame_cs(false);
    }

    fn transfer(&mut self, tx: &[u8], rx: &mut [u8]) -> Result<(), Self::Error> {
        if tx.len() != rx.len() {
            return Err(SpiError::LengthMismatch);
        }

        // TX-Frame über UART senden
        Self::send_frame_tx(tx);

        // RX: mit qemu-uart blockierend auf Antwort warten
        let n = self.recv_rx_frame(rx)?;

        // Wenn Host weniger Bytes schickt als erwartet: Rest mit 0xFF auffüllen
        for r in rx[n..].iter_mut() {
            *r = 0xFF;
        }

        Ok(())
    }
}
