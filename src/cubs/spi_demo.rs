//! SPI-Demo Cub — sendet Sensor-Anfragen über GazeboBridgeSpi
//! und gibt die empfangenen Daten per SBI-Console aus.
//!
//! Nur aktiv mit Features `gpio-spi` + `qemu-uart`.
//! Ausgabe ist in der Bridge als `[KERN] ...` sichtbar.

use crate::spi::{mock::GazeboBridgeSpi, SpiBus};
use crate::{sbi_putchar, sbi_puts};

/// Wartet `ms` Millisekunden via rdtime (QEMU timer @ 10 MHz).
fn sleep_ms(ms: u64) {
    let start: u64;
    unsafe { core::arch::asm!("rdtime {}", out(reg) start, options(nomem, nostack)); }
    let deadline = start + ms * 10_000;
    loop {
        let now: u64;
        unsafe { core::arch::asm!("rdtime {}", out(reg) now, options(nomem, nostack)); }
        if now >= deadline { break; }
        core::hint::spin_loop();
    }
}

/// Einmalige SPI-Demo: fragt JEDEC-ID und einen Datenbyte ab,
/// gibt das Ergebnis über UART aus (sichtbar in der Bridge als [KERN]-Zeile).
pub fn run() {
    // Kurz warten bis TCP-Bridge sicher verbunden und bereit ist
    sbi_puts("[SPI-Demo] Warte auf Bridge-Verbindung...\n");
    sleep_ms(500);

    let mut spi = GazeboBridgeSpi::new();

    // ── JEDEC-ID lesen (Kommando 0x9F) ────────────────────────────────────
    sbi_puts("[SPI-Demo] JEDEC-ID Anfrage (0x9F)...\n");

    let tx = [0x9F, 0x00, 0x00, 0x00];
    let mut rx = [0u8; 4];

    spi.cs_assert();
    match spi.transfer(&tx, &mut rx) {
        Ok(()) => {
            sbi_puts("[SPI-Demo] RX: ");
            put_hex_bytes(&rx);
            sbi_puts("\n");

            // Hersteller-ID auswerten (Byte 1 = Manufacturer, Byte 2 = Memory Type, Byte 3 = Capacity)
            if rx[1] == 0xEF {
                sbi_puts("[SPI-Demo] Hersteller: Winbond\n");
            } else if rx[1] == 0x20 {
                sbi_puts("[SPI-Demo] Hersteller: Micron\n");
            } else if rx[1] != 0x00 && rx[1] != 0xFF {
                sbi_puts("[SPI-Demo] Hersteller: unbekannt (ID=0x");
                put_hex_byte(rx[1]);
                sbi_puts(")\n");
            }
        }
        Err(crate::spi::SpiError::Timeout) => {
            sbi_puts("[SPI-Demo] TIMEOUT — Bridge nicht verbunden oder Gazebo antwortet nicht\n");
        }
        Err(_) => {
            sbi_puts("[SPI-Demo] Fehler bei SPI-Transfer\n");
        }
    }
    spi.cs_deassert();

    sbi_puts("\n");

    // ── Datenbyte lesen (Kommando 0x03, Adresse 0x001000) ─────────────────
    sbi_puts("[SPI-Demo] Read-Data @ 0x001000...\n");

    let tx2 = [0x03, 0x00, 0x10, 0x00, 0x00]; // cmd + 3-Byte-Adresse + 1 Dummy
    let mut rx2 = [0u8; 5];

    spi.cs_assert();
    match spi.transfer(&tx2, &mut rx2) {
        Ok(()) => {
            sbi_puts("[SPI-Demo] RX: ");
            put_hex_bytes(&rx2);
            sbi_puts("\n");
            sbi_puts("[SPI-Demo] Datenbyte @ 0x1000 = 0x");
            put_hex_byte(rx2[4]);
            sbi_puts("\n");
        }
        Err(crate::spi::SpiError::Timeout) => {
            sbi_puts("[SPI-Demo] TIMEOUT\n");
        }
        Err(_) => {
            sbi_puts("[SPI-Demo] Fehler\n");
        }
    }
    spi.cs_deassert();
}

fn put_hex_bytes(bytes: &[u8]) {
    for (i, &b) in bytes.iter().enumerate() {
        put_hex_byte(b);
        if i + 1 < bytes.len() {
            sbi_putchar(b' ');
        }
    }
}

fn put_hex_byte(b: u8) {
    const H: &[u8; 16] = b"0123456789ABCDEF";
    sbi_putchar(H[(b >> 4) as usize]);
    sbi_putchar(H[(b & 0xF) as usize]);
}
