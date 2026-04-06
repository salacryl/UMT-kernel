//! Direkter NS16550A UART-Treiber (RX + TX ohne SBI)
//!
//! Wird nur mit Feature `qemu-uart` kompiliert, da sich QEMU und VisionFive2
//! in der Register-Breite unterscheiden:
//!
//! | Platform     | Base         | Reg-Stride |
//! |--------------|--------------|------------|
//! | QEMU virt    | 0x10000000   | 1 Byte     |
//! | VisionFive2  | 0x10000000   | 4 Byte     |
//!
//! Mit `qemu-uart` wird 1-Byte-Stride verwendet.
//! Ohne Feature (VF2): Register-Stride = 4 Byte (Standard NS16550A auf RISC-V SoCs).
//!
//! # Gazebo-Bridge Nutzung
//!
//! Dieser Treiber ermöglicht es dem Kernel, Antwort-Frames vom Host zu empfangen:
//! ```text
//! Kernel             UART (TCP)         Python-Bridge         Gazebo
//! ───────────────────────────────────────────────────────────────────
//! GazeboBridgeSpi::transfer():
//!   uart_putline("SPI:TX:AABBCC") ──→  filtert SPI:-Frames ──→  simuliert Sensor
//!   uart_readline() ←──────────────── schreibt "SPI:RX:DDEEFF" ←── gibt Antwort
//!   rx = [0xDD, 0xEE, 0xFF] ✓
//! ```

// ─── Konstanten ───────────────────────────────────────────────────────────────

const UART0_BASE: usize = 0x10000000;

/// Register-Stride in Bytes: QEMU=1, VF2=4
#[cfg(feature = "qemu-uart")]
const REG_STRIDE: usize = 1;
#[cfg(not(feature = "qemu-uart"))]
const REG_STRIDE: usize = 4;

// NS16550A Register-Offsets (×REG_STRIDE)
const RBR: usize = 0; // Receive Buffer Register (DLAB=0, read)
const THR: usize = 0; // Transmit Holding Register (DLAB=0, write)
const LSR: usize = 5; // Line Status Register

// LSR Bits
const LSR_DR:   u8 = 0x01; // Data Ready — empfangenes Byte verfügbar
const LSR_THRE: u8 = 0x20; // Transmit Holding Register Empty

// ─── Register-Zugriff ─────────────────────────────────────────────────────────

#[inline(always)]
unsafe fn reg(offset: usize) -> *mut u8 {
    (UART0_BASE + offset * REG_STRIDE) as *mut u8
}

#[inline(always)]
unsafe fn read_reg(offset: usize) -> u8 {
    core::ptr::read_volatile(reg(offset))
}

#[inline(always)]
unsafe fn write_reg(offset: usize, val: u8) {
    core::ptr::write_volatile(reg(offset), val);
}

// ─── Öffentliche API ──────────────────────────────────────────────────────────

/// Sendet ein Byte direkt über UART (blockierend bis TX-FIFO frei).
pub fn putc(c: u8) {
    unsafe {
        // Warten bis THR frei ist
        while read_reg(LSR) & LSR_THRE == 0 {
            core::hint::spin_loop();
        }
        write_reg(THR, c);
    }
}

/// Sendet einen String direkt über UART.
pub fn puts(s: &str) {
    for b in s.bytes() { putc(b); }
}

/// Sendet Hex-Byte (2 ASCII-Zeichen).
pub fn put_hex_byte(b: u8) {
    const H: &[u8; 16] = b"0123456789ABCDEF";
    putc(H[(b >> 4) as usize]);
    putc(H[(b & 0xF) as usize]);
}

/// Versucht ein Byte zu empfangen (nicht-blockierend).
/// Gibt `None` zurück wenn kein Byte bereit.
pub fn getc_nowait() -> Option<u8> {
    unsafe {
        if read_reg(LSR) & LSR_DR != 0 {
            Some(read_reg(RBR))
        } else {
            None
        }
    }
}

/// Liest den RISC-V `time` CSR (QEMU virt: 10 MHz Timer).
#[inline(always)]
fn rdtime() -> u64 {
    let t: u64;
    unsafe { core::arch::asm!("rdtime {}", out(reg) t, options(nomem, nostack)); }
    t
}

/// Empfängt ein Byte mit echtem Zeit-Timeout (basierend auf rdtime).
/// `timeout_ms`: Millisekunden. Zuverlässiger als Spin-Loop-Zählung auf QEMU.
pub fn getc_timeout_ms(timeout_ms: u64) -> Option<u8> {
    const TIMER_HZ: u64 = 10_000_000; // QEMU virt timer @ 10 MHz
    let deadline = rdtime() + (timeout_ms * TIMER_HZ / 1000);
    loop {
        if let Some(c) = getc_nowait() { return Some(c); }
        if rdtime() >= deadline { return None; }
        core::hint::spin_loop();
    }
}

/// Empfängt ein Byte mit Timeout (blockierend bis Byte kommt oder Timeout).
/// `timeout_loops`: maximale Anzahl Spin-Iterationen (~Millionen pro Sekunde auf RV64).
pub fn getc_timeout(timeout_loops: usize) -> Option<u8> {
    for _ in 0..timeout_loops {
        if let Some(c) = getc_nowait() {
            return Some(c);
        }
        core::hint::spin_loop();
    }
    None
}

/// Liest eine komplette Zeile (bis `\n`) in `buf`.
///
/// Gibt `Some(len)` zurück wenn `\n` empfangen, `None` bei Timeout.
/// `\r` wird ignoriert. Die Zeile wird **ohne** `\n` in `buf` gespeichert.
///
/// Timeout: `timeout_ms` Millisekunden pro Zeichen (rdtime-basiert).
pub fn readline(buf: &mut [u8], timeout_ms: u64) -> Option<usize> {
    let mut pos = 0;
    loop {
        let c = getc_timeout_ms(timeout_ms)?;
        match c {
            b'\n' => return Some(pos),
            b'\r' => {}  // Ignorieren
            _ => {
                if pos < buf.len() {
                    buf[pos] = c;
                    pos += 1;
                }
            }
        }
    }
}

/// Parst einen Hex-String (ASCII) in Bytes.
/// Gibt `Some(n)` = Anzahl geparster Bytes, `None` bei ungültigem Format.
pub fn parse_hex(hex: &[u8], out: &mut [u8]) -> Option<usize> {
    if hex.len() % 2 != 0 { return None; }
    let n = hex.len() / 2;
    if n > out.len() { return None; }
    for i in 0..n {
        let hi = hex_nibble(hex[i * 2])?;
        let lo = hex_nibble(hex[i * 2 + 1])?;
        out[i] = (hi << 4) | lo;
    }
    Some(n)
}

fn hex_nibble(c: u8) -> Option<u8> {
    match c {
        b'0'..=b'9' => Some(c - b'0'),
        b'a'..=b'f' => Some(c - b'a' + 10),
        b'A'..=b'F' => Some(c - b'A' + 10),
        _ => None,
    }
}
