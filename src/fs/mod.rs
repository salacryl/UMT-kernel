//! UMTF — minimales Flat-Filesystem im RAM
//!
//! Das Image wird vor dem Kernel-Start an [`BASE_ADDR`] geladen:
//! - QEMU:        `-device loader,file=umt-fs.img,addr=0x82000000,force-raw=on`
//! - VisionFive2: `fatload mmc 1:1 0x82000000 umt-fs.img` im boot.scr
//!
//! # Imageformat
//!
//! ```text
//! Offset  Größe  Inhalt
//! 0x00    4      Magic  0x46544D55 ("UMTF", little-endian)
//! 0x04    4      Anzahl Dateien (u32 LE)
//! 0x08    n×32   FileEntry-Array
//!                  +0x00  24 Bytes  Dateiname (null-terminiertes ASCII)
//!                  +0x18   4 Bytes  Offset in die Datensektion (u32 LE)
//!                  +0x1C   4 Bytes  Dateigröße in Bytes (u32 LE)
//! 0x08+n×32  …   Datensektion (Dateiinhalte hintereinander)
//! ```
//!
//! Images erstellen: `python3 tools/mkfs-umt.py umt-fs.img datei1 datei2 ...`

/// Ladeadresse des FS-Images im physikalischen RAM
pub const BASE_ADDR: usize = 0x8200_0000;

const MAGIC: u32 = 0x46544D55; // "UMTF"
const HEADER_SIZE: usize = 8;
const ENTRY_SIZE: usize = 32;
const NAME_SIZE: usize = 24;

// ─── Filesystem-Handle ────────────────────────────────────────────────────

/// Gemountetes Filesystem (zeigt in physikalischen RAM).
pub struct Fs {
    base: usize,   // Startadresse des Images
    count: usize,  // Anzahl Dateien
}

impl Fs {
    /// Versucht, ein UMTF-Image an [`BASE_ADDR`] zu mounten.
    /// Gibt `None` zurück wenn kein gültiges Image vorhanden.
    pub fn mount() -> Option<Self> {
        Self::mount_at(BASE_ADDR)
    }

    /// Wie [`mount`], aber mit expliziter Adresse (nützlich für Tests).
    pub fn mount_at(addr: usize) -> Option<Self> {
        let magic = unsafe { (addr as *const u32).read() };
        if magic != MAGIC {
            return None;
        }
        let count = unsafe { (addr as *const u32).add(1).read() } as usize;
        Some(Fs { base: addr, count })
    }

    /// Anzahl der Dateien im Filesystem.
    pub fn file_count(&self) -> usize {
        self.count
    }

    /// Datei nach Name suchen und Inhalt zurückgeben.
    ///
    /// Gibt `None` zurück wenn nicht gefunden.
    /// Das zurückgegebene Slice zeigt direkt in das geladene Image (`'static`).
    pub fn open(&self, name: &str) -> Option<&'static [u8]> {
        #[cfg(feature = "metrics")]
        crate::metrics::inc(crate::metrics::Counter::FsReads);
        let name_b = name.as_bytes();
        let data_start = self.base + HEADER_SIZE + self.count * ENTRY_SIZE;

        for i in 0..self.count {
            let ebase = self.base + HEADER_SIZE + i * ENTRY_SIZE;

            // Name aus Entry lesen und vergleichen
            let stored = unsafe {
                core::slice::from_raw_parts(ebase as *const u8, NAME_SIZE)
            };
            let end = stored.iter().position(|&b| b == 0).unwrap_or(NAME_SIZE);
            if &stored[..end] != name_b {
                continue;
            }

            // Offset und Größe lesen (beide 4-Byte-aligned, s. Format)
            let offs = unsafe { ((ebase + NAME_SIZE) as *const u32).read() } as usize;
            let size = unsafe { ((ebase + NAME_SIZE + 4) as *const u32).read() } as usize;

            return Some(unsafe {
                core::slice::from_raw_parts((data_start + offs) as *const u8, size)
            });
        }
        None
    }

    /// Alle Dateien im Filesystem aufzählen.
    /// Ruft `cb(name, size_bytes)` für jede Datei auf.
    pub fn list(&self, mut cb: impl FnMut(&str, usize)) {
        for i in 0..self.count {
            let ebase = self.base + HEADER_SIZE + i * ENTRY_SIZE;
            let stored = unsafe {
                core::slice::from_raw_parts(ebase as *const u8, NAME_SIZE)
            };
            let end = stored.iter().position(|&b| b == 0).unwrap_or(NAME_SIZE);
            let size = unsafe { ((ebase + NAME_SIZE + 4) as *const u32).read() } as usize;
            if let Ok(name) = core::str::from_utf8(&stored[..end]) {
                cb(name, size);
            }
        }
    }
}
