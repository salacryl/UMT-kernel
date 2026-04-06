//! Speichererkennung: DTB-basierte RAM-Größe + physischer Bank-Probe.

// ─── FDT-Konstanten ───────────────────────────────────────────────────────

const FDT_MAGIC:      u32 = 0xD00D_FEED;
const FDT_BEGIN_NODE: u32 = 1;
const FDT_END_NODE:   u32 = 2;
const FDT_PROP:       u32 = 3;
const FDT_NOP:        u32 = 4;
const FDT_END:        u32 = 9;

// ─── Hilfsfunktionen ──────────────────────────────────────────────────────

/// Big-Endian u32 aus physikalischer Adresse lesen (FDT ist immer BE).
#[inline(always)]
fn rbe32(addr: usize) -> u32 {
    u32::from_be(unsafe { (addr as *const u32).read_volatile() })
}

/// Länge eines null-terminierten Byte-Strings (ohne Null-Byte).
fn cstr_len(addr: usize) -> usize {
    let mut n = 0usize;
    loop {
        if unsafe { ((addr + n) as *const u8).read_volatile() } == 0 { return n; }
        n += 1;
    }
}

/// True wenn der C-String an `addr` mit `prefix` beginnt.
fn cstr_starts_with(addr: usize, prefix: &[u8]) -> bool {
    for (i, &b) in prefix.iter().enumerate() {
        if unsafe { ((addr + i) as *const u8).read_volatile() } != b { return false; }
    }
    true
}

/// True wenn der C-String an `addr` exakt `s` ist.
fn cstr_eq(addr: usize, s: &[u8]) -> bool {
    for (i, &b) in s.iter().enumerate() {
        if unsafe { ((addr + i) as *const u8).read_volatile() } != b { return false; }
    }
    unsafe { ((addr + s.len()) as *const u8).read_volatile() == 0 }
}

// ─── Öffentliche Typen ────────────────────────────────────────────────────

/// Erste RAM-Region aus dem FDT.
pub struct MemInfo {
    pub base: usize,
    pub size: usize,
}

/// Fehlerursache bei der DTB-Auswertung (für Diagnose).
pub enum DtbError {
    /// dtb_pa == 0
    NoDtb,
    /// FDT-Magic stimmt nicht, echte Magic als Diagnosewert
    BadMagic(u32),
    /// DTB lesbar, aber kein /memory-Knoten gefunden
    NoMemoryNode,
}

// ─── DTB-Parser ───────────────────────────────────────────────────────────

/// Parst den FDT an `dtb_pa` und gibt die erste RAM-Region zurück.
///
/// Robuste Variante:
/// - Keine Tiefenbeschränkung (memory-Knoten auf beliebiger Ebene)
/// - Unterstützt 1-Zellen-reg (8 Bytes) und 2-Zellen-reg (16 Bytes)
/// - Gibt genauen `DtbError` bei Misserfolg zurück
pub fn dtb_memory_detail(dtb_pa: usize) -> Result<MemInfo, DtbError> {
    if dtb_pa == 0 {
        return Err(DtbError::NoDtb);
    }

    let magic = rbe32(dtb_pa);
    if magic != FDT_MAGIC {
        return Err(DtbError::BadMagic(magic));
    }

    let off_struct  = rbe32(dtb_pa +  8) as usize;
    let off_strings = rbe32(dtb_pa + 12) as usize;
    let strings     = dtb_pa + off_strings;

    let mut pos       = dtb_pa + off_struct;
    let mut in_memory = false;

    loop {
        let token = rbe32(pos);
        pos += 4;

        match token {
            FDT_BEGIN_NODE => {
                let name = pos;
                let len  = cstr_len(name);
                // Kein depth-Check: memory-Knoten auf beliebiger Ebene akzeptiert.
                // "memory@XXXXXXXX" ist eindeutig genug.
                in_memory = cstr_starts_with(name, b"memory");
                pos += (len + 1 + 3) & !3;
            }
            FDT_END_NODE => {
                in_memory = false;
            }
            FDT_PROP => {
                let data_len = rbe32(pos)     as usize;
                let name_off = rbe32(pos + 4) as usize;
                pos += 8;
                let data = pos;
                pos += (data_len + 3) & !3;

                if in_memory && cstr_eq(strings + name_off, b"reg") {
                    if data_len >= 16 {
                        // 2-Zellen-Adressierung (Standard 64-Bit RISC-V)
                        let base_hi = rbe32(data)      as usize;
                        let base_lo = rbe32(data +  4) as usize;
                        let size_hi = rbe32(data +  8) as usize;
                        let size_lo = rbe32(data + 12) as usize;
                        let base = (base_hi << 32) | base_lo;
                        let size = (size_hi << 32) | size_lo;
                        if size > 0 { return Ok(MemInfo { base, size }); }
                    } else if data_len >= 8 {
                        // 1-Zellen-Adressierung (ältere / vereinfachte DTBs)
                        let base = rbe32(data)     as usize;
                        let size = rbe32(data + 4) as usize;
                        if size > 0 { return Ok(MemInfo { base, size }); }
                    }
                }
            }
            FDT_NOP => {}
            _ => break, // FDT_END oder unbekannt
        }
    }

    Err(DtbError::NoMemoryNode)
}

/// Kurzform: gibt `Some(MemInfo)` oder `None`.
pub fn dtb_memory(dtb_pa: usize) -> Option<MemInfo> {
    dtb_memory_detail(dtb_pa).ok()
}

// ─── Bank-Probe ───────────────────────────────────────────────────────────

/// Startadresse für den Bank-Probe.
/// Hart-0-Stack: 0x80400000, Hart-1-Stack: 0x80410000 → Puffer → 0x80420000.
pub const PROBE_START: usize = 0x8042_0000;

/// Schreibt/liest ein Testmuster in jede 4-KB-Page von `[start, end)`.
///
/// Nicht-destruktiv: Originalwert wird gesichert und wiederhergestellt.
/// Stoppt beim ersten Access-Fault (Bus-Error = RAM-Ende).
/// Gibt `(good_pages, bad_pages)` zurück.
#[cfg(feature = "fault-recovery")]
pub fn probe_pages(start: usize, end: usize) -> (usize, usize) {
    use crate::fault;

    const PATTERN: u64 = 0xAA55_55AA_DEAD_BEEF;

    let mut good = 0usize;
    let mut bad  = 0usize;
    let mut addr = (start + 0xFFF) & !0xFFF;

    while addr + 8 <= end {
        fault::clear();

        let orig = unsafe { core::ptr::read_volatile(addr as *const u64) };
        if fault::has_fault() { fault::clear(); break; }

        unsafe { core::ptr::write_volatile(addr as *mut u64, PATTERN); }
        if fault::has_fault() { fault::clear(); break; }

        let got = unsafe { core::ptr::read_volatile(addr as *const u64) };
        if fault::has_fault() { fault::clear(); break; }

        unsafe { core::ptr::write_volatile(addr as *mut u64, orig); }

        if got == PATTERN { good += 1; } else { bad += 1; }

        addr += 4096;
    }

    fault::clear();
    (good, bad)
}
