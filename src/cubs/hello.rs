//! Hello-Cub — Beispiel-Cub der das Filesystem demonstriert
//!
//! Läuft einmalig beim ersten Tick:
//! 1. Prüft ob ein Filesystem gemountet ist
//! 2. Listet alle Dateien auf
//! 3. Liest und gibt `hello.txt` und `config.txt` aus
//!
//! Danach meldet er sich idle (gibt `false` zurück).

/// Aktuell aktive Tick-Funktion — nach erstem Aufruf auf `noop` umgestellt.
static mut TICK_FN: fn() -> bool = init;

fn tick() -> bool {
    // read_volatile erzwingt echten ld-Befehl — LLVM kann den Fn-Ptr
    // nicht analysieren und generiert echtes jalr statt amoor.w
    let f = unsafe { core::ptr::read_volatile(&raw const TICK_FN) };
    f()
}

fn noop() -> bool {
    false
}

fn init() -> bool {
    // Einmalig: Funktion auf noop umstellen, dann Arbeit erledigen
    unsafe { TICK_FN = noop; }

    crate::sbi_puts("[hello-cub] gestartet\n");

    // Filesystem prüfen
    let fs = match crate::get_fs() {
        Some(f) => f,
        None => {
            crate::sbi_puts("[hello-cub] kein Filesystem gemountet\n");
            return true;
        }
    };

    // Dateien auflisten
    crate::sbi_puts("[hello-cub] Dateien im Filesystem:\n");
    fs.list(|name, size| {
        crate::sbi_puts("  • ");
        crate::sbi_puts(name);
        crate::sbi_puts(" (");
        print_dec(size);
        crate::sbi_puts(" Bytes)\n");
    });
    crate::sbi_puts("\n");

    // hello.txt lesen und ausgeben
    print_file(fs, "hello.txt");

    // config.txt lesen und ausgeben
    print_file(fs, "config.txt");

    true // hatte Arbeit in diesem Tick
}

fn print_file(fs: &crate::fs::Fs, name: &str) {
    match fs.open(name) {
        None => {
            crate::sbi_puts("[hello-cub] ");
            crate::sbi_puts(name);
            crate::sbi_puts(" nicht gefunden\n");
        }
        Some(data) => {
            crate::sbi_puts("── ");
            crate::sbi_puts(name);
            crate::sbi_puts(" ──\n");
            for &b in data {
                crate::sbi_putchar(b);
            }
            if data.last() != Some(&b'\n') {
                crate::sbi_puts("\n");
            }
        }
    }
}

fn print_dec(mut n: usize) {
    if n == 0 {
        crate::sbi_putchar(b'0');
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
        crate::sbi_putchar(d);
    }
}

pub static HELLO_CUB: crate::cub::Cub = crate::cub::Cub::new("hello", tick);
