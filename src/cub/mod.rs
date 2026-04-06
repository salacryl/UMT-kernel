//! Cub — kooperative Ausführungseinheit
//!
//! Cubs sind der Ersatz für Prozesse/Threads in UMT.
//! Sie werden nicht präemptiv unterbrochen, sondern kooperativ
//! aus dem Main-Loop aufgerufen.
//!
//! # Scheduling-Modell
//!
//! ```text
//! Main-Loop:
//!   loop {
//!       für jeden Cub: tick()
//!       wenn kein Cub aktiv war → wfi
//!   }
//! ```
//!
//! Jeder Cub entscheidet selbst, ob er gerade Arbeit hat (`true`)
//! oder idle ist (`false`). Idle-Cubs werden trotzdem aufgerufen —
//! sie kehren nur schnell zurück.
//!
//! # Eigener Lebenszyklus
//!
//! Ein Cub verwaltet seinen Zustand über eigene `static`-Variablen.
//! Kein externer Scheduler greift ein.

/// Kooperative Ausführungseinheit.
pub struct Cub {
    /// Anzeigename (für Diagnose/Logs)
    pub name: &'static str,
    /// Tick-Funktion.
    /// - `true`  → hatte Arbeit, Main-Loop soll nicht sofort `wfi` aufrufen
    /// - `false` → idle, nichts zu tun
    pub tick: fn() -> bool,
}

impl Cub {
    pub const fn new(name: &'static str, tick: fn() -> bool) -> Self {
        Cub { name, tick }
    }
}

/// Registry aller registrierten Cubs.
pub struct CubRegistry {
    cubs: &'static [&'static Cub],
}

impl CubRegistry {
    pub const fn new(cubs: &'static [&'static Cub]) -> Self {
        CubRegistry { cubs }
    }

    /// Einen Pass über alle Cubs ausführen.
    /// Gibt `true` zurück wenn mindestens ein Cub aktiv war.
    pub fn tick_all(&self) -> bool {
        let mut any_active = false;
        for cub in self.cubs {
            if (cub.tick)() {
                any_active = true;
            }
        }
        any_active
    }

    pub fn count(&self) -> usize {
        self.cubs.len()
    }
}
