//! Eingebaute Cubs (Beispiele und System-Cubs)

pub mod hello;

#[cfg(all(feature = "gpio-spi", feature = "qemu-uart"))]
pub mod spi_demo;

#[cfg(feature = "flight")]
pub mod flight_cub;
