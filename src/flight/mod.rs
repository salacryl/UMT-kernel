//! Flight-Computer Module
//!
//! Multi-Hart Architektur:
//!   Hart 0 — Zustandsmaschine + 400 kHz Main-Loop (tick() MUSS O(1) bleiben)
//!   Hart 2 — Sensor-Akquisition (IMU, Barometer) + CMD-Empfang von UART
//!   Hart 3 — PID Flight Controller + Frequenz-Watchdog
//!   Hart 4 — Aktuator-Output (Motor-RPM-Frames an Gazebo via UART)
//!
//! Einziger Kommunikationsweg: `shared::FLIGHT` (lock-free Atomics).

pub mod shared;
pub mod pid;
pub mod sensor_hart;
pub mod controller_hart;
pub mod actuator_hart;
