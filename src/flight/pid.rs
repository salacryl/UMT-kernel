//! PID-Regler (no_std, kein Heap)
//!
//! Keine künstlichen Limits. Integral und Output unbegrenzt — die Physik
//! und Motor-Clamp [0, MAX_RPM] sind die einzigen Grenzen.
//!
//! Derivative-Filter (α=0.2) nur für `update()` — unterdrückt Quantisierungs-
//! rauschen diskreter Sensoren (z.B. Baro 1cm Auflösung).

/// Tiefpass-Koeffizient für Derivative-Filter.
/// α=0.2: Zeitkonstante ≈ 5 Samples.
const DERIV_ALPHA: f32 = 0.2;

pub struct Pid {
    pub kp: f32,
    pub ki: f32,
    pub kd: f32,
    integral:       f32,
    prev_error:     f32,
    filtered_deriv: f32,
}

impl Pid {
    pub const fn new(kp: f32, ki: f32, kd: f32) -> Self {
        Self { kp, ki, kd, integral: 0.0, prev_error: 0.0, filtered_deriv: 0.0 }
    }

    /// PID mit gefiltertem D-Term. Für Sensoren mit Quantisierungsrauschen (Baro, Yaw).
    #[inline]
    pub fn update(&mut self, error: f32, dt: f32) -> f32 {
        self.integral += error * dt;
        let raw_deriv = if dt > 0.0 { (error - self.prev_error) / dt } else { 0.0 };
        self.filtered_deriv = self.filtered_deriv * (1.0 - DERIV_ALPHA) + raw_deriv * DERIV_ALPHA;
        self.prev_error = error;
        self.kp * error + self.ki * self.integral + self.kd * self.filtered_deriv
    }

    /// PID mit direkt übergebener Ableitung (z.B. Gyro für Roll/Pitch).
    /// Kein Filter — Gyro liefert rauscharme Winkelrate direkt.
    #[inline]
    pub fn update_with_rate(&mut self, error: f32, rate: f32, dt: f32) -> f32 {
        self.integral += error * dt;
        self.prev_error = error;
        self.kp * error + self.ki * self.integral + self.kd * rate
    }

    pub fn reset(&mut self) {
        self.integral       = 0.0;
        self.prev_error     = 0.0;
        self.filtered_deriv = 0.0;
    }

    #[inline]
    pub fn warm_start(&mut self, error: f32) {
        self.prev_error = error;
        self.filtered_deriv = 0.0;
    }
}
