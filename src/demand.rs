//! Time-of-day demand: a 24-hour profile of the generated demand and the
//! simulation clock that reads it.
//!
//! A [`DemandProfile`] holds one factor per hour of the day, relative to a
//! reference hour (1.0). The factor at a clock time interpolates linearly
//! between the middles of the hours (the curve wraps at midnight). The
//! simulation multiplies its flow rates by `demand_scale x profile(clock)`
//! (see `Simulation::set_demand_profile` and `Simulation::set_clock`).

/// Seconds in one day.
pub const DAY: f64 = 86_400.0;

/// Hourly factors of the generated demand (index 0 = 00:00-01:00).
#[derive(Debug, Clone, PartialEq)]
pub struct DemandProfile {
    pub hourly: [f64; 24],
}

/// Two-way vehicle volumes of all crossings into Manhattan by hour, fall 2005
/// counts: NYC DOT, "Manhattan River Crossings 2005", table "Total Manhattan
/// Crossings, 2005 Average Hourly Traffic Volumes" (24-hour total 1,884,733).
/// [V] The table does not say whether the days are weekdays only.
pub const MANHATTAN_CROSSINGS_2005: [f64; 24] = [
    42_275.0, 27_941.0, 21_169.0, 19_647.0, 26_598.0, 51_339.0, 93_146.0, 110_998.0, 108_151.0, 95_384.0, 85_216.0, 82_874.0, 82_599.0,
    86_580.0, 98_126.0, 109_141.0, 114_336.0, 116_381.0, 109_930.0, 99_562.0, 87_839.0, 80_108.0, 73_718.0, 61_675.0,
];

impl DemandProfile {
    /// A profile from hourly volumes (any unit), relative to the hour
    /// `reference_hour` (that hour gets 1.0).
    pub fn from_volumes(volumes: [f64; 24], reference_hour: usize) -> Self {
        assert!(reference_hour < 24, "reference hour must be 0-23");
        assert!(volumes.iter().all(|v| v.is_finite() && *v >= 0.0), "volumes must be finite and >= 0");
        let r = volumes[reference_hour];
        assert!(r > 0.0, "the reference hour must have a volume above 0");
        DemandProfile { hourly: volumes.map(|v| v / r) }
    }

    /// The Manhattan crossings profile (fall 2005), relative to 12:00-13:00:
    /// the scenarios' scale 1.0 is a weekday midday. Night 0.24, morning peak
    /// (07:00-08:00) 1.34, evening peak (17:00-18:00) 1.41. The same shape is
    /// used for the people on foot [D] (no hourly pedestrian count was used).
    pub fn manhattan() -> Self {
        Self::from_volumes(MANHATTAN_CROSSINGS_2005, 12)
    }

    /// Factor at `clock` seconds after midnight (any value: it wraps).
    pub fn factor_at(&self, clock: f64) -> f64 {
        // Hour h holds at its middle, h + 0.5.
        let x = clock.rem_euclid(DAY) / 3600.0 - 0.5;
        let i = x.floor();
        let u = x - i;
        let a = self.hourly[(i as i64).rem_euclid(24) as usize];
        let b = self.hourly[(i as i64 + 1).rem_euclid(24) as usize];
        a + (b - a) * u
    }

    /// Mean factor over the day.
    pub fn mean(&self) -> f64 {
        self.hourly.iter().sum::<f64>() / 24.0
    }
}

/// Format seconds after midnight as "HH:MM".
pub fn clock_text(clock: f64) -> String {
    let m = (clock.rem_euclid(DAY) / 60.0).floor() as u64;
    format!("{:02}:{:02}", m / 60, m % 60)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn manhattan_profile_values() {
        let p = DemandProfile::manhattan();
        assert_eq!(p.hourly[12], 1.0);
        assert!((p.factor_at(12.5 * 3600.0) - 1.0).abs() < 1e-12);
        assert!((p.hourly[17] - 116_381.0 / 82_599.0).abs() < 1e-12);
        assert!((p.hourly[3] - 0.2379).abs() < 1e-3);
        // Interpolation between hour middles, and the wrap at midnight.
        let mid = (p.hourly[23] + p.hourly[0]) / 2.0;
        assert!((p.factor_at(0.0) - mid).abs() < 1e-12);
        assert!((p.factor_at(DAY) - mid).abs() < 1e-12);
        assert!((p.factor_at(-DAY) - mid).abs() < 1e-12);
        let q = p.factor_at(8.0 * 3600.0);
        assert!((q - (p.hourly[7] + p.hourly[8]) / 2.0).abs() < 1e-12);
        // The daily volume implied by the profile matches the total.
        let total: f64 = MANHATTAN_CROSSINGS_2005.iter().sum();
        assert_eq!(total, 1_884_733.0);
        assert!((p.mean() * 24.0 * 82_599.0 - total).abs() < 1e-6);
    }

    #[test]
    fn clock_text_wraps() {
        assert_eq!(clock_text(0.0), "00:00");
        assert_eq!(clock_text(7.0 * 3600.0 + 59.0 * 60.0 + 59.0), "07:59");
        assert_eq!(clock_text(DAY + 3600.0), "01:00");
    }
}
