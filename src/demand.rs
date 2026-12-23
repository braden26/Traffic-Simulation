//! Time-of-day demand: a 24-hour profile of the generated demand and the
//! simulation clock that reads it.
//!
//! A [`DemandProfile`] holds one factor per hour of the day, relative to a
//! reference hour (1.0). The factor at a clock time interpolates linearly
//! between the middles of the hours (the curve wraps at midnight). The
//! simulation multiplies its flow rates by `demand_scale x profile(clock)`
//! (see `Simulation::set_demand_profile` and `Simulation::set_clock`).

use crate::vehicle::VehicleClass;

/// Seconds in one day.
pub const DAY: f64 = 86_400.0;

/// Hourly factors of the generated demand (index 0 = 00:00-01:00).
#[derive(Debug, Clone, PartialEq)]
pub struct DemandProfile {
    pub hourly: [f64; 24],
}

/// A charge to drive into the area (congestion charge) and how the number of
/// trips changes with it. The trips of taxis and for-hire cars do not
/// change: their passengers pay a small part, and the trips into the zone in
/// New York did not become fewer (+1.4 %, January to September 2025). [V]
#[derive(Debug, Clone, PartialEq)]
pub struct RoadCharge {
    /// Charge for a private car ($). Trucks pay in proportion to it.
    pub amount: f64,
    /// Charge that the flow rates, as given, already contain ($).
    pub included: f64,
    /// Share of private cars in the cars at the charge `included`; the other
    /// cars are taxis and for-hire cars.
    pub private_share: f64,
    /// Fewer private car trips per $: the number goes with `exp(-k x amount)`.
    pub private_per_dollar: f64,
    /// The same for trucks, per $ of the private car charge.
    pub truck_per_dollar: f64,
}

impl RoadCharge {
    /// The charge for Manhattan south of 60th Street, $9 from January 2025,
    /// with the results of its first ten months (MTA, "Congestion Relief Zone
    /// Tolling: First Evaluation Report", tables 2-1 to 2-3) [V]: 11 % fewer
    /// entries; private cars 65.7 % of them before and 59.8 % after, thus
    /// 19 % fewer; trucks 2 % fewer. In the zone, private cars are 56.6 % and
    /// taxis and for-hire cars 36.3 % of the entries with the charge.
    /// The exponential form for other amounts is a design choice [D].
    pub fn new_york_2025() -> Self {
        let private_left: f64 = 0.89 * 59.8 / 65.7;
        RoadCharge {
            amount: 9.0,
            included: 9.0,
            private_share: 56.6 / (56.6 + 36.3),
            private_per_dollar: -private_left.ln() / 9.0,
            truck_per_dollar: -(0.98f64.ln()) / 9.0,
        }
    }

    /// Factor on the number of trips of `class` against the rates as given.
    pub fn factor(&self, class: VehicleClass) -> f64 {
        let more = self.amount - self.included;
        match class {
            VehicleClass::Car => 1.0 + self.private_share * ((-self.private_per_dollar * more).exp() - 1.0),
            VehicleClass::Truck => (-self.truck_per_dollar * more).exp(),
            _ => 1.0,
        }
    }
}

/// Vehicles into plus out of the Manhattan central business district (south
/// of 60th Street) by hour, one fall weekday of 2024: NYMTC, "Hub Bound
/// Travel" 2024 (24-hour totals: 618,970 in, 607,345 out). [V]
/// (Research pass 11; it replaces the 2005 counts of all Manhattan crossings.)
pub const MANHATTAN_CBD_2024: [f64; 24] = [
    30_633.0, 18_367.0, 12_423.0, 11_711.0, 18_350.0, 37_317.0, 57_801.0, 65_438.0, 64_762.0, 60_663.0, 57_925.0, 57_180.0, 57_946.0,
    60_310.0, 64_427.0, 69_468.0, 68_030.0, 66_667.0, 66_128.0, 64_575.0, 59_705.0, 57_378.0, 54_958.0, 44_153.0,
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

    /// The Manhattan profile (CBD cordon, 2024), relative to 12:00-13:00: the
    /// scenarios' scale 1.0 is a weekday midday. Night (03:00) 0.20, morning
    /// (08:00-09:00) 1.12, afternoon peak (15:00-16:00) 1.20. The same shape is
    /// used for the people on foot [D] (no hourly pedestrian count was used).
    pub fn manhattan() -> Self {
        Self::from_volumes(MANHATTAN_CBD_2024, 12)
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
        assert!((p.hourly[17] - 66_667.0 / 57_946.0).abs() < 1e-12);
        assert!((p.hourly[3] - 0.2021).abs() < 1e-3);
        // Interpolation between hour middles, and the wrap at midnight.
        let mid = (p.hourly[23] + p.hourly[0]) / 2.0;
        assert!((p.factor_at(0.0) - mid).abs() < 1e-12);
        assert!((p.factor_at(DAY) - mid).abs() < 1e-12);
        assert!((p.factor_at(-DAY) - mid).abs() < 1e-12);
        let q = p.factor_at(8.0 * 3600.0);
        assert!((q - (p.hourly[7] + p.hourly[8]) / 2.0).abs() < 1e-12);
        // The daily volume implied by the profile matches the total.
        let total: f64 = MANHATTAN_CBD_2024.iter().sum();
        assert_eq!(total, 1_226_315.0);
        assert!((p.mean() * 24.0 * 57_946.0 - total).abs() < 1e-6);
    }

    #[test]
    fn clock_text_wraps() {
        assert_eq!(clock_text(0.0), "00:00");
        assert_eq!(clock_text(7.0 * 3600.0 + 59.0 * 60.0 + 59.0), "07:59");
        assert_eq!(clock_text(DAY + 3600.0), "01:00");
    }
}
