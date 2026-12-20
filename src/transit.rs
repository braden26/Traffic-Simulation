//! Bus and tram lines, stops, and the dwell-time process.
//!
//! Dwell model (baseline Section 7.1, TCQSM 4th ed. research, TCRP RRD 116):
//! dwell = door open/close + passenger exchange, where boarding and alighting
//! run as flows through their doors. Passengers who arrive during the dwell
//! also board. Because of this, bus bunching emerges by itself.

use crate::network::{LaneId, LinkId};
use crate::params::TransitParams;
use crate::vehicle::VehicleClass;
use serde::{Deserialize, Serialize};

pub type StopId = usize;
pub type LineId = usize;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Fare {
    SmartCard,
    Cash,
    /// Prepaid / free / proof-of-payment.
    Free,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Stop {
    pub id: StopId,
    pub name: String,
    /// Link lane where the vehicle stops.
    pub lane: LaneId,
    /// Stop position of the vehicle front (m along the lane).
    pub pos: f64,
    /// Bus bay: the vehicle leaves the travel lane during the dwell.
    pub bay: bool,
    /// Waiting passengers per line.
    pub waiting: Vec<(LineId, u32)>,
    /// Passenger arrival rate per line (passengers per second).
    pub arrival_rate: Vec<(LineId, f64)>,
}

impl Stop {
    pub fn waiting_for(&self, line: LineId) -> u32 {
        self.waiting.iter().find(|w| w.0 == line).map_or(0, |w| w.1)
    }
    pub fn add_waiting(&mut self, line: LineId, n: u32) {
        if let Some(w) = self.waiting.iter_mut().find(|w| w.0 == line) {
            w.1 += n;
        } else {
            self.waiting.push((line, n));
        }
    }
    pub fn take_one(&mut self, line: LineId) -> bool {
        if let Some(w) = self.waiting.iter_mut().find(|w| w.0 == line) {
            if w.1 > 0 {
                w.1 -= 1;
                return true;
            }
        }
        false
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Line {
    pub id: LineId,
    pub name: String,
    pub class: VehicleClass,
    pub route: Vec<LinkId>,
    pub stops: Vec<StopId>,
    pub fare: Fare,
    /// Door streams used for boarding and for alighting.
    pub board_streams: u32,
    pub alight_streams: u32,
    pub capacity: u32,
    pub seats: u32,
    /// Share of the load that alights at each intermediate stop.
    pub alight_share: f64,
    /// Request transit signal priority.
    pub signal_priority: bool,
}

/// Boarding time per passenger per stream, including the crowding penalty.
pub fn board_time(line: &Line, load: u32, p: &TransitParams) -> f64 {
    let base = match line.fare {
        Fare::SmartCard => p.board_smart_card,
        Fare::Cash => p.board_cash,
        Fare::Free => p.board_free,
    };
    if load as f64 > p.crowding_threshold * line.seats as f64 {
        base + p.crowding_penalty
    } else {
        base
    }
}

/// Closed-form dwell estimate for a fixed number of boarders and alighters
/// (no arrivals during the dwell). Used for tests and for the meso layer.
pub fn dwell_estimate(line: &Line, boarders: u32, alighters: u32, load_before: u32, p: &TransitParams) -> f64 {
    let load_after = load_before - alighters.min(load_before) + boarders;
    let tb = board_time(line, load_after.max(load_before), p);
    let t_board = boarders as f64 * tb / line.board_streams.max(1) as f64;
    let t_alight = alighters as f64 * p.alight / line.alight_streams.max(1) as f64;
    p.door_open_close + t_board.max(t_alight)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Params;

    fn line() -> Line {
        Line {
            id: 0,
            name: "1".into(),
            class: VehicleClass::Bus,
            route: vec![],
            stops: vec![],
            fare: Fare::SmartCard,
            board_streams: 1,
            alight_streams: 1,
            capacity: 80,
            seats: 30,
            alight_share: 0.2,
            signal_priority: false,
        }
    }

    #[test]
    fn dwell_formula() {
        let p = Params::default().transit;
        // 10 boarders at 2.75 s, 4 alighters at 1.0 s through another door: 3.5 + 27.5 = 31 s.
        let d = dwell_estimate(&line(), 10, 4, 20, &p);
        assert!((d - 31.0).abs() < 1e-9, "{d}");
        // Crowded (load 50 > 1.4 x 30 = 42): +0.5 s per boarder.
        let d = dwell_estimate(&line(), 10, 0, 45, &p);
        assert!((d - (3.5 + 10.0 * 3.25)).abs() < 1e-9, "{d}");
    }
}
