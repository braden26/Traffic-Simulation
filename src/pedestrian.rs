//! Pedestrians: anticipatory time-to-collision interaction (Karamouzas,
//! Skinner & Guy, PRL 2014) along the walk graph, with a density-dependent
//! desired speed (Weidmann / Kladek fundamental diagram).
//!
//! See baseline Section 5 and pass 2 Section 3. The crossing logic (who may
//! step onto a crossing) lives in `sim.rs` because it needs vehicle state.

use crate::geom::Vec2;
use crate::network::{CrossingId, WalkEdgeId, WalkNodeId};
use crate::params::PedestrianParams;
use serde::{Deserialize, Serialize};

pub type PedId = usize;

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum PedState {
    Walking,
    /// At the kerb, waiting for permission to use the crossing.
    Waiting {
        crossing: CrossingId,
        since: f64,
    },
    /// On a crossing (committed).
    Crossing {
        crossing: CrossingId,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Ped {
    pub id: PedId,
    /// Unique key for the whole run (ids are reused, keys are not).
    pub key: u64,
    pub alive: bool,
    pub pos: Vec2,
    pub vel: Vec2,
    pub radius: f64,
    pub v_pref: f64,
    pub path: Vec<WalkEdgeId>,
    /// Start node of each path edge (gives the walking direction).
    pub path_from: Vec<WalkNodeId>,
    pub edge_idx: usize,
    pub state: PedState,
    /// Committed to the crossing of the next edge (not yet on it).
    pub committed: Option<CrossingId>,
    /// Time of the last crossing commit (s).
    pub commit_time: f64,
    pub dest: WalkNodeId,
    pub depart_time: f64,
    /// This pedestrian will cross on red when a gap exists (decided while waiting).
    pub violator: bool,
    /// Bus/tram stop to join on arrival.
    pub dest_stop: Option<usize>,
    /// On a crossing, and a vehicle on the next lane stops them now.
    pub held: bool,
    /// Time (s) that this pedestrian makes almost no way in a crowd.
    #[serde(default)]
    pub slow_time: f64,
    /// Stands still: at the kerb, or in the crowd that waits there.
    #[serde(default)]
    pub standing: bool,
    /// Direction (rad) that the body faces.
    #[serde(default)]
    pub facing: f64,
}

impl Ped {
    /// Turn towards the direction `to` (rad), by at most `most`.
    pub(crate) fn turn_to(&mut self, to: f64, most: f64) {
        use std::f64::consts::{PI, TAU};
        let by = (to - self.facing + PI).rem_euclid(TAU) - PI;
        self.facing = (self.facing + by.clamp(-most, most) + PI).rem_euclid(TAU) - PI;
    }
}

/// Speed factor from the Kladek form of the Weidmann fundamental diagram:
/// v / v0 = 1 - exp(-gamma (1/rho - 1/rho_max)). Returns a value in [0.05, 1].
pub fn weidmann_factor(density: f64, p: &PedestrianParams) -> f64 {
    if density <= 1e-6 {
        return 1.0;
    }
    if density >= p.jam_density {
        return 0.05;
    }
    let f = 1.0 - (-p.kladek_gamma * (1.0 / density - 1.0 / p.jam_density)).exp();
    f.clamp(0.05, 1.0)
}

/// Time to collision of two discs, or None if they do not collide on
/// their current velocities. Returns Some(0) when the discs already overlap.
pub fn time_to_collision(xi: Vec2, vi: Vec2, ri: f64, xj: Vec2, vj: Vec2, rj: f64) -> Option<f64> {
    let x = xi - xj;
    let v = vi - vj;
    let r = ri + rj;
    let c = x.dot(x) - r * r;
    if c < 0.0 {
        return Some(0.0);
    }
    let a = v.dot(v);
    let b = x.dot(v);
    if a < 1e-12 || b >= 0.0 {
        return None;
    }
    let disc = b * b - a * c;
    if disc <= 0.0 {
        return None;
    }
    let tau = (-b - disc.sqrt()) / a;
    if tau < 0.0 {
        None
    } else {
        Some(tau)
    }
}

/// Interaction force on agent i from agent j: F = -grad_x [k tau^-m exp(-tau/tau0)].
/// Analytic gradient (derivation in docs/ARCHITECTURE.md):
/// F = -k e^{-tau/tau0} / (|v|^2 tau^m) (m/tau + 1/tau0) (v - (|v|^2 x - (x.v) v) / sqrt(D)).
/// Overlapping discs get a linear contact push.
pub fn ttc_force(xi: Vec2, vi: Vec2, ri: f64, xj: Vec2, vj: Vec2, rj: f64, p: &PedestrianParams) -> Vec2 {
    let x = xi - xj;
    let v = vi - vj;
    let r = ri + rj;
    let dist = x.length();
    if dist < r {
        let n = if dist > 1e-9 { x * (1.0 / dist) } else { Vec2::new(1.0, 0.0) };
        return n * ((r - dist) * 50.0);
    }
    let a = v.dot(v);
    let b = x.dot(v);
    let c = x.dot(x) - r * r;
    if a < 1e-12 || b >= 0.0 {
        return Vec2::ZERO;
    }
    let disc = b * b - a * c;
    if disc <= 1e-12 {
        return Vec2::ZERO;
    }
    let sd = disc.sqrt();
    let tau = (-b - sd) / a;
    if tau.is_nan() || tau <= 1e-3 || tau > 4.0 * p.ttc_tau0 {
        return if (0.0..=1e-3).contains(&tau) { x.normalized() * 10.0 } else { Vec2::ZERO };
    }
    let m = p.ttc_power;
    let coef = -p.ttc_k * (-tau / p.ttc_tau0).exp() / (a * if m == 2.0 { tau * tau } else { tau.powf(m) }) * (m / tau + 1.0 / p.ttc_tau0);
    (v - (x * a - v * b) * (1.0 / sd)) * coef
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::params::Params;

    #[test]
    fn weidmann_curve_values() {
        let p = Params::default().pedestrian;
        assert!((weidmann_factor(0.0, &p) - 1.0).abs() < 1e-12);
        // At 1 p/m^2 the Kladek curve gives about 0.80 of free speed.
        let f1 = weidmann_factor(1.0, &p);
        assert!((f1 - 0.79).abs() < 0.03, "{f1}");
        // Monotone decreasing.
        assert!(weidmann_factor(2.0, &p) < f1);
        assert!(weidmann_factor(5.5, &p) <= 0.05 + 1e-12);
    }

    #[test]
    fn head_on_ttc_and_force_direction() {
        let p = Params::default().pedestrian;
        let xi = Vec2::new(4.0, 0.0);
        let xj = Vec2::new(0.0, 0.0);
        let vi = Vec2::new(-1.0, 0.0);
        let vj = Vec2::new(1.0, 0.0);
        let tau = time_to_collision(xi, vi, 0.2, xj, vj, 0.2).unwrap();
        assert!((tau - 1.8).abs() < 1e-9, "{tau}");
        let f = ttc_force(xi, vi, 0.2, xj, vj, 0.2, &p);
        assert!(f.x > 0.0, "force must push i away from j: {f:?}");
    }

    #[test]
    fn force_matches_numeric_gradient() {
        let p = Params::default().pedestrian;
        let xj = Vec2::new(0.0, 0.0);
        let vj = Vec2::new(0.8, 0.1);
        let xi = Vec2::new(3.0, 0.6);
        let vi = Vec2::new(-0.9, -0.05);
        let (ri, rj) = (0.22, 0.22);
        let energy = |x: Vec2| -> f64 {
            match time_to_collision(x, vi, ri, xj, vj, rj) {
                Some(t) if t > 0.0 => p.ttc_k / t.powf(p.ttc_power) * (-t / p.ttc_tau0).exp(),
                _ => 0.0,
            }
        };
        let h = 1e-6;
        let gx = (energy(xi + Vec2::new(h, 0.0)) - energy(xi - Vec2::new(h, 0.0))) / (2.0 * h);
        let gy = (energy(xi + Vec2::new(0.0, h)) - energy(xi - Vec2::new(0.0, h))) / (2.0 * h);
        let f = ttc_force(xi, vi, ri, xj, vj, rj, &p);
        assert!((f.x + gx).abs() < 1e-4 * (1.0 + gx.abs()), "fx {} vs {}", f.x, -gx);
        assert!((f.y + gy).abs() < 1e-4 * (1.0 + gy.abs()), "fy {} vs {}", f.y, -gy);
    }

    #[test]
    fn no_force_when_diverging() {
        let p = Params::default().pedestrian;
        let f = ttc_force(Vec2::new(2.0, 0.0), Vec2::new(1.0, 0.0), 0.2, Vec2::ZERO, Vec2::new(-1.0, 0.0), 0.2, &p);
        assert_eq!(f, Vec2::ZERO);
    }
}
