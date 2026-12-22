//! Kerb deliveries: delivery trucks that double-park in the kerb lane for
//! their delivery, and block it until they go on (research doc 06 Section
//! 2.6, Urban Freight Lab "Final 50 Feet", Seattle: delivery dwell median
//! about 10 min, 81 % within 30 min; about 40 % of commercial vehicles park
//! where they may not, mostly double-parked or in a travel lane, when no
//! loading space is free). The vehicles behind wait or change lanes around
//! the truck, as for an incident; the street is not closed for routes.
//!
//! `set_kerb_deliveries(share)`: the share of trucks that double-park once
//! on their route (the others are taken to find legal kerb space, which the
//! model does not hold). Only on links with two or more lanes for trucks
//! (on a one-lane street a double-parked truck would block every vehicle
//! for its whole stop) that have room for others behind and ahead of the
//! truck.
use super::blockers::ENTRY_ROOM;
use super::Simulation;
use crate::network::modes;
use crate::rng::SplitMix64;
use crate::vehicle::{Delivery, VehicleClass, VehicleId};

/// Delivery dwell: log-normal with median 10 min and 80th percentile 30 min
/// (sigma = ln 3 / 0.8416), cut at 60 min.
const DWELL_MEDIAN: f64 = 600.0;
const DWELL_SIGMA: f64 = 1.3054;
const DWELL_MAX: f64 = 3600.0;
/// Free lane (m) between the truck and the stop line.
const ROOM_AFTER: f64 = 20.0;
const DELIVERY_STREAM: u64 = 0x4B45_5242;

impl Simulation {
    /// Share (0-1) of trucks that double-park once for a delivery.
    pub fn set_kerb_deliveries(&mut self, share: f64) {
        self.kerb_share = share.clamp(0.0, 1.0);
    }

    pub fn kerb_deliveries(&self) -> f64 {
        self.kerb_share
    }

    /// Trucks double-parked for a delivery now: (vehicle id, lane, front
    /// position, seconds left).
    pub fn deliveries_now(&self) -> Vec<(VehicleId, usize, f64, f64)> {
        self.vehicles
            .iter()
            .filter(|v| v.alive)
            .filter_map(|v| v.delivery.as_ref().and_then(|d| d.until).map(|u| (v.id, v.lane, v.s, (u - self.time).max(0.0))))
            .collect()
    }

    /// Plan a delivery for a new vehicle `id` (trucks only, by share).
    pub(crate) fn plan_delivery(&mut self, id: VehicleId) {
        if self.kerb_share <= 0.0 {
            return;
        }
        let v = &self.vehicles[id];
        if v.class != VehicleClass::Truck || v.transit.is_some() {
            return;
        }
        let mut rng = SplitMix64::keyed(&[self.seed, DELIVERY_STREAM, v.agent_key]);
        if rng.unit() >= self.kerb_share {
            return;
        }
        // Where on a lane of length `len` the front stops: a bus or truck
        // that comes behind has room on the link (else it stands in the
        // junction and cannot change lanes), and a driver who turns at the
        // end of the street has room to come back into the kerb lane. [D]
        let truck = v.driver.length;
        let spots = |len: f64| ((0.3 * len).max(truck + ENTRY_ROOM), (0.7 * len).min(len - ROOM_AFTER));
        // Links of the route, not the first or the last, with room (none
        // for a route of one or two links).
        let inner = v.route.get(1..v.route.len().saturating_sub(1)).unwrap_or(&[]);
        let cands: Vec<usize> = inner
            .iter()
            .copied()
            .filter(|&l| {
                let lanes = &self.net.links[l].lanes;
                lanes.iter().filter(|&&q| self.net.lanes[q].allows(modes::TRUCK)).count() >= 2
                    && self.net.lanes[lanes[0]].allows(modes::TRUCK)
                    && {
                        let (from, to) = spots(self.net.lanes[lanes[0]].length);
                        from <= to
                    }
            })
            .collect();
        if cands.is_empty() {
            return;
        }
        let link = cands[(rng.unit() * cands.len() as f64) as usize % cands.len()];
        let len = self.net.lanes[self.net.links[link].lanes[0]].length;
        let (from, to) = spots(len);
        let s = rng.uniform(from, to);
        let z = rng.normal();
        let dwell = (DWELL_MEDIAN * (DWELL_SIGMA * z).exp()).min(DWELL_MAX);
        self.vehicles[id].delivery = Some(Delivery { link, s, dwell, until: None });
    }

    /// Stop point (front, m on `lane`) of a planned delivery, for path_accel.
    pub(crate) fn delivery_stop(&self, id: VehicleId, lane: usize) -> Option<f64> {
        let d = self.vehicles[id].delivery.as_ref()?;
        (d.until.is_none() && self.net.links[d.link].lanes[0] == lane).then_some(d.s)
    }

    /// Start and end deliveries (after the move).
    pub(crate) fn kerb_step(&mut self, dt: f64) {
        let now = self.time + dt;
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive {
                continue;
            }
            let Some(d) = v.delivery.clone() else { continue };
            match d.until {
                Some(until) => {
                    if now >= until {
                        // Done: the truck goes on.
                        let v = &mut self.vehicles[id];
                        v.delivery = None;
                        v.stuck_time = 0.0;
                    }
                }
                None => {
                    let on_link = self.net.lanes[v.lane].link == Some(d.link);
                    let kerb = self.net.links[d.link].lanes[0];
                    if !on_link {
                        // Gone past the link (a new route): no delivery.
                        if !v.route[v.route_idx..].contains(&d.link) {
                            self.vehicles[id].delivery = None;
                        }
                        continue;
                    }
                    if (v.lane != kerb && v.s > d.s - 15.0) || v.s > d.s + 2.0 {
                        // Not in the kerb lane 15 m before the point (it
                        // changes lanes towards it until then), or past the
                        // point: no stop.
                        self.vehicles[id].delivery = None;
                        continue;
                    }
                    if v.v < 0.3 && d.s - v.s < 2.5 && v.lc_from.is_none() {
                        let v = &mut self.vehicles[id];
                        v.delivery.as_mut().unwrap().until = Some(now + d.dwell);
                        v.v = 0.0;
                        self.stats.deliveries += 1;
                    }
                }
            }
        }
    }
}
