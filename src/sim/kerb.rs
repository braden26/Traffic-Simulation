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
use crate::network::LinkId;
use crate::rng::SplitMix64;
use crate::vehicle::{Delivery, VehicleClass, VehicleId};

/// Delivery dwell: log-normal with median 10 min and 80th percentile 30 min
/// (sigma = ln 3 / 0.8416), cut at 60 min.
const DWELL_MEDIAN: f64 = 600.0;
const DWELL_SIGMA: f64 = 1.3054;
const DWELL_MAX: f64 = 3600.0;
/// Free lane (m) between the truck and the stop line.
const ROOM_AFTER: f64 = 20.0;
/// Passenger stops: half are pick-ups, half are drop-offs (TLC trips of May
/// 2026: 4,630 and 4,370 per hour in Midtown). Dwell (median, sigma, cut):
/// pick-up 48 s, mean 78 s (TLC); drop-off 11 s, 90 % within 72 s (Seattle).
/// Sources: docs/research/13-midtown-delay-causes.md.
const PICK_UP: (f64, f64, f64) = (48.0, 0.95, 300.0);
const DROP_OFF: (f64, f64, f64) = (11.0, 1.47, 180.0);
const DELIVERY_STREAM: u64 = 0x4B45_5242;
const ADDRESS_STREAM: u64 = 0x4144_4452;
/// Share of the passenger stops at an address that are in a travel lane: no
/// count for Midtown (Seattle 7-26 %, but the Midtown kerb is full: 104 % in
/// Midtown East) [D].
const STOPS_IN_LANE: f64 = 0.6;

/// Distance (m) to the next point that a driver tries for a passenger stop.
const NEXT_SPOT: f64 = 10.0;

/// Where on a lane of length `len` the front of a vehicle of length `own`
/// stops (first and last point): a bus or truck that comes behind has room on
/// the link (else it stands in the junction and cannot change lanes), and a
/// driver who turns at the end of the street has room to come back into the
/// kerb lane. [D]
fn spots(len: f64, own: f64) -> (f64, f64) {
    ((0.3 * len).max(own + ENTRY_ROOM), (0.7 * len).min(len - ROOM_AFTER))
}

impl Simulation {
    /// Share (0-1) of trucks that double-park once for a delivery.
    pub fn set_kerb_deliveries(&mut self, share: f64) {
        self.kerb_share = share.clamp(0.0, 1.0);
    }

    pub fn kerb_deliveries(&self) -> f64 {
        self.kerb_share
    }

    /// Share (0-1) of cars that stop once in the kerb lane of their route to
    /// let passengers in or out (taxis and for-hire cars).
    pub fn set_passenger_stops(&mut self, share: f64) {
        self.passenger_share = share.clamp(0.0, 1.0);
    }

    /// The addresses of the passengers, as links with weights. The cars of
    /// `set_passenger_stops` then drive to an address on their way (a trip
    /// with two parts), and 60 % of them stop there in the lane; the others
    /// find free kerb space, which the model does not hold. With no address
    /// (the default) all of them stop somewhere on their direct way.
    pub fn set_addresses(&mut self, weights: &[(LinkId, f64)]) {
        let mut sum = 0.0;
        self.addresses = weights
            .iter()
            .filter(|w| w.1 > 0.0)
            .map(|&(l, w)| {
                sum += w;
                (l, sum)
            })
            .collect();
    }

    /// Address that the new trip `key` goes to on its way, if any.
    pub(crate) fn address_for(&self, class: VehicleClass, key: u64) -> Option<LinkId> {
        let &(_, sum) = self.addresses.last()?;
        let mut rng = SplitMix64::keyed(&[self.seed, ADDRESS_STREAM, key]);
        if class != VehicleClass::Car || rng.unit() >= self.passenger_share_now() {
            return None;
        }
        let at = rng.unit() * sum;
        self.addresses.get(self.addresses.partition_point(|a| a.1 <= at)).map(|a| a.0)
    }

    pub fn passenger_stops(&self) -> f64 {
        self.passenger_share
    }

    /// Cars that stand in the kerb lane for passengers now.
    pub fn passenger_stops_now(&self) -> usize {
        self.vehicles.iter().filter(|v| v.alive && v.class == VehicleClass::Car && v.delivering()).count()
    }

    /// Trucks double-parked for a delivery now: (vehicle id, lane, front
    /// position, seconds left).
    pub fn deliveries_now(&self) -> Vec<(VehicleId, usize, f64, f64)> {
        self.vehicles
            .iter()
            .filter(|v| v.alive && v.class == VehicleClass::Truck)
            .filter_map(|v| v.delivery.as_ref().and_then(|d| d.until).map(|u| (v.id, v.lane, v.s, (u - self.time).max(0.0))))
            .collect()
    }

    /// Plan a delivery for a new vehicle `id` (trucks only, by share).
    pub(crate) fn plan_delivery(&mut self, id: VehicleId, via: Option<LinkId>) {
        let v = &self.vehicles[id];
        let (share, min_lanes) = match v.class {
            VehicleClass::Truck => (self.kerb_share, 2),
            VehicleClass::Car => (self.passenger_share_now(), 1),
            _ => return,
        };
        if share <= 0.0 || v.transit.is_some() {
            return;
        }
        let mask = v.class.mask();
        let mut rng = SplitMix64::keyed(&[self.seed, DELIVERY_STREAM, v.agent_key]);
        // With addresses, the trip has its stop already (`address_for`), and
        // a part of the cars finds free kerb space there.
        let by_address = v.class == VehicleClass::Car && !self.addresses.is_empty();
        if rng.unit() >= if by_address { STOPS_IN_LANE } else { share } || (by_address && via.is_none()) {
            return;
        }
        let own = v.driver.length;
        // Links of the route, not the first or the last, with room (none
        // for a route of one or two links).
        let inner = v.route.get(1..v.route.len().saturating_sub(1)).unwrap_or(&[]);
        let cands: Vec<usize> = inner
            .iter()
            .copied()
            .filter(|&l| !by_address || via == Some(l))
            .filter(|&l| {
                let lanes = &self.net.links[l].lanes;
                lanes.iter().filter(|&&q| self.net.lanes[q].allows(mask) && self.net.lanes[q].is_full()).count() >= min_lanes
                    && self.net.lanes[self.net.kerb_lane(l)].allows(mask)
                    && {
                        let (from, to) = spots(self.net.lanes[self.net.kerb_lane(l)].length, own);
                        from <= to
                    }
            })
            .collect();
        if cands.is_empty() {
            return;
        }
        let link = cands[(rng.unit() * cands.len() as f64) as usize % cands.len()];
        let len = self.net.lanes[self.net.kerb_lane(link)].length;
        let (from, to) = spots(len, own);
        let s = rng.uniform(from, to);
        let z = rng.normal();
        let (median, sigma, max) = match self.vehicles[id].class {
            VehicleClass::Truck => (DWELL_MEDIAN, DWELL_SIGMA, DWELL_MAX),
            _ if rng.unit() < 0.5 => PICK_UP,
            _ => DROP_OFF,
        };
        let dwell = (median * (sigma * z).exp()).min(max);
        self.vehicles[id].delivery = Some(Delivery { link, s, dwell, until: None });
    }

    /// Stop point (front, m on `lane`) of a planned delivery, for path_accel.
    pub(crate) fn delivery_stop(&self, id: VehicleId, lane: usize) -> Option<f64> {
        let d = self.vehicles[id].delivery.as_ref()?;
        (d.until.is_none() && self.net.kerb_lane(d.link) == lane).then_some(d.s)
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
                    let kerb = self.net.kerb_lane(d.link);
                    if !on_link {
                        // Gone past the link (a new route): no delivery.
                        if !v.route[v.route_idx..].contains(&d.link) {
                            self.vehicles[id].delivery = None;
                        }
                        continue;
                    }
                    if (v.lane != kerb && v.s > d.s - 15.0) || v.s > d.s + 2.0 {
                        // A car that is not in the kerb lane in time takes a
                        // point further on, while there is room.
                        let to = spots(self.net.lanes[kerb].length, v.driver.length).1;
                        if v.class == VehicleClass::Car && v.lc_from.is_none() && d.s + NEXT_SPOT <= to {
                            self.vehicles[id].delivery.as_mut().unwrap().s += NEXT_SPOT;
                            continue;
                        }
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
                        if v.class == VehicleClass::Car {
                            self.stats.passenger_stops += 1;
                        } else {
                            self.stats.deliveries += 1;
                        }
                    }
                }
            }
        }
    }
}
