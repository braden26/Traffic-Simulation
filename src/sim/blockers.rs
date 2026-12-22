//! Stopped vehicles that block a part of a lane for a long time: incidents
//! (broken-down cars, `add_incident`) and trucks double-parked for a delivery
//! (`kerb`). This module holds the way of a vehicle around them on its link
//! (`detour`), and the links and turns that incidents close for route choice.
//!
//! Blockers cut the lanes of a link into free stretches. A driver goes from
//! stretch to stretch: the cost of a lane is the least number of lane changes
//! from it to a stretch that leads on (or to the next bus stop or delivery
//! point), as `Simulation::lane_cost` counts them on a link without blockers.

use super::Simulation;
use crate::network::{modes, LaneId, LinkId, ModeMask};
use crate::rng::hash_words;
use crate::routing::route;
use crate::vehicle::{VehicleClass, VehicleId};

/// Room (m) a driver needs to change lanes between two blockers in different
/// lanes, and after the last one before the stop line [D].
const BLOCKER_ROOM: f64 = 30.0;
/// Where a driver finds no way with that room, it goes through a gap of its
/// own length plus this (m) [D].
const SQUEEZE_ROOM: f64 = 3.0;
/// An incident with its rear in the first metres of a lane closes the
/// connectors into that lane: a truck or a bus has no room behind it [D].
const ENTRY_ROOM: f64 = 20.0;
/// Cost of a lane that does not lead on.
pub(crate) const NO_WAY: i32 = 1000;
/// Direction of a lane cost when the lanes on both sides may be right.
pub(crate) const EITHER_SIDE: i32 = 2;

/// A stopped vehicle that blocks its lane from `rear` to `front`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Blocker {
    pub veh: VehicleId,
    pub lane: LaneId,
    pub rear: f64,
    pub front: f64,
    /// An incident; else a truck on its delivery stop.
    pub incident: bool,
}

/// A free part of a lane between blockers. Positions are along a reference
/// lane of the link.
#[derive(Clone, Copy, Debug)]
struct Stretch {
    lane: LaneId,
    start: f64,
    end: f64,
    /// It goes on to the end of the lane.
    open: bool,
}

/// Lane costs of a vehicle with a blocker ahead on its link: its own lane
/// first, then the neighbour lanes that its class may use.
pub(crate) type Detour = Vec<(LaneId, i32)>;

impl Simulation {
    // ------------------------------------------------------------------
    // Incidents
    // ------------------------------------------------------------------

    /// Place an incident: a broken-down car whose front is at `s` on link
    /// lane `lane`. It stands still and blocks the lane until it is cleared;
    /// the vehicles behind it stop or change lanes around it. When incidents
    /// leave no way through a link for cars, the link is closed for route
    /// choice, and vehicles whose route uses it choose a new route.
    /// Errors: the lane is a connector or not for cars, `s` is too close to
    /// a lane end, or another road user is within a few metres.
    pub fn add_incident(&mut self, lane: LaneId, s: f64) -> Result<VehicleId, String> {
        let l = &self.net.lanes[lane];
        let Some(link) = l.link else { return Err("incidents go on a link lane, not inside a junction".into()) };
        // A meso link goes back to the micro model first (the incident needs
        // the vehicles on its lanes).
        if self.meso.links[link].on {
            let mut on: Vec<bool> = self.meso.links.iter().map(|m| m.on).collect();
            on[link] = false;
            self.set_meso_links(&on);
        }
        let l = &self.net.lanes[lane];
        if !l.allows(modes::CAR) {
            return Err("the lane is not for cars".into());
        }
        // Room for the longest car body (5.5 m) and 1 m to each lane end.
        if !(s.is_finite() && s >= 6.5 && s <= l.length - 1.0) {
            return Err(format!("position {s:.1} m is too close to an end of the {:.1} m lane", l.length));
        }
        const CLEAR: f64 = 2.0;
        if self.occ[lane].iter().any(|o| o.pos > s - 5.5 - CLEAR && o.pos - o.len < s + CLEAR) {
            return Err("another road user is there".into());
        }
        // A vehicle behind must be able to stop before it (a breakdown in
        // front of a car that cannot stop in time is not placed): in the
        // lane, on a connector into it, or on its way to that connector.
        let rear = s - 5.5;
        let cannot_stop = |gap: f64, id: VehicleId| {
            let w = &self.vehicles[id];
            gap >= 0.0 && gap < w.v * w.v / (2.0 * w.driver.max_decel) + CLEAR
        };
        let too_close = self.occ[lane].iter().any(|o| cannot_stop(rear - o.pos, o.veh))
            || l.prev.iter().any(|&c| {
                let cl = &self.net.lanes[c];
                let before = rear + cl.length;
                self.occ[c].iter().any(|o| o.main && cannot_stop(before - o.pos, o.veh))
                    || cl.from_lane.is_some_and(|f| {
                        let before = before + self.net.lanes[f].length;
                        let comes = |o: &&super::Occ| o.main && self.vehicles[o.veh].plan_next == Some(c);
                        self.occ[f].iter().filter(comes).any(|o| cannot_stop(before - o.pos, o.veh))
                    })
            });
        if too_close {
            return Err("a vehicle behind could not stop in time".into());
        }
        let id = self.spawn_vehicle_at(VehicleClass::Car, vec![link], lane, s, 0.0);
        let v = &mut self.vehicles[id];
        v.s = s;
        v.v = 0.0;
        v.a = 0.0;
        v.disabled = true;
        v.plan_next = None;
        self.stats.spawned -= 1; // not a trip
        self.stats.incidents += 1;
        self.rebuild_occupancy();
        self.update_closed_links();
        Ok(id)
    }

    /// Remove an incident placed with `add_incident`. Returns false if `id`
    /// is not an incident.
    pub fn clear_incident(&mut self, id: VehicleId) -> bool {
        if !self.vehicles.get(id).is_some_and(|v| v.alive && v.disabled) {
            return false;
        }
        self.remove_vehicle(id);
        self.rebuild_occupancy();
        self.update_closed_links();
        true
    }

    /// Remove all incidents.
    pub fn clear_incidents(&mut self) {
        for (id, _, _) in self.incidents() {
            self.remove_vehicle(id);
        }
        self.rebuild_occupancy();
        self.update_closed_links();
    }

    /// The incidents now: (vehicle id, lane, front position).
    pub fn incidents(&self) -> Vec<(VehicleId, LaneId, f64)> {
        self.vehicles.iter().filter(|v| v.alive && v.disabled).map(|v| (v.id, v.lane, v.s)).collect()
    }

    /// True if incidents leave no way through `link` for cars.
    pub fn link_closed(&self, link: LinkId) -> bool {
        self.travel_times.closed[link]
    }

    /// True if the route from index `k` on uses a closed link (after link
    /// `k`) or a blocked turn (from link `k` on).
    pub(crate) fn route_blocked(&self, route: &[LinkId], k: usize) -> bool {
        let tt = &self.travel_times;
        route[k + 1..].iter().any(|&l| tt.closed[l])
            || (!tt.blocked_turns.is_empty() && route[k..].windows(2).any(|w| tt.blocked_turns.contains(&(w[0], w[1]))))
    }

    // ------------------------------------------------------------------
    // The way around blockers on a link
    // ------------------------------------------------------------------

    /// The free stretches of the lanes of `link` that `mask` may use, from
    /// position `from` on lane `reference` to the end of the link. None if
    /// no blocker is in the way. A truck on its delivery stop near the lane
    /// end does not count: there is no room to come back after it, and it
    /// goes on by itself. `routes`: for route choice, incidents only.
    fn stretches(&self, link: LinkId, mask: ModeMask, reference: LaneId, from: f64, routes: bool) -> Option<Vec<Stretch>> {
        let len = self.net.lanes[reference].length;
        let mut out = Vec::new();
        let mut any = false;
        for &q in self.net.links[link].lanes.iter().filter(|&&q| self.net.lanes[q].allows(mask)) {
            let mut on: Vec<(f64, f64)> = self
                .blockers
                .iter()
                .filter(|b| b.lane == q && (b.incident || (!routes && b.front < self.net.lanes[q].length - BLOCKER_ROOM)))
                .map(|b| {
                    if q == reference {
                        (b.rear, b.front)
                    } else {
                        (self.net.map_pos(q, b.rear, reference), self.net.map_pos(q, b.front, reference))
                    }
                })
                // Passed already; or beside me in my own lane (a rider that
                // goes by it).
                .filter(|&(rear, front)| front > from && !(q == reference && rear <= from))
                .collect();
            on.sort_by(|a, b| a.0.total_cmp(&b.0));
            any |= !on.is_empty();
            let mut start = from;
            for (rear, front) in on {
                if rear > start {
                    out.push(Stretch { lane: q, start, end: rear, open: false });
                }
                start = start.max(front);
            }
            if start < len {
                out.push(Stretch { lane: q, start, end: len, open: true });
            }
        }
        any.then_some(out)
    }

    /// Least cost from position `from` on `lane` to a goal: the number of
    /// lane changes plus the cost that `goal` gives for ending in a stretch
    /// that is entered at a position. None if there is no way. A change
    /// needs `room` metres where both lanes are free, except for the way out
    /// of the lane that I am in now.
    fn way_cost(&self, st: &[Stretch], lane: LaneId, from: f64, room: f64, goal: impl Fn(&Stretch, f64) -> Option<i32>) -> Option<i32> {
        // First position at which each stretch can be reached.
        let mut at: Vec<Option<f64>> = st.iter().map(|x| (x.lane == lane && x.start <= from).then_some(from)).collect();
        let mut best: Option<i32> = None;
        for changes in 0..=st.len() as i32 {
            let ends = st.iter().zip(&at).filter_map(|(x, p)| goal(x, (*p)?));
            best = ends.map(|g| g + changes).chain(best).min();
            let mut next = at.clone();
            for (x, p) in st.iter().zip(&at) {
                let Some(p) = *p else { continue };
                let l = &self.net.lanes[x.lane];
                for (y, py) in st.iter().zip(&mut next) {
                    if l.inner != Some(y.lane) && l.outer != Some(y.lane) {
                        continue;
                    }
                    let start = p.max(y.start);
                    let need = if start > from || y.end < x.end { room } else { 0.0 };
                    if x.end.min(y.end) - start > need && py.is_none_or(|old| start < old) {
                        *py = Some(start);
                    }
                }
            }
            if next == at || best.is_some_and(|b| b <= changes) {
                break;
            }
            at = next;
        }
        best
    }

    /// Lane costs of vehicle `id` on a link with a blocker ahead (in any
    /// lane). None if there is none, or no way around it: then the usual
    /// lane costs hold (`lane_cost`), and the vehicle waits behind it.
    pub(crate) fn detour(&self, id: VehicleId) -> Option<Detour> {
        if self.blockers.is_empty() {
            return None;
        }
        let v = &self.vehicles[id];
        let link = self.net.lanes[v.lane].link?;
        if !self.blockers.iter().any(|b| b.veh != id && self.net.lanes[b.lane].link == Some(link)) {
            return None;
        }
        let st = self.stretches(link, v.class.mask(), v.lane, v.s, false)?;
        self.detour_with(id, link, &st, BLOCKER_ROOM).or_else(|| self.detour_with(id, link, &st, v.driver.length + SQUEEZE_ROOM))
    }

    fn detour_with(&self, id: VehicleId, link: LinkId, st: &[Stretch], room: f64) -> Option<Detour> {
        let v = &self.vehicles[id];
        // To a point in a lane before the lane end: a stretch that holds it,
        // with room to come back into the lane after a blocker.
        let to_point = |lane: LaneId, s: f64| {
            let s = if lane == v.lane { s } else { self.net.map_pos(lane, s, v.lane) };
            let goal = move |x: &Stretch, at: f64| {
                let ok = x.lane == lane && x.start <= s && s <= x.end && (at <= v.s || s - at >= room);
                ok.then_some(0)
            };
            (s >= v.s).then(|| self.lane_costs_to(id, st, room, goal)).flatten()
        };
        if let Some(d) = v.delivery.as_ref().filter(|d| d.until.is_none() && d.link == link) {
            if let Some(costs) = to_point(self.net.links[link].lanes[0], d.s) {
                return Some(costs);
            }
        }
        let (line, mut ns) = v.transit.as_ref().map_or((None, 0), |t| (Some(t.line), t.next_stop));
        if let Some(&stop) = line.and_then(|li| self.lines[li].stops.get(ns)) {
            let stop = &self.stops[stop];
            if self.net.lanes[stop.lane].link == Some(link) {
                if let Some(costs) = to_point(stop.lane, stop.pos) {
                    return Some(costs);
                }
                // The stop itself is blocked: go on to the one after it.
                ns += 1;
            }
        }
        // To the lane end, with the usual cost of the lane there.
        let usual: Vec<(LaneId, i32)> = st
            .iter()
            .filter(|x| x.open)
            .map(|x| (x.lane, self.lane_cost_for(v.class, &v.route, v.route_idx, x.lane, line, ns).0))
            .filter(|u| u.1 < NO_WAY)
            .collect();
        // A driver that ends in a wrong lane takes another route from there.
        // A transit vehicle keeps its route: it waits behind the incident in
        // the lane that it needs, and leaves the other lanes free.
        let most = if line.is_some() { usual.iter().map(|u| u.1).min()? } else { NO_WAY };
        let goal = |x: &Stretch, _: f64| usual.iter().find(|u| x.open && u.0 == x.lane && u.1 <= most).map(|u| u.1);
        self.lane_costs_to(id, st, room, goal)
    }

    /// Costs to reach `goal` from the lane of vehicle `id` and from its
    /// neighbour lanes. None if there is no way from its own lane.
    fn lane_costs_to(&self, id: VehicleId, st: &[Stretch], room: f64, goal: impl Fn(&Stretch, f64) -> Option<i32>) -> Option<Detour> {
        let v = &self.vehicles[id];
        let l = &self.net.lanes[v.lane];
        let own = self.way_cost(st, v.lane, v.s, room, &goal)?;
        let mut out = vec![(v.lane, own)];
        for n in [l.inner, l.outer].into_iter().flatten().filter(|&n| self.net.lanes[n].allows(v.class.mask())) {
            let cost = self.way_cost(st, n, v.s, room, &goal).unwrap_or(NO_WAY);
            // Into a lane that is blocked further on only as a step on the way.
            let through = st.iter().any(|x| x.lane == n && x.start <= v.s && goal(x, v.s).is_some());
            out.push((n, if through || cost < own { cost } else { NO_WAY }));
        }
        Some(out)
    }

    // ------------------------------------------------------------------
    // Links and turns closed for route choice
    // ------------------------------------------------------------------

    /// The car lanes of `link` whose end can be reached from the start of
    /// the link past its incidents.
    fn open_lane_ends(&self, link: LinkId) -> Vec<LaneId> {
        let car_lanes = || self.net.links[link].lanes.iter().copied().filter(|&q| self.net.lanes[q].allows(modes::CAR));
        let Some(reference) = car_lanes().next() else { return Vec::new() };
        let Some(st) = self.stretches(link, modes::CAR, reference, 0.0, true) else { return car_lanes().collect() };
        car_lanes()
            .filter(|&q| {
                let goal = |x: &Stretch, _: f64| (x.open && x.lane == q).then_some(0);
                car_lanes().any(|from| !self.entry_blocked.contains(&from) && self.way_cost(&st, from, 0.0, BLOCKER_ROOM, goal).is_some())
            })
            .collect()
    }

    /// A lane of `link` leads to `target` for `mask` without an incident
    /// close to the start of the next lane.
    pub(super) fn leads_clear(&self, lane: LaneId, target: LinkId, mask: ModeMask) -> bool {
        self.net.lanes[lane].next.iter().any(|&c| {
            let cl = &self.net.lanes[c];
            cl.allows(mask) && cl.to_lane.is_some_and(|t| self.net.lanes[t].link == Some(target) && !self.entry_blocked.contains(&t))
        })
    }

    /// Mark the links that incidents close (no way past them for cars) and
    /// the closed turns (no lane that leads to the next link can be reached,
    /// or an incident is close to the start of every lane it leads to), and
    /// give vehicles whose remaining route uses one a new route (traffic
    /// news).
    fn update_closed_links(&mut self) {
        self.entry_blocked = self.blockers.iter().filter(|b| b.incident && b.rear < ENTRY_ROOM).map(|b| b.lane).collect();
        let mut closed = vec![false; self.net.links.len()];
        let mut turns = Vec::new();
        if self.blockers.iter().any(|b| b.incident) {
            for (k, link) in self.net.links.iter().enumerate() {
                if !link.lanes.iter().any(|&q| self.net.lanes[q].allows(modes::CAR)) {
                    continue;
                }
                let ends = self.open_lane_ends(k);
                closed[k] = ends.is_empty();
                if closed[k] {
                    continue;
                }
                // Next link -> a car connector to it is free.
                let mut moves: Vec<(LinkId, bool)> = Vec::new();
                for &q in &link.lanes {
                    for &c in &self.net.lanes[q].next {
                        let cl = &self.net.lanes[c];
                        let Some(to) = cl.to_lane.filter(|_| cl.allows(modes::CAR)) else { continue };
                        let Some(next) = self.net.lanes[to].link else { continue };
                        let free = ends.contains(&q) && !self.entry_blocked.contains(&to);
                        match moves.iter_mut().find(|m| m.0 == next) {
                            Some(m) => m.1 |= free,
                            None => moves.push((next, free)),
                        }
                    }
                }
                turns.extend(moves.into_iter().filter(|m| !m.1).map(|m| (k, m.0)));
            }
        }
        let tt = &mut self.travel_times;
        let changed = closed.iter().zip(&tt.closed).any(|(new, old)| *new && !old) || turns.iter().any(|t| !tt.blocked_turns.contains(t));
        tt.closed = closed;
        tt.blocked_turns = turns;
        if !changed {
            return;
        }
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            // Keep the next link when the vehicle has committed to it (it
            // chooses again on that link: `avoid_closed_links`).
            if !v.alive || v.disabled || v.is_last_link() || v.committed.is_some() {
                continue;
            }
            if self.new_route_past_closures(id, 0x1C1D) {
                let pn = self.next_on_route(id, self.vehicles[id].lane, 0);
                self.vehicles[id].plan_next = pn;
            }
        }
    }

    /// Choose a new route from the current link if incidents closed a link
    /// or a turn of the rest of the route. Transit vehicles keep theirs.
    fn new_route_past_closures(&mut self, id: VehicleId, salt: u64) -> bool {
        let v = &self.vehicles[id];
        if v.transit.is_some() || !self.route_blocked(&v.route, v.route_idx) {
            return false;
        }
        let cur = v.current_link();
        let dest = *v.route.last().unwrap();
        let key = hash_words(&[v.agent_key, self.tick, salt]);
        let Some(r) = route(&self.net, &self.travel_times, &self.params.routing, v.class.mask(), cur, dest, self.seed, key) else {
            return false;
        };
        let v = &mut self.vehicles[id];
        v.route = r;
        v.route_idx = 0;
        true
    }

    /// The same on link entry: vehicles that were committed to their next
    /// junction when the closure came choose here, on the next link; meso
    /// vehicles do so in `meso_check_route`.
    pub(super) fn avoid_closed_links(&mut self, id: VehicleId) {
        self.new_route_past_closures(id, 0x1C1E);
    }
}
