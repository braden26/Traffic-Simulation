//! Emergency vehicles on a call (siren and red lights), New York Vehicle and
//! Traffic Law 1104 and 1144:
//!
//! - it may go past a red light or a stop sign after it slows down, and
//!   faster than the speed limit, with due regard for the others;
//! - the other drivers pull over to the edge of the road, clear of the
//!   junctions, and stop until it has passed;
//! - nobody goes into a junction that it is about to cross.
//!
//! Where the traffic is slow, it drives between two lanes, and the drivers
//! ahead in these two lanes move to the outer edge of their lane ("rescue
//! lane"). Between the lanes its body is in both: the state of a lane change
//! (`Vehicle::lc_from`) that stays half-way while it needs the gap. A truck or
//! a bus does not leave enough room: it drives on, and so does everyone on a
//! road with one lane.
//!
//! Without an emergency vehicle in the simulation nothing here runs.

use super::{NewUser, Occ, PutSpot, Simulation};
use crate::geom::Vec2;
use crate::network::{modes, LaneId, LinkId, PathRef, Sign};
use crate::signals::Aspect;
use crate::snapshot::vehicle_pose;
use crate::vehicle::{Driver, Vehicle, VehicleId};

/// Size (m) of the ambulance [D: a large van].
const LENGTH: f64 = 6.7;
const WIDTH: f64 = 2.2;
/// Wish speed over the speed limit [D] (the example of the SUMO manual has
/// 1.5).
const SPEED_FACTOR: f64 = 1.4;
/// Highest speed (m/s) between two lanes of vehicles, and past a red light or
/// a stop sign [D].
const GAP_SPEED: f64 = 7.0;
const RED_SPEED: f64 = 4.5;
/// Drivers notice it this far (m) behind them, each at an own distance
/// [D: SUMO has 25 m; a driving simulator study found 23 m, and 84 m with a
/// warning in the car].
const NOTICE: (f64, f64) = (25.0, 60.0);
/// It goes between the lanes when a vehicle is this near ahead (m).
const QUEUE_AHEAD: f64 = 35.0;
/// Free width (m) that it needs on each side.
const SIDE_ROOM: f64 = 0.1;
/// Others stay out of a junction that it reaches in this time (s).
const JUNCTION_TIME: f64 = 7.0;
/// Drivers do not stay stopped for one that stands this long (s) itself.
const STUCK: f64 = 6.0;
/// Its speed to the side (m/s).
const SIDE_SPEED: f64 = 1.5;
/// Signals react to it from this distance (m) [D].
const PREEMPT_DISTANCE: f64 = 150.0;
const PREEMPT_STUCK: f64 = 15.0;
/// The major road lets a queue with it out for this time (s) [D].
const LET_OUT: f64 = 20.0;
/// A driver beside it in a junction slows down with this rate (m/s^2) [D].
const LET_PASS: f64 = 1.5;
/// Links ahead on its route that leave the fast model.
const FULL_MODEL_LINKS: usize = 3;

/// An emergency vehicle in this step.
#[derive(Clone, Debug)]
pub(crate) struct Siren {
    id: VehicleId,
    /// Connector that it takes next, or is on.
    conn: Option<LaneId>,
    /// Time (s) until it is there.
    eta: f64,
    /// It drives on a street with these two lanes (kerb side first).
    pair: Option<(LaneId, LaneId)>,
}

/// A driver who has moved aside for emergency vehicle `for_key`.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Aside {
    for_key: u64,
    /// It comes towards them, partly in their lane.
    oncoming: bool,
    /// Place in the lane (m from its centre).
    pub lat: f64,
}

impl Simulation {
    /// Make a new vehicle an ambulance on a call.
    pub(super) fn into_ambulance(v: &mut Vehicle) {
        v.emergency = true;
        let d: &mut Driver = &mut v.driver;
        (d.length, d.width) = (LENGTH, WIDTH);
        (d.v0_factor, d.v0_factor_mean) = (SPEED_FACTOR, SPEED_FACTOR);
        d.politeness = 0.0;
        v.s = v.s.max(LENGTH);
    }

    /// Put a new ambulance on a street near `at`; it drives to a destination
    /// of the demand. Returns its snapshot id.
    pub fn add_ambulance(&mut self, at: Vec2) -> Result<(u64, PutSpot), String> {
        self.place_new(NewUser::Ambulance, at)
    }

    /// Emergency vehicles on the road: (snapshot id, middle, heading).
    pub fn emergency_vehicles(&self) -> Vec<(u64, Vec2, f64)> {
        let on_call = self.sirens.iter().map(|q| &self.vehicles[q.id]).filter(|v| v.alive && v.emergency);
        on_call.map(|v| (v.agent_key, vehicle_pose(self, v))).map(|(k, (p, h))| (k, p, h)).collect()
    }

    /// Cars, trucks and buses that stand aside for an emergency vehicle now.
    pub fn moved_aside(&self) -> usize {
        self.vehicles.iter().filter(|v| v.alive && v.aside.is_some()).count()
    }

    /// Find the emergency vehicles and the drivers who make room for them.
    /// Runs on the occupancy of this step.
    pub(super) fn update_sirens(&mut self) {
        let had = !self.sirens.is_empty();
        self.sirens.clear();
        if !self.any_emergency && !had {
            return;
        }
        let ids: Vec<VehicleId> = self.vehicles.iter().filter(|v| v.alive && v.emergency).map(|v| v.id).collect();
        self.any_emergency = !ids.is_empty();
        for &id in &ids {
            self.leave_fast_model(id);
        }
        for id in ids {
            self.plan_gap(id);
            let v = &self.vehicles[id];
            let l = &self.net.lanes[v.lane];
            let (conn, d) = if l.is_connector() { (Some(v.lane), 0.0) } else { (v.plan_next, l.length - v.s) };
            let conn = conn.filter(|&c| self.net.lanes[c].is_connector());
            let pair = v.lc_from.filter(|_| v.in_gap).map(|p| self.kerb_first(v.lane, p));
            self.sirens.push(Siren { id, conn, eta: d / v.v.max(1.5), pair });
        }
        self.let_drivers_back();
        for k in 0..self.sirens.len() {
            self.move_drivers_aside(k);
        }
    }

    fn kerb_first(&self, a: LaneId, b: LaneId) -> (LaneId, LaneId) {
        if self.net.lanes[a].index < self.net.lanes[b].index {
            (a, b)
        } else {
            (b, a)
        }
    }

    /// The streets just ahead of an emergency vehicle run in the full model.
    fn leave_fast_model(&mut self, id: VehicleId) {
        let v = &self.vehicles[id];
        let ahead: Vec<LinkId> = v.route[v.route_idx..].iter().copied().take(FULL_MODEL_LINKS).collect();
        if ahead.iter().any(|&l| self.meso.links[l].on) {
            let on: Vec<bool> = (0..self.meso.links.len()).map(|l| self.meso.links[l].on && !ahead.contains(&l)).collect();
            self.set_meso_links(&on);
        }
    }

    /// An emergency vehicle comes over this link next.
    pub(super) fn siren_route(&self, link: LinkId) -> bool {
        self.any_emergency
            && self.vehicles.iter().any(|v| {
                let rest = v.route.get(v.route_idx..).unwrap_or(&[]);
                v.alive && v.emergency && rest.iter().take(FULL_MODEL_LINKS).any(|&l| l == link)
            })
    }

    /// The lane beside `lane` with which vehicle `id` makes a gap: on the side
    /// of the lane that its route needs, else towards the road centre.
    fn gap_partner(&self, id: VehicleId, lane: LaneId) -> Option<LaneId> {
        let l = &self.net.lanes[lane];
        let side = self.lane_cost(id, lane).1;
        let fits = |n: &LaneId| {
            let n = &self.net.lanes[*n];
            n.allows(modes::CAR) && n.is_full() && l.width + n.width >= 2.0 * CAR_WIDTH + WIDTH + 2.0 * SIDE_ROOM
        };
        let order = if side < 0 { [l.outer, l.inner] } else { [l.inner, l.outer] };
        order.into_iter().flatten().find(fits)
    }

    /// The lane of the oncoming traffic beside `lane`, if `id` can use a part
    /// of it: no wide vehicle is near in the two lanes.
    fn oncoming_lane(&self, id: VehicleId, lane: LaneId) -> Option<LaneId> {
        let l = &self.net.lanes[lane];
        if l.inner.is_some() || l.width < CAR_WIDTH + WIDTH / 2.0 + 2.0 * SIDE_ROOM {
            return None;
        }
        let back = &self.net.links[self.net.links[l.link?].reverse?].lanes;
        let q = *back.last()?;
        let n = &self.net.lanes[q];
        let v = &self.vehicles[id];
        let (p, _) = self.net.lane_pose(lane, v.s, 0.0);
        if n.modes & modes::CAR == 0 || n.modes & modes::TRAM != 0 || n.geom.distance_to(p) > self.net.lane_spacing(lane, q) + 0.3 {
            return None;
        }
        let at = self.net.map_pos(lane, v.s, q);
        let wide = |o: &Occ| o.width > CAR_WIDTH + 0.3 && o.veh != id;
        let near_here = |o: &Occ| o.pos > v.s - LENGTH && o.pos - o.len < v.s + NOTICE.1;
        let near_there = |o: &Occ| o.pos > at - 1.5 * NOTICE.1 && o.pos - o.len < at + LENGTH;
        let blocked = self.occ[lane].iter().any(|o| wide(o) && near_here(o)) || self.occ[q].iter().any(|o| wide(o) && near_there(o));
        (!blocked).then_some(q)
    }

    /// Occupancy entry `base` of a body on `lane`, seen from the oncoming lane
    /// `q` beside it.
    pub(super) fn occ_beside(&self, base: Occ, lane: LaneId, q: LaneId) -> Occ {
        Occ { lat: self.net.lane_spacing(lane, q) - base.lat, ..base }
    }

    /// Signals on the way of an emergency vehicle give it a green light.
    pub(crate) fn siren_demand(&self, demand: &mut [crate::signals::GroupDemand]) {
        if !self.params.signal.emergency_preemption {
            return;
        }
        for s in &self.sirens {
            let v = &self.vehicles[s.id];
            // (One that does not get through gives the signal back: the
            // others must clear the junction.)
            if self.net.lanes[v.lane].is_connector() || v.is_last_link() || v.stuck_time > PREEMPT_STUCK {
                continue;
            }
            let d = self.net.lanes[v.lane].length - v.s;
            let next = v.plan_next.and_then(|c| self.net.lanes[c].signal_group);
            // (In a lane that does not lead on: the signal of the lane.)
            let g = next.or_else(|| self.net.lanes[v.lane].next.iter().find_map(|&c| self.net.lanes[c].signal_group));
            if let Some(g) = g.filter(|_| d < PREEMPT_DISTANCE) {
                demand[g].emergency = true;
            }
        }
    }

    /// Start, keep or end the drive between two lanes.
    fn plan_gap(&mut self, id: VehicleId) {
        let v = &self.vehicles[id];
        let lane = v.lane;
        if self.net.lanes[lane].is_connector() {
            return;
        }
        if let Some(q) = v.oncoming {
            // On the centre line of the road: until the queue ends, or the
            // last metres before the end of the trip.
            let here = self.oncoming_lane(id, lane) == Some(q) || v.lat.abs() >= 0.4;
            self.vehicles[id].in_gap = here && self.slow_ahead(id, lane);
            return;
        }
        if v.in_gap {
            let Some(other) = v.lc_from else {
                self.vehicles[id].in_gap = false;
                return;
            };
            // The other lane of the two leads on, this one does not.
            if self.lane_cost(id, other).0 < self.lane_cost(id, lane).0 && v.committed.is_none() {
                let pos = self.net.map_pos(lane, v.s, other);
                let lat = v.lat + v.lc_side * self.net.lane_spacing(lane, other);
                let plan = self.next_on_route(id, other, v.route_idx);
                let v = &mut self.vehicles[id];
                (v.lane, v.s, v.lat, v.plan_next) = (other, pos, lat, plan);
                (v.lc_from, v.lc_side) = (Some(lane), -v.lc_side);
                self.rebuild_occupancy();
                return;
            }
            // Free road ahead in both lanes: back into the lane.
            if !self.slow_ahead(id, lane) && !self.slow_ahead(id, other) {
                self.vehicles[id].in_gap = false;
            }
            return;
        }
        if v.lc_from.is_some() || v.is_last_link() && self.net.lanes[lane].length - v.s < 20.0 || !self.slow_ahead(id, lane) {
            return;
        }
        let Some(other) = self.gap_partner(id, lane) else {
            if let Some(q) = self.oncoming_lane(id, lane) {
                let v = &mut self.vehicles[id];
                (v.in_gap, v.oncoming) = (true, Some(q));
                self.rebuild_occupancy();
            }
            return;
        };
        let side = if self.net.lanes[lane].inner == Some(other) { -1.0 } else { 1.0 };
        let v = &mut self.vehicles[id];
        v.in_gap = true;
        v.lc_from = Some(other);
        v.lc_side = side;
        v.lc_aborted = false;
        self.rebuild_occupancy();
    }

    /// Someone near ahead of `id` in `lane`, or beside it, holds it up.
    fn slow_ahead(&self, id: VehicleId, lane: LaneId) -> bool {
        let v = &self.vehicles[id];
        let pos = if lane == v.lane { v.s } else { self.net.map_pos(v.lane, v.s, lane) };
        self.occ[lane].iter().any(|o| {
            o.veh != id && !o.micro && o.pos > pos - v.driver.length - 1.0 && o.pos - o.len < pos + QUEUE_AHEAD && o.v < v.v.max(GAP_SPEED)
        })
    }

    /// Drivers go back to the middle of their lane when the emergency vehicle
    /// has passed them, or is far away.
    fn let_drivers_back(&mut self) {
        const FAR: f64 = 90.0;
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            let Some(a) = v.aside.filter(|_| v.alive) else { continue };
            let gone = |e: &Vehicle| {
                if a.oncoming {
                    let ((p, _), (q, g)) = (vehicle_pose(self, v), vehicle_pose(self, e));
                    let behind = (q - p).dot(Vec2::new(g.cos(), g.sin()));
                    let here = [Some(v.lane), self.net.lanes[v.lane].to_lane];
                    // (At the start of the junction its body is still beside them.)
                    let beside = here.contains(&e.oncoming) || self.net.lanes[e.lane].is_connector() && e.lat.abs() > 0.3;
                    return !beside || q.distance(p) > FAR || behind > (v.driver.length + e.driver.length) / 2.0 + 1.0;
                }
                let ((p, h), (q, g)) = (vehicle_pose(self, v), vehicle_pose(self, e));
                let ahead = Vec2::new(h.cos(), h.sin());
                let tail = q - Vec2::new(g.cos(), g.sin()) * (e.driver.length / 2.0);
                (tail - p).dot(ahead) > v.driver.length / 2.0 + 2.0 || q.distance(p) > FAR
            };
            // It is behind them on a road with one lane and cannot use the
            // oncoming lane now: they drive on (else both creep along).
            let no_way = |e: &Vehicle| e.lane == v.lane && e.oncoming.is_none() && self.gap_partner(e.id, e.lane).is_none();
            let siren = self.sirens.iter().map(|s| &self.vehicles[s.id]).find(|e| e.agent_key == a.for_key);
            if siren.is_none_or(|e| gone(e) || no_way(e)) {
                self.vehicles[id].aside = None;
            }
        }
    }

    /// The drivers ahead of emergency vehicle `k` in the two lanes of its gap,
    /// on this street and at the start of the next one, move aside.
    fn move_drivers_aside(&mut self, k: usize) {
        let siren = self.sirens[k].clone();
        let e = &self.vehicles[siren.id];
        let (key, lane) = (e.agent_key, e.lane);
        let mut found: Vec<(VehicleId, f64, bool)> = Vec::new();
        let mut look = |(low, high): (LaneId, LaneId), front: &dyn Fn(LaneId) -> f64| {
            for (q, side) in [(low, -1.0), (high, 1.0)] {
                let from = front(q);
                for o in self.occ[q].iter().filter(|o| o.main && !o.micro && o.veh != siren.id) {
                    let w = &self.vehicles[o.veh];
                    let ahead = o.pos - from;
                    let u = crate::rng::keyed_u01(self.seed, NOTICE_STREAM, w.agent_key, key);
                    let notices = NOTICE.0 + (NOTICE.1 - NOTICE.0) * u;
                    let busy = w.emergency || w.disabled || w.lc_from.is_some() || w.delivering();
                    let at_stop = w.transit.as_ref().is_some_and(|t| t.dwell.is_some());
                    let lat = side * ((self.net.lanes[q].width - w.driver.width) / 2.0).max(0.0);
                    // (To the other side when the gap changes ahead of them.)
                    let new = w.aside.is_none_or(|a| a.lat * lat < 0.0 && ahead > w.driver.length + 3.0);
                    if ahead > -LENGTH && ahead < notices && !busy && !at_stop && new {
                        found.push((o.veh, lat, false));
                    }
                }
            }
        };
        let l = &self.net.lanes[lane];
        let ahead_of = |e: &Vehicle, to: LaneId| self.gap_partner(e.id, to).map(|p| self.kerb_first(to, p));
        if !l.is_connector() {
            let pair = siren.pair.or_else(|| self.gap_partner(siren.id, lane).map(|p| self.kerb_first(lane, p)));
            if let Some(pair) = pair {
                look(pair, &|q| if q == lane { e.s } else { self.net.map_pos(lane, e.s, q) });
            }
        }
        if let Some((c, to)) = siren.conn.and_then(|c| Some((c, self.net.lanes[c].to_lane?))) {
            let to_end = if l.is_connector() { l.length - e.s } else { l.length - e.s + self.net.lanes[c].length };
            if let Some(pair) = ahead_of(e, to) {
                look(pair, &|_| -to_end);
            }
        }
        if let Some(q) = e.oncoming {
            let at = self.net.map_pos(lane, e.s, q);
            for (q, own) in [(lane, true), (q, false)] {
                for o in self.occ[q].iter().filter(|o| o.main && !o.micro && o.veh != siren.id) {
                    let w = &self.vehicles[o.veh];
                    let ahead = if own { o.pos - e.s } else { at - o.pos };
                    let notices = if own { NOTICE.1 } else { 1.5 * NOTICE.1 };
                    let busy = w.emergency || w.disabled || w.lc_from.is_some() || w.delivering();
                    if ahead > -2.0 * LENGTH && ahead < notices && !busy && w.aside.is_none() {
                        found.push((o.veh, -((self.net.lanes[q].width - w.driver.width) / 2.0).max(0.0), !own));
                    }
                }
            }
        }
        // And those who come out of the junction into the oncoming lane.
        if let Some(q) = e.oncoming {
            let at = self.net.map_pos(lane, e.s, q);
            for &c in &self.net.lanes[q].prev {
                let len = self.net.lanes[c].length;
                for o in self.occ[c].iter().filter(|o| o.main && !o.micro && at + len - o.pos < NOTICE.1) {
                    let w = &self.vehicles[o.veh];
                    if w.aside.is_none() && !w.emergency {
                        found.push((o.veh, -((self.net.lanes[q].width - w.driver.width) / 2.0).max(0.0), true));
                    }
                }
            }
        }
        for (id, lat, oncoming) in found {
            self.vehicles[id].aside = Some(Aside { for_key: key, oncoming, lat });
        }
    }

    /// Vehicle `id` stands aside and leaves room for the emergency vehicle: it
    /// stays there. (One that is too wide drives on, and so does everyone
    /// when the emergency vehicle does not get through.)
    pub(crate) fn holds_aside(&self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        let Some(a) = v.aside else { return false };
        if v.driver.width > CAR_WIDTH + 0.3 {
            return false;
        }
        self.sirens.iter().map(|s| &self.vehicles[s.id]).any(|e| e.agent_key == a.for_key && e.stuck_time < STUCK)
    }

    /// Wait before the junction: vehicle `id`, `d` m before connector `c`,
    /// stands aside, is not yet back in its lane, or an emergency vehicle is
    /// about to cross its way.
    pub(crate) fn waits_for_siren(&self, id: VehicleId, c: LaneId) -> bool {
        if self.sirens.is_empty() {
            return false;
        }
        let v = &self.vehicles[id];
        if self.holds_aside(id) || !v.class.is_micro() && v.lc_from.is_none() && v.aside.is_none() && v.lat.abs() > 0.3 {
            return true;
        }
        self.sirens.iter().any(|s| {
            if s.eta < JUNCTION_TIME && self.vehicles[s.id].stuck_time < STUCK && self.meets_oncoming(&self.vehicles[s.id], c) {
                return true;
            }
            if self.lets_queue_out(s, c) {
                return true;
            }
            s.eta < JUNCTION_TIME
                && s.conn.is_some_and(|k| k != c && self.net.lanes[k].node == self.net.lanes[c].node && self.conflicts_with(k, c))
                && self.vehicles[s.id].stuck_time < STUCK
        })
    }

    /// Emergency vehicle `s` stands in a queue at a stop or yield sign that it
    /// cannot pass (a ramp): the drivers on the major road let this queue out,
    /// in turn with their own traffic when that does not help.
    fn lets_queue_out(&self, s: &Siren, c: LaneId) -> bool {
        let e = &self.vehicles[s.id];
        let Some(k) = s.conn.filter(|&k| k != c && k != e.lane) else { return false };
        let (mine, other) = (&self.net.lanes[k], &self.net.lanes[c]);
        mine.node == other.node
            && mine.signal_group.is_none()
            && mine.sign != Sign::None
            && other.sign == Sign::None
            && e.lc_from.is_none()
            && e.oncoming.is_none()
            && self.net.lanes[e.lane].length - e.s < PREEMPT_DISTANCE
            && e.stuck_time % (2.0 * LET_OUT) < LET_OUT
            && self.occ[e.lane].iter().any(|o| o.pos > e.s && o.veh != s.id)
            && self.conflicts_with(k, c)
    }

    /// Emergency vehicle `e` is on the centre line of its road, and connector
    /// `c` leads into the lane beside it: the two would meet head-on.
    fn meets_oncoming(&self, e: &Vehicle, c: LaneId) -> bool {
        e.oncoming.is_some_and(|q| self.net.lanes[c].to_lane == Some(q))
    }

    /// An emergency vehicle is about to drive over crossing `x`: people wait.
    pub(crate) fn siren_at_crossing(&self, x: usize) -> bool {
        self.sirens.iter().any(|s| {
            let over = |c| self.net.crossings[x].conflicts.iter().any(|k| k.other == PathRef::Lane(c));
            s.eta < JUNCTION_TIME && self.vehicles[s.id].stuck_time < 2.0 * STUCK && s.conn.is_some_and(over)
        })
    }

    /// Emergency vehicle `id` may enter connector `c`, `d` m ahead: also at a
    /// red light, slowly, and when nobody is in the way or comes too fast to
    /// stop.
    pub(crate) fn siren_may_commit(&self, id: VehicleId, c: LaneId) -> bool {
        let v = &self.vehicles[id];
        let conn = &self.net.lanes[c];
        let green = conn.signal_group.map(|g| self.signals.aspect(g) == Aspect::Green);
        let first = green.unwrap_or(conn.sign == Sign::None);
        if !first && v.v > RED_SPEED {
            return false;
        }
        // Room after the junction: in the lane, or between two lanes.
        let to = conn.to_lane.unwrap();
        if self.exit_room(id, c).is_none() && self.gap_partner(id, to).is_none() || !self.swept_clear(id, c) {
            return false;
        }
        // From the centre line: nobody comes out of the junction beside it.
        if let Some(q) = v.oncoming {
            let comes = |u: VehicleId, o: LaneId| {
                let w = &self.vehicles[u];
                let d = self.dist_to_connector(u, o).unwrap_or(0.0);
                w.committed == Some(o) || d <= 0.0 || d < w.v * w.v / (2.0 * w.driver.idm_b)
            };
            if self.net.lanes[q].prev.iter().any(|&o| self.users_of_connector(o).into_iter().any(|u| u != id && comes(u, o))) {
                return false;
            }
        }
        let h = self.params.junction.conflict_headway;
        conn.conflicts.iter().all(|k| {
            let Some(mine) = self.vehicle_window(id, c, k.my_begin, k.my_end, true) else { return true };
            match k.other {
                PathRef::Crossing(x) => self.crossing_clear_for_vehicle(id, x, k, &mine, false),
                PathRef::Lane(o) => self.users_of_connector(o).into_iter().filter(|&u| u != id).all(|u| {
                    let w = &self.vehicles[u];
                    // Behind me in the other lane of the gap: it waits for me.
                    if Some(w.lane) == v.lc_from && w.s < self.net.map_pos(v.lane, v.s, w.lane) {
                        return true;
                    }
                    let d = self.dist_to_connector(u, o).unwrap_or(0.0);
                    let stops = w.committed != Some(o) && d > 0.0 && d > w.v * w.v / (2.0 * w.driver.idm_b);
                    stops || self.vehicle_window(u, o, k.other_begin, k.other_end, true).is_none_or(|q| !q.overlaps(&mine, h))
                }),
            }
        })
    }

    /// Two bodies side by side, one of them an emergency vehicle: in the way
    /// only when they would touch.
    pub(crate) fn siren_overlap(&self, me: &Vehicle, my_lat: f64, o: &Occ) -> Option<bool> {
        if self.sirens.is_empty() || !(me.emergency || self.vehicles[o.veh].emergency) {
            return None;
        }
        Some((my_lat - o.lat).abs() < (me.driver.width + o.width) / 2.0 + SIDE_ROOM)
    }

    /// Limits of the acceleration of `id` from emergency vehicles.
    pub(super) fn siren_accel(&self, id: VehicleId, a: f64) -> f64 {
        let v = &self.vehicles[id];
        let slow_to = |v1: f64| ((v1 - v.v) / 1.0).clamp(-v.driver.idm_b, v.driver.idm_a);
        if v.emergency {
            let mut a = a;
            if v.in_gap || v.lat.abs() > 0.5 {
                a = a.min(slow_to(GAP_SPEED));
            }
            // Not past a car that is about to go into the junction: it can turn
            // across the way.
            for q in [Some(v.lane), v.lc_from].into_iter().flatten().filter(|&q| !self.net.lanes[q].is_connector()) {
                let at = if q == v.lane { v.s } else { self.net.map_pos(v.lane, v.s, q) };
                let goes = |o: &&Occ| o.main && o.veh != id && o.pos - o.len > at && self.vehicles[o.veh].committed.is_some();
                if let Some(o) = self.occ[q].iter().rev().find(goes) {
                    a = a.min(crate::car_following::acc(&v.driver.idm(), v.v, GAP_SPEED, o.pos - o.len - at, o.v, o.a));
                }
            }
            // Someone comes the other way who has not made room.
            if let Some(q) = v.oncoming {
                let at = self.net.map_pos(v.lane, v.s, q);
                let lat = self.net.lane_spacing(v.lane, q) - v.lat;
                let near = self.occ[q].iter().filter(|o| o.veh != id && o.pos < at + 1.0 && self.siren_overlap(v, lat, o) == Some(true));
                if let Some(gap) = near.map(|o| at - o.pos - 1.5 * o.v).max_by(|a, b| b.total_cmp(a)) {
                    a = a.min(crate::car_following::acc(&v.driver.idm(), v.v, GAP_SPEED, gap.max(0.1), 0.0, 0.0));
                }
            }
            // From the junction into the gap of the next street: someone at
            // the start of the other lane.
            let l = &self.net.lanes[v.lane];
            if let Some((to, p)) = l.to_lane.filter(|_| l.is_connector()).and_then(|t| Some((t, self.gap_partner(id, t)?))) {
                let side = if self.net.lanes[to].inner == Some(p) { -1.0 } else { 1.0 };
                let lat = v.lat + side * self.net.lane_spacing(to, p);
                let ahead = self.occ[p].iter().filter(|o| o.main && self.siren_overlap(v, lat, o) == Some(true));
                for gap in ahead.map(|o| l.length - v.s + o.pos - o.len) {
                    if gap > 0.0 {
                        a = a.min(crate::car_following::acc(&v.driver.idm(), v.v, GAP_SPEED, gap, 0.0, 0.0));
                    }
                }
            }
            return a;
        }
        if self.holds_aside(id) && !self.net.lanes[v.lane].is_connector() && v.committed.is_none() {
            return a.min(if v.v > 0.0 { -0.7 * v.driver.idm_b } else { 0.0 });
        }
        // On into the junction, side by side with it: let it go ahead.
        if let Some(e) = v.aside.and_then(|x| self.sirens.iter().map(|s| &self.vehicles[s.id]).find(|e| e.agent_key == x.for_key)) {
            let ((p, h), (q, _)) = (vehicle_pose(self, v), vehicle_pose(self, e));
            let along = (q - p).dot(Vec2::new(h.cos(), h.sin())).abs();
            if v.v > 1.0 && e.v > 0.5 && along < (v.driver.length + e.driver.length) / 2.0 + 1.0 {
                return a.min(-LET_PASS);
            }
        }
        a
    }

    /// Sideways move of emergency vehicle `id` in this step.
    pub(crate) fn siren_lateral(&mut self, id: VehicleId, dt: f64) {
        let v = &self.vehicles[id];
        let target = match v.lc_from.filter(|_| v.in_gap) {
            _ if v.in_gap && v.oncoming.is_some() => self.net.lanes[v.lane].width / 2.0,
            // The line between the two lanes.
            Some(other) => -v.lc_side * self.net.lane_spacing(v.lane, other) / 2.0,
            None => 0.0,
        };
        let step = SIDE_SPEED * dt * (v.v / 2.0).clamp(0.3, 1.0);
        let dl = target - v.lat;
        let lat = if dl.abs() <= step { target } else { v.lat + step * dl.signum() };
        if lat != v.lat && !self.lat_free(id, lat) {
            return;
        }
        // Out into the oncoming lane only where nobody is beside or near.
        if let Some(q) = v.oncoming.filter(|_| lat > v.lat) {
            let at = self.net.map_pos(v.lane, v.s, q);
            let side = self.net.lane_spacing(v.lane, q) - lat;
            let near = |o: &Occ| o.veh != id && o.pos - o.len < at + v.driver.length + 0.5 && o.pos > at - 3.0 - 2.0 * o.v;
            if self.occ[q].iter().any(|o| near(o) && (side - o.lat).abs() < (o.width + v.driver.width) / 2.0 + SIDE_ROOM) {
                return;
            }
        }
        let v = &mut self.vehicles[id];
        v.lat = lat;
        if !v.in_gap && v.lat.abs() < 0.3 {
            v.oncoming = None;
        }
        if v.lc_from.is_some() && !v.in_gap && v.lat.abs() < 0.05 {
            v.lc_from = None;
        }
    }
}

/// Width (m) of a car.
const CAR_WIDTH: f64 = 1.8;
const NOTICE_STREAM: u64 = 0x51_4E;
