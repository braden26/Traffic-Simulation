//! Mesoscopic level of detail (baseline Section 8.2, doc 05 Section 2.3).
//!
//! Links far from the camera can run as **meso links**. A vehicle on a meso
//! link is not moved by the car-following model: it leaves the vehicle list
//! and waits in the link's queue for its exit time (entry time plus the link
//! length at its own free speed). This is the link-transmission idea with
//! the same fundamental diagram as the micro model:
//!
//! - free speed: the driver's own desired speed on the link;
//! - capacity: `MESO_SATURATION_FLOW` per lane, the saturation flow that the
//!   micro model gives (examples/calibrate.rs, about 1,849 veh/h/ln);
//! - storage: the link length per lane, with each vehicle using its length
//!   plus its jam gap s0 (the same count as the micro exit-room check);
//! - backward wave: space that a leaving vehicle frees reaches the link
//!   entry only after length / `MESO_WAVE_SPEED`.
//!
//! Between two meso links a vehicle crosses the junction in the queue model
//! (green aspect for its movement, capacity, room downstream). Into a micro
//! link it goes back into the micro model near the end of its meso link
//! (`MESO_TAIL` before the stop line), where a gap check places it, and
//! then crosses the junction as a normal vehicle. A micro vehicle that comes
//! onto a meso link and continues on meso links leaves the micro model once
//! its rear is off the junction.
//!
//! Not in the meso model: transit vehicles (they stay micro), broken-down
//! vehicles, links with transit stops or incidents. Meso vehicles do not
//! take the random en-route re-route of `maybe_reroute`; they choose a new
//! route when a link of their route is closed.
//!
//! Turning vehicles let the people on the crossing go first: the capacity of
//! the turn falls with the people per hour that the pedestrian flows bring
//! to that crossing (HCM 7th ed., pedestrian adjustment for turning groups).
//! A planned stop in the lane (`kerb`) takes its time, and blocks one lane.
use super::{Simulation, SPAWN_MIN_GAP, SPAWN_TIME_GAP};
use crate::geom::Vec2;
use crate::network::{LaneId, LinkId, ModeMask, PathRef, Sign, Turn};
use crate::rng::hash_words;
use crate::vehicle::{Vehicle, VehicleId};
use std::collections::VecDeque;

/// Capacity per lane (veh/s): the saturation flow of the micro model.
pub const MESO_SATURATION_FLOW: f64 = 1849.0 / 3600.0;
/// Backward wave speed (m/s): jam spacing / time gap of the micro model
/// (car 4.5 m + s0 2.0 m in T = 1.0 s).
pub const MESO_WAVE_SPEED: f64 = 6.5;
/// Distance (m) before the stop line where a meso vehicle comes back into
/// the micro model for a junction into a micro link.
pub const MESO_TAIL: f64 = 40.0;
/// Capacity factor of a movement from a stop or yield approach [D]: about
/// the share of saturation flow left by major-road traffic at moderate
/// volumes (HCM two-way stop control, potential capacity 500-1,100 veh/h).
const MINOR_APPROACH_FACTOR: f64 = 0.5;
/// A vehicle that has waited this long (s) only for room on its next meso
/// link goes on anyway (breaks a gridlock in a closed loop of full links,
/// like the micro deadlock token).
const MESO_GRIDLOCK_WAIT: f64 = 120.0;
/// Start-up lost time at a signal (s): HCM 7th ed. default 2.0 s. Meso
/// vehicles start to cross this long after the aspect turns green.
const START_UP_LOST_TIME: f64 = 2.0;
/// Capacity factors by turn, after the HCM saturation flow adjustments:
/// near-side turn 0.85 (f_RT for an exclusive lane); far-side turn 0.95
/// (f_LT), but about 0.5 [D] across opposing traffic without a protected
/// phase (permitted lefts at moderate opposing flow).
const NEAR_TURN_FACTOR: f64 = 0.85;
const FAR_TURN_FACTOR: f64 = 0.95;
const FAR_TURN_OPPOSED_FACTOR: f64 = 0.5;
/// People come over a crossing in its green only: about half of the cycle [D].
const PED_GREEN_SHARE: f64 = 0.5;
/// The pedestrian flows can start and end: add them up again after this
/// time (s).
const WALKERS_EVERY: f64 = 300.0;

/// Share of the green time in which the people on a crossing leave a turning
/// vehicle no room, for `flow` people per hour of green (HCM 7th ed.,
/// signalized intersections, pedestrian-bicycle adjustment).
fn crossing_occupancy(flow: f64) -> f64 {
    if flow <= 1000.0 {
        flow / 2000.0
    } else {
        (0.4 + flow / 10_000.0).min(0.9)
    }
}

/// A vehicle in a meso queue.
#[derive(Clone, Debug)]
pub(crate) struct MesoVehicle {
    pub veh: Vehicle,
    /// Time it came onto this link.
    pub entered: f64,
    /// Time it reaches the link end at free speed.
    pub ready: f64,
    /// Time it has waited only for room downstream (s).
    pub blocked: f64,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct MesoLink {
    /// The link runs in the meso model (new vehicles leave the micro model).
    pub on: bool,
    /// Vehicles in the link, by ready time (then agent key).
    pub queue: Vec<MesoVehicle>,
    /// Space (m) that recent leavers still hold: (time when it reaches the
    /// link entry, metres).
    pub leaving: VecDeque<(f64, f64)>,
    /// Free storage (m) for vehicles that come onto the link.
    pub free: f64,
    /// Capacity credit (vehicles).
    pub credit: f64,
    /// Vehicles that stand in a lane for a stop: (from, until).
    pub stops: Vec<(f64, f64)>,
}

#[derive(Clone, Debug, Default)]
pub(crate) struct Meso {
    pub links: Vec<MesoLink>,
    /// Per signal group: time its aspect last turned green.
    pub green_since: Vec<f64>,
    last_aspect: Vec<bool>,
    /// Per connector: time from which its lane can send the next vehicle.
    next_go: Vec<f64>,
    /// Per crossing: people per hour from the pedestrian flows at demand 1.
    walkers: Vec<f64>,
    /// Number of flows and time slot of `walkers`.
    walkers_of: Option<(usize, u64)>,
}

impl Meso {
    pub fn new(links: usize) -> Self {
        Meso { links: vec![MesoLink::default(); links], ..Default::default() }
    }
    pub fn count(&self) -> usize {
        self.links.iter().map(|l| l.queue.len()).sum()
    }
    fn busy(&self) -> bool {
        self.links.iter().any(|l| l.on || !l.queue.is_empty())
    }
}

/// Time lost (s) against free speed `v_free` by a vehicle at speed `v`
/// that speeds up at `a` (constant-acceleration estimate).
fn accel_loss(v: f64, v_free: f64, a: f64) -> f64 {
    let dv = (v_free - v).max(0.0);
    dv * dv / (2.0 * a.max(0.1) * v_free.max(0.1))
}

fn space(v: &Vehicle) -> f64 {
    v.driver.length + v.driver.idm_s0
}

impl Simulation {
    /// True if `link` can run in the meso model: it has lanes for cars,
    /// no transit stop and no incident.
    pub fn meso_eligible(&self, link: LinkId) -> bool {
        let lanes = &self.net.links[link].lanes;
        let car = crate::network::modes::CAR;
        lanes.iter().any(|&q| self.net.lanes[q].allows(car))
            && !self.stops.iter().any(|s| lanes.contains(&s.lane))
            && !self.vehicles.iter().any(|v| v.alive && v.disabled && lanes.contains(&v.lane))
            && !self.siren_route(link)
    }

    /// Choose the links that run in the meso model (`on[link]`; links that
    /// are not `meso_eligible` stay micro). A link that leaves the meso model
    /// puts its vehicles back on its lanes where there is room (the others
    /// come back near the link end when they are due).
    pub fn set_meso_links(&mut self, on: &[bool]) {
        assert_eq!(on.len(), self.net.links.len(), "one flag per link");
        for link in 0..on.len() {
            let want = on[link] && self.meso_eligible(link);
            let was = self.meso.links[link].on;
            self.meso.links[link].on = want;
            if was && !want {
                self.meso_materialize(link);
            }
        }
        self.meso_refresh_free();
    }

    /// Meso model for every eligible link that is wholly outside the
    /// rectangle `view` (corners `lo`, `hi`) grown by `margin` metres; None
    /// puts every link back in the micro model.
    pub fn set_meso_view(&mut self, view: Option<(Vec2, Vec2)>, margin: f64) {
        let on: Vec<bool> = match view {
            None => vec![false; self.net.links.len()],
            Some((lo, hi)) => {
                let (x0, y0, x1, y1) = (lo.x.min(hi.x) - margin, lo.y.min(hi.y) - margin, lo.x.max(hi.x) + margin, lo.y.max(hi.y) + margin);
                self.net
                    .links
                    .iter()
                    .map(|l| {
                        // Bounding box of the lanes (a long straight link
                        // through the view has no point inside it).
                        let (mut a0, mut b0, mut a1, mut b1) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
                        for &q in &l.lanes {
                            for p in self.net.lanes[q].geom.points() {
                                (a0, b0, a1, b1) = (a0.min(p.x), b0.min(p.y), a1.max(p.x), b1.max(p.y));
                            }
                        }
                        a1 < x0 || a0 > x1 || b1 < y0 || b0 > y1
                    })
                    .collect()
            }
        };
        self.set_meso_links(&on);
    }

    /// True if `link` runs in the meso model now.
    pub fn is_meso(&self, link: LinkId) -> bool {
        self.meso.links[link].on
    }

    /// Vehicles in meso queues.
    pub fn meso_vehicles(&self) -> usize {
        self.meso.count()
    }

    /// Meso vehicles on a link: (agent key, class, fraction of the link
    /// covered, capped at 1, and mean speed estimate in m/s: the link length
    /// over the planned time on it, 0 once it waits at the end).
    pub fn meso_link_vehicles(&self, link: LinkId) -> Vec<(u64, crate::vehicle::VehicleClass, f64, f64)> {
        let now = self.time;
        let len = self.net.links[link].length;
        self.meso.links[link]
            .queue
            .iter()
            .map(|m| {
                let span = (m.ready - m.entered).max(1e-9);
                let speed = if now < m.ready { len / span } else { 0.0 };
                (m.veh.agent_key, m.veh.class, ((now - m.entered) / span).clamp(0.0, 1.0), speed)
            })
            .collect()
    }

    /// Meso vehicles on link `a` whose next link is `b` (with a class in
    /// `modes`), for signal detection: (due within 12 s, due within 3 s).
    /// 12 s is about the travel time over the 150 m detection range of the
    /// micro model at city speed, 3 s over its 40 m passage zone.
    pub(crate) fn meso_due(&self, a: LinkId, b: LinkId, modes: crate::network::ModeMask) -> Vec<(bool, bool)> {
        let now = self.time;
        self.meso.links[a]
            .queue
            .iter()
            .filter(|m| m.veh.class.mask() & modes != 0 && m.veh.route.get(m.veh.route_idx + 1) == Some(&b))
            .map(|m| (m.ready - now <= 12.0, m.ready - now <= 3.0))
            .collect()
    }

    /// Words for `state_hash`.
    pub(crate) fn meso_hash_words(&self, words: &mut Vec<u64>) {
        for (k, l) in self.meso.links.iter().enumerate() {
            for m in &l.queue {
                words.extend([k as u64, m.veh.agent_key, m.ready.to_bits(), m.veh.route_idx as u64]);
            }
        }
    }

    /// Room (m) that the meso part of `link` holds per lane: the exit-room
    /// check of a junction into the link counts it as used.
    pub(crate) fn meso_used_per_lane(&self, link: LinkId) -> f64 {
        let l = &self.meso.links[link];
        if !l.on && l.queue.is_empty() {
            return 0.0;
        }
        let n = self.net.links[link].lanes.len().max(1) as f64;
        let used: f64 = l.queue.iter().map(|m| space(&m.veh)).sum::<f64>() + l.leaving.iter().map(|e| e.1).sum::<f64>();
        used / n
    }

    /// Stop point (m from the lane start) for vehicle `id` on lane `lane`
    /// of a full meso link that it would join; None if it may go on.
    pub(crate) fn meso_entry_stop(&self, id: VehicleId, lane: LaneId, k: usize) -> Option<f64> {
        let link = self.net.lanes[lane].link?;
        let ml = &self.meso.links[link];
        if !ml.on {
            return None;
        }
        let v = &self.vehicles[id];
        if !self.meso_absorbable(v, k) || ml.free >= space(v) {
            return None;
        }
        Some((v.driver.length + 1.0).max(8.0))
    }

    /// Vehicle `v` (on route index `k`) would leave the micro model on its
    /// link `route[k]` if that is a meso link.
    fn meso_absorbable(&self, v: &Vehicle, k: usize) -> bool {
        if v.disabled || v.delivering() || v.transit.is_some() || v.emergency {
            return false;
        }
        k + 1 >= v.route.len() || self.meso.links[v.route[k + 1]].on
    }

    /// One step of the meso model, after the micro move (time `self.time +
    /// dt`) and an occupancy rebuild.
    pub(crate) fn meso_step(&mut self, dt: f64) {
        if !self.meso.busy() {
            return;
        }
        let now = self.time + dt;
        // Green starts (the signals were updated earlier in this step).
        let ng = self.signals.aspects.len();
        self.meso.green_since.resize(ng, f64::NEG_INFINITY);
        self.meso.last_aspect.resize(ng, false);
        for g in 0..ng {
            let green = self.signals.aspect(g) == crate::signals::Aspect::Green;
            if green && !self.meso.last_aspect[g] {
                self.meso.green_since[g] = self.time;
            }
            self.meso.last_aspect[g] = green;
        }
        // 1. Micro vehicles that leave the micro model: on a meso link, rear
        // off the junction, not in a lane change, and the rest of the way to
        // the link end is in the meso model.
        let mut absorbed = false;
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive || v.lc_from.is_some() || self.net.lanes[v.lane].is_connector() {
                continue;
            }
            let link = v.current_link();
            if !self.meso.links[link].on || v.s < v.driver.length + 0.5 || !self.meso_absorbable(v, v.route_idx) {
                continue;
            }
            let lane = &self.net.lanes[v.lane];
            let v_free = v.driver.desired_speed(lane.speed_limit).max(1.0);
            let ready = now + (lane.length - v.s).max(0.0) / v_free + accel_loss(v.v, v_free, v.driver.idm_a);
            self.release_reservation(id);
            let mut veh = self.vehicles[id].clone();
            veh.committed = None;
            veh.plan_next = None;
            self.vehicles[id].alive = false;
            self.free_ids.push(id);
            let entered = veh.enter_link_time.min(now);
            let ready = ready + self.meso_stop(link, &mut veh, now);
            self.meso_push(link, MesoVehicle { veh, entered, ready, blocked: 0.0 });
            absorbed = true;
        }
        if absorbed {
            self.rebuild_occupancy();
        }
        self.meso_refresh_free();
        self.meso_refresh_walkers();
        // 2. Due vehicles leave their link.
        let alpha = self.params.routing.ema_alpha;
        let sat = MESO_SATURATION_FLOW * self.params.weather.capacity_factor;
        let closures = self.travel_times.closures();
        for link in 0..self.meso.links.len() {
            if self.meso.links[link].queue.is_empty() {
                continue;
            }
            let n_lanes = self.net.links[link].lanes.len() as f64;
            let ml = &mut self.meso.links[link];
            ml.stops.retain(|t| t.1 > now);
            let blocked = ml.stops.iter().filter(|t| t.0 <= now).count() as f64;
            ml.credit = (ml.credit + (n_lanes - blocked).max(0.0) * sat * dt).min(n_lanes.max(1.0));
            let mut used_lanes: Vec<LaneId> = Vec::new();
            // Movements (next link, class) that nobody can make in this step.
            let mut shut: Vec<(LinkId, ModeMask)> = Vec::new();
            let mut i = 0;
            while i < self.meso.links[link].queue.len() {
                if self.meso.links[link].queue[i].ready > now {
                    break;
                }
                // Destination: the trip ends at the link end.
                if self.meso.links[link].queue[i].veh.is_last_link() {
                    let m = self.meso.links[link].queue.remove(i);
                    self.stats.arrived += 1;
                    self.stats.total_travel_time += now - m.veh.depart_time;
                    self.travel_times.observe(link, now - m.entered, alpha);
                    self.meso_leave(link, now, space(&m.veh));
                    continue;
                }
                if closures {
                    self.meso_check_route(link, i);
                }
                let m = &self.meso.links[link].queue[i];
                let next = m.veh.route[m.veh.route_idx + 1];
                let moved = if self.meso.links[link].on && self.meso.links[next].on {
                    let movement = (next, m.veh.class.mask());
                    !shut.contains(&movement)
                        && self.meso_transfer(link, i, now, dt).unwrap_or_else(|| {
                            shut.push(movement);
                            false
                        })
                } else {
                    self.meso_insert_tail(link, i, now, &mut used_lanes)
                };
                if !moved {
                    i += 1;
                }
            }
        }
    }

    /// The planned stop of `veh` on `link`, if any: returns its time (s), and
    /// books the lane that it blocks. The vehicle comes onto the link now.
    fn meso_stop(&mut self, link: LinkId, veh: &mut Vehicle, now: f64) -> f64 {
        let Some(d) = veh.delivery.take_if(|d| d.link == link && d.until.is_none()) else { return 0.0 };
        let v_free = veh.driver.desired_speed(self.net.lanes[self.net.links[link].lanes[0]].speed_limit).max(1.0);
        let from = now + d.s / v_free;
        self.meso.links[link].stops.push((from, from + d.dwell));
        if veh.class == crate::vehicle::VehicleClass::Car {
            self.stats.passenger_stops += 1;
        } else {
            self.stats.deliveries += 1;
        }
        d.dwell + accel_loss(0.0, v_free, veh.driver.idm_a)
    }

    /// Add up the people per hour on each crossing.
    fn meso_refresh_walkers(&mut self) {
        let key = (self.ped_flows.len(), (self.time / WALKERS_EVERY) as u64);
        if self.meso.walkers_of == Some(key) {
            return;
        }
        self.meso.walkers_of = Some(key);
        let mut walkers = vec![0.0; self.net.crossings.len()];
        for &(a, b, rate, start, end) in &self.ped_flows {
            if self.time < start || self.time >= end {
                continue;
            }
            let path = self.walk_paths.entry((a, b)).or_insert_with(|| crate::routing::walk_path(&self.net, a, b));
            for &e in path.iter().flatten() {
                if let Some(x) = self.net.walk_edges[e].crossing {
                    walkers[x] += rate * 3600.0;
                }
            }
        }
        self.meso.walkers = walkers;
        self.meso.next_go.resize(self.net.lanes.len(), f64::NEG_INFINITY);
    }

    /// Capacity of connector `c` as a share of the saturation flow.
    fn meso_turn_factor(&self, c: LaneId) -> f64 {
        let cl = &self.net.lanes[c];
        let from = cl.from_lane.map(|q| self.net.lanes[q].geom.end_dir());
        let base = match cl.turn {
            Turn::Straight => return 1.0,
            Turn::Near => NEAR_TURN_FACTOR,
            Turn::Far | Turn::UTurn => {
                let opposed = cl.conflicts.iter().any(|k| match k.other {
                    PathRef::Lane(o) if k.i_yield => {
                        let other = self.net.lanes[o].from_lane.map(|q| self.net.lanes[q].geom.end_dir());
                        from.zip(other).is_some_and(|(a, b)| a.dot(b) < -0.5)
                    }
                    _ => false,
                });
                if opposed {
                    FAR_TURN_OPPOSED_FACTOR
                } else {
                    FAR_TURN_FACTOR
                }
            }
        };
        // The crossing at the exit (the one at the entry has a red signal).
        let people = cl
            .conflicts
            .iter()
            .filter_map(|k| match k.other {
                PathRef::Crossing(x) if k.my_begin > 0.5 * cl.length => self.meso.walkers.get(x).copied(),
                _ => None,
            })
            .fold(0.0, f64::max);
        let occupied = crossing_occupancy(people * self.demand_factor() / PED_GREEN_SHARE);
        // With more than one lane to turn into, drivers go around people.
        let lanes = cl.to_lane.and_then(|t| self.net.lanes[t].link).map_or(1, |l| self.net.links[l].lanes.len());
        base * (1.0 - if lanes > 1 { 0.6 } else { 1.0 } * occupied)
    }

    fn meso_push(&mut self, link: LinkId, m: MesoVehicle) {
        let q = &mut self.meso.links[link].queue;
        let at = q.partition_point(|x| (x.ready, x.veh.agent_key) < (m.ready, m.veh.agent_key));
        q.insert(at, m);
    }

    fn meso_leave(&mut self, link: LinkId, now: f64, metres: f64) {
        let wave = self.net.links[link].length / MESO_WAVE_SPEED;
        self.meso.links[link].leaving.push_back((now + wave, metres));
    }

    /// Free storage of every meso link: its length per lane times lanes,
    /// less the meso queue, recent leavers (backward wave) and the micro
    /// vehicles on its lanes.
    fn meso_refresh_free(&mut self) {
        let now = self.time;
        for link in 0..self.meso.links.len() {
            let ml = &mut self.meso.links[link];
            while ml.leaving.front().is_some_and(|e| e.0 <= now) {
                ml.leaving.pop_front();
            }
            if !ml.on && ml.queue.is_empty() {
                ml.free = 0.0;
                continue;
            }
            let lanes = &self.net.links[link].lanes;
            let total: f64 = lanes.iter().map(|&q| self.net.lanes[q].length - self.net.lanes[q].opens).sum();
            let micro: f64 =
                lanes.iter().flat_map(|&q| self.occ[q].iter()).filter(|o| o.main).map(|o| o.len + self.vehicles[o.veh].driver.idm_s0).sum();
            let ml = &self.meso.links[link];
            let meso: f64 = ml.queue.iter().map(|m| space(&m.veh)).sum::<f64>() + ml.leaving.iter().map(|e| e.1).sum::<f64>();
            self.meso.links[link].free = total - micro - meso;
        }
    }

    /// A link or a turn of the rest of the route is closed: choose a new
    /// route from this link.
    fn meso_check_route(&mut self, link: LinkId, i: usize) {
        let m = &self.meso.links[link].queue[i];
        let v = &m.veh;
        if !self.route_blocked(&v.route, v.route_idx) {
            return;
        }
        let dest = *v.route.last().unwrap();
        let key = hash_words(&[v.agent_key, self.tick, 0x3E50]);
        if let Some(r) = self.route_over(v.class.mask(), link, v.stop_ahead().filter(|&l| !self.link_closed(l)), dest, key) {
            self.meso.links[link].queue[i].veh.set_route(r);
        }
    }

    /// Queue model junction crossing from meso link `link` to the next meso
    /// link of the route. Returns true if the vehicle moved, and None if no
    /// vehicle can make this movement now (red signal, no capacity).
    fn meso_transfer(&mut self, link: LinkId, i: usize, now: f64, dt: f64) -> Option<bool> {
        let m = &self.meso.links[link].queue[i];
        let v = &m.veh;
        let next = v.route[v.route_idx + 1];
        let mask = v.class.mask();
        // A connector of the movement that the vehicle may use now.
        let mut conn = None;
        let mut any = false;
        for &q in &self.net.links[link].lanes {
            for &c in &self.net.lanes[q].next {
                let cl = &self.net.lanes[c];
                if !cl.allows(mask) || cl.to_lane.and_then(|t| self.net.lanes[t].link) != Some(next) {
                    continue;
                }
                any = true;
                let green = cl.signal_group.is_none_or(|g| {
                    self.signals.aspect(g) == crate::signals::Aspect::Green
                        && now - self.meso.green_since.get(g).copied().unwrap_or(f64::NEG_INFINITY) >= START_UP_LOST_TIME
                });
                if green && conn.is_none() && self.meso.next_go[c] <= now {
                    conn = Some(c);
                }
            }
        }
        if !any {
            // No movement for this class (should not happen on a route):
            // go back to the micro model at the link end.
            let mut used = Vec::new();
            return Some(self.meso_insert_tail(link, i, now, &mut used));
        }
        let c = conn?;
        let cl = &self.net.lanes[c];
        let mut factor = self.meso_turn_factor(c);
        if self.net.links[link].sign != Sign::None && cl.signal_group.is_none() {
            factor *= MINOR_APPROACH_FACTOR;
        }
        // A cost above the credit cap (one-lane link, slow movement) is paid
        // from a full credit, which then goes below zero: the mean rate is
        // still capacity times the factor.
        let cost = 1.0 / factor;
        let cap = (self.net.links[link].lanes.len() as f64).max(1.0);
        if self.meso.links[link].credit < cost.min(cap) {
            return None;
        }
        let need = space(&self.meso.links[link].queue[i].veh);
        if self.meso.links[next].free < need {
            let m = &mut self.meso.links[link].queue[i];
            m.blocked += dt;
            if m.blocked < MESO_GRIDLOCK_WAIT {
                return Some(false);
            }
            self.stats.deadlock_tokens += 1;
        }
        self.meso.links[link].credit -= cost;
        // One lane: a slow turn does not get the capacity of the others.
        let headway = 1.0 / (MESO_SATURATION_FLOW * self.params.weather.capacity_factor * factor);
        self.meso.next_go[c] = self.meso.next_go[c].max(now - dt) + headway;
        let mut m = self.meso.links[link].queue.remove(i);
        self.travel_times.observe(link, now - m.entered, self.params.routing.ema_alpha);
        self.meso_leave(link, now, need);
        m.veh.route_idx += 1;
        m.veh.enter_link_time = now;
        let to = self.net.lanes[c].to_lane.unwrap();
        let limit = self.net.lanes[to].speed_limit;
        let v_free = m.veh.driver.desired_speed(limit).max(1.0);
        let dist = self.net.lanes[c].length + self.net.lanes[to].length;
        // A vehicle that had to wait starts from a stop.
        let v_start = if now - m.ready > 1.0 { 0.0 } else { v_free };
        m.ready = now + dist / v_free + accel_loss(v_start, v_free, m.veh.driver.idm_a);
        m.ready += self.meso_stop(next, &mut m.veh, now);
        m.entered = now;
        m.blocked = 0.0;
        self.meso.links[next].free -= need;
        self.meso_push(next, m);
        Some(true)
    }

    /// Put meso vehicle `i` of `link` back into the micro model before the
    /// link end, in a lane that leads on along its route. Returns true if it
    /// moved.
    fn meso_insert_tail(&mut self, link: LinkId, i: usize, now: f64, used_lanes: &mut Vec<LaneId>) -> bool {
        if self.meso.links[link].credit < 1.0 {
            return false;
        }
        let v = &self.meso.links[link].queue[i].veh;
        let mut best: Option<(f64, LaneId, f64, f64)> = None;
        for &q in &self.net.links[link].lanes {
            let l = &self.net.lanes[q];
            if !l.allows(v.class.mask()) || used_lanes.contains(&q) {
                continue;
            }
            if self.lane_cost_for(v.class, &v.route, v.route_idx, q, None, 0, None).0 != 0 {
                continue;
            }
            let s = (l.length - MESO_TAIL).max(l.opens + v.driver.length + 0.5).min(l.length);
            if let Some((speed, gap)) = self.meso_gap(v, q, s) {
                if best.is_none_or(|b| gap > b.0) {
                    best = Some((gap, q, s, speed));
                }
            }
        }
        let Some((_, lane, s, speed)) = best else { return false };
        used_lanes.push(lane);
        self.meso.links[link].credit -= 1.0;
        let m = self.meso.links[link].queue.remove(i);
        self.meso_leave(link, now, space(&m.veh));
        self.meso_place(m.veh, lane, s, speed);
        true
    }

    /// Speed for vehicle `v` put with its front at `s` on `lane`, and the
    /// gap ahead; None if there is no room: no overlap, a gap of s0 + 1 m to
    /// the vehicle ahead, room for the vehicles behind (as for a spawn) and
    /// room to stop at the lane end.
    fn meso_gap(&self, v: &Vehicle, lane: LaneId, s: f64) -> Option<(f64, f64)> {
        self.place_gap(v, lane, s, f64::INFINITY)
    }

    /// `meso_gap` with the speed at most `max_speed`.
    pub(crate) fn place_gap(&self, v: &Vehicle, lane: LaneId, s: f64, max_speed: f64) -> Option<(f64, f64)> {
        let d = &v.driver;
        let l = &self.net.lanes[lane];
        let mut speed = d.desired_speed(l.speed_limit).min(max_speed);
        speed = speed.min((2.0 * d.idm_b * (l.length - s - 1.0).max(0.0)).sqrt());
        let mut gap_ahead = f64::INFINITY;
        let mut followers: Vec<(f64, f64)> = Vec::new();
        for o in &self.occ[lane] {
            if o.pos - o.len >= s {
                let gap = o.pos - o.len - s;
                if gap < d.idm_s0 + 1.0 {
                    return None;
                }
                if gap < gap_ahead {
                    gap_ahead = gap;
                    speed = speed.min((o.v * o.v + 2.0 * d.idm_b * (gap - d.idm_s0)).sqrt());
                }
            } else if o.pos <= s - d.length {
                followers.push((s - d.length - o.pos, o.v));
            } else {
                return None;
            }
        }
        let b_safe = self.params.mobil.b_safe;
        let need = |vf: f64, v: f64| SPAWN_MIN_GAP + vf * SPAWN_TIME_GAP + (vf - v).max(0.0).powi(2) / (2.0 * b_safe);
        if followers.iter().any(|&(gap, vf)| gap < need(vf, speed)) {
            return None;
        }
        // Near the lane start: the road users still on the connectors.
        if s - d.length < 60.0 && !self.upstream_clear_at(lane, s - d.length, speed) {
            return None;
        }
        Some((speed.max(0.0), gap_ahead))
    }

    /// Like `upstream_clear`, with the rear of the new vehicle at `rear`.
    fn upstream_clear_at(&self, lane: LaneId, rear: f64, v: f64) -> bool {
        let need = |vf: f64| SPAWN_MIN_GAP + vf * SPAWN_TIME_GAP + (vf - v).max(0.0).powi(2) / (2.0 * self.params.mobil.b_safe);
        for &c in &self.net.lanes[lane].prev {
            let cl = &self.net.lanes[c];
            if self.occ[c].iter().any(|o| rear + cl.length - o.pos < need(o.v)) {
                return false;
            }
            let Some(from) = cl.from_lane.filter(|_| cl.is_connector()) else { continue };
            let fl = self.net.lanes[from].length;
            if self.occ[from]
                .iter()
                .any(|o| o.main && self.vehicles[o.veh].plan_next == Some(c) && rear + cl.length + fl - o.pos < need(o.v))
            {
                return false;
            }
        }
        true
    }

    /// Put a meso vehicle back into the vehicle list on `lane` at `s`.
    pub(crate) fn meso_place(&mut self, mut veh: Vehicle, lane: LaneId, s: f64, speed: f64) -> VehicleId {
        let id = self.free_ids.pop().unwrap_or(self.vehicles.len());
        veh.id = id;
        veh.alive = true;
        veh.lane = lane;
        veh.s = s;
        veh.v = speed;
        veh.a = 0.0;
        veh.lat = if veh.class.is_micro() { self.kerb_lat(lane, veh.driver.width) } else { 0.0 };
        veh.lc_from = None;
        veh.lc_aborted = false;
        veh.in_gap = false;
        veh.oncoming = None;
        veh.aside = None;
        veh.lc_side = 0.0;
        veh.plan_next = None;
        veh.committed = None;
        veh.amber_go = None;
        veh.stopped_at_line = false;
        veh.wait_time = 0.0;
        veh.stuck_time = 0.0;
        veh.tail = [None, None];
        veh.reservation = None;
        let k = veh.route_idx;
        if id == self.vehicles.len() {
            self.vehicles.push(veh);
        } else {
            self.vehicles[id] = veh;
        }
        if self.accel.len() < self.vehicles.len() {
            self.accel.resize(self.vehicles.len(), 0.0);
        }
        let pn = self.next_on_route(id, lane, k);
        self.vehicles[id].plan_next = pn;
        self.push_occ(id);
        self.occ[lane].sort_by(|a, b| b.pos.partial_cmp(&a.pos).unwrap().then(a.veh.cmp(&b.veh)));
        id
    }

    /// A link leaves the meso model: put its vehicles on the lanes at the
    /// place they have reached (the ones waiting at the end form the queue
    /// back from the end) where there is room.
    fn meso_materialize(&mut self, link: LinkId) {
        let now = self.time;
        let mut queue = std::mem::take(&mut self.meso.links[link].queue);
        // Front first: the vehicles that have gone furthest.
        queue.sort_by(|a, b| a.ready.partial_cmp(&b.ready).unwrap().then(a.veh.agent_key.cmp(&b.veh.agent_key)));
        let mut keep = Vec::new();
        let mut placed = false;
        for m in queue {
            let span = (m.ready - m.entered).max(1e-9);
            let frac = ((now - m.entered) / span).clamp(0.0, 1.0);
            let mut done = false;
            let lanes = self.net.links[link].lanes.clone();
            // Preferred lanes first (the ones that lead on along the route).
            let mut order: Vec<(i32, LaneId)> = lanes
                .iter()
                .filter(|&&q| self.net.lanes[q].allows(m.veh.class.mask()))
                .map(|&q| (self.lane_cost_for(m.veh.class, &m.veh.route, m.veh.route_idx, q, None, 0, None).0, q))
                .collect();
            order.sort();
            'lanes: for (_, q) in order {
                let len = self.net.lanes[q].length;
                let lo = self.net.lanes[q].opens + m.veh.driver.length + 0.5;
                if lo > len {
                    continue;
                }
                // (At the stop line: past it, a long truck that turns can
                // need the room.)
                let hi = (len - self.net.lanes[q].stop_back.max(1.0)).max(lo);
                let mut s = (lo + frac * (hi - lo)).clamp(lo, hi);
                // Back along the lane in steps until there is room.
                while s >= lo {
                    if let Some((speed, _)) = self.meso_gap(&m.veh, q, s) {
                        let speed = if frac >= 1.0 { 0.0 } else { speed };
                        self.meso_place(m.veh.clone(), q, s, speed);
                        done = true;
                        placed = true;
                        break 'lanes;
                    }
                    s -= 4.0;
                }
            }
            if !done {
                keep.push(m);
            }
        }
        self.meso.links[link].queue = keep;
        if placed {
            self.rebuild_occupancy();
        }
    }
}
