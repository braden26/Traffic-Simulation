//! The microscopic simulation: vehicles on the lane graph, pedestrians on the
//! walk graph, signals, and transit.
//!
//! One step (fixed `dt`, default 0.25 s):
//! 1. demand -> spawn queues
//! 2. lane occupancy index (sorted per lane), plans, crossing occupancy
//! 3. signal detection and controllers
//! 4. pedestrians (crossing permission, movement)
//! 5. junction permissions for vehicles (sequential, deterministic order)
//! 6. accelerations from a read-only view of the state (IIDM + ACC)
//! 7. lane changes (MOBIL), then accelerations again if any change happened
//! 8. lateral movement, ballistic integration, lane transitions
//! 9. transit dwell, spawning, rail
//! 10. safety check (overlap counter)

use crate::car_following::{acc as acc_model, ballistic, iidm_free, Idm};
use crate::lane_change::{mobil_incentive, mobil_safe, MobilDecision, MobilInput, MobilRule};
use crate::network::{modes, CrossingId, LaneId, LaneKind, LinkId, Network, PathRef};
use crate::params::Params;
use crate::pedestrian::{Ped, PedId};
use crate::rail::RailSystem;
use crate::rng::{hash_words, keyed_u01, stream, SplitMix64};
use crate::routing::{route, TravelTimes};
use crate::signals::{Aspect, Controller, GroupDemand, Signals};
use crate::transit::{Line, LineId, Stop, StopId};
use crate::vehicle::{Driver, DriverType, TransitState, Vehicle, VehicleClass, VehicleId};
use serde::{Deserialize, Serialize};
use std::collections::VecDeque;

/// One entry of the per-lane occupancy index.
#[derive(Clone, Copy, Debug)]
pub struct Occ {
    pub veh: VehicleId,
    /// Front position in this lane's coordinates (m).
    pub pos: f64,
    /// Lateral offset in this lane's frame (m).
    pub lat: f64,
    pub len: f64,
    pub width: f64,
    pub v: f64,
    pub a: f64,
    pub micro: bool,
    /// Main entry (the vehicle's own lane), not a shadow or a tail.
    pub main: bool,
    /// Diverge copy: the body is on a sibling connector in their shared start
    /// zone. It blocks followers and lateral moves, but it is not a user of
    /// this connector's conflict areas.
    pub diverge: bool,
}

/// Pedestrian on or near a crossing, in the crossing's a->b frame.
#[derive(Clone, Copy, Debug)]
pub struct PedOcc {
    pub ped: PedId,
    pub s: f64,
    /// +1 walking a->b, -1 walking b->a.
    pub dir: f64,
    pub speed: f64,
    pub radius: f64,
    pub on: bool,
    pub committed: bool,
    pub waiting: bool,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Stats {
    pub spawned: u64,
    pub arrived: u64,
    pub total_travel_time: f64,
    pub overlaps: u64,
    pub forced_entries: u64,
    pub red_runs: u64,
    pub teleported: u64,
    pub deadlock_tokens: u64,
    pub lane_changes: u64,
    pub ped_spawned: u64,
    pub ped_arrived: u64,
    pub ped_red_violations: u64,
    pub boardings: u64,
    pub alightings: u64,
    pub unroutable: u64,
    /// Vehicles that gave up a failed mandatory lane change and took another route.
    pub stranded_reroutes: u64,
    /// Steps x conflict areas where two vehicles on crossing connectors were
    /// inside the same conflict area at the same time (should be 0).
    pub conflict_overlaps: u64,
    /// Steps x conflict areas where a vehicle and a pedestrian were inside the
    /// same crossing conflict area at the same time (should be 0).
    pub ped_conflicts: u64,
}

#[derive(Clone, Debug)]
struct SpawnReq {
    class: VehicleClass,
    route: Vec<LinkId>,
    line: Option<LineId>,
}

#[derive(Clone, Debug)]
struct Flow {
    origin: LinkId,
    dest: LinkId,
    class: VehicleClass,
    rate: f64, // veh/s
    start: f64,
    end: f64,
    id: u64,
}

#[derive(Clone, Debug)]
struct PendingTrip {
    time: f64,
    class: VehicleClass,
    origin: LinkId,
    dest: LinkId,
}

pub struct Simulation {
    pub params: Params,
    pub net: Network,
    pub signals: Signals,
    pub time: f64,
    pub tick: u64,
    pub seed: u64,
    pub vehicles: Vec<Vehicle>,
    free_ids: Vec<VehicleId>,
    next_key: u64,
    pub(crate) occ: Vec<Vec<Occ>>,
    pub(crate) reserved: Vec<f64>,
    pub(crate) conn_last_entry: Vec<f64>,
    pub peds: Vec<Ped>,
    pub(crate) crossing_occ: Vec<Vec<PedOcc>>,
    pub stops: Vec<Stop>,
    pub lines: Vec<Line>,
    pub travel_times: TravelTimes,
    spawn_queue: Vec<VecDeque<SpawnReq>>,
    pending: Vec<PendingTrip>,
    flows: Vec<Flow>,
    pub(crate) ped_flows: Vec<(usize, usize, f64, f64, f64)>,
    pub stats: Stats,
    pub(crate) accel: Vec<f64>,
    courtesy: Vec<(LaneId, VehicleId)>,
    pub(crate) token: Vec<Option<VehicleId>>,
    pub rail: RailSystem,
    pub(crate) group_demand: Vec<GroupDemand>,
}

impl Simulation {
    pub fn new(net: Network, params: Params, seed: u64) -> Self {
        let problems = params.validate();
        assert!(problems.is_empty(), "invalid parameters: {problems:?}");
        let nl = net.lanes.len();
        let signals = Signals::new(&net);
        let tt = TravelTimes::new(&net);
        let nlinks = net.links.len();
        let ncross = net.crossings.len();
        let nnodes = net.nodes.len();
        Simulation {
            params,
            signals,
            time: 0.0,
            tick: 0,
            seed,
            vehicles: Vec::new(),
            free_ids: Vec::new(),
            next_key: 0,
            occ: vec![Vec::new(); nl],
            reserved: vec![0.0; nl],
            conn_last_entry: vec![f64::NEG_INFINITY; nl],
            peds: Vec::new(),
            crossing_occ: vec![Vec::new(); ncross],
            stops: Vec::new(),
            lines: Vec::new(),
            travel_times: tt,
            spawn_queue: vec![VecDeque::new(); nlinks],
            pending: Vec::new(),
            flows: Vec::new(),
            ped_flows: Vec::new(),
            stats: Stats::default(),
            accel: Vec::new(),
            courtesy: Vec::new(),
            token: vec![None; nnodes],
            rail: RailSystem::default(),
            group_demand: Vec::new(),
            net,
        }
    }

    pub fn dt(&self) -> f64 {
        self.params.sim.dt
    }

    // ------------------------------------------------------------------
    // Setup API
    // ------------------------------------------------------------------

    /// Add a signal controller (see `signals::auto_plan`).
    pub fn add_controller(&mut self, c: Controller) {
        self.signals.sync_groups(&self.net);
        self.signals.controllers.push(c);
        let last = self.signals.controllers.len() - 1;
        self.signals.controllers[last].write_aspects(&mut self.signals.aspects);
    }

    /// Schedule one vehicle trip.
    pub fn add_trip(&mut self, class: VehicleClass, origin: LinkId, dest: LinkId, depart: f64) {
        self.pending.push(PendingTrip { time: depart, class, origin, dest });
        self.pending.sort_by(|a, b| b.time.partial_cmp(&a.time).unwrap());
    }

    /// Poisson flow of vehicles (veh/h) between start and end time.
    pub fn add_flow(&mut self, class: VehicleClass, origin: LinkId, dest: LinkId, veh_per_hour: f64, start: f64, end: f64) {
        let id = self.flows.len() as u64;
        self.flows.push(Flow { origin, dest, class, rate: veh_per_hour / 3600.0, start, end, id });
    }

    pub fn add_stop(&mut self, name: &str, lane: LaneId, pos: f64, bay: bool) -> StopId {
        assert!(self.net.lanes[lane].kind == LaneKind::Road, "stops must be on link lanes");
        let id = self.stops.len();
        self.stops.push(Stop { id, name: name.into(), lane, pos, bay, waiting: vec![], arrival_rate: vec![] });
        id
    }

    pub fn add_line(&mut self, mut line: Line) -> LineId {
        line.id = self.lines.len();
        for &s in &line.stops {
            let link = self.net.lanes[self.stops[s].lane].link.unwrap();
            assert!(line.route.contains(&link), "stop {s} is not on the line route");
        }
        self.lines.push(line);
        self.lines.len() - 1
    }

    /// Passenger arrival rate (passengers per hour) at a stop for a line.
    pub fn set_stop_demand(&mut self, stop: StopId, line: LineId, pax_per_hour: f64) {
        let st = &mut self.stops[stop];
        st.arrival_rate.retain(|r| r.0 != line);
        st.arrival_rate.push((line, pax_per_hour / 3600.0));
    }

    /// Put a transit vehicle of `line` into the spawn queue now.
    pub fn dispatch(&mut self, line: LineId) {
        let l = &self.lines[line];
        let origin = l.route[0];
        self.spawn_queue[origin].push_back(SpawnReq { class: l.class, route: l.route.clone(), line: Some(line) });
    }

    // ------------------------------------------------------------------
    // Main step
    // ------------------------------------------------------------------

    pub fn step(&mut self) {
        let dt = self.dt();
        self.generate_demand(dt);
        self.drift_time_gaps(dt);
        self.rebuild_occupancy();
        self.update_plans();
        self.build_crossing_occ();
        self.update_signals(dt);
        self.update_peds(dt);
        self.build_crossing_occ();
        self.junction_permissions(dt);
        self.compute_accels();
        if self.lane_changes() {
            self.rebuild_occupancy();
            self.compute_accels();
        }
        self.lateral_update(dt);
        self.integrate(dt);
        self.transit_update(dt);
        self.spawn();
        let t = self.time;
        self.rail.step(dt, t, &self.params, self.seed);
        self.rebuild_occupancy();
        self.safety_check();
        self.time += dt;
        self.tick += 1;
    }

    pub fn run_for(&mut self, seconds: f64) {
        let n = (seconds / self.dt()).round() as u64;
        for _ in 0..n {
            self.step();
        }
    }

    pub fn active_vehicles(&self) -> usize {
        self.vehicles.iter().filter(|v| v.alive).count()
    }

    pub fn active_peds(&self) -> usize {
        self.peds.iter().filter(|p| p.alive).count()
    }

    /// Hash of the full dynamic state (for determinism tests).
    pub fn state_hash(&self) -> u64 {
        let mut words = vec![self.tick];
        for v in &self.vehicles {
            if v.alive {
                words.extend([v.id as u64, v.lane as u64, v.s.to_bits(), v.v.to_bits(), v.lat.to_bits()]);
            }
        }
        for p in &self.peds {
            if p.alive {
                words.extend([p.id as u64, p.pos.x.to_bits(), p.pos.y.to_bits()]);
            }
        }
        for t in &self.rail.trains {
            words.extend([t.pos.to_bits(), t.v.to_bits()]);
        }
        hash_words(&words)
    }

    // ------------------------------------------------------------------
    // Demand and spawning
    // ------------------------------------------------------------------

    fn generate_demand(&mut self, dt: f64) {
        // Scheduled trips.
        while let Some(t) = self.pending.last() {
            if t.time > self.time {
                break;
            }
            let t = self.pending.pop().unwrap();
            self.queue_trip(t.class, t.origin, t.dest);
        }
        // Poisson flows: keyed RNG per flow and tick.
        for i in 0..self.flows.len() {
            let f = self.flows[i].clone();
            if self.time < f.start || self.time >= f.end {
                continue;
            }
            let mut rng = SplitMix64::keyed(&[self.seed, stream::DEMAND, f.id, self.tick]);
            let n = rng.poisson(f.rate * dt);
            for _ in 0..n {
                self.queue_trip(f.class, f.origin, f.dest);
            }
        }
        // Pedestrian flows.
        for i in 0..self.ped_flows.len() {
            let (a, b, rate, start, end) = self.ped_flows[i];
            if self.time < start || self.time >= end {
                continue;
            }
            let mut rng = SplitMix64::keyed(&[self.seed, stream::DEMAND, 1_000_000 + i as u64, self.tick]);
            let n = rng.poisson(rate * dt);
            for _ in 0..n {
                self.spawn_ped(a, b, None);
            }
        }
        // Transit passenger arrivals.
        for s in 0..self.stops.len() {
            for k in 0..self.stops[s].arrival_rate.len() {
                let (line, rate) = self.stops[s].arrival_rate[k];
                let mut rng = SplitMix64::keyed(&[self.seed, stream::TRANSIT, s as u64, line as u64, self.tick]);
                let n = rng.poisson(rate * dt);
                if n > 0 {
                    self.stops[s].add_waiting(line, n);
                }
            }
        }
    }

    fn queue_trip(&mut self, class: VehicleClass, origin: LinkId, dest: LinkId) {
        let key = self.next_key;
        match route(&self.net, &self.travel_times, &self.params.routing, class.mask(), origin, dest, self.seed, key) {
            Some(r) => self.spawn_queue[origin].push_back(SpawnReq { class, route: r, line: None }),
            None => self.stats.unroutable += 1,
        }
        self.next_key += 1;
    }

    fn spawn(&mut self) {
        for link in 0..self.spawn_queue.len() {
            // At most one vehicle per lane per step.
            let mut used: Vec<LaneId> = Vec::new();
            while let Some(req) = self.spawn_queue[link].front().cloned() {
                let key = self.next_key;
                let mut rng = SplitMix64::keyed(&[self.seed, stream::SPAWN_PARAMS, key]);
                let driver = Driver::sample(req.class, &self.params, &mut rng);
                let Some((lane, v0)) = self.find_insert_lane(link, &req, &driver, &used) else { break };
                self.spawn_queue[link].pop_front();
                used.push(lane);
                self.next_key += 1;
                self.insert_vehicle(req, driver, lane, v0, key);
            }
        }
    }

    fn find_insert_lane(&self, link: LinkId, req: &SpawnReq, d: &Driver, used: &[LaneId]) -> Option<(LaneId, f64)> {
        let m = req.class.mask();
        let mut best: Option<(i32, LaneId, f64)> = None;
        for &lane in &self.net.links[link].lanes {
            let l = &self.net.lanes[lane];
            if !l.allows(m) || used.contains(&lane) {
                continue;
            }
            // Free space at the lane start.
            let mut rear_most = f64::INFINITY;
            let mut lead_v = f64::INFINITY;
            for o in &self.occ[lane] {
                if o.pos - o.len < rear_most {
                    rear_most = o.pos - o.len;
                    lead_v = o.v;
                }
            }
            let gap = rear_most - d.length;
            if gap < d.idm_s0 + 1.0 {
                continue;
            }
            let v_des = d.desired_speed(l.speed_limit);
            let v_safe = (2.0 * d.idm_b * (gap - d.idm_s0).max(0.0)).sqrt();
            let v = v_des.min(v_safe).min(if gap < 3.0 * v_des { lead_v } else { f64::INFINITY }).max(0.0);
            let cost = self.lane_cost_for(req.class, &req.route, 0, lane, req.line, 0).0;
            let score = cost * 1000 - (gap.min(500.0) as i32);
            if best.map_or(true, |(s, _, _)| score < s) {
                best = Some((score, lane, v));
            }
        }
        best.map(|(_, l, v)| (l, v))
    }

    fn insert_vehicle(&mut self, req: SpawnReq, driver: Driver, lane: LaneId, v: f64, key: u64) {
        let id = self.free_ids.pop().unwrap_or(self.vehicles.len());
        let transit = req.line.map(|l| {
            let line = &self.lines[l];
            TransitState { line: l, next_stop: 0, load: 0, capacity: line.capacity, seats: line.seats, dwell: None, in_bay: false }
        });
        let lat = if req.class.is_micro() { self.kerb_lat(lane, driver.width) } else { 0.0 };
        let veh = Vehicle {
            id,
            alive: true,
            class: req.class,
            lane,
            s: driver.length,
            v,
            a: 0.0,
            lat,
            lc_from: None,
            last_lc_time: f64::NEG_INFINITY,
            route: req.route,
            route_idx: 0,
            plan_next: None,
            committed: None,
            amber_go: None,
            stopped_at_line: false,
            stop_time: 0.0,
            wait_time: 0.0,
            tail: [None, None],
            depart_time: self.time,
            enter_link_time: self.time,
            stuck_time: 0.0,
            transit,
            reservation: None,
            lc_side: 0.0,
            agent_key: key,
            driver,
        };
        if id == self.vehicles.len() {
            self.vehicles.push(veh);
        } else {
            self.vehicles[id] = veh;
        }
        self.stats.spawned += 1;
        let pn = self.next_on_route(id, lane, 0);
        self.vehicles[id].plan_next = pn;
        self.push_occ(id);
    }

    fn remove_vehicle(&mut self, id: VehicleId) {
        self.release_reservation(id);
        self.vehicles[id].alive = false;
        self.free_ids.push(id);
    }

    pub(crate) fn release_reservation(&mut self, id: VehicleId) {
        if let Some((lane, m)) = self.vehicles[id].reservation.take() {
            self.reserved[lane] = (self.reserved[lane] - m).max(0.0);
        }
    }

    // ------------------------------------------------------------------
    // Occupancy index
    // ------------------------------------------------------------------

    fn push_occ(&mut self, id: VehicleId) {
        let v = &self.vehicles[id];
        if v.transit.as_ref().map_or(false, |t| t.in_bay) {
            return;
        }
        let base = Occ {
            veh: id,
            pos: v.s,
            lat: v.lat,
            len: v.driver.length,
            width: v.driver.width,
            v: v.v,
            a: v.a,
            micro: v.class.is_micro(),
            main: true,
            diverge: false,
        };
        self.occ[v.lane].push(base);
        if let Some(from) = v.lc_from {
            let scale = self.net.lanes[from].length / self.net.lanes[v.lane].length;
            let spacing = self.net.lane_spacing(from, v.lane);
            let e = Occ { pos: v.s * scale, lat: v.lat + v.lc_side * spacing, main: false, ..base };
            self.occ[from].push(e);
        }
        // Diverge zone: a body in the shared start zone of two connectors from
        // one lane also occupies the sibling connector (same position).
        // Position and lateral offset are measured in the sibling's own frame
        // (the paths separate inside the zone; a kerb-side rider on a far turn
        // swings across the straight path).
        for &(other, z) in &self.net.lanes[v.lane].diverge {
            if v.s - v.driver.length < z {
                let (front, _) = self.net.lane_pose(v.lane, v.s, v.lat);
                let (s_o, left) = self.net.lanes[other].geom.project(front);
                let lat_o = -self.net.kerb_sign() * left;
                self.occ[other].push(Occ { pos: s_o, lat: lat_o, main: false, diverge: true, ..base });
            }
        }
        // Tails: the body may extend back over up to two previous lanes.
        let mut back = v.s - v.driver.length;
        let mut offset = 0.0;
        for t in v.tail.iter().flatten() {
            if back >= 0.0 {
                break;
            }
            let tl = self.net.lanes[*t].length;
            offset += tl;
            let e = Occ { pos: v.s + offset, main: false, ..base };
            self.occ[*t].push(e);
            back += tl;
        }
    }

    pub(crate) fn rebuild_occupancy(&mut self) {
        for o in &mut self.occ {
            o.clear();
        }
        for id in 0..self.vehicles.len() {
            if self.vehicles[id].alive {
                self.push_occ(id);
            }
        }
        for o in &mut self.occ {
            // Descending by front position; ties by id for determinism.
            o.sort_by(|a, b| b.pos.partial_cmp(&a.pos).unwrap().then(a.veh.cmp(&b.veh)));
        }
    }

    /// Lateral overlap test between a vehicle and an occupancy entry.
    pub(crate) fn lat_overlap(&self, me: &Vehicle, my_lat: f64, o: &Occ) -> bool {
        // Two motor vehicles in one lane always interact: a car that has begun a
        // lane change is committed to the target lane (MOBIL assumes the new
        // follower reacts at once), and its shadow stays in the old lane until
        // the change ends. Lateral filtering applies only to micro-vehicles.
        if !me.class.is_micro() && !o.micro {
            return true;
        }
        let cp = &self.params.cyclist;
        let clearance = match (me.class.is_micro(), o.micro) {
            (true, true) => cp.bike_bike_clearance,
            (false, true) => me.driver.pass_clearance,
            (true, false) => 0.3,
            (false, false) => unreachable!(),
        };
        (my_lat - o.lat).abs() < (me.driver.width + o.width) / 2.0 + clearance
    }

    /// Lateral offset of a micro-vehicle riding near the kerb.
    pub(crate) fn kerb_lat(&self, lane: LaneId, width: f64) -> f64 {
        let w = self.net.lanes[lane].width;
        (-w / 2.0 + self.params.cyclist.kerb_margin + width / 2.0).min(0.0)
    }

    // ------------------------------------------------------------------
    // Route plans and lane choice
    // ------------------------------------------------------------------

    /// Lane-change cost on link `route[k]` from `lane`: (number of changes,
    /// direction +1 = towards centre, -1 = towards kerb, 0 = none).
    pub(crate) fn lane_cost_for(&self, class: VehicleClass, route: &[LinkId], k: usize, lane: LaneId, line: Option<LineId>, next_stop: usize) -> (i32, i32) {
        let link = route[k];
        let m = class.mask();
        let lanes = &self.net.links[link].lanes;
        let my_idx = self.net.lanes[lane].index as i32;
        // Transit: the next stop on this link fixes the lane.
        if let Some(li) = line {
            let l = &self.lines[li];
            if next_stop < l.stops.len() {
                let st = &self.stops[l.stops[next_stop]];
                if self.net.lanes[st.lane].link == Some(link) {
                    let j = self.net.lanes[st.lane].index as i32;
                    return ((my_idx - j).abs(), (j - my_idx).signum());
                }
            }
        }
        let good = |j: LaneId| -> bool {
            let l = &self.net.lanes[j];
            if !l.allows(m) {
                return false;
            }
            if k + 1 >= route.len() {
                return true;
            }
            l.next.iter().any(|&c| {
                let cl = &self.net.lanes[c];
                cl.allows(m) && self.net.lanes[cl.to_lane.unwrap()].link == Some(route[k + 1])
            })
        };
        let dedicated_micro = class.is_micro() && lanes.iter().any(|&j| good(j) && self.net.lanes[j].modes & modes::MOTOR == 0);
        let mut best = (i32::MAX, 0);
        for &j in lanes {
            if !good(j) {
                continue;
            }
            let jl = &self.net.lanes[j];
            let pref = if dedicated_micro && jl.modes & modes::MOTOR != 0 { 1 } else { 0 };
            let c = (my_idx - jl.index as i32).abs() + pref;
            if c < best.0 {
                best = (c, (jl.index as i32 - my_idx).signum());
            }
        }
        if best.0 == i32::MAX {
            (1000, 0)
        } else {
            best
        }
    }

    pub(crate) fn lane_cost(&self, id: VehicleId, lane: LaneId) -> (i32, i32) {
        let v = &self.vehicles[id];
        let (line, ns) = v.transit.as_ref().map_or((None, 0), |t| (Some(t.line), t.next_stop));
        self.lane_cost_for(v.class, &v.route, v.route_idx, lane, line, ns)
    }

    /// Next lane on the route after `lane`, where `k` is the route index of
    /// the link that `lane` belongs to (or that the connector leaves).
    pub(crate) fn next_on_route(&self, id: VehicleId, lane: LaneId, k: usize) -> Option<LaneId> {
        let l = &self.net.lanes[lane];
        if l.is_connector() {
            return l.to_lane;
        }
        let v = &self.vehicles[id];
        if k + 1 >= v.route.len() {
            return None;
        }
        let m = v.class.mask();
        let target = v.route[k + 1];
        let (line, ns) = v.transit.as_ref().map_or((None, 0), |t| (Some(t.line), t.next_stop));
        let mut best: Option<(i32, usize, LaneId)> = None;
        for &c in &l.next {
            let cl = &self.net.lanes[c];
            if !cl.allows(m) {
                continue;
            }
            let to = cl.to_lane.unwrap();
            if self.net.lanes[to].link != Some(target) {
                continue;
            }
            let cost = self.lane_cost_for(v.class, &v.route, k + 1, to, line, ns).0;
            let load = self.occ[to].len();
            if best.map_or(true, |(bc, bl, bid)| (cost, load, c) < (bc, bl, bid)) {
                best = Some((cost, load, c));
            }
        }
        best.map(|b| b.2)
    }

    fn update_plans(&mut self) {
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive {
                continue;
            }
            let v = &self.vehicles[id];
            // A committed vehicle keeps its plan.
            if v.committed.is_some() && v.plan_next == v.committed {
                continue;
            }
            let mut pn = self.next_on_route(id, v.lane, v.route_idx);
            if pn.is_none() && self.is_stranded(id) {
                if self.reroute_from_lane(id) {
                    self.stats.stranded_reroutes += 1;
                    pn = self.next_on_route(id, self.vehicles[id].lane, self.vehicles[id].route_idx);
                }
            }
            self.vehicles[id].plan_next = pn;
        }
    }

    // ------------------------------------------------------------------
    // Longitudinal model on a path
    // ------------------------------------------------------------------

    /// Acceleration of vehicle `id` if it were on `lane0` at `pos0` with
    /// lateral offset `lat`. Walks the planned path ahead and takes the
    /// minimum over all constraints. Returns (acc, gap to the vehicle leader).
    pub(crate) fn path_accel(&self, id: VehicleId, lane0: LaneId, pos0: f64, lat: f64) -> (f64, f64) {
        let v = &self.vehicles[id];
        let d = &v.driver;
        let p: Idm = d.idm();
        let speed = v.v;
        let v0 = d.desired_speed(self.net.lanes[lane0].speed_limit);
        let mut acc = iidm_free(&p, speed, v0).clamp(-p.b_max, p.a);
        let mut leader_gap = f64::INFINITY;
        let look = (speed * 8.0 + speed * speed / (2.0 * p.b) + 40.0).min(400.0);
        let mut lane = lane0;
        let mut base = -pos0;
        let mut k = v.route_idx;
        let mut first = true;
        let mut found = false;
        let emit = |gap: f64, vl: f64, al: f64, acc: &mut f64| {
            let a = acc_model(&p, speed, v0, gap, vl, al);
            if a < *acc {
                *acc = a;
            }
        };
        // Fixed stop point `dist` ahead of the front (stop line, conflict zone,
        // transit stop). The IDM gap is dist + s0 - margin so that the model
        // stops `margin` before the point. The CAH part of the ACC blend
        // treats that s0 as free space, so with a large s0 the blend can brake
        // too softly and overshoot. If the kinematic deceleration needed to
        // stop at the point exceeds the comfortable b, use it (capped at b_max).
        let emit_stop = |dist: f64, margin: f64, acc: &mut f64| {
            let mut a = acc_model(&p, speed, v0, dist + p.s0 - margin, 0.0, 0.0);
            if speed > 0.0 {
                let d_stop = dist - margin;
                let need = if d_stop > 0.05 { speed * speed / (2.0 * d_stop) } else { p.b_max };
                if need > p.b {
                    a = a.min(-need.min(p.b_max));
                }
            }
            if a < *acc {
                *acc = a;
            }
        };
        let in_dwell = v.transit.as_ref().map_or(false, |t| t.dwell.is_some());
        if in_dwell {
            return (-p.b_max, f64::INFINITY);
        }
        loop {
            let l = &self.net.lanes[lane];
            // Lower speed limit ahead (e.g. a turn): brake in time with about 0.6 b.
            if !first {
                let vl = d.desired_speed(l.speed_limit);
                if vl < speed && base > 0.0 {
                    let need = (speed * speed - vl * vl) / (2.0 * base);
                    if need > 0.6 * p.b {
                        acc = acc.min(-need);
                    }
                }
            }
            // Vehicle leader in this lane.
            if !found {
                for o in self.occ[lane].iter().rev() {
                    if o.veh == id {
                        continue;
                    }
                    if first && o.pos <= pos0 {
                        continue;
                    }
                    if !self.lat_overlap(v, lat, o) {
                        continue;
                    }
                    let gap = base + o.pos - o.len;
                    emit(gap, o.v, o.a, &mut acc);
                    leader_gap = leader_gap.min(gap);
                    found = true;
                    break;
                }
            }
            // Conflict areas ahead (safety net for the reservation logic): stop
            // before a zone that is occupied, or that a committed user of the
            // other path will reach first while our windows overlap.
            if l.is_connector() {
                for c in &l.conflicts {
                    if first && pos0 > c.my_begin {
                        continue;
                    }
                    if self.path_occupied(c.other, c.other_begin, c.other_end, id) || self.conflict_first_user_other(id, lane, c) {
                        emit_stop(base + c.my_begin, 0.5, &mut acc);
                    }
                }
            }
            // Transit stop on this lane.
            if let Some(t) = &v.transit {
                if t.dwell.is_none() {
                    let line = &self.lines[t.line];
                    if t.next_stop < line.stops.len() {
                        let st = &self.stops[line.stops[t.next_stop]];
                        if st.lane == lane && (!first || st.pos > pos0 - 1.0) {
                            emit_stop(base + st.pos, 0.0, &mut acc);
                        }
                    }
                }
            }
            // End of this lane.
            let next = if first && lane == v.lane { v.plan_next } else { self.next_on_route(id, lane, k) };
            if !l.is_connector() {
                if k + 1 >= v.route.len() {
                    break; // destination: leave at the lane end
                }
                match next {
                    None => {
                        emit_stop(base + l.length, 0.5, &mut acc);
                        break;
                    }
                    Some(c) => {
                        // Uncommitted: virtual stopped leader at the stop line, but
                        // only inside the request zone. The zone is longer than the
                        // comfortable stopping distance, so the vehicle can still
                        // stop smoothly if the request fails.
                        if v.committed != Some(c) && base + l.length <= self.request_distance(id) {
                            emit_stop(base + l.length, 0.5, &mut acc);
                            break;
                        }
                    }
                }
            }
            base += l.length;
            if base > look {
                break;
            }
            let Some(nl) = next else { break };
            if l.is_connector() {
                k += 1;
            }
            lane = nl;
            first = false;
        }
        // Courtesy: let a mandatory lane changer in.
        for &(cl, other) in &self.courtesy {
            if cl != lane0 || other == id || !self.vehicles[other].alive {
                continue;
            }
            let o = &self.vehicles[other];
            let from = o.lane;
            if self.net.lanes[from].link != self.net.lanes[lane0].link {
                continue;
            }
            let pos_o = o.s * self.net.lanes[lane0].length / self.net.lanes[from].length;
            let gap = pos_o - o.driver.length - pos0;
            if gap > 0.0 && gap < 40.0 {
                let a = acc_model(&p, speed, v0, gap, o.v, o.a);
                if a > -self.params.mobil.courtesy_decel && a < acc {
                    acc = a;
                }
            }
        }
        (acc.clamp(-p.b_max, p.a), leader_gap)
    }

    /// Distance before a stop line at which a vehicle asks for permission:
    /// max(request_distance, v t_req + v^2 / (2 b)).
    pub(crate) fn request_distance(&self, id: VehicleId) -> f64 {
        let v = &self.vehicles[id];
        let jp = &self.params.junction;
        jp.request_distance.max(v.v * jp.request_time + v.v * v.v / (2.0 * v.driver.idm_b))
    }

    /// True if a committed vehicle on the other path of conflict `c` will
    /// enter the zone before vehicle `id` (on connector `lane`) and their
    /// occupancy windows overlap. Ties go to the lower id.
    fn conflict_first_user_other(&self, id: VehicleId, lane: LaneId, c: &crate::network::Conflict) -> bool {
        let PathRef::Lane(o) = c.other else { return false };
        let Some(mine) = self.vehicle_window(id, lane, c.my_begin, c.my_end, true) else { return false };
        let h = self.params.junction.conflict_headway;
        let mut users: Vec<VehicleId> = self.occ[o].iter().filter(|x| x.main).map(|x| x.veh).collect();
        if let Some(from) = self.net.lanes[o].from_lane {
            users.extend(self.occ[from].iter().filter(|x| x.main && self.vehicles[x.veh].committed == Some(o)).map(|x| x.veh));
        }
        for u in users {
            if u == id {
                continue;
            }
            let Some(w) = self.vehicle_window(u, o, c.other_begin, c.other_end, true) else { continue };
            let earlier = w.t_in < mine.t_in || (w.t_in == mine.t_in && u < id);
            if earlier && w.overlaps(&mine, h * 0.5) {
                return true;
            }
        }
        false
    }

    /// Is any road user inside the zone [b, e] of a path (excluding `except`)?
    pub(crate) fn path_occupied(&self, path: PathRef, b: f64, e: f64, except: VehicleId) -> bool {
        match path {
            PathRef::Lane(l) => self.occ[l].iter().any(|o| o.veh != except && !o.diverge && o.pos > b && o.pos - o.len < e),
            PathRef::Crossing(x) => self.crossing_occ[x].iter().any(|po| po.on && po.s + po.radius > b && po.s - po.radius < e),
        }
    }

    /// Ornstein-Uhlenbeck drift of each car driver's time gap T around the
    /// driver's own mean (exact discretisation), clamped to the range.
    fn drift_time_gaps(&mut self, dt: f64) {
        let d = self.params.time_gap_drift.clone();
        if !d.enabled || d.sd <= 0.0 {
            return;
        }
        let rho = (-dt / d.tau).exp();
        let noise = d.sd * (1.0 - rho * rho).sqrt();
        for v in self.vehicles.iter_mut() {
            if !v.alive || v.class != VehicleClass::Car {
                continue;
            }
            let z = crate::rng::keyed_normal(self.seed, stream::TIME_GAP_DRIFT, v.agent_key, self.tick);
            let dr = &mut v.driver;
            dr.idm_t = (dr.idm_t_mean + (dr.idm_t - dr.idm_t_mean) * rho + noise * z).clamp(d.min, d.max);
        }
    }

    fn compute_accels(&mut self) {
        self.accel.clear();
        self.accel.resize(self.vehicles.len(), 0.0);
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive {
                continue;
            }
            let v = &self.vehicles[id];
            let (mut a, _) = self.path_accel(id, v.lane, v.s, v.lat);
            // During a lane change, also respect leaders in the lane being left.
            if let Some(from) = v.lc_from {
                let scale = self.net.lanes[from].length / self.net.lanes[v.lane].length;
                let pos = v.s * scale;
                let lat_from = v.lat + v.lc_side * self.net.lane_spacing(from, v.lane);
                let p = v.driver.idm();
                let v0 = v.driver.desired_speed(self.net.lanes[from].speed_limit);
                for o in self.occ[from].iter().rev() {
                    if o.veh == id || o.pos <= pos || !self.lat_overlap(v, lat_from, o) {
                        continue;
                    }
                    a = a.min(acc_model(&p, v.v, v0, o.pos - o.len - pos, o.v, o.a));
                    break;
                }
            }
            self.accel[id] = a;
        }
        for id in 0..self.vehicles.len() {
            if self.vehicles[id].alive {
                self.vehicles[id].a = self.accel[id];
            }
        }
    }

    // ------------------------------------------------------------------
    // Lane changes (MOBIL + mandatory changes)
    // ------------------------------------------------------------------

    /// Nearest follower in `lane` behind position `pos` that overlaps laterally with
    /// a vehicle of the given width at `lat`.
    fn follower_in(&self, lane: LaneId, pos: f64, me: &Vehicle, lat: f64) -> Option<Occ> {
        self.occ[lane].iter().find(|o| o.veh != me.id && o.pos <= pos && self.lat_overlap(me, lat, o)).copied()
    }

    /// Nearest follower that will be behind position `pos` of `lane`: in the
    /// lane itself, or upstream on a connector into it, or on the connector's
    /// from-lane with that connector as its plan. Returns the occupancy entry
    /// with `pos` given in `lane`'s coordinates (negative upstream).
    fn follower_with_upstream(&self, lane: LaneId, pos: f64, me: &Vehicle, lat: f64) -> Option<Occ> {
        if let Some(o) = self.follower_in(lane, pos, me, lat) {
            return Some(o);
        }
        let mut best: Option<Occ> = None;
        let consider = |o: &Occ, offset: f64, best: &mut Option<Occ>| {
            let e = Occ { pos: o.pos - offset, ..*o };
            if best.map_or(true, |b| e.pos > b.pos) {
                *best = Some(e);
            }
        };
        for &c in &self.net.lanes[lane].prev {
            let cl = self.net.lanes[c].length;
            if let Some(o) = self.occ[c].iter().find(|o| o.main && o.veh != me.id && self.lat_overlap(me, lat, o)) {
                consider(o, cl, &mut best);
                continue;
            }
            if !self.net.lanes[c].is_connector() {
                continue;
            }
            let Some(from) = self.net.lanes[c].from_lane else { continue };
            let fl = self.net.lanes[from].length;
            if let Some(o) = self.occ[from].iter().find(|o| o.main && o.veh != me.id && self.vehicles[o.veh].plan_next == Some(c) && self.lat_overlap(me, lat, o)) {
                consider(o, cl + fl, &mut best);
            }
        }
        best
    }

    fn lane_changes(&mut self) -> bool {
        let mp = self.params.mobil.clone();
        let mut changes: Vec<(VehicleId, LaneId, f64)> = Vec::new();
        // Claimed intervals in target lanes this step: (lane, rear, front).
        let mut claims: Vec<(LaneId, f64, f64)> = Vec::new();
        let mut courtesy = Vec::new();
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive || !v.class.can_change_lane() || v.lc_from.is_some() || v.committed.is_some() {
                continue;
            }
            if v.transit.as_ref().map_or(false, |t| t.dwell.is_some()) {
                continue;
            }
            let l = &self.net.lanes[v.lane];
            if l.is_connector() || v.rear() < 0.0 || self.time - v.last_lc_time < mp.cooldown {
                continue;
            }
            let remaining = l.length - v.s;
            let (cur_cost, cur_dir) = self.lane_cost(id, v.lane);
            let a_self = self.accel[id];
            let old_follower = self.follower_in(v.lane, v.s, v, v.lat);
            let mut best: Option<(f64, LaneId)> = None;
            for (nb, side) in [(l.inner, 1.0), (l.outer, -1.0)] {
                let Some(n) = nb else { continue };
                let nl = &self.net.lanes[n];
                if !nl.allows(v.class.mask()) {
                    continue;
                }
                let (n_cost, _) = self.lane_cost(id, n);
                let mandatory = cur_cost > 0 && n_cost < cur_cost && (side as i32) == cur_dir;
                if n_cost > cur_cost && remaining < mp.mandatory_horizon * (n_cost as f64 + 1.0) {
                    continue;
                }
                // A transit vehicle does not leave the lane of its next stop.
                if n_cost > cur_cost && v.transit.is_some() {
                    continue;
                }
                if !mandatory && remaining < 20.0 {
                    continue;
                }
                let scale = nl.length / l.length;
                let pos_n = v.s * scale;
                let lat_n = if v.class.is_micro() { self.kerb_lat(n, v.driver.width) } else { 0.0 };
                // Body must fit: no lateral+longitudinal overlap in the target lane.
                let blocked = self.occ[n].iter().any(|o| {
                    o.veh != id && o.pos > pos_n - v.driver.length - 0.5 && o.pos - o.len < pos_n + 0.5 && self.lat_overlap(v, lat_n, o)
                });
                if blocked || claims.iter().any(|&(cl, r, f)| cl == n && r < pos_n + 2.0 && f > pos_n - v.driver.length - 2.0) {
                    if mandatory {
                        courtesy.push((n, id));
                    }
                    continue;
                }
                let (a_new, _) = self.path_accel(id, n, pos_n, lat_n);
                let nf = self.follower_with_upstream(n, pos_n, v, lat_n);
                let (a_nf, a_nf_new) = match nf {
                    Some(o) => {
                        let f = &self.vehicles[o.veh];
                        let p = f.driver.idm();
                        let v0 = f.driver.desired_speed(nl.speed_limit);
                        let gap = pos_n - v.driver.length - o.pos;
                        let an = acc_model(&p, f.v, v0, gap, v.v, a_self);
                        (self.accel[o.veh], an.min(self.accel[o.veh]))
                    }
                    None => (0.0, 0.0),
                };
                let (a_of, a_of_new) = match old_follower {
                    Some(o) => {
                        let f = &self.vehicles[o.veh];
                        let p = f.driver.idm();
                        let v0 = f.driver.desired_speed(l.speed_limit);
                        // Without me, the old follower follows my leader (if any).
                        let lead = self.occ[v.lane].iter().rev().find(|x| x.veh != id && x.pos > v.s && self.lat_overlap(f, o.lat, x));
                        let an = match lead {
                            Some(x) => acc_model(&p, f.v, v0, x.pos - x.len - o.pos, x.v, x.a),
                            None => iidm_free(&p, f.v, v0),
                        };
                        (self.accel[o.veh], an)
                    }
                    None => (0.0, 0.0),
                };
                let input = MobilInput {
                    a_self,
                    a_self_new: a_new,
                    a_old_follower: a_of,
                    a_old_follower_new: a_of_new,
                    a_new_follower: a_nf,
                    a_new_follower_new: a_nf_new,
                };
                // Route bias [D]: a lane that needs more changes later is less attractive.
                let mut bias = 0.0;
                if n_cost > cur_cost {
                    bias -= 0.5 * (n_cost - cur_cost) as f64;
                }
                let rule = match (mp.keep_side_law, side < 0.0) {
                    (false, _) => MobilRule::Symmetric,
                    (true, true) => MobilRule::ToKerb { a_bias: mp.a_bias },
                    (true, false) => MobilRule::ToCentre { a_bias: mp.a_bias },
                };
                let b_safe = if v.driver.dtype == DriverType::Aggressive { mp.b_safe_aggressive } else { mp.b_safe };
                let dec = MobilDecision { politeness: v.driver.politeness, b_safe: b_safe * self.params.weather.decel_factor, a_thr: mp.a_thr, bias, rule };
                if !mobil_safe(&input, &dec) {
                    if mandatory {
                        courtesy.push((n, id));
                    }
                    continue;
                }
                let score = if mandatory {
                    // Urgency grows near the lane end.
                    100.0 + 1000.0 / remaining.max(1.0)
                } else {
                    mobil_incentive(&input, &dec)
                };
                if score > 0.0 && best.map_or(true, |(s, _)| score > s) {
                    best = Some((score, n));
                }
            }
            if let Some((_, n)) = best {
                let scale = self.net.lanes[n].length / l.length;
                let pos_n = v.s * scale;
                claims.push((n, pos_n - v.driver.length, pos_n));
                changes.push((id, n, pos_n));
            }
        }
        self.courtesy = courtesy;
        let any = !changes.is_empty();
        for (id, n, pos_n) in changes {
            let old = self.vehicles[id].lane;
            let side = if self.net.lanes[old].inner == Some(n) { 1.0 } else { -1.0 };
            let spacing = self.net.lane_spacing(old, n);
            let v = &mut self.vehicles[id];
            v.lc_from = Some(old);
            v.lc_side = side;
            v.lane = n;
            v.s = pos_n;
            v.lat -= side * spacing;
            v.last_lc_time = self.time;
            v.tail = [None, None];
            self.stats.lane_changes += 1;
            let pn = self.next_on_route(id, n, self.vehicles[id].route_idx);
            self.vehicles[id].plan_next = pn;
        }
        any
    }

    // ------------------------------------------------------------------
    // Lateral motion
    // ------------------------------------------------------------------

    fn lateral_update(&mut self, dt: f64) {
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive {
                continue;
            }
            let v = &self.vehicles[id];
            let lane = v.lane;
            let micro = v.class.is_micro();
            let target = if micro { self.micro_lat_target(id) } else { 0.0 };
            let rate = if let Some(from) = v.lc_from {
                self.net.lane_spacing(from, lane) / v.driver.lc_duration.max(0.5)
            } else if micro {
                self.params.cyclist.lateral_speed
            } else {
                1.0
            };
            let dl = target - v.lat;
            let step = rate * dt;
            let new_lat = if dl.abs() <= step { target } else { v.lat + step * dl.signum() };
            // Micro-vehicles never move sideways into another road user.
            if micro && v.lc_from.is_none() && !self.lat_free(id, new_lat) {
                continue;
            }
            let v = &mut self.vehicles[id];
            v.lat = new_lat;
            if v.lc_from.is_some() && (v.lat - target).abs() < 0.05 {
                v.lc_from = None;
            }
        }
    }

    /// In-lane lateral target of a bicycle or e-scooter: keep to the kerb,
    /// move out to pass a slower rider when the lane is wide enough.
    fn micro_lat_target(&self, id: VehicleId) -> f64 {
        let v = &self.vehicles[id];
        let l = &self.net.lanes[v.lane];
        let kerb = self.kerb_lat(v.lane, v.driver.width);
        if v.lc_from.is_some() || l.is_connector() {
            // No passing inside junctions or during a lane change: go to the kerb
            // position when that does not cut into someone alongside.
            return if self.lat_free(id, kerb) { kerb } else { v.lat };
        }
        let max_lat = l.width / 2.0 - v.driver.width / 2.0 - 0.1;
        let (a_kerb, _) = self.path_accel(id, v.lane, v.s, kerb);
        let mut best = (a_kerb + 0.15, kerb); // small preference for the kerb position
        // Candidate: pass the nearest slower leader.
        let leader = self.occ[v.lane].iter().rev().find(|o| o.veh != id && o.pos > v.s && self.lat_overlap(v, kerb, o));
        let mut cands = vec![v.lat];
        if let Some(o) = leader {
            let pass = o.lat + (o.width + v.driver.width) / 2.0 + self.params.cyclist.bike_bike_clearance + 0.05;
            if pass <= max_lat {
                cands.push(pass);
            }
        }
        for c in cands {
            if (c - kerb).abs() < 1e-6 || c > max_lat + 1e-9 {
                continue;
            }
            if !self.lat_free(id, c) {
                continue;
            }
            let (a, _) = self.path_accel(id, v.lane, v.s, c);
            if a > best.0 + 0.2 {
                best = (a, c);
            }
        }
        // Moving back to the kerb must not cut into someone alongside.
        if (best.1 - kerb).abs() < 1e-6 && !self.lat_free(id, kerb) {
            return v.lat;
        }
        best.1
    }

    /// True if no road user overlaps the swept area when moving to `lat`.
    fn lat_free(&self, id: VehicleId, lat: f64) -> bool {
        let v = &self.vehicles[id];
        let lo = v.lat.min(lat);
        let hi = v.lat.max(lat);
        // The body is on the current lane and may extend back over tail lanes.
        let mut lanes = vec![(v.lane, v.s)];
        let mut offset = 0.0;
        for t in v.tail.iter().flatten() {
            if v.s - v.driver.length + offset >= 0.0 {
                break;
            }
            offset += self.net.lanes[*t].length;
            lanes.push((*t, v.s + offset));
        }
        for (lane, front) in lanes {
            let blocked = self.occ[lane].iter().any(|o| {
                if o.veh == id || !(o.pos > front - v.driver.length - 1.0 && o.pos - o.len < front + 1.0) {
                    return false;
                }
                let half = (o.width + v.driver.width) / 2.0 + 0.2;
                let touches = o.lat + half > lo && o.lat - half < hi;
                // Moving straight away from someone is always allowed.
                let away = (lat - o.lat).abs() > (v.lat - o.lat).abs() && (lat - o.lat).signum() == (v.lat - o.lat).signum();
                touches && !away
            });
            if blocked {
                return false;
            }
        }
        true
    }

    // ------------------------------------------------------------------
    // Integration and lane transitions
    // ------------------------------------------------------------------

    fn integrate(&mut self, dt: f64) {
        let alpha = self.params.routing.ema_alpha;
        let stop_speed = self.params.junction.stop_speed;
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive {
                continue;
            }
            let a = self.accel[id];
            let st = ballistic(self.vehicles[id].v, a, dt);
            {
                let v = &mut self.vehicles[id];
                v.s += st.ds;
                v.v = st.v;
                if v.v < stop_speed {
                    v.stuck_time += dt;
                } else {
                    v.stuck_time = 0.0;
                }
            }
            loop {
                let v = &self.vehicles[id];
                let lane = v.lane;
                let len = self.net.lanes[lane].length;
                if v.s <= len {
                    break;
                }
                let is_conn = self.net.lanes[lane].is_connector();
                if !is_conn && v.is_last_link() {
                    // Arrived.
                    let tt = self.time + dt - v.depart_time;
                    let link = v.current_link();
                    let lt = self.time + dt - v.enter_link_time;
                    self.travel_times.observe(link, lt, alpha);
                    self.stats.arrived += 1;
                    self.stats.total_travel_time += tt;
                    self.remove_vehicle(id);
                    break;
                }
                let Some(next) = v.plan_next else {
                    let v = &mut self.vehicles[id];
                    v.s = len;
                    v.v = 0.0;
                    break;
                };
                if self.net.lanes[next].is_connector() && v.committed != Some(next) {
                    // Overshoot without permission (should be rare): enter anyway.
                    self.stats.forced_entries += 1;
                    self.vehicles[id].committed = Some(next);
                    self.reserve_exit(id, next);
                }
                let v = &mut self.vehicles[id];
                v.s -= len;
                v.tail = [Some(lane), v.tail[0]];
                v.lane = next;
                v.lc_from = None;
                if !v.class.is_micro() {
                    v.lat = 0.0;
                }
                if self.net.lanes[next].is_connector() {
                    self.conn_last_entry[next] = self.time + dt;
                    let v = &mut self.vehicles[id];
                    v.amber_go = None;
                    v.stopped_at_line = false;
                    v.wait_time = 0.0;
                } else {
                    let old_link = self.vehicles[id].current_link();
                    let lt = self.time + dt - self.vehicles[id].enter_link_time;
                    self.travel_times.observe(old_link, lt, alpha);
                    self.release_reservation(id);
                    let v = &mut self.vehicles[id];
                    v.route_idx += 1;
                    v.committed = None;
                    v.enter_link_time = self.time + dt;
                    self.maybe_reroute(id);
                }
                let k = self.vehicles[id].route_idx;
                let pn = self.next_on_route(id, next, k);
                self.vehicles[id].plan_next = pn;
            }
            // Optional removal of permanently stuck vehicles.
            let ta = self.params.junction.teleport_after;
            if ta > 0.0 && self.vehicles[id].alive && self.vehicles[id].stuck_time > ta && self.vehicles[id].transit.is_none() {
                self.stats.teleported += 1;
                self.remove_vehicle(id);
            }
        }
    }

    /// A vehicle stopped near the end of a lane that has no connector to the
    /// next link of its route (the mandatory lane change failed, for example
    /// in a jam where two drivers need to swap lanes). [D] after
    /// `stranded_wait` seconds it gives up the lane change.
    fn is_stranded(&self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        let l = &self.net.lanes[v.lane];
        !l.is_connector()
            && v.transit.is_none()
            && !v.is_last_link()
            && v.lc_from.is_none()
            && l.length - v.s < 30.0
            && v.stuck_time > self.params.mobil.stranded_wait
    }

    /// New route that starts with a connector from the current lane.
    /// Candidates are ordered by link id for determinism; the cheapest
    /// route by current travel times wins.
    fn reroute_from_lane(&mut self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        let m = v.class.mask();
        let cur = v.current_link();
        let dest = *v.route.last().unwrap();
        let key = hash_words(&[v.agent_key, self.tick, 0x5752]);
        let mut cands: Vec<LinkId> = self.net.lanes[v.lane]
            .next
            .iter()
            .filter(|&&c| self.net.lanes[c].allows(m))
            .filter_map(|&c| self.net.lanes[self.net.lanes[c].to_lane?].link)
            .collect();
        cands.sort_unstable();
        cands.dedup();
        let mut best: Option<(f64, Vec<LinkId>)> = None;
        for &nl in &cands {
            let Some(r) = route(&self.net, &self.travel_times, &self.params.routing, m, nl, dest, self.seed, key) else { continue };
            let cost: f64 = r.iter().map(|&l| self.travel_times.ema[l]).sum();
            if best.as_ref().map_or(true, |(c, _)| cost < *c) {
                best = Some((cost, r));
            }
        }
        // No route to the destination from any reachable link (for example
        // all of them leave the network): take an exit link and leave there.
        if best.is_none() {
            if let Some(&exit) = cands.iter().find(|&&l| self.net.successor_links(l, m).is_empty()) {
                best = Some((0.0, vec![exit]));
            }
        }
        let Some((_, r)) = best else { return false };
        let v = &mut self.vehicles[id];
        let mut nr = vec![cur];
        nr.extend(r);
        v.route = nr;
        v.route_idx = 0;
        true
    }

    fn maybe_reroute(&mut self, id: VehicleId) {
        let p = self.params.routing.reroute_probability;
        let v = &self.vehicles[id];
        if v.transit.is_some() || v.is_last_link() || p <= 0.0 {
            return;
        }
        let u = keyed_u01(self.seed, stream::REROUTE, v.agent_key, self.tick);
        if u >= p {
            return;
        }
        let cur = v.current_link();
        let dest = *v.route.last().unwrap();
        let key = hash_words(&[v.agent_key, self.tick]);
        if let Some(r) = route(&self.net, &self.travel_times, &self.params.routing, v.class.mask(), cur, dest, self.seed, key) {
            let v = &mut self.vehicles[id];
            v.route = r;
            v.route_idx = 0;
        }
    }

    pub(crate) fn reserve_exit(&mut self, id: VehicleId, conn: LaneId) {
        self.release_reservation(id);
        let exit = self.net.lanes[conn].to_lane.unwrap();
        let v = &self.vehicles[id];
        let m = v.driver.length + v.driver.idm_s0;
        self.reserved[exit] += m;
        self.vehicles[id].reservation = Some((exit, m));
    }

    // ------------------------------------------------------------------
    // Transit dwell
    // ------------------------------------------------------------------

    fn transit_update(&mut self, dt: f64) {
        let tp = self.params.transit.clone();
        let stop_speed = self.params.junction.stop_speed;
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive || self.vehicles[id].transit.is_none() {
                continue;
            }
            let (line_id, next_stop, dwelling) = {
                let t = self.vehicles[id].transit.as_ref().unwrap();
                (t.line, t.next_stop, t.dwell.is_some())
            };
            let nstops = self.lines[line_id].stops.len();
            if !dwelling {
                if next_stop >= nstops {
                    continue;
                }
                let sid = self.lines[line_id].stops[next_stop];
                let st = &self.stops[sid];
                let v = &self.vehicles[id];
                if v.lane == st.lane && v.v < stop_speed && (st.pos - v.s).abs() < 2.5 {
                    let load = v.transit.as_ref().unwrap().load;
                    let last = next_stop + 1 == nstops;
                    let share = self.lines[line_id].alight_share;
                    let alight = if last { load } else { (load as f64 * share).round() as u32 };
                    let bay = st.bay;
                    let t = self.vehicles[id].transit.as_mut().unwrap();
                    t.in_bay = bay;
                    t.dwell = Some(crate::vehicle::Dwell {
                        stop: sid,
                        phase: crate::vehicle::DwellPhase::Opening,
                        timer: 0.0,
                        alight_remaining: alight.min(load),
                        alight_progress: 0.0,
                        board_progress: 0.0,
                        total_time: 0.0,
                        boarded: 0,
                        alighted: 0,
                    });
                }
                continue;
            }
            // Dwell process.
            let line = self.lines[line_id].clone();
            let last = next_stop + 1 == nstops;
            let mut done = false;
            let mut leave_bay = false;
            {
                let t = self.vehicles[id].transit.as_mut().unwrap();
                let dw = t.dwell.as_mut().unwrap();
                dw.timer += dt;
                dw.total_time += dt;
                use crate::vehicle::DwellPhase::*;
                match dw.phase {
                    Opening => {
                        if dw.timer >= tp.door_open_close / 2.0 {
                            dw.phase = Exchange;
                            dw.timer = 0.0;
                        }
                    }
                    Exchange => {
                        dw.alight_progress += dt * line.alight_streams.max(1) as f64 / tp.alight;
                        while dw.alight_progress >= 1.0 && dw.alight_remaining > 0 {
                            dw.alight_progress -= 1.0;
                            dw.alight_remaining -= 1;
                            dw.alighted += 1;
                            t.load -= 1;
                            self.stats.alightings += 1;
                        }
                        if dw.alight_remaining == 0 {
                            dw.alight_progress = dw.alight_progress.min(1.0);
                        }
                        let tb = crate::transit::board_time(&line, t.load, &tp);
                        let st = &mut self.stops[dw.stop];
                        let can_board = !last && t.load < t.capacity && st.waiting_for(line_id) > 0;
                        if can_board {
                            dw.board_progress += dt * line.board_streams.max(1) as f64 / tb;
                            while dw.board_progress >= 1.0 && t.load < t.capacity && st.take_one(line_id) {
                                dw.board_progress -= 1.0;
                                t.load += 1;
                                dw.boarded += 1;
                                self.stats.boardings += 1;
                            }
                        } else {
                            dw.board_progress = 0.0;
                        }
                        let more_board = !last && t.load < t.capacity && st.waiting_for(line_id) > 0;
                        if dw.alight_remaining == 0 && !more_board {
                            dw.phase = Closing;
                            dw.timer = 0.0;
                        }
                    }
                    Closing => {
                        if dw.timer >= tp.door_open_close / 2.0 {
                            if t.in_bay {
                                dw.phase = Leaving;
                                dw.timer = 0.0;
                            } else {
                                done = true;
                            }
                        }
                    }
                    Leaving => {
                        leave_bay = true;
                    }
                }
            }
            if leave_bay && self.bay_exit_safe(id) {
                done = true;
            }
            if done {
                let t = self.vehicles[id].transit.as_mut().unwrap();
                t.dwell = None;
                t.in_bay = false;
                t.next_stop += 1;
            }
        }
    }

    fn bay_exit_safe(&self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        let mp = &self.params.mobil;
        for o in &self.occ[v.lane] {
            if o.veh == id {
                continue;
            }
            // Body overlap.
            if o.pos > v.s - v.driver.length - 1.0 && o.pos - o.len < v.s + 1.0 {
                return false;
            }
            if o.pos <= v.s - v.driver.length {
                // Nearest follower: must not need to brake harder than b_safe.
                let f = &self.vehicles[o.veh];
                let p = f.driver.idm();
                let v0 = f.driver.desired_speed(self.net.lanes[v.lane].speed_limit);
                let a = acc_model(&p, f.v, v0, v.s - v.driver.length - o.pos, 0.0, 0.0);
                return a > -mp.b_safe;
            }
        }
        true
    }

    // ------------------------------------------------------------------
    // Safety check
    // ------------------------------------------------------------------

    fn safety_check(&mut self) {
        let mut overlaps = 0;
        for lane in 0..self.occ.len() {
            let list = &self.occ[lane];
            for i in 0..list.len() {
                let f = list[i];
                let fv = &self.vehicles[f.veh];
                for l in list[..i].iter().rev() {
                    // Two diverge copies: both bodies are on other connectors,
                    // where their real overlap (if any) is counted.
                    if l.veh == f.veh || (l.diverge && f.diverge) {
                        continue;
                    }
                    if l.pos - l.len >= f.pos + 0.05 {
                        break;
                    }
                    if self.lat_overlap_raw(fv, f.lat, l) && f.pos > l.pos - l.len + 0.05 && f.pos - f.len < l.pos {
                        overlaps += 1;
                        if std::env::var("TS_DEBUG").is_ok() {
                            let lv = &self.vehicles[l.veh];
                            eprintln!(
                                "t={:.2} overlap lane {lane} ({:?}, conn={}) follower {} {:?} pos {:.2} lat {:.2} main {} v {:.2} | leader {} {:?} pos {:.2} len {:.2} lat {:.2} main {} v {:.2}",
                                self.time, self.net.lanes[lane].modes, self.net.lanes[lane].is_connector(), f.veh, fv.class, f.pos, f.lat, f.main, f.v, l.veh, lv.class, l.pos, l.len, l.lat, l.main, l.v
                            );
                        }
                    }
                }
            }
        }
        self.stats.overlaps += overlaps;
        // Conflict areas: simultaneous occupation by users of both paths.
        let mut cv = 0;
        let mut pc = 0;
        for l in 0..self.net.lanes.len() {
            if self.occ[l].is_empty() {
                continue;
            }
            for k in &self.net.lanes[l].conflicts {
                let inside: Vec<VehicleId> = self.occ[l].iter().filter(|o| !o.diverge && o.pos > k.my_begin + 0.1 && o.pos - o.len < k.my_end - 0.1).map(|o| o.veh).collect();
                if inside.is_empty() {
                    continue;
                }
                match k.other {
                    PathRef::Lane(o) => {
                        if o < l || k.kind != crate::network::ConflictKind::Cross {
                            continue;
                        }
                        if let Some(x) = self.occ[o].iter().find(|x| !x.diverge && !inside.contains(&x.veh) && x.pos > k.other_begin + 0.1 && x.pos - x.len < k.other_end - 0.1) {
                            cv += 1;
                            if std::env::var_os("TS_DEBUG").is_some() {
                                let a = &self.vehicles[inside[0]];
                                let b = &self.vehicles[x.veh];
                                eprintln!(
                                    "t={:.2} conflict overlap lanes {} / {} kind {:?} | A {} {:?} lane {} s {:.2} v {:.2} committed {:?} | B {} {:?} lane {} s {:.2} v {:.2} committed {:?} | zones [{:.2},{:.2}] [{:.2},{:.2}]",
                                    self.time, l, o, k.kind, a.id, a.class, a.lane, a.s, a.v, a.committed, b.id, b.class, b.lane, b.s, b.v, b.committed, k.my_begin, k.my_end, k.other_begin, k.other_end
                                );
                            }
                        }
                    }
                    PathRef::Crossing(x) => {
                        if let Some(p) = self.crossing_occ[x].iter().find(|p| p.on && p.s + p.radius > k.other_begin + 0.1 && p.s - p.radius < k.other_end - 0.1) {
                            pc += 1;
                            if std::env::var_os("TS_DEBUG").is_some() {
                                let v = &self.vehicles[inside[0]];
                                eprintln!(
                                    "t={:.2} ped conflict crossing {} ctl {:?} lane {} veh {} s {:.2} v {:.2} a {:.2} committed {:?} | ped {} s {:.2} dir {} speed {:.2} committed {} area [{:.2},{:.2}] my [{:.2},{:.2}]",
                                    self.time, x, self.net.crossings[x].control, l, v.id, v.s, v.v, v.a, v.committed, p.ped, p.s, p.dir, p.speed, p.committed, k.other_begin, k.other_end, k.my_begin, k.my_end
                                );
                            }
                        }
                    }
                }
            }
        }
        self.stats.conflict_overlaps += cv;
        self.stats.ped_conflicts += pc;
    }

    /// Insert a vehicle directly (tests and tools). `route` must start with the
    /// link of `lane`. Returns the vehicle id.
    pub fn spawn_vehicle_at(&mut self, class: VehicleClass, route: Vec<LinkId>, lane: LaneId, s: f64, v: f64) -> VehicleId {
        assert_eq!(self.net.lanes[lane].link, Some(route[0]), "route must start on the lane's link");
        let key = self.next_key;
        self.next_key += 1;
        let mut rng = SplitMix64::keyed(&[self.seed, stream::SPAWN_PARAMS, key]);
        let driver = Driver::sample(class, &self.params, &mut rng);
        self.insert_vehicle(SpawnReq { class, route, line: None }, driver, lane, v, key);
        let id = self.vehicles.iter().rposition(|x| x.alive && x.agent_key == key).unwrap();
        self.vehicles[id].s = s.max(self.vehicles[id].driver.length);
        self.rebuild_occupancy();
        id
    }

    /// Physical overlap test (no clearance margins).
    fn lat_overlap_raw(&self, me: &Vehicle, my_lat: f64, o: &Occ) -> bool {
        (my_lat - o.lat).abs() < (me.driver.width + o.width) / 2.0 - 0.05
    }

    // ------------------------------------------------------------------
    // Queries for UI and tests
    // ------------------------------------------------------------------

    /// Vehicles on a lane, front first: (id, front position).
    pub fn lane_vehicles(&self, lane: LaneId) -> Vec<(VehicleId, f64)> {
        self.occ[lane].iter().filter(|o| o.main).map(|o| (o.veh, o.pos)).collect()
    }

    pub fn aspect_of_crossing(&self, x: CrossingId) -> Option<Aspect> {
        self.net.crossings[x].signal_group.map(|g| self.signals.aspect(g))
    }
}
