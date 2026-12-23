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
//!
//! Parts of the step live in their own files as further `impl Simulation`
//! blocks: `junction.rs` (permissions), `lane_sim.rs` (lane changes and
//! lateral motion), `ped_sim.rs` (pedestrians, signal detection),
//! `transit_sim.rs` (dwell) and `safety.rs` (counters).

use crate::car_following::{acc as acc_model, acc_with_free, ballistic, iidm_free, Idm};
use crate::geom::Vec2;
use crate::network::{modes, CrossingId, LaneId, LaneKind, LinkId, ModeMask, Network, PathRef, Structure};
use crate::params::Params;
use crate::pedestrian::{Ped, PedId};
use crate::rail::RailSystem;
use crate::rng::{hash_words, keyed_u01, stream, SplitMix64};
use crate::routing::{route, TravelTimes};
use crate::signals::{Aspect, Controller, Signals};
use crate::transit::{Line, LineId, Stop, StopId};
use crate::vehicle::{Driver, TransitState, Vehicle, VehicleClass, VehicleId};
use lane_plan::LanePlan;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};

mod blockers;
mod emergency;
mod junction_type;
mod kerb;
pub(crate) mod lane_plan;
mod meso;
pub mod near_miss;
mod pickup;
mod road_charge;
mod signal_plan;
mod swept;
mod trip;
mod weather;
mod zones;
pub(crate) use emergency::Aside;

pub(crate) use blockers::{EITHER_SIDE, NO_WAY};
pub use meso::{MESO_SATURATION_FLOW, MESO_TAIL, MESO_WAVE_SPEED};
pub use pickup::{Held, HeldBody, NewUser, PutSpot, PED_ID_BASE};
pub use signal_plan::{PhasePlan, SignalPlan};
pub use trip::TripInfo;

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
    /// Transit stops that a bus or tram passed without a dwell (spawned past
    /// the stop, or could not reach the stop lane in time).
    pub missed_stops: u64,
    /// Incidents placed (`add_incident`).
    #[serde(default)]
    pub incidents: u64,
    /// Kerb deliveries started (double-parked trucks).
    #[serde(default)]
    pub deliveries: u64,
    /// Passenger stops of cars in the kerb lane started.
    #[serde(default)]
    pub passenger_stops: u64,
}

#[derive(Clone, Debug)]
struct SpawnReq {
    class: VehicleClass,
    route: Vec<LinkId>,
    line: Option<LineId>,
    /// Link of the address where a passenger gets in or out on the way.
    via: Option<LinkId>,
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
    /// The road charge applies (see `set_road_charge`).
    charged: bool,
}

#[derive(Clone, Debug)]
struct PendingTrip {
    time: f64,
    class: VehicleClass,
    origin: LinkId,
    dest: LinkId,
}

#[derive(Clone)]
pub struct Simulation {
    pub params: Params,
    pub net: Network,
    pub signals: Signals,
    /// Signals that the player changed, as built (`set_signal_greens`).
    built_signals: Vec<signal_plan::BuiltSignal>,
    near_misses: Option<Box<near_miss::NearMissWatch>>,
    /// Junctions with another control than as built.
    built_junctions: Vec<junction_type::BuiltJunction>,
    pub time: f64,
    pub tick: u64,
    pub seed: u64,
    /// Factor on every vehicle and pedestrian flow rate (`add_flow`,
    /// `add_ped_flow`); see `set_demand_scale`.
    demand_scale: f64,
    /// Vehicles at which half of the drivers stay away (see `set_full_at`).
    full_at: Option<f64>,
    /// Time-of-day profile of the flow demand (None: constant).
    demand_profile: Option<crate::demand::DemandProfile>,
    /// Clock: seconds after midnight at time 0, and clock seconds per
    /// simulation second (1 = real time; more for a faster game day).
    clock_start: f64,
    clock_rate: f64,
    pub vehicles: Vec<Vehicle>,
    free_ids: Vec<VehicleId>,
    next_key: u64,
    pub(crate) occ: Vec<Vec<Occ>>,
    pub(crate) reserved: Vec<f64>,
    /// The vehicles that hold a reservation on each lane, by id.
    pub(crate) reserved_by: Vec<Vec<VehicleId>>,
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
    pub(crate) courtesy: Vec<(LaneId, VehicleId)>,
    pub(crate) token: Vec<Option<VehicleId>>,
    pub rail: RailSystem,
    /// Per lane: the links that its outgoing connectors reach, each with the
    /// union of the modes of those connectors. Derived from `net` in `new`;
    /// the network topology does not change after that.
    reach: Vec<Vec<(LinkId, ModeMask)>>,
    /// Mesoscopic level of detail (`set_meso_links`, `set_meso_view`).
    pub(crate) meso: meso::Meso,
    /// Road users in the player's hand (`pick_up`, `put_down`).
    held: Vec<Held>,
    /// Speed limits as built (per lane, per link), kept on the first
    /// `set_speed_limit`, and the changed streets.
    base_limits: Vec<f64>,
    base_link_limits: Vec<f64>,
    zone_limits: Vec<(LinkId, f64)>,
    /// Share of trucks that double-park for a delivery.
    kerb_share: f64,
    /// The pedestrian flows bring people (`set_walks`).
    pub(crate) walks_on: bool,
    /// No free pedestrian id is below this one.
    pub(crate) free_ped_from: usize,
    /// The people to whom the rules of `ped_sim` apply in this step (the
    /// others have moved already, see `walk_alone`).
    pub(crate) ped_ids: Vec<usize>,
    pub(crate) ped_frames: Vec<crate::ped_sim::PedFrame>,
    pub(crate) first_strips: Vec<[f64; 2]>,
    /// The straight sidewalks, by walk edge.
    pub(crate) walk_lines: Vec<Option<crate::ped_alone::WalkLine>>,
    /// Paths of the walks so far, by (start, end); the walk graph is fixed.
    pub(crate) walk_paths: crate::rng::FastMap<(usize, usize), Option<Vec<usize>>>,
    /// Where people avoid each other (None: everywhere).
    pub(crate) ped_detail: Option<(Vec2, Vec2)>,
    /// Share of cars that stop in the kerb lane for passengers.
    passenger_share: f64,
    /// Emergency vehicles in this step (see `sim::emergency`).
    pub(crate) sirens: Vec<emergency::Siren>,
    any_emergency: bool,
    /// Charge to drive into the area (see `set_road_charge`).
    road_charge: Option<crate::demand::RoadCharge>,
    /// Addresses of passengers: links with the sum of the weights up to each.
    addresses: Vec<(LinkId, f64)>,
    /// Incidents and trucks on their delivery stop (with `occ`).
    blockers: Vec<blockers::Blocker>,
    /// Lanes with an incident close to their start.
    entry_blocked: Vec<LaneId>,
}

/// A transit vehicle prepares its lane for the next stop when the stop is
/// this far (m) ahead along the route, from the end of the current link.
const TRANSIT_STOP_LOOKAHEAD: f64 = 150.0;

/// Part of a rider's body (m) outside its lane before it counts as being in
/// the neighbour lane too.
const OVERHANG_TOLERANCE: f64 = 0.05;

/// Gap (m) plus time gap (s) at the follower's speed that a spawned vehicle
/// leaves to road users coming into the lane from upstream.
const SPAWN_MIN_GAP: f64 = 2.0;
const SPAWN_TIME_GAP: f64 = 1.0;

/// A bus that is not in the lane of its stop yet drives at this speed (m/s)
/// over this distance (m) before the stop [D].
const STOP_SEARCH_SPEED: f64 = 3.0;
const STOP_SEARCH_ROOM: f64 = 20.0;

/// Smallest gap behind a mandatory lane changer at which a follower holds
/// back for it (m).
const COURTESY_MIN_GAP: f64 = 1.0;
/// Two drivers side by side, one of whom must change into the lane of the
/// other: the one behind falls back at this speed difference (m/s), while the
/// one ahead goes faster than `SYNC_MIN_SPEED` (m/s) [D]. (As the
/// "synchronisation" and the "gap creation" of the LMRS lane change model,
/// Schakel, Knoop and van Arem 2012.)
const FALL_BACK_SPEED: f64 = 1.5;
const SYNC_MIN_SPEED: f64 = 1.0;
/// Steps between two calls of `TravelTimes::fade`.
const FADE_TICKS: u64 = 40;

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
        let reach = net
            .lanes
            .iter()
            .map(|l| {
                let mut r: Vec<(LinkId, ModeMask)> = Vec::new();
                for &c in &l.next {
                    let cl = &net.lanes[c];
                    let Some(to) = cl.to_lane.and_then(|t| net.lanes[t].link) else { continue };
                    match r.iter_mut().find(|e| e.0 == to) {
                        Some(e) => e.1 |= cl.modes,
                        None => r.push((to, cl.modes)),
                    }
                }
                r
            })
            .collect();
        Simulation {
            meso: meso::Meso::new(nlinks),
            held: Vec::new(),
            base_limits: Vec::new(),
            base_link_limits: Vec::new(),
            zone_limits: Vec::new(),
            kerb_share: 0.0,
            walks_on: true,
            free_ped_from: 0,
            walk_paths: Default::default(),
            walk_lines: crate::ped_alone::walk_lines(&net),
            first_strips: crate::ped_alone::first_strips(&net),
            ped_ids: Vec::new(),
            ped_frames: Vec::new(),
            ped_detail: None,
            passenger_share: 0.0,
            road_charge: None,
            sirens: Vec::new(),
            any_emergency: false,
            addresses: Vec::new(),
            blockers: Vec::new(),
            entry_blocked: Vec::new(),
            reach,
            params,
            signals,
            built_signals: Vec::new(),
            near_misses: None,
            built_junctions: Vec::new(),
            time: 0.0,
            tick: 0,
            seed,
            demand_scale: 1.0,
            full_at: None,
            demand_profile: None,
            clock_start: 0.0,
            clock_rate: 1.0,
            vehicles: Vec::new(),
            free_ids: Vec::new(),
            next_key: 0,
            occ: vec![Vec::new(); nl],
            reserved: vec![0.0; nl],
            reserved_by: vec![Vec::new(); nl],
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

    /// Set the factor on every vehicle and pedestrian flow rate. The factor
    /// must be finite and not negative; 1.0 gives the rates as given. It applies from the next step, so a
    /// player can change the demand while the simulation runs. Scheduled
    /// trips (`add_trip`), transit timetables and passenger demand at stops
    /// do not change. Same seed and same changes at the same steps give the
    /// same run.
    pub fn set_demand_scale(&mut self, scale: f64) {
        assert!(scale.is_finite() && scale >= 0.0, "demand scale must be finite and >= 0, got {scale}");
        self.demand_scale = scale;
    }

    /// Drivers stay away from full streets (take another way, another time or
    /// the train) [D]: with `vehicles` on the streets or in the queues to
    /// them, half of the new trips do not start; with 15 % fewer all start,
    /// with 15 % more none. The number goes with the demand scale and the
    /// 24-hour profile, and for each trip with the road charge. Without it
    /// (None, the default) the queues grow as long as the demand is more than
    /// the streets carry. Scheduled trips and transit do not change.
    pub fn set_full_at(&mut self, vehicles: Option<f64>) {
        assert!(vehicles.is_none_or(|n| n.is_finite() && n > 0.0), "the number of vehicles must be finite and > 0");
        self.full_at = vehicles;
    }

    /// The number of `set_full_at`.
    pub fn full_at(&self) -> Option<f64> {
        self.full_at
    }

    /// The factor on flow rates (see `set_demand_scale`).
    pub fn demand_scale(&self) -> f64 {
        self.demand_scale
    }

    /// Set a 24-hour profile of the flow demand (None: constant demand, the
    /// default). The flows then run at `demand_scale x profile(clock)`.
    /// Applies from the next step.
    pub fn set_demand_profile(&mut self, profile: Option<crate::demand::DemandProfile>) {
        if let Some(p) = &profile {
            assert!(p.hourly.iter().all(|f| f.is_finite() && *f >= 0.0), "profile factors must be finite and >= 0");
        }
        self.demand_profile = profile;
    }

    pub fn demand_profile(&self) -> Option<&crate::demand::DemandProfile> {
        self.demand_profile.as_ref()
    }

    /// Set the clock so that it shows `clock` seconds after midnight now and
    /// runs `rate` clock seconds per simulation second (1.0 = real time;
    /// 60.0 = one day in 24 minutes, for a game). The clock only selects the
    /// demand profile factor; vehicle motion is not changed.
    pub fn set_clock(&mut self, clock: f64, rate: f64) {
        assert!(clock.is_finite() && rate.is_finite() && rate >= 0.0, "clock must be finite, rate finite and >= 0");
        self.clock_start = clock - self.time * rate;
        self.clock_rate = rate;
    }

    /// Seconds after midnight now (0 to 86,400).
    pub fn clock(&self) -> f64 {
        (self.clock_start + self.time * self.clock_rate).rem_euclid(crate::demand::DAY)
    }

    /// The factor on flow rates now: demand scale times the profile factor.
    pub fn demand_factor(&self) -> f64 {
        self.demand_scale * self.demand_profile.as_ref().map_or(1.0, |p| p.factor_at(self.clock()))
    }

    /// The generated demand at time `t` before the demand scale: vehicles
    /// per hour and pedestrians per hour of the flows (`add_flow`,
    /// `add_ped_flow`) that run at `t`.
    pub fn base_demand_at(&self, t: f64) -> (f64, f64) {
        let active = |start: f64, end: f64| start <= t && t < end;
        let veh: f64 = self.flows.iter().filter(|f| active(f.start, f.end)).map(|f| f.rate * self.charge_factor(f) * 3600.0).sum();
        let peds: f64 = self.ped_flows.iter().filter(|f| active(f.3, f.4)).map(|f| f.2 * 3600.0).sum();
        (veh, peds)
    }

    /// Poisson flow of vehicles (veh/h) between start and end time.
    pub fn add_flow(&mut self, class: VehicleClass, origin: LinkId, dest: LinkId, veh_per_hour: f64, start: f64, end: f64) {
        let id = self.flows.len() as u64;
        self.flows.push(Flow { origin, dest, class, rate: veh_per_hour / 3600.0, start, end, id, charged: false });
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
        self.spawn_queue[origin].push_back(SpawnReq { class: l.class, route: l.route.clone(), line: Some(line), via: None });
    }

    // ------------------------------------------------------------------
    // Main step
    // ------------------------------------------------------------------

    pub fn step(&mut self) {
        let dt = self.dt();
        self.generate_demand(dt);
        self.drift_time_gaps(dt);
        self.drift_desired_speeds(dt);
        self.rebuild_occupancy();
        self.update_plans();
        self.update_sirens();
        self.walk_alone(dt);
        self.build_crossing_occ();
        self.update_signals(dt);
        self.update_peds(dt);
        self.build_crossing_occ();
        self.junction_permissions(dt);
        self.compute_accels();
        let changed = self.lane_changes();
        if !changed.is_empty() {
            self.rebuild_occupancy();
            self.compute_accels_near(&changed);
        }
        self.lateral_update(dt);
        self.integrate(dt);
        self.transit_update(dt);
        // Spawn on the occupancy after the move (insert_vehicle adds the new
        // vehicles to it).
        self.kerb_step(dt);
        self.rebuild_occupancy();
        self.meso_step(dt);
        self.spawn();
        let t = self.time;
        self.rail.step(dt, t, &self.params, self.seed);
        self.safety_check();
        self.find_near_misses();
        self.time += dt;
        self.tick += 1;
        if self.tick.is_multiple_of(FADE_TICKS) {
            self.travel_times.fade(FADE_TICKS as f64 * dt);
        }
    }

    pub fn run_for(&mut self, seconds: f64) {
        let n = (seconds / self.dt()).round() as u64;
        for _ in 0..n {
            self.step();
        }
    }

    /// Vehicles that wait outside the network for room on their entry link.
    pub fn waiting_to_enter(&self) -> usize {
        self.spawn_queue.iter().map(VecDeque::len).sum()
    }

    /// Vehicles that wait outside for room on entry link `link`.
    pub fn waiting_at(&self, link: LinkId) -> usize {
        self.spawn_queue[link].len()
    }

    /// Vehicles on their trip: in the micro model, in meso queues and in
    /// the player's hand.
    pub fn active_vehicles(&self) -> usize {
        let held = self.held.iter().filter(|h| matches!(h.body, HeldBody::Vehicle(_))).count();
        self.vehicles.iter().filter(|v| v.alive).count() + self.meso.count() + held
    }

    /// Pedestrians on their trip (walking or in the player's hand).
    pub fn active_peds(&self) -> usize {
        let held = self.held.iter().filter(|h| matches!(h.body, HeldBody::Pedestrian(_))).count();
        self.peds.iter().filter(|p| p.alive).count() + held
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
        self.meso_hash_words(&mut words);
        words.extend(self.held.iter().map(|h| h.id));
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
        let factor = self.demand_factor();
        let now = self.full_at.map(|n| (self.active_vehicles() + self.waiting_to_enter()) as f64 / (n * factor).max(1e-9));
        for i in 0..self.flows.len() {
            let f = self.flows[i].clone();
            if self.time < f.start || self.time >= f.end {
                continue;
            }
            let mut rng = SplitMix64::keyed(&[self.seed, stream::DEMAND, f.id, self.tick]);
            let charge = self.charge_factor(&f);
            let start = now.map_or(1.0, |full| ((1.15 - full / charge) / 0.3).clamp(0.0, 1.0));
            let n = rng.poisson(f.rate * charge * start * factor * dt);
            for _ in 0..n {
                self.queue_trip(f.class, f.origin, f.dest);
            }
        }
        // Pedestrian flows.
        for i in 0..self.ped_flows.len() {
            let (a, b, rate, start, end) = self.ped_flows[i];
            if !self.walks_on || self.time < start || self.time >= end {
                continue;
            }
            let mut rng = SplitMix64::keyed(&[self.seed, stream::DEMAND, 1_000_000 + i as u64, self.tick]);
            let n = rng.poisson(rate * factor * dt);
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

    /// Route from one link to another, by way of link `via` if any.
    pub(crate) fn route_over(&self, m: ModeMask, from: LinkId, via: Option<LinkId>, to: LinkId, key: u64) -> Option<Vec<LinkId>> {
        let find = |a: LinkId, b: LinkId| route(&self.net, &self.travel_times, &self.params.routing, m, a, b, self.seed, key);
        let Some(via) = via.filter(|&w| w != from && w != to) else { return find(from, to) };
        let mut r = find(from, via)?;
        r.extend(&find(via, to)?[1..]);
        Some(r)
    }

    fn queue_trip(&mut self, class: VehicleClass, origin: LinkId, dest: LinkId) {
        let key = self.next_key;
        // Some cars go to an address on the way (see `kerb`).
        let via = self.address_for(class, key).filter(|&a| a != origin && a != dest);
        let by_address = via.and_then(|_| self.route_over(class.mask(), origin, via, dest, key));
        let via = via.filter(|_| by_address.is_some());
        match by_address.or_else(|| self.route_over(class.mask(), origin, None, dest, key)) {
            Some(r) => self.spawn_queue[origin].push_back(SpawnReq { class, route: r, line: None, via }),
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
                // Keep the occupancy order (front first) of rebuild_occupancy.
                self.occ[lane].sort_by(|a, b| b.pos.partial_cmp(&a.pos).unwrap().then(a.veh.cmp(&b.veh)));
            }
        }
    }

    fn find_insert_lane(&self, link: LinkId, req: &SpawnReq, d: &Driver, used: &[LaneId]) -> Option<(LaneId, f64)> {
        let m = req.class.mask();
        let mut plan = LanePlan::default();
        if !req.class.is_micro() {
            self.make_lane_plan(m, &req.route, 0, &mut plan);
        }
        let mut best: Option<(i32, LaneId, f64)> = None;
        for &lane in &self.net.links[link].lanes {
            let l = &self.net.lanes[lane];
            if !l.allows(m) || !l.is_full() || used.contains(&lane) {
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
            if !self.upstream_clear(lane, v) {
                continue;
            }
            let cost = self.lane_cost_for(req.class, &req.route, 0, lane, req.line, 0, Some(&plan)).0;
            let score = cost * 1000 - (gap.min(500.0) as i32);
            if best.is_none_or(|(s, _, _)| score < s) {
                best = Some((score, lane, v));
            }
        }
        best.map(|(_, l, v)| (l, v))
    }

    /// A vehicle put at the start of `lane` (rear at 0) with speed `v` leaves
    /// room for the road users that come into the lane from upstream: on a
    /// connector into it, or on that connector's from-lane with it as plan.
    /// Each needs a gap of 2 m + 1 s at its speed, and room to brake at
    /// `mobil.b_safe` to my speed.
    fn upstream_clear(&self, lane: LaneId, v: f64) -> bool {
        let need = |vf: f64| SPAWN_MIN_GAP + vf * SPAWN_TIME_GAP + (vf - v).max(0.0).powi(2) / (2.0 * self.params.mobil.b_safe);
        for &c in &self.net.lanes[lane].prev {
            let cl = &self.net.lanes[c];
            if self.occ[c].iter().any(|o| cl.length - o.pos < need(o.v)) {
                return false;
            }
            let Some(from) = cl.from_lane.filter(|_| cl.is_connector()) else { continue };
            let fl = self.net.lanes[from].length;
            if self.occ[from].iter().any(|o| o.main && self.vehicles[o.veh].plan_next == Some(c) && cl.length + fl - o.pos < need(o.v)) {
                return false;
            }
        }
        true
    }

    fn insert_vehicle(&mut self, req: SpawnReq, driver: Driver, lane: LaneId, v: f64, key: u64) {
        let id = self.free_ids.pop().unwrap_or(self.vehicles.len());
        let transit = req.line.map(|l| {
            let line = &self.lines[l];
            TransitState { line: l, next_stop: 0, load: 0, capacity: line.capacity, seats: line.seats, dwell: None, in_bay: false }
        });
        let lat = if req.class.is_micro() { self.kerb_lat(lane, driver.width) } else { 0.0 };
        let veh = Vehicle { id, lane, v, lat, route: req.route, transit, ..Vehicle::at_rest(req.class, driver, key, self.time) };
        if id == self.vehicles.len() {
            self.vehicles.push(veh);
        } else {
            self.vehicles[id] = veh;
        }
        self.stats.spawned += 1;
        let pn = self.next_on_route(id, lane, 0);
        self.vehicles[id].plan_next = pn;
        self.plan_delivery(id, req.via);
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
            self.reserved_by[lane].retain(|&w| w != id);
        }
    }

    // ------------------------------------------------------------------
    // Occupancy index
    // ------------------------------------------------------------------

    fn push_occ(&mut self, id: VehicleId) {
        let v = &self.vehicles[id];
        if v.transit.as_ref().is_some_and(|t| t.in_bay) {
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
            let spacing = self.net.lane_spacing(from, v.lane);
            let e = Occ { pos: self.net.map_pos(v.lane, v.s, from), lat: v.lat + v.lc_side * spacing, main: false, ..base };
            self.occ[from].push(e);
        } else if let Some(q) = v.oncoming {
            // Its lane runs the other way: the front is the far end.
            let rear = self.net.map_pos(v.lane, v.s, q);
            let e = Occ { pos: rear + v.driver.length, main: false, v: 0.0, a: 0.0, ..self.occ_beside(base, v.lane, q) };
            self.occ[q].push(e);
        } else if v.class.is_micro() {
            // A rider whose body sticks out of its lane (two riders side by
            // side in a narrow cycle lane) is also in the neighbour lane on
            // that side, as a shadow.
            let l = &self.net.lanes[v.lane];
            let over = v.lat.abs() + v.driver.width / 2.0 - l.width / 2.0;
            let side_lane = if v.lat < 0.0 { l.outer } else { l.inner };
            if let (true, Some(n)) = (over > OVERHANG_TOLERANCE, side_lane) {
                let side = if v.lat < 0.0 { 1.0 } else { -1.0 };
                let e = Occ {
                    pos: self.net.map_pos(v.lane, v.s, n),
                    lat: v.lat + side * self.net.lane_spacing(n, v.lane),
                    main: false,
                    ..base
                };
                self.occ[n].push(e);
            }
        }
        // Diverge zone: a body in the shared start zone of two connectors from
        // one lane also occupies the sibling connector (same position).
        // Position and lateral offset are measured in the sibling's own frame
        // (the paths separate inside the zone; a kerb-side rider on a far turn
        // swings across the straight path).
        // The copy spans the projections of both ends of the body: on a turn
        // the body is at an angle to the sibling, and its rear end (not the
        // front) may be the part that still reaches across the sibling path.
        for &(other, z) in &self.net.lanes[v.lane].diverge {
            if v.s - v.driver.length < z {
                let (front, _) = self.net.lane_pose(v.lane, v.s, v.lat);
                let (rear, _) = self.net.lane_pose(v.lane, (v.s - v.driver.length).max(0.0), v.lat);
                let e = self.sibling_occ(base, other, front, rear, v.driver.width);
                self.occ[other].push(e);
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
            // A rear end still in the start zone of a diverging connector also
            // occupies the sibling connector: the part of the body from the
            // rear to the end of this lane, in the frame of the sibling.
            for &(other, z) in &self.net.lanes[*t].diverge {
                if back + tl < z {
                    let (end, _) = self.net.lane_pose(*t, tl, v.lat);
                    let (rear, _) = self.net.lane_pose(*t, (back + tl).max(0.0), v.lat);
                    let e = self.sibling_occ(base, other, end, rear, v.driver.width);
                    self.occ[other].push(e);
                }
            }
            back += tl;
        }
    }

    /// Entry of a body (from `rear` to `front`) in the start zone of the
    /// sibling connector `other`. It covers the projections of both ends.
    fn sibling_occ(&self, base: Occ, other: LaneId, front: Vec2, rear: Vec2, width: f64) -> Occ {
        let g = &self.net.lanes[other].geom;
        let ((sf, lf), (sr, lr)) = (g.project(front), g.project(rear));
        let (lo, hi) = (sf.min(sr), sf.max(sr));
        Occ {
            pos: hi,
            len: (hi - lo).max(0.5),
            lat: -self.net.kerb_sign() * (lf + lr) / 2.0,
            width: width + (lf - lr).abs(),
            main: false,
            diverge: true,
            ..base
        }
    }

    pub(crate) fn rebuild_occupancy(&mut self) {
        for o in &mut self.occ {
            o.clear();
        }
        self.blockers.clear();
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive {
                continue;
            }
            if v.disabled || v.delivering() {
                let b = blockers::Blocker { veh: id, lane: v.lane, rear: v.rear(), front: v.s, incident: v.disabled };
                self.blockers.push(b);
            }
            self.push_occ(id);
        }
        for o in &mut self.occ {
            // Descending by front position; ties by id for determinism.
            o.sort_by(|a, b| b.pos.partial_cmp(&a.pos).unwrap().then(a.veh.cmp(&b.veh)));
        }
    }

    /// A rider and a motor vehicle side by side (the other's rear is beside
    /// my front: the caller checks that) whose bodies do not touch: the
    /// other is beside me, not ahead. The passing clearance of
    /// `lat_overlap` applies to a rider ahead, not to one that is alongside
    /// already (else the two wait for each other at the stop line).
    pub(crate) fn beside_not_ahead(&self, me: &Vehicle, my_lat: f64, o: &Occ) -> bool {
        me.class.is_micro() != o.micro && (my_lat - o.lat).abs() >= (me.driver.width + o.width) / 2.0 + 0.1
    }

    /// Lateral overlap test between a vehicle and an occupancy entry.
    pub(crate) fn lat_overlap(&self, me: &Vehicle, my_lat: f64, o: &Occ) -> bool {
        if let Some(touch) = self.siren_overlap(me, my_lat, o) {
            return touch;
        }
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
        let reach = (me.driver.width + o.width) / 2.0 + clearance;
        // A road user that is changing lanes still moves sideways to its
        // target position (a motor vehicle to the lane centre, a rider to its
        // kerb position): its body takes the whole span from where it is now
        // to that target. A motor vehicle that has begun a change is in the
        // way of a rider beside that span (or it would ride on alongside
        // until the car cuts in close ahead); a rider that has begun one is
        // in the way of everyone beside its span.
        // A rider's target is its kerb position in the new lane (where it
        // goes once the move is free), not where a blocked move holds it now.
        let target = |id: VehicleId, micro: bool| {
            if micro {
                let w = &self.vehicles[id];
                self.kerb_lat(w.lane, w.driver.width)
            } else {
                0.0
            }
        };
        let span = |lat: f64, t: f64| (lat.min(t), lat.max(t));
        let mine = if me.lc_from.is_some() && (!me.class.is_micro() || my_lat == me.lat) {
            span(my_lat, target(me.id, me.class.is_micro()))
        } else {
            (my_lat, my_lat)
        };
        let other = if o.main && self.vehicles[o.veh].lc_from.is_some() { span(o.lat, target(o.veh, o.micro)) } else { (o.lat, o.lat) };
        let d = (other.0 - mine.1).max(mine.0 - other.1).max(0.0);
        d < reach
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
    /// direction +1 = towards centre, -1 = towards kerb, 0 = none). With a
    /// `plan` for link `k`, the changes for the turns after it count too.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lane_cost_for(
        &self,
        class: VehicleClass,
        route: &[LinkId],
        k: usize,
        lane: LaneId,
        line: Option<LineId>,
        next_stop: usize,
        plan: Option<&LanePlan>,
    ) -> (i32, i32) {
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
        // An incident close to the start of a lane of the next link closes the
        // connectors into it: use the others, if there are any.
        let around_entry = !self.entry_blocked.is_empty()
            && k + 1 < route.len()
            && lanes.iter().any(|&j| self.net.lanes[j].allows(m) && self.leads_clear(j, route[k + 1], m));
        let good = |j: LaneId| -> bool {
            let l = &self.net.lanes[j];
            if !l.allows(m) {
                return false;
            }
            if k + 1 >= route.len() {
                return true;
            }
            let target = route[k + 1];
            if around_entry {
                self.leads_clear(j, target, m)
            } else {
                self.leads_to(j, target, m)
            }
        };
        let dedicated_micro = class.is_micro() && lanes.iter().any(|&j| good(j) && self.net.lanes[j].modes & modes::MOTOR == 0);
        // Transit: the next stop is a short way down the route (far-side
        // stops on short blocks): come in a lane that leads to the stop
        // lane, as a vehicle that is committed to a junction does not change
        // lanes and there is little room on each block. Over the next link:
        // the lane change needed after the connector; further on: the lane
        // index difference.
        let stop_ahead = line.and_then(|li| {
            let l = &self.lines[li];
            let st = &self.stops[*l.stops.get(next_stop)?];
            let sl = &self.net.lanes[st.lane];
            let mut dist = 0.0;
            for d in 1..route.len().saturating_sub(k) {
                if sl.link == Some(route[k + d]) {
                    return (dist + st.pos < TRANSIT_STOP_LOOKAHEAD).then_some((d, sl.index as i32));
                }
                dist += self.net.links[route[k + d]].length;
                if dist > TRANSIT_STOP_LOOKAHEAD {
                    break;
                }
            }
            None
        });
        let after_cost = |j: LaneId| -> i32 {
            match stop_ahead {
                None => plan.map_or(0, |p| p.changes_after(k, self.net.lanes[j].index)),
                Some((1, si)) => self.net.lanes[j]
                    .next
                    .iter()
                    .filter_map(|&c| {
                        let cl = &self.net.lanes[c];
                        let to = &self.net.lanes[cl.to_lane?];
                        (cl.allows(m) && to.link == Some(route[k + 1])).then(|| (to.index as i32 - si).abs())
                    })
                    .min()
                    .unwrap_or(0),
                Some((_, si)) => (self.net.lanes[j].index as i32 - si).abs(),
            }
        };
        // Of lanes with the same cost, the one with the fewest changes after
        // it: a driver makes a change now, if there is room, not later.
        let mut best = (i32::MAX, 0, 0);
        for &j in lanes {
            if !good(j) {
                continue;
            }
            let jl = &self.net.lanes[j];
            let pref = if dedicated_micro && jl.modes & modes::MOTOR != 0 { 1 } else { 0 };
            let after = after_cost(j);
            let c = (my_idx - jl.index as i32).abs() + pref + after;
            if (c, after) < (best.0, best.1) {
                best = (c, after, (jl.index as i32 - my_idx).signum());
            }
        }
        if best.0 == i32::MAX {
            (NO_WAY, 0)
        } else {
            (best.0, best.2)
        }
    }

    /// Lane changes that vehicle `id` needs from `lane` of its link for the
    /// next part of its route, and the side of the first one. With a blocker
    /// ahead on the link, `detour` counts them instead.
    pub(crate) fn lane_cost(&self, id: VehicleId, lane: LaneId) -> (i32, i32) {
        let v = &self.vehicles[id];
        // A truck before its kerb delivery on this link wants the kerb lane.
        if let Some(d) = v.delivery.as_ref().filter(|d| d.until.is_none() && v.route[v.route_idx] == d.link && v.s < d.s) {
            if self.net.lanes[lane].link == Some(d.link) {
                let my = self.net.lanes[lane].index as i32;
                return (my, -my.signum());
            }
        }
        let (line, ns) = v.transit.as_ref().map_or((None, 0), |t| (Some(t.line), t.next_stop));
        self.lane_cost_for(v.class, &v.route, v.route_idx, lane, line, ns, Some(&v.lane_plan))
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
            let mut cost = self.lane_cost_for(v.class, &v.route, k + 1, to, line, ns, None).0;
            if line.is_none() {
                cost = v.lane_plan.changes_from_next(k, self.net.lanes[to].index).unwrap_or(cost);
            }
            // Into the link of a kerb delivery: the kerb lane.
            if v.delivery.as_ref().is_some_and(|d| d.until.is_none() && d.link == target) {
                cost = self.net.lanes[to].index as i32;
            }
            if self.entry_blocked.contains(&to) {
                cost += NO_WAY;
            }
            let load = self.occ[to].len();
            if best.is_none_or(|(bc, bl, bid)| (cost, load, c) < (bc, bl, bid)) {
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
            if v.disabled || v.delivering() {
                self.vehicles[id].plan_next = None;
                continue;
            }
            // A committed vehicle keeps its plan.
            if v.committed.is_some() && v.plan_next == v.committed {
                continue;
            }
            if !v.lane_plan.is_for(v.route_idx) && !v.class.is_micro() {
                let mut plan = std::mem::take(&mut self.vehicles[id].lane_plan);
                let v = &self.vehicles[id];
                self.make_lane_plan(v.class.mask(), &v.route, v.route_idx, &mut plan);
                self.vehicles[id].lane_plan = plan;
            }
            let v = &self.vehicles[id];
            let mut pn = self.next_on_route(id, v.lane, v.route_idx);
            let new_way = match pn {
                None => self.is_stranded(id) && self.reroute_from_lane(id),
                Some(c) => self.is_boxed_in(id, c) && self.reroute_to_free_exit(id),
            };
            if new_way {
                self.stats.stranded_reroutes += 1;
                pn = self.next_on_route(id, self.vehicles[id].lane, self.vehicles[id].route_idx);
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
        let mut p: Idm = d.idm();
        let speed = v.v;
        let mut v0 = d.desired_speed(self.net.lanes[lane0].limit_for(v.class));
        // Grade and tunnel (doc 09 Section 2): a longer time gap for drivers;
        // on an upgrade, less power for acceleration (motor vehicles) or a
        // lower speed (riders).
        let mut climb = None;
        if self.net.has_levels {
            let grade = self.body_grade(lane0, pos0, d.length);
            let gp = &self.params.grade;
            let motor = !v.class.is_micro() && v.class != VehicleClass::Tram;
            if motor {
                let tunnel = self.net.lanes[lane0].link.is_some_and(|l| self.net.links[l].structure == Structure::Tunnel);
                let f = 1.0 + if tunnel { gp.tunnel_time_gap_factor - 1.0 } else { 0.0 } + gp.upgrade_time_gap_slope * grade.max(0.0);
                p.t_gap *= f.min(gp.max_time_gap_factor);
            }
            if let (true, Some(cp)) = (grade > 0.0 && d.climb_power > 0.0, v.class.climb(&self.params)) {
                if motor {
                    climb = Some((cp, grade));
                } else {
                    v0 = v0.min(climb_speed(cp, d.climb_power, v0, grade));
                }
            }
        }
        // The next stop is on this link but in another lane: slow down before
        // it, so that the vehicle beside this one gets out of the way.
        let stop_beside = self.next_stop_on_link(id).filter(|st| st.lane != lane0 && st.pos > pos0).map(|st| st.pos - pos0);
        if stop_beside.is_some_and(|dist| dist < STOP_SEARCH_ROOM) {
            v0 = v0.min(STOP_SEARCH_SPEED);
        }
        // Free-road term, the same for every constraint below.
        let mut a_free = iidm_free(&p, speed, v0);
        if let Some((cp, grade)) = climb {
            // Power left on the level, less what the grade costs; never more
            // than the driver wants.
            let a0 = d.climb_power / speed.max(1.0) - cp.level_resistance(speed);
            a_free = a_free.min(a0.max(a_free) - crate::params::G * grade);
        }
        let acc_model = |p: &Idm, v: f64, v0: f64, gap: f64, vl: f64, al: f64| acc_with_free(p, v, v0, a_free, gap, vl, al);
        let mut acc = a_free.clamp(-p.b_max, p.a);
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
        // Slow down to `vl` within `dist`.
        let slow_to = |vl: f64, dist: f64, acc: &mut f64| {
            if vl < speed && dist > 0.0 {
                let need = (speed * speed - vl * vl) / (2.0 * dist);
                if need > 0.6 * p.b {
                    *acc = acc.min(-need);
                }
            }
        };
        if let Some(dist) = stop_beside {
            slow_to(STOP_SEARCH_SPEED, dist - STOP_SEARCH_ROOM, &mut acc);
        }
        let in_dwell = v.transit.as_ref().is_some_and(|t| t.dwell.is_some());
        if in_dwell {
            return (-p.b_max, f64::INFINITY);
        }
        loop {
            let l = &self.net.lanes[lane];
            // Lower speed limit ahead (e.g. a turn): brake in time with about 0.6 b.
            if !first {
                slow_to(d.desired_speed(l.limit_for(v.class)), base, &mut acc);
            }
            // Vehicle leader in this lane.
            if !found {
                // Entries are sorted by front position, descending. On an
                // ordinary lane (no diverge copies) only those ahead of pos0
                // can lead: skip the others at once.
                let entries = &self.occ[lane];
                let entries = if first && !l.is_connector() { &entries[..entries.partition_point(|o| o.pos > pos0)] } else { &entries[..] };
                for o in entries.iter().rev() {
                    if o.veh == id {
                        continue;
                    }
                    if first && !self.is_ahead(id, lane0, pos0, o) {
                        continue;
                    }
                    if !self.lat_overlap(v, lat, o) {
                        continue;
                    }
                    let mut gap = base + o.pos - o.len;
                    if gap < 0.0 && self.beside_not_ahead(v, lat, o) {
                        continue;
                    }
                    // (`!main`: its front is past this lane, maybe in a turn.)
                    if l.is_connector() || self.net.lanes[lane0].is_connector() || !o.main {
                        gap -= self.corner_room(id, o, gap);
                    }
                    emit(gap, o.v, o.a, &mut acc);
                    leader_gap = leader_gap.min(gap);
                    // A micro-vehicle ahead may ride beside the lane centre
                    // (kerb position, a slow lateral move after a lane
                    // change): someone further ahead can still be in my
                    // path. Only a motor vehicle ends the search.
                    if !o.micro {
                        found = true;
                        break;
                    }
                }
            }
            // Own kerb delivery stop on this lane.
            if !l.is_connector() {
                if let Some(ds) = self.delivery_stop(id, lane) {
                    // Only a stop that the driver can make with about the
                    // comfortable deceleration (else it drives on, and the
                    // delivery is dropped once past the point).
                    let dist = base + ds;
                    let need = if dist > 0.05 { speed * speed / (2.0 * dist) } else { f64::INFINITY };
                    if dist > -2.0 && (need <= 1.5 * p.b || speed < 1.0) {
                        emit_stop(dist.max(0.0), 0.0, &mut acc);
                    }
                }
            }
            // A full meso link ahead that this vehicle would join: stop at its
            // entry (only when that is comfortable; a vehicle that cannot
            // stop joins the queue anyway).
            if !l.is_connector() {
                if let Some(stop) = self.meso_entry_stop(id, lane, k) {
                    let dist = base + stop;
                    if dist > 0.05 && speed * speed / (2.0 * dist) <= p.b {
                        emit_stop(dist, 0.0, &mut acc);
                    }
                }
            }
            // Swept zones of long trucks and buses (see `sim::swept`): stop
            // before one that is in use. On a road lane only when that is
            // comfortable (or already slow); on a connector as the conflict
            // safety net below.
            if let Some(ss) = self.swept_stop(id, lane, first.then_some(pos0)) {
                let dist = base + ss;
                if l.is_connector() {
                    emit_stop(dist.max(0.0), 0.5, &mut acc);
                } else if dist > 0.05 && (speed * speed / (2.0 * dist) <= p.b || speed < 1.0) {
                    emit_stop(dist, 0.5, &mut acc);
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
                    let (from, to) = match c.other {
                        PathRef::Lane(_) => (c.other_begin, c.other_end),
                        PathRef::Crossing(_) => c.crossing_part(v.class),
                    };
                    if self.path_occupied(c.other, from, to, id) || self.conflict_first_user_other(id, lane, c) {
                        // A rider beside the lane centre reaches the zone
                        // earlier in a turn than the centre line does.
                        let margin = 0.5 + if v.class.is_micro() { 0.5 * lat.abs() } else { 0.0 };
                        let mut stop = c.my_begin;
                        // Not on a crossing before the zone: people there
                        // would wait for this vehicle, and the one in the
                        // zone for the people.
                        if matches!(c.other, PathRef::Lane(_)) {
                            for x in l.conflicts.iter().filter(|x| matches!(x.other, PathRef::Crossing(_))) {
                                let dist = base + x.my_begin;
                                if x.my_begin < stop && c.my_begin < x.my_end && dist > 0.05 && speed * speed / (2.0 * dist) <= p.b {
                                    stop = x.my_begin;
                                }
                            }
                        }
                        emit_stop(base + stop, margin, &mut acc);
                    } else if lane == lane0 && self.waits_for_people(id, c, base + c.my_begin - 0.5) {
                        emit_stop(base + c.my_begin, 1.0, &mut acc);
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
                        // (No lane from here leads on.)
                        let line = l.length - l.stop_back;
                        let line = if first && pos0 > line { l.length.min(pos0 + 0.5 + speed * speed / (2.0 * p.b)) } else { line };
                        emit_stop(base + line, 0.5, &mut acc);
                        break;
                    }
                    Some(c) => {
                        // Uncommitted: virtual stopped leader at the stop line, but
                        // only inside the request zone. The zone is longer than the
                        // comfortable stopping distance, so the vehicle can still
                        // stop smoothly if the request fails.
                        if v.committed != Some(c) && base + l.length <= self.request_distance(id) {
                            // At the stop line (set back: `Lane::stop_back`).
                            // Already past it: soon, but in the lane.
                            let line = l.length - l.stop_back;
                            let line = if first && pos0 > line { l.length.min(pos0 + 0.5 + speed * speed / (2.0 * p.b)) } else { line };
                            emit_stop(base + line, 0.5, &mut acc);
                            // Somebody can stand just after the line.
                            let rear = |o: &&Occ| o.pos - o.len;
                            let next = self.occ[c].iter().filter(|o| o.veh != id && self.lat_overlap(v, lat, o));
                            if let Some(o) = next.min_by(|a, b| rear(a).total_cmp(&rear(b))).filter(|_| !found) {
                                let gap = base + l.length + rear(&o);
                                if gap > 0.0 {
                                    emit(gap - self.corner_room(id, o, gap), o.v, o.a, &mut acc);
                                }
                            }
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
        // Fall back behind a vehicle beside that moves at `vl`.
        let fall_back = |vl: f64| (vl - FALL_BACK_SPEED - speed).max(-self.params.mobil.courtesy_decel);
        // Courtesy: let a mandatory lane changer in.
        // As a zipper: each driver in the queue lets in one vehicle.
        let gave_way = v.let_in == Some(lane0);
        let from = self.courtesy.partition_point(|c| c.0 < lane0);
        for &(_, other) in self.courtesy[from..].iter().take_while(|c| c.0 == lane0 && !gave_way) {
            if other == id || !self.vehicles[other].alive {
                continue;
            }
            let o = &self.vehicles[other];
            let from = o.lane;
            if self.net.lanes[from].link != self.net.lanes[lane0].link {
                continue;
            }
            let pos_o = self.net.map_pos(from, o.s, lane0);
            let gap = pos_o - o.driver.length - pos0;
            // Closer than the changer needs (the body-fit check keeps 0.5 m
            // clear) the gap opens only while the changer moves: beside one
            // that stands, holding back would only freeze both (a standstill
            // follower right at the rear of a bus that waits for it).
            if gap > COURTESY_MIN_GAP && gap < 40.0 {
                let a = acc_model(&p, speed, v0, gap, o.v, o.a);
                if a > -self.params.mobil.courtesy_decel && a < acc {
                    acc = a;
                }
            } else if gap <= COURTESY_MIN_GAP && pos_o > pos0 && o.v > SYNC_MIN_SPEED {
                acc = acc.min(fall_back(o.v));
            }
        }
        // My own lane change that must come soon: go in behind the vehicle
        // beside me or just ahead of me in that lane.
        if let Some(n) = v.merge_to.filter(|_| lane0 == v.lane) {
            let pos = self.net.map_pos(lane0, pos0, n);
            let ahead = self.occ[n].iter().rev().find(|o| o.pos > pos && !o.micro);
            if let Some(o) = ahead.filter(|o| o.v > SYNC_MIN_SPEED) {
                let gap = o.pos - o.len - pos;
                if gap <= COURTESY_MIN_GAP {
                    acc = acc.min(fall_back(o.v));
                } else {
                    acc = acc.min(acc_model(&p, speed, v0, gap, o.v, o.a).max(-self.params.mobil.courtesy_decel));
                }
            }
        }
        (acc.clamp(-p.b_max, p.a), leader_gap)
    }

    /// Room (m) that the corners of two bodies need in a turn, besides the
    /// gap on the path: the front of `id` and the rear of the road user `o`
    /// ahead of it are at an angle.
    fn corner_room(&self, id: VehicleId, o: &Occ, gap: f64) -> f64 {
        const NEAR: f64 = 8.0;
        if gap > NEAR {
            return 0.0;
        }
        let heading = |u: VehicleId| crate::snapshot::vehicle_pose(self, &self.vehicles[u]).1;
        let half_angle = (heading(id) - heading(o.veh)) / 2.0;
        self.vehicles[id].driver.width.min(self.vehicles[o.veh].driver.width) * half_angle.sin().abs()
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
        let on = self.occ[o].iter().filter(|x| x.main).map(|x| x.veh);
        let from = self.net.lanes[o].from_lane.map_or(&[][..], |f| &self.occ[f][..]);
        let approaching = from.iter().filter(|x| x.main && self.vehicles[x.veh].committed == Some(o)).map(|x| x.veh);
        for u in on.chain(approaching) {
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
        // The same range as at spawn (see `Driver::sample`).
        let wf = self.params.weather.time_gap_factor;
        let (lo, hi) = (d.min * wf, d.max * wf);
        for v in self.vehicles.iter_mut() {
            if !v.alive || v.class != VehicleClass::Car {
                continue;
            }
            let z = crate::rng::keyed_normal(self.seed, stream::TIME_GAP_DRIFT, v.agent_key, self.tick);
            let dr = &mut v.driver;
            dr.idm_t = (dr.idm_t_mean + (dr.idm_t - dr.idm_t_mean) * rho + noise * z).clamp(lo, hi);
        }
    }

    /// Ornstein-Uhlenbeck drift of each car driver's v0 factor around the
    /// driver's own mean (exact discretisation). The deviation is relative
    /// to the mean (sd 0.03 = 3 % of the driver's speed) and stays within
    /// three standard deviations.
    fn drift_desired_speeds(&mut self, dt: f64) {
        let d = self.params.speed_drift.clone();
        if !d.enabled || d.sd <= 0.0 {
            return;
        }
        let rho = (-dt / d.tau).exp();
        let noise = d.sd * (1.0 - rho * rho).sqrt();
        for v in self.vehicles.iter_mut() {
            if !v.alive || v.class != VehicleClass::Car {
                continue;
            }
            let z = crate::rng::keyed_normal(self.seed, stream::SPEED_DRIFT, v.agent_key, self.tick);
            let dr = &mut v.driver;
            let mean = dr.v0_factor_mean;
            if mean <= 0.0 {
                continue; // no recorded mean (state from an older file)
            }
            let dev = ((dr.v0_factor / mean - 1.0) * rho + noise * z).clamp(-3.0 * d.sd, 3.0 * d.sd);
            dr.v0_factor = mean * (1.0 + dev);
        }
    }

    /// Mean grade under a body of length `len` whose front is at `pos` on
    /// `lane` (the part of the body on this lane; the grade at the front if
    /// less than 1 m of it is).
    fn body_grade(&self, lane: LaneId, pos: f64, len: f64) -> f64 {
        let l = &self.net.lanes[lane];
        if l.z.is_empty() {
            return 0.0;
        }
        let front = pos.clamp(0.0, l.length);
        let rear = (front - len).max(0.0);
        if front - rear < 1.0 {
            return l.grade_at(front);
        }
        (l.z_at(front) - l.z_at(rear)) / (front - rear)
    }

    fn compute_accels(&mut self) {
        self.accel.clear();
        self.accel.resize(self.vehicles.len(), 0.0);
        for id in 0..self.vehicles.len() {
            if self.vehicles[id].alive {
                self.accel[id] = self.accel_of(id);
            }
        }
        for (v, &a) in self.vehicles.iter_mut().zip(&self.accel).filter(|(v, _)| v.alive) {
            v.a = a;
        }
    }

    /// Compute the accelerations again of the vehicles that changed lanes
    /// (`changed`: vehicle, old lane, new lane) and of those in these lanes
    /// or on the way into them from the junction before.
    fn compute_accels_near(&mut self, changed: &[(VehicleId, LaneId, LaneId)]) {
        let mut lanes: Vec<LaneId> = Vec::new();
        for lane in changed.iter().flat_map(|c| [c.1, c.2]) {
            lanes.push(lane);
            for &p in &self.net.lanes[lane].prev {
                lanes.push(p);
                lanes.extend(self.net.lanes[p].from_lane);
            }
        }
        lanes.sort_unstable();
        lanes.dedup();
        let mut ids: Vec<VehicleId> = lanes.iter().flat_map(|&l| self.occ[l].iter().map(|o| o.veh)).collect();
        ids.sort_unstable();
        ids.dedup();
        for &id in &ids {
            self.accel[id] = self.accel_of(id);
        }
        for id in ids {
            self.vehicles[id].a = self.accel[id];
        }
    }

    /// Acceleration (m/s^2) of vehicle `id` for this step.
    fn accel_of(&self, id: VehicleId) -> f64 {
        let v = &self.vehicles[id];
        if v.disabled || v.delivering() {
            // Stands still (it was stopped when it was placed, or it
            // stopped for its delivery).
            return 0.0;
        }
        let (mut a, _) = self.path_accel(id, v.lane, v.s, v.lat);
        // During a lane change, also respect leaders in the lane being
        // left; a rider that sticks out of its lane, those in the
        // neighbour lane on that side.
        let side_lane = match v.lc_from {
            Some(from) => Some((from, v.lc_side)),
            None if v.class.is_micro() => {
                let l = &self.net.lanes[v.lane];
                let over = v.lat.abs() + v.driver.width / 2.0 - l.width / 2.0;
                let n = if v.lat < 0.0 { l.outer } else { l.inner };
                n.filter(|_| over > OVERHANG_TOLERANCE).map(|n| (n, if v.lat < 0.0 { 1.0 } else { -1.0 }))
            }
            None => None,
        };
        if let Some((from, side)) = side_lane {
            let pos = self.net.map_pos(v.lane, v.s, from);
            let lat_from = v.lat + side * self.net.lane_spacing(from, v.lane);
            let p = v.driver.idm();
            let v0 = v.driver.desired_speed(self.net.lanes[from].speed_limit);
            for o in self.occ[from].iter().rev() {
                if o.veh == id || o.pos <= pos || !self.lat_overlap(v, lat_from, o) {
                    continue;
                }
                a = a.min(acc_model(&p, v.v, v0, o.pos - o.len - pos, o.v, o.a));
                if !o.micro {
                    break;
                }
            }
            // A rider out of its lane drops back behind a rider alongside
            // that is ahead of it, so that it can get in line.
            if v.lc_from.is_none() {
                let alongside = self.occ[v.lane].iter().any(|o| o.veh != id && o.main && o.micro && o.pos > v.s && o.pos - o.len < v.s);
                if alongside {
                    a = a.min(-v.driver.idm_b);
                }
            }
        }
        if !self.sirens.is_empty() {
            a = self.siren_accel(id, a);
        }
        a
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
                let was_changing = v.lc_from.take().is_some();
                v.lc_aborted = false;
                self.vehicles[id].oncoming = None;
                let v = &mut self.vehicles[id];
                if v.emergency || v.aside.is_some() || !v.class.is_micro() && v.lat.abs() > 0.1 {
                    // It moves back to its lane on the way (`lateral_update`),
                    // also from a lane change that was not at its end.
                } else if !v.class.is_micro() {
                    v.lat = 0.0;
                } else {
                    // The body moves into the new lane: always for a rider
                    // that could not stop before the line mid-change (safety
                    // net); in a lane narrower than the one before, only when
                    // that does not cut into someone alongside.
                    let max = ((self.net.lanes[next].width - v.driver.width) / 2.0).max(0.0);
                    let inside = v.lat.clamp(-max, max);
                    if inside != v.lat && (was_changing || self.lat_free(id, inside)) {
                        self.vehicles[id].lat = inside;
                    }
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
                    if !v.class.is_micro() && v.transit.is_none() {
                        self.travel_times.observe_turn(old_link, v.route[v.route_idx], lt);
                    }
                    v.committed = None;
                    v.enter_link_time = self.time + dt;
                    self.maybe_reroute(id);
                    self.avoid_closed_links(id);
                }
                let k = self.vehicles[id].route_idx;
                let pn = self.next_on_route(id, next, k);
                self.vehicles[id].plan_next = pn;
            }
            // Optional removal of permanently stuck vehicles.
            let ta = self.params.junction.teleport_after;
            let v = &self.vehicles[id];
            if ta > 0.0 && v.alive && !v.disabled && !v.delivering() && v.stuck_time > ta && v.transit.is_none() {
                self.stats.teleported += 1;
                self.remove_vehicle(id);
            }
        }
    }

    /// A vehicle stopped near the end of a lane that has no connector to the
    /// next link of its route (the mandatory lane change failed, for example
    /// in a jam where two drivers need to swap lanes). [D] after
    /// `stranded_wait` seconds it gives up the lane change. The first
    /// vehicle at a green light holds up the lane behind it, so it goes
    /// on after `STRANDED_AT_GREEN` seconds.
    fn is_stranded(&self, id: VehicleId) -> bool {
        const STRANDED_AT_GREEN: f64 = 4.0;
        let v = &self.vehicles[id];
        let l = &self.net.lanes[v.lane];
        if l.is_connector() || v.transit.is_some() || v.is_last_link() || v.lc_from.is_some() || l.length - v.s > 30.0 {
            return false;
        }
        let holds_up_green = || {
            let m = v.class.mask();
            l.length - v.s < l.stop_back + 6.0
                && l.next.iter().any(|&c| {
                    let c = &self.net.lanes[c];
                    c.allows(m) && c.signal_group.is_some_and(|g| self.signals.green_for(g) > STRANDED_AT_GREEN)
                })
        };
        v.stuck_time > self.params.mobil.stranded_wait || v.stuck_time > STRANDED_AT_GREEN && holds_up_green()
    }

    /// New route that starts with a connector from the current lane.
    /// Candidates are ordered by link id for determinism; the cheapest
    /// route by current travel times wins.
    fn reroute_from_lane(&mut self, id: VehicleId) -> bool {
        let m = self.vehicles[id].class.mask();
        // Not over a turn that an incident closes.
        let cands = self.links_after_lane(id, |c| {
            self.net.lanes[c]
                .to_lane
                .is_some_and(|t| !self.entry_blocked.contains(&t) && self.net.lanes[t].link.is_some_and(|l| !self.link_closed(l)))
        });
        if self.reroute_over(id, &cands) {
            return true;
        }
        // No route to the destination from any reachable link (turn bans, or
        // all of the links leave the network): take the way to the exit with
        // the fewest links and leave there. A driver who stood here for ever
        // would block the lane.
        let Some(way) = self.way_out(m, &cands) else { return false };
        self.go_on_with(id, way);
        true
    }

    /// The links from one of `starts` to the first link with no link after it.
    fn way_out(&self, m: ModeMask, starts: &[LinkId]) -> Option<Vec<LinkId>> {
        let mut came: HashMap<LinkId, Option<LinkId>> = starts.iter().map(|&l| (l, None)).collect();
        let mut queue: VecDeque<LinkId> = starts.iter().copied().collect();
        while let Some(l) = queue.pop_front() {
            let next = self.net.successor_links(l, m);
            if next.is_empty() {
                let mut way = vec![l];
                while let Some(before) = came[way.last().unwrap()] {
                    way.push(before);
                }
                way.reverse();
                return Some(way);
            }
            for n in next {
                came.entry(n).or_insert_with(|| {
                    queue.push_back(n);
                    Some(l)
                });
            }
        }
        None
    }

    /// A driver who has stood at the stop line for a long time because the
    /// street after the turn is full, or (a truck) because somebody stands in
    /// the area that the turn needs, or (after a longer time) for any reason.
    /// [D] The driver then looks for another way from time to time: full
    /// streets around a block that wait for each other never clear without
    /// this.
    fn is_boxed_in(&self, id: VehicleId, c: LaneId) -> bool {
        const BOXED_IN_WAIT: f64 = 120.0;
        const ANY_REASON_WAIT: f64 = 300.0;
        const LOOK_EVERY: u64 = 40;
        let v = &self.vehicles[id];
        v.wait_time > BOXED_IN_WAIT
            && (self.tick + id as u64).is_multiple_of(LOOK_EVERY)
            && v.transit.is_none()
            && !v.is_last_link()
            && (v.wait_time > ANY_REASON_WAIT || self.cannot_go(id, c))
    }

    /// New route over another turn from this lane, with room after it now.
    fn reroute_to_free_exit(&mut self, id: VehicleId) -> bool {
        let now = self.vehicles[id].plan_next;
        let cands = self.links_after_lane(id, |c| {
            let to = self.net.lanes[c].to_lane.and_then(|l| self.net.lanes[l].link);
            now != Some(c) && to.is_some_and(|l| !self.link_closed(l)) && !self.cannot_go(id, c)
        });
        self.reroute_over(id, &cands)
    }

    /// The links after the lane of the vehicle, over the connectors that it
    /// may use and that `usable` accepts, by link id.
    fn links_after_lane(&self, id: VehicleId, usable: impl Fn(LaneId) -> bool) -> Vec<LinkId> {
        let v = &self.vehicles[id];
        let m = v.class.mask();
        let mut links: Vec<LinkId> = self.net.lanes[v.lane]
            .next
            .iter()
            .filter(|&&c| self.net.lanes[c].allows(m) && usable(c))
            .filter_map(|&c| self.net.lanes[self.net.lanes[c].to_lane?].link)
            .collect();
        links.sort_unstable();
        links.dedup();
        links
    }

    /// Take the cheapest route to the destination over one of `links`, which
    /// follow the link of the vehicle. False if there is none.
    fn reroute_over(&mut self, id: VehicleId, links: &[LinkId]) -> bool {
        let v = &self.vehicles[id];
        let m = v.class.mask();
        let dest = *v.route.last().unwrap();
        let stop = v.stop_ahead();
        let key = hash_words(&[v.agent_key, self.tick, 0x5752]);
        let mut best: Option<(f64, Vec<LinkId>)> = None;
        for &nl in links {
            // Still by way of its stop, if there is a way.
            let by_stop = stop.and_then(|_| self.route_over(m, nl, stop, dest, key));
            let Some(r) = by_stop.or_else(|| self.route_over(m, nl, None, dest, key)) else { continue };
            let cost: f64 = r.iter().map(|&l| self.travel_times.ema[l]).sum();
            if best.as_ref().is_none_or(|(c, _)| cost < *c) {
                best = Some((cost, r));
            }
        }
        let Some((_, r)) = best else { return false };
        self.go_on_with(id, r);
        true
    }

    /// The route of the vehicle is its current link and then `rest`.
    fn go_on_with(&mut self, id: VehicleId, rest: Vec<LinkId>) {
        let v = &mut self.vehicles[id];
        let mut nr = vec![v.current_link()];
        nr.extend(rest);
        v.set_route(nr);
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
        if let Some(r) = self.route_over(v.class.mask(), cur, v.stop_ahead(), dest, key) {
            self.vehicles[id].set_route(r);
        }
    }

    pub(crate) fn reserve_exit(&mut self, id: VehicleId, conn: LaneId) {
        self.release_reservation(id);
        let exit = self.net.lanes[conn].to_lane.unwrap();
        let v = &self.vehicles[id];
        let m = v.driver.length + v.driver.idm_s0;
        self.reserved[exit] += m;
        let by = &mut self.reserved_by[exit];
        by.insert(by.partition_point(|&w| w < id), id);
        self.vehicles[id].reservation = Some((exit, m));
    }

    /// Insert a vehicle directly (tests and tools). `route` must start with the
    /// link of `lane`. Returns the vehicle id.
    pub fn spawn_vehicle_at(&mut self, class: VehicleClass, route: Vec<LinkId>, lane: LaneId, s: f64, v: f64) -> VehicleId {
        assert_eq!(self.net.lanes[lane].link, Some(route[0]), "route must start on the lane's link");
        let key = self.next_key;
        self.next_key += 1;
        let mut rng = SplitMix64::keyed(&[self.seed, stream::SPAWN_PARAMS, key]);
        let driver = Driver::sample(class, &self.params, &mut rng);
        self.insert_vehicle(SpawnReq { class, route, line: None, via: None }, driver, lane, v, key);
        let id = self.vehicles.iter().rposition(|x| x.alive && x.agent_key == key).unwrap();
        self.vehicles[id].s = s.max(self.vehicles[id].driver.length);
        self.rebuild_occupancy();
        id
    }

    // ------------------------------------------------------------------
    // Queries for UI and tests
    // ------------------------------------------------------------------

    /// Vehicles on a lane, front first: (id, front position).
    pub fn lane_vehicles(&self, lane: LaneId) -> Vec<(VehicleId, f64)> {
        self.occ[lane].iter().filter(|o| o.main).map(|o| (o.veh, o.pos)).collect()
    }

    /// True if occupant `o` of `lane` is ahead of vehicle `id` at `pos`.
    /// A diverge copy of a vehicle on a sibling connector (same start) is
    /// compared by that vehicle's own position on its connector: the copy is
    /// mapped into this lane's frame, and two side-by-side riders whose paths
    /// cross could each see the other's copy a few centimetres ahead and
    /// wait for ever. Equal positions: the lower id goes first.
    fn is_ahead(&self, id: VehicleId, lane: LaneId, pos: f64, o: &Occ) -> bool {
        if o.diverge {
            let other = &self.vehicles[o.veh];
            let (me, ol) = (&self.net.lanes[lane], &self.net.lanes[other.lane]);
            if me.is_connector() && ol.is_connector() && other.lane != lane && ol.from_lane == me.from_lane {
                return other.s > pos || (other.s == pos && o.veh < id);
            }
        }
        o.pos > pos
    }

    /// Every body on a lane (main entries, lane-change shadows, tails and
    /// diverge copies), front first. For debugging and tools.
    pub fn lane_occupancy(&self, lane: LaneId) -> &[Occ] {
        &self.occ[lane]
    }

    pub fn aspect_of_crossing(&self, x: CrossingId) -> Option<Aspect> {
        self.net.crossings[x].signal_group.map(|g| self.signals.aspect(g))
    }
}

/// Speed (m/s) at which a rider with climbing power `power` (W/kg) holds
/// upgrade `grade`: v (g grade + level resistance(v)) = max(power, power
/// to hold `v0` on the level), at most `v0`. The max keeps a strong rider
/// at `v0` on a slight upgrade (no jump in speed at the start of a grade).
pub(crate) fn climb_speed(cp: &crate::params::ClimbParams, power: f64, v0: f64, grade: f64) -> f64 {
    let need = |v: f64| v * (crate::params::G * grade + cp.level_resistance(v));
    let p = power.max(v0 * cp.level_resistance(v0));
    if need(v0) <= p {
        return v0;
    }
    // need() rises with v: bisection on [0, v0].
    let (mut lo, mut hi) = (0.0, v0);
    for _ in 0..40 {
        let m = 0.5 * (lo + hi);
        if need(m) > p {
            hi = m;
        } else {
            lo = m;
        }
    }
    lo
}
