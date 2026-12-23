//! WebAssembly entry points for the live demo pages: the demonstration city
//! (`scenarios::demo_city`) and Midtown Manhattan (`manhattan::midtown`) run
//! in the browser, and the page changes the demand while traffic moves
//! (`Simulation::set_demand_scale`).
//!
//! The ABI is plain functions with integer and float arguments, so the page
//! needs no generated glue code. Text results (JSON) are at `tl_out_ptr()` /
//! `tl_out_len()` until the next call that writes output.
//!
//! 1. `tl_start(scenario, seed)`: 0 = demonstration city, 1 = Midtown.
//!    Returns 0, or 1 for an unknown scenario. The demand starts at scale 1.
//! 2. `tl_network()`: output = the network (`NetworkView` JSON, with
//!    `"type":"network"`, the same as line 1 of a recording).
//! 3. `tl_set_demand(scale)` at any time (finite, >= 0).
//!    `tl_time_of_day(on, clock, rate)`: on = 1 uses the 24-hour demand
//!    profile (`DemandProfile::manhattan`) with the clock at `clock` s after
//!    midnight, running `rate` clock seconds per simulated second; on = 0
//!    gives constant demand. `tl_profile()`: output = the 24 hourly factors.
//!    `tl_add_incident(x, y, whole)`: a broken-down car on the car lane
//!    nearest to (x, y) m (within 4 m); whole = 1 blocks every car lane of
//!    that street (direction) and closes it. Returns the number placed, or 0
//!    (output = the reason as JSON text). `tl_clear_incidents()`.
//!    `tl_view(x0, y0, x1, y1)`: the part of the network on screen (m).
//!    `tl_fast_model(on)`: on = 1 runs the links outside the view (plus
//!    [`VIEW_MARGIN`]) in the fast queue model (`Simulation::set_meso_view`);
//!    on = 0 runs every link in the full model. Default: on, with no view
//!    yet (all links full until the first `tl_view`).
//!    `tl_walks(on)`: on = 0 stops the pedestrian flows; on = 1 starts them
//!    again, with the full crowd on its way at once (`Simulation::set_walks`:
//!    for a short warm-up).
//!    Pick-up tool (`Simulation::pick_up`): `tl_pick_up(id)` lifts the road
//!    user with snapshot id `id` (as in the frames) out of the traffic;
//!    `tl_put_down(id, x, y)` puts it down near (x, y) m, and it goes on to
//!    its destination; `tl_put_back(id)` puts it where it was taken. Each
//!    returns 0, or 1 when refused (output = the reason as JSON text). A
//!    successful `tl_put_down` or `tl_put_back` writes where the road user
//!    stands (`PutSpot` JSON: x, y, heading, length, width).
//!    `tl_destination(id)`: output = where a held road user goes (JSON
//!    [x, y]); `tl_set_destination(id, x, y)`: send it to another street or
//!    sidewalk (same output, or the reason).
//!    `tl_check(id, x, y)`: the same answer as `tl_put_down`, but nothing
//!    changes (for a mark at the pointer).
//!    `tl_place_new(kind, x, y)` adds a new road user near (x, y) m: kind
//!    0 = car, 1 = truck, 2 = bicycle, 3 = e-scooter, 4 = person,
//!    5 = ambulance on a call. It goes to
//!    a destination of the demand. Output = [snapshot id, `PutSpot`], or the
//!    reason. `tl_check_new(kind, x, y)`: where it would stand, or the
//!    reason; nothing changes. `tl_drop_lanes(kind)`: output = the lane ids
//!    where a vehicle of this kind can be put (JSON list; empty for a
//!    person, who goes on any sidewalk).
//!    `tl_speed_limit(x, y, limit)`: the street nearest to (x, y) m (both
//!    directions) gets the speed limit `limit` m/s; `limit` < 0 puts back
//!    the limit as built. Returns the number of streets changed, or 0
//!    (output = the reason as JSON text).
//!    Signals: `tl_signal_at(x, y)`: output = the plan of the signal nearest
//!    to (x, y) m ([`SignalInfo`] JSON). `tl_signal(node)`: the same for the
//!    signal at junction `node`. `tl_signal_green(node, phase, seconds)`: set
//!    one green time; `tl_signal_reset(node)`: as built; output = the new
//!    plan. All return 0, or 1 (output = the reason as JSON text).
//!    Junctions: `tl_junction_at(x, y)`: output = the junction nearest to
//!    (x, y) m that can change ([`JunctionInfo`] JSON).
//!    `tl_junction_set(node, kind)`: stop signs (0), traffic lights (1), or
//!    as built (2); then call `tl_network` again. A roundabout needs a new
//!    run: `tl_start_demo(seed, places)` in place of `tl_start`.
//!    `tl_charge(dollars)`: the congestion charge of Midtown (0 = done).
//!    Delay map: `tl_link_lanes()`: output = the lane ids of each link (JSON
//!    list of lists, by link id); `tl_heat()`: output = per link the mean
//!    speed of its road users now over its speed limit, or -1 when it is
//!    empty (JSON list, see [`LiveRun::heat`]).
//!    Near misses: `tl_watch_near_misses(on)`: count from now on (1) or stop
//!    (0); `tl_near_misses()`: output = the counts and the map
//!    ([`NearMissMap`] JSON).
//!    `tl_trip(id)`: output = the trip of the road user with snapshot id
//!    `id` (`TripInfo` JSON: kind, speeds, trip time, path left), for a
//!    follow camera. Returns 0, or 1 when it is not on the road.
//!    `tl_weather(kind)`: 0 = clear, 1 = rain, 2 = snow (FHWA presets, see
//!    `WeatherParams::rain`); the drivers on the road take it at once.
//! 4. `tl_advance(seconds)` runs the simulation and returns the new time.
//! 5. `tl_frame()`: output = the current frame (`FrameView` JSON, rounded as
//!    in recordings). `tl_stats()`: output = totals (JSON, see [`LiveStats`]).
//!
//! Status codes: 0 = done, 1 = bad argument, 2 = no run is active.
//!
//! A panic in the core stops the module with a trap (wasm has no unwinding).
//! The message is kept: the page reads it with `tl_panic_ptr()` /
//! `tl_panic_len()`. Make a new instance after a trap.

use std::cell::RefCell;
use std::sync::Once;

use traffic_sim::demand::DemandProfile;
use traffic_sim::geom::Vec2;
use traffic_sim::network::NodeControl;
use traffic_sim::params::WeatherParams;
use traffic_sim::scenarios::DemoCity;
use traffic_sim::sim::NewUser;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::{manhattan, scenarios, Params};
use traffic_view_api::{round_frame, AgentKind, AgentView, FrameView, NetworkView};

/// Demand runs to this time (s): 30 days, longer than any page visit.
pub const DEMAND_UNTIL: f64 = 30.0 * 86_400.0;

/// Links within this distance (m) of the view stay in the full model, so
/// that vehicles near the edge of the screen do not come and go.
pub const VIEW_MARGIN: f64 = 60.0;

/// A tap this near (m) to the centre of a junction means its signal.
const SIGNAL_REACH: f64 = 45.0;

/// The plan of a signal, with its place (m) and the travel directions of the
/// streets of each phase (unit vectors).
#[derive(serde::Serialize)]
pub struct SignalInfo {
    pub x: f64,
    pub y: f64,
    pub headings: Vec<Vec<[f64; 2]>>,
    #[serde(flatten)]
    pub plan: traffic_sim::sim::SignalPlan,
}

/// How a junction is controlled, for the page.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "lowercase")]
pub enum JunctionKind {
    /// Stop signs for everyone.
    Stop,
    /// Traffic lights.
    Signal,
    /// Signs on the smaller streets, or no signs.
    Signs,
    Roundabout,
}

/// A junction that the player can change.
#[derive(Clone, Debug, serde::Serialize)]
pub struct JunctionInfo {
    /// Its number in the network (none for a roundabout, which has many).
    pub node: Option<usize>,
    pub x: f64,
    pub y: f64,
    pub kind: JunctionKind,
    pub changed: bool,
    /// Its bit in the list of roundabouts of `tl_start_demo`, if there is
    /// room for one.
    pub place: Option<usize>,
}

/// People this far (m) outside the view still go to the page, and still
/// avoid each other.
const PED_MARGIN: f64 = 20.0;
/// In a view of a larger area (m2) people are too small to see how they walk.
const PED_DETAIL_AREA: f64 = 0.6e6;
/// Most people in one frame.
const MAX_PEOPLE: usize = 5000;

/// A click up to this distance (m) beside a street lane is on that lane.
const CLICK_REACH: f64 = 4.0;

/// When another road user is at the click, an incident goes this far (m) up or
/// down the lane: the first of these with room.
const INCIDENT_SHIFTS: [f64; 10] = [3.0, 6.0, 9.0, 12.0, 16.0, 22.0, 30.0, 40.0, 50.0, 60.0];
/// The number of these for one lane. (A closed street is closed wherever on
/// it the cars stand, so there the shift can be longer.)
const ONE_LANE_SHIFTS: usize = 5;

/// The scenarios a page can start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Scenario {
    DemoCity,
    Midtown,
}

impl Scenario {
    pub fn from_code(code: u32) -> Option<Self> {
        match code {
            0 => Some(Scenario::DemoCity),
            1 => Some(Scenario::Midtown),
            _ => None,
        }
    }
}

/// One live run: the scenario, its view mapping and the stepping logic.
pub struct LiveRun {
    pub city: DemoCity,
    pub bridge: ViewBridge,
    scenario: Scenario,
    /// Bits of the places with a roundabout (demo city).
    roundabouts: u32,
    /// Fast queue model outside the view.
    pub fast_model: bool,
    /// The view: lower-left and upper-right corners (m).
    pub view: Option<(Vec2, Vec2)>,
}

/// One incident for the page: where to draw its marker.
#[derive(Debug, Clone, serde::Serialize)]
pub struct IncidentView {
    pub id: usize,
    pub x: f64,
    pub y: f64,
    /// The street is closed (every car lane blocked).
    pub closed: bool,
}

/// One speed sign of a changed street, for the page to draw.
#[derive(Debug, Clone, serde::Serialize)]
pub struct ZoneView {
    pub x: f64,
    pub y: f64,
    /// Travel direction (radians from +x).
    pub heading: f64,
    /// Speed limit (m/s).
    pub limit: f64,
    /// Lanes of the street (network lane ids), to mark the zone.
    pub lanes: Vec<usize>,
}

/// Totals for the page's statistics panel.
#[derive(Debug, Clone, serde::Serialize)]
pub struct LiveStats {
    /// Simulation time (s).
    pub t: f64,
    pub demand_scale: f64,
    /// Seconds after midnight when the time-of-day demand is on, else -1.
    pub clock: f64,
    /// Factor on the flows now: demand scale x time-of-day factor.
    pub demand_factor: f64,
    /// Generated demand at demand scale 1.0 now (vehicles/h, persons/h);
    /// the page multiplies by `demand_scale` to show the current demand.
    pub base_vehicles_per_hour: f64,
    pub base_peds_per_hour: f64,
    /// Charge ($) for a private car to drive into the area, or -1 when the
    /// scenario has none, and the number of car and truck trips under the
    /// charge over the number with no charge.
    pub road_charge: f64,
    pub charge_effect: f64,
    /// Vehicles in the network now, by class.
    pub cars: usize,
    pub buses: usize,
    pub trams: usize,
    pub bikes: usize,
    pub scooters: usize,
    pub trucks: usize,
    pub pedestrians: usize,
    /// Mean speed of the cars in the network now (m/s); a car in the fast
    /// model counts with its link length over its planned time on the link.
    pub car_mean_speed: f64,
    /// Share of cars in the network that are slower than 1 m/s.
    pub cars_stopped_share: f64,
    /// Totals since the start.
    pub vehicles_spawned: u64,
    pub vehicles_arrived: u64,
    pub peds_arrived: u64,
    pub boardings: u64,
    /// Mean travel time of the vehicles that arrived (s).
    pub mean_trip_time: f64,
    /// Vehicles in the fast queue model now (in the class counts too).
    pub fast_model_vehicles: usize,
    /// Links in the fast model now.
    pub fast_model_links: usize,
    /// Trucks double-parked for a kerb delivery now, and deliveries so far.
    pub deliveries_now: usize,
    pub deliveries: u64,
    /// Streets with a changed speed limit: a sign at the start of each.
    pub speed_zones: Vec<ZoneView>,
    /// Places (m) of the junctions whose green times the player changed.
    pub changed_signals: Vec<[f64; 2]>,
    /// Places (m) of the junctions with another control than as built.
    pub changed_junctions: Vec<[f64; 2]>,
    /// Ambulances on a call now (agent ids).
    pub ambulances: Vec<u64>,
    /// Incidents now (broken-down cars).
    pub incidents: Vec<IncidentView>,
    /// Fault counters (must stay 0).
    pub overlaps: u64,
    pub conflict_overlaps: u64,
    pub ped_conflicts: u64,
}

impl LiveRun {
    /// Build a scenario with demand at scale 1.0 until [`DEMAND_UNTIL`].
    pub fn new(scenario: Scenario, seed: u64) -> Self {
        let p = Params::default();
        let city = match scenario {
            Scenario::DemoCity => scenarios::demo_city(p, seed, DEMAND_UNTIL),
            Scenario::Midtown => manhattan::midtown(p, seed, DEMAND_UNTIL),
        };
        Self::of(city, scenario, 1)
    }

    /// The demo city with roundabouts at the junctions of `places` (bit `k`:
    /// `scenarios::DEMO_ROUNDABOUTS[k]`).
    pub fn demo_with(seed: u64, places: u32) -> Self {
        let all = scenarios::DEMO_ROUNDABOUTS.iter().enumerate();
        let at: Vec<_> = all
            .filter(|(k, _)| places >> k & 1 == 1)
            .map(|(_, &r)| r)
            .collect();
        let city = scenarios::demo_city_with(Params::default(), seed, DEMAND_UNTIL, 1.0, &at);
        Self::of(city, Scenario::DemoCity, places)
    }

    fn of(city: scenarios::DemoCity, scenario: Scenario, roundabouts: u32) -> Self {
        let bridge = ViewBridge::new(&city.sim);
        LiveRun {
            city,
            bridge,
            scenario,
            roundabouts,
            fast_model: true,
            view: None,
        }
    }

    /// Set the view and the fast-model switch, and choose the links of the
    /// fast model from them.
    pub fn set_view(&mut self, view: Option<(Vec2, Vec2)>, fast_model: bool) {
        self.view = view;
        self.fast_model = fast_model;
        let v = if fast_model { view } else { None };
        self.city.sim.set_meso_view(v, VIEW_MARGIN);
        self.choose_ped_detail();
    }

    /// People avoid each other only where the screen shows it.
    /// (A small crowd costs little: then everywhere.)
    fn choose_ped_detail(&mut self) {
        let v = self
            .view
            .filter(|_| self.fast_model && self.city.sim.active_peds() > MAX_PEOPLE);
        self.city.sim.set_ped_detail(v.map(|(lo, hi)| {
            if (hi.x - lo.x) * (hi.y - lo.y) > PED_DETAIL_AREA {
                return (Vec2::ZERO, Vec2::ZERO);
            }
            let m = Vec2::new(PED_MARGIN, PED_MARGIN);
            (lo - m, hi + m)
        }));
    }

    pub fn network(&self) -> &NetworkView {
        self.bridge.network()
    }

    /// Run until `seconds` more of simulation time have passed (whole steps).
    pub fn advance(&mut self, seconds: f64) -> f64 {
        // (The crowd can grow or go while the view stays.)
        self.choose_ped_detail();
        let end = self.city.sim.time + seconds.max(0.0);
        while self.city.sim.time < end - 1e-9 {
            self.city.step();
        }
        self.city.sim.time
    }

    /// Place an incident on the car lane nearest to `(x, y)` (within 4 m of
    /// the lane edge), centred there; with `whole_street`, on every car lane
    /// of that link (all or none). Returns the incident ids.
    pub fn add_incident_at(
        &mut self,
        x: f64,
        y: f64,
        whole_street: bool,
    ) -> Result<Vec<usize>, String> {
        let sim = &mut self.city.sim;
        let car = traffic_sim::network::modes::CAR;
        let Some((lane, s)) = sim.net.lane_at(Vec2::new(x, y), CLICK_REACH, car) else {
            return Err("no street for cars here".into());
        };
        // The click marks the middle of the car (about 4.5 m long).
        let front = s + 2.25;
        let lanes: Vec<usize> = if whole_street {
            let link = sim.net.lanes[lane].link.unwrap();
            sim.net.links[link]
                .lanes
                .iter()
                .copied()
                .filter(|&q| sim.net.lanes[q].allows(car))
                .collect()
        } else {
            vec![lane]
        };
        let shifts = if whole_street {
            &INCIDENT_SHIFTS[..]
        } else {
            &INCIDENT_SHIFTS[..ONE_LANE_SHIFTS]
        };
        let mut ids = Vec::new();
        for q in lanes {
            let sq = if q == lane {
                front
            } else {
                sim.net.map_pos(lane, front, q)
            };
            // Traffic can stand at the click: then the nearest free place in
            // the lane. (The reason to give is the one for the click.)
            let first = sim.add_incident(q, sq);
            let placed = first.or_else(|e| {
                let mut near = shifts.iter().flat_map(|&d| [sq + d, sq - d]);
                near.find_map(|s| sim.add_incident(q, s).ok()).ok_or(e)
            });
            match placed {
                Ok(id) => ids.push(id),
                Err(e) => {
                    for id in ids {
                        sim.clear_incident(id);
                    }
                    return Err(e);
                }
            }
        }
        Ok(ids)
    }

    /// Speed limit `limit` (m/s; None: as built) on the street nearest to
    /// (x, y) (a motor lane within 4 m), both directions. Returns the links
    /// changed.
    pub fn set_speed_limit_at(
        &mut self,
        x: f64,
        y: f64,
        limit: Option<f64>,
    ) -> Result<Vec<usize>, String> {
        let sim = &mut self.city.sim;
        let motor = traffic_sim::network::modes::MOTOR;
        let Some((lane, _)) = sim.net.lane_at(Vec2::new(x, y), CLICK_REACH, motor) else {
            return Err("no street here".into());
        };
        let link = sim.net.lanes[lane].link.unwrap();
        let mut links = vec![link];
        if let Some(r) = sim.net.links[link].reverse {
            links.push(r);
        }
        for &l in &links {
            sim.set_speed_limit(l, limit)?;
        }
        Ok(links)
    }

    /// The junction nearest to a point that the player can change.
    pub fn junction_at(&self, p: Vec2) -> Result<JunctionInfo, String> {
        if self.scenario == Scenario::DemoCity {
            for (k, &r) in scenarios::DEMO_ROUNDABOUTS.iter().enumerate() {
                let at = scenarios::demo_junction(r);
                if self.roundabouts >> k & 1 == 1 && at.distance(p) <= SIGNAL_REACH {
                    return Ok(JunctionInfo {
                        node: None,
                        x: at.x,
                        y: at.y,
                        kind: JunctionKind::Roundabout,
                        changed: k != 0,
                        place: Some(k),
                    });
                }
            }
        }
        let n = self.city.sim.junction_at(p, SIGNAL_REACH);
        self.junction(n.ok_or("no junction here that can change")?)
    }

    pub fn junction(&self, node: usize) -> Result<JunctionInfo, String> {
        let sim = &self.city.sim;
        if !sim.can_change_junction(node) {
            return Err("this junction cannot change".into());
        }
        let n = &sim.net.nodes[node];
        let place = scenarios::DEMO_ROUNDABOUTS
            .iter()
            .position(|&r| scenarios::demo_junction(r).distance(n.pos) < 1.0);
        let place = place.filter(|_| self.scenario == Scenario::DemoCity);
        Ok(JunctionInfo {
            node: Some(node),
            x: n.pos.x,
            y: n.pos.y,
            kind: match n.control {
                NodeControl::AllWayStop => JunctionKind::Stop,
                NodeControl::Signal => JunctionKind::Signal,
                _ => JunctionKind::Signs,
            },
            changed: sim.changed_junctions().contains(&node) || place == Some(0),
            place,
        })
    }

    /// Give junction `node` stop signs (0), traffic lights (1), or its
    /// control as built (2). The network of the page changes.
    pub fn set_junction(&mut self, node: usize, kind: u32) -> Result<(), String> {
        let sim = &mut self.city.sim;
        match kind {
            0 => sim.set_junction_control(node, NodeControl::AllWayStop)?,
            1 => sim.set_junction_control(node, NodeControl::Signal)?,
            _ => sim.reset_junction(node)?,
        }
        self.bridge = ViewBridge::new(&self.city.sim);
        Ok(())
    }

    /// The green times and queues of the signal at junction `node`.
    pub fn signal(&self, node: usize) -> Result<SignalInfo, String> {
        let sim = &self.city.sim;
        let plan = sim.signal_plan(node)?;
        let p = sim.net.nodes[node].pos;
        // Travel directions of the streets with green, for the labels.
        let headings = plan.phases.iter().map(|q| {
            let dir = |&l: &usize| sim.net.links[l].reference.end_dir();
            q.links.iter().map(dir).map(|d| [d.x, d.y]).collect()
        });
        Ok(SignalInfo {
            x: p.x,
            y: p.y,
            headings: headings.collect(),
            plan,
        })
    }

    /// Delay map: per link, the mean speed of the motor vehicles and riders
    /// on it now (micro and fast model) over its speed limit, rounded to
    /// 0.01; -1 for a link with nobody on it. Incidents and double-parked
    /// trucks count as standing still.
    pub fn heat(&self) -> Vec<f64> {
        let sim = &self.city.sim;
        let n = sim.net.links.len();
        let (mut sum, mut cnt) = (vec![0.0; n], vec![0usize; n]);
        for v in sim.vehicles.iter().filter(|v| v.alive) {
            if let Some(l) = sim.net.lanes[v.lane].link {
                sum[l] += v.v;
                cnt[l] += 1;
            }
        }
        for (l, (s, c)) in sum.iter_mut().zip(cnt.iter_mut()).enumerate() {
            for (_, _, _, v) in sim.meso_link_vehicles(l) {
                *s += v;
                *c += 1;
            }
        }
        (0..n)
            .map(|l| {
                if cnt[l] == 0 {
                    -1.0
                } else {
                    let r = sum[l] / cnt[l] as f64 / sim.net.links[l].speed_limit.max(1.0);
                    (r * 100.0).round() / 100.0
                }
            })
            .collect()
    }

    /// Leave out the people that are not on screen, and show at most
    /// [`MAX_PEOPLE`] of the others (always the same ones): a frame with the
    /// whole crowd of Midtown (about 40,000) takes too long to send.
    fn thin_people(&self, f: &mut FrameView) {
        let person = |a: &AgentView| a.kind == AgentKind::Pedestrian;
        if let Some((lo, hi)) = self.view {
            let (x, y) = (
                lo.x - PED_MARGIN..hi.x + PED_MARGIN,
                lo.y - PED_MARGIN..hi.y + PED_MARGIN,
            );
            f.agents
                .retain(|a| !person(a) || (x.contains(&a.x) && y.contains(&a.y)));
        }
        let n = f.agents.iter().filter(|a| person(a)).count();
        if n > MAX_PEOPLE {
            let one_in = n.div_ceil(MAX_PEOPLE).next_power_of_two() as u64;
            f.agents.retain(|a| !person(a) || a.id % one_in == 0);
        }
    }

    pub fn frame(&self) -> FrameView {
        let mut f = self.bridge.frame(&self.city.sim);
        self.thin_people(&mut f);
        round_frame(&mut f);
        f
    }

    pub fn stats(&self) -> LiveStats {
        let sim = &self.city.sim;
        let (base_veh, base_peds) = sim.base_demand_at(sim.time);
        let mut s = LiveStats {
            t: sim.time,
            demand_scale: sim.demand_scale(),
            clock: if sim.demand_profile().is_some() {
                sim.clock()
            } else {
                -1.0
            },
            demand_factor: sim.demand_factor(),
            base_vehicles_per_hour: base_veh,
            base_peds_per_hour: base_peds,
            road_charge: sim.road_charge().map_or(-1.0, |c| c.amount),
            charge_effect: sim.road_charge().map_or(1.0, |c| {
                sim.charged_trips(c.amount) / sim.charged_trips(0.0)
            }),
            cars: 0,
            buses: 0,
            trams: 0,
            bikes: 0,
            scooters: 0,
            trucks: 0,
            pedestrians: sim.active_peds(),
            car_mean_speed: 0.0,
            cars_stopped_share: 0.0,
            vehicles_spawned: sim.stats.spawned,
            vehicles_arrived: sim.stats.arrived,
            peds_arrived: sim.stats.ped_arrived,
            boardings: sim.stats.boardings,
            mean_trip_time: if sim.stats.arrived > 0 {
                sim.stats.total_travel_time / sim.stats.arrived as f64
            } else {
                0.0
            },
            incidents: sim
                .incidents()
                .into_iter()
                .map(|(id, lane, s)| {
                    let (p, _) =
                        sim.net
                            .lane_pose(lane, s - sim.vehicles[id].driver.length / 2.0, 0.0);
                    let closed = sim.net.lanes[lane].link.is_some_and(|l| sim.link_closed(l));
                    IncidentView {
                        id,
                        x: p.x,
                        y: p.y,
                        closed,
                    }
                })
                .collect(),
            deliveries_now: sim.deliveries_now().len(),
            deliveries: sim.stats.deliveries,
            ambulances: sim.emergency_vehicles().iter().map(|v| v.0).collect(),
            changed_junctions: sim
                .changed_junctions()
                .iter()
                .map(|&n| [sim.net.nodes[n].pos.x, sim.net.nodes[n].pos.y])
                .collect(),
            changed_signals: sim
                .changed_signals()
                .iter()
                .map(|&n| [sim.net.nodes[n].pos.x, sim.net.nodes[n].pos.y])
                .collect(),
            speed_zones: sim
                .speed_zones()
                .iter()
                .map(|&(link, limit)| {
                    let lane = sim.net.links[link].lanes[0];
                    let l = &sim.net.lanes[lane];
                    let (p, heading) =
                        sim.net
                            .lane_pose(lane, (l.length / 2.0).min(12.0), -(l.width / 2.0 + 1.5));
                    ZoneView {
                        x: p.x,
                        y: p.y,
                        heading,
                        limit,
                        lanes: sim.net.links[link].lanes.clone(),
                    }
                })
                .collect(),
            fast_model_vehicles: sim.meso_vehicles(),
            fast_model_links: (0..sim.net.links.len()).filter(|&l| sim.is_meso(l)).count(),
            overlaps: sim.stats.overlaps,
            conflict_overlaps: sim.stats.conflict_overlaps,
            ped_conflicts: sim.stats.ped_conflicts,
        };
        let (mut sum, mut stopped) = (0.0, 0usize);
        let meso = (0..sim.net.links.len())
            .flat_map(|l| sim.meso_link_vehicles(l))
            .map(|(_, c, _, v)| (c, v));
        for (class, v) in sim
            .vehicles
            .iter()
            .filter(|v| v.alive)
            .map(|v| (v.class, v.v))
            .chain(meso)
        {
            match class {
                VehicleClass::Car => {
                    s.cars += 1;
                    sum += v;
                    if v < 1.0 {
                        stopped += 1;
                    }
                }
                VehicleClass::Bus => s.buses += 1,
                VehicleClass::Tram => s.trams += 1,
                VehicleClass::Bicycle => s.bikes += 1,
                VehicleClass::EScooter => s.scooters += 1,
                VehicleClass::Truck => s.trucks += 1,
            }
        }
        if s.cars > 0 {
            s.car_mean_speed = sum / s.cars as f64;
            s.cars_stopped_share = stopped as f64 / s.cars as f64;
        }
        s
    }
}

#[derive(Default)]
struct State {
    out: Vec<u8>,
    run: Option<LiveRun>,
}

thread_local! {
    static STATE: RefCell<State> = RefCell::new(State::default());
    static PANIC: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

fn keep_panics() {
    static HOOK: Once = Once::new();
    HOOK.call_once(|| {
        let default = std::panic::take_hook();
        std::panic::set_hook(Box::new(move |info| {
            let msg = info.to_string().into_bytes();
            let _ = PANIC.try_with(|p| {
                if let Ok(mut p) = p.try_borrow_mut() {
                    *p = msg;
                }
            });
            default(info);
        }));
    });
}

/// Network JSON with the `"type":"network"` tag of recordings.
pub fn network_json(net: &NetworkView) -> Vec<u8> {
    let mut v = serde_json::to_value(net).unwrap();
    if let serde_json::Value::Object(m) = &mut v {
        m.insert("type".into(), "network".into());
    }
    serde_json::to_vec(&v).unwrap()
}

#[no_mangle]
pub extern "C" fn tl_start(scenario: u32, seed: u32) -> u32 {
    keep_panics();
    let Some(sc) = Scenario::from_code(scenario) else {
        return 1;
    };
    let run = LiveRun::new(sc, seed as u64);
    STATE.with(|s| s.borrow_mut().run = Some(run));
    0
}

/// The demo city with roundabouts at the places of the bits of `places`.
#[no_mangle]
pub extern "C" fn tl_start_demo(seed: u32, places: u32) -> u32 {
    keep_panics();
    let run = LiveRun::demo_with(seed as u64, places);
    STATE.with(|s| s.borrow_mut().run = Some(run));
    0
}

#[no_mangle]
pub extern "C" fn tl_network() -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &s.run else { return 2 };
        let out = network_json(run.network());
        s.out = out;
        0
    })
}

#[no_mangle]
pub extern "C" fn tl_set_demand(scale: f64) -> u32 {
    if !(scale.is_finite() && scale >= 0.0) {
        return 1;
    }
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => {
            run.city.sim.set_demand_scale(scale);
            0
        }
        None => 2,
    })
}

/// Time-of-day demand on (1) or off (0); see the module documentation.
#[no_mangle]
pub extern "C" fn tl_time_of_day(on: u32, clock: f64, rate: f64) -> u32 {
    if on > 1 || !(clock.is_finite() && rate.is_finite() && rate >= 0.0) {
        return 1;
    }
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => {
            let sim = &mut run.city.sim;
            if on == 1 {
                sim.set_demand_profile(Some(DemandProfile::manhattan()));
                sim.set_clock(clock, rate);
            } else {
                sim.set_demand_profile(None);
            }
            0
        }
        None => 2,
    })
}

/// Place an incident at (x, y); see the module documentation.
#[no_mangle]
pub extern "C" fn tl_add_incident(x: f64, y: f64, whole: u32) -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &mut s.run else { return 0 };
        match run.add_incident_at(x, y, whole == 1) {
            Ok(ids) => ids.len() as u32,
            Err(e) => {
                s.out = serde_json::to_vec(&e).unwrap();
                0
            }
        }
    })
}

#[no_mangle]
pub extern "C" fn tl_clear_incidents() -> u32 {
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => {
            run.city.sim.clear_incidents();
            0
        }
        None => 2,
    })
}

/// Output: the 24 hourly factors of the time-of-day profile (JSON list).
#[no_mangle]
pub extern "C" fn tl_profile() -> u32 {
    let out = serde_json::to_vec(&DemandProfile::manhattan().hourly.to_vec()).unwrap();
    STATE.with(|s| s.borrow_mut().out = out);
    0
}

/// The view on screen; see the module documentation.
#[no_mangle]
pub extern "C" fn tl_view(x0: f64, y0: f64, x1: f64, y1: f64) -> u32 {
    if ![x0, y0, x1, y1].iter().all(|v| v.is_finite()) {
        return 1;
    }
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => {
            let fast = run.fast_model;
            run.set_view(
                Some((
                    Vec2::new(x0.min(x1), y0.min(y1)),
                    Vec2::new(x0.max(x1), y0.max(y1)),
                )),
                fast,
            );
            0
        }
        None => 2,
    })
}

/// Fast model outside the view on (1) or off (0).
#[no_mangle]
pub extern "C" fn tl_fast_model(on: u32) -> u32 {
    if on > 1 {
        return 1;
    }
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => {
            let view = run.view;
            run.set_view(view, on == 1);
            0
        }
        None => 2,
    })
}

/// Trip of a road user; see the module documentation.
#[no_mangle]
pub extern "C" fn tl_trip(id: f64) -> u32 {
    if !(0.0..9.0e15).contains(&id) {
        return 1;
    }
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &s.run else { return 2 };
        match run.city.sim.trip(id as u64) {
            Some(t) => {
                s.out = serde_json::to_vec(&t).unwrap();
                0
            }
            None => 1,
        }
    })
}

/// Pedestrian flows: 0 = off, 1 = on, with the full crowd at once.
#[no_mangle]
pub extern "C" fn tl_walks(on: u32) -> u32 {
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => {
            run.city.sim.set_walks(on != 0);
            0
        }
        None => 2,
    })
}

/// Charge ($) for a private car to drive into the area; 1 when the scenario
/// has none or the amount is not valid.
#[no_mangle]
pub extern "C" fn tl_charge(amount: f64) -> u32 {
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) if amount.is_finite() && amount >= 0.0 => {
            !run.city.sim.set_charge_amount(amount) as u32
        }
        Some(_) => 1,
        None => 2,
    })
}

/// Weather: 0 = clear, 1 = rain, 2 = snow.
#[no_mangle]
pub extern "C" fn tl_weather(kind: u32) -> u32 {
    let w = match kind {
        0 => WeatherParams::clear(),
        1 => WeatherParams::rain(),
        2 => WeatherParams::snow(),
        _ => return 1,
    };
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => match run.city.sim.set_weather(w) {
            Ok(()) => 0,
            Err(_) => 1,
        },
        None => 2,
    })
}

/// Run a pick-up tool call; 0 with the result in the output, or 1 with the
/// reason in the output.
fn hand<T: serde::Serialize>(
    f: impl FnOnce(&mut traffic_sim::Simulation) -> Result<T, String>,
) -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &mut s.run else { return 2 };
        match f(&mut run.city.sim) {
            Ok(v) => {
                s.out = serde_json::to_vec(&v).unwrap();
                0
            }
            Err(e) => {
                s.out = serde_json::to_vec(&e).unwrap();
                1
            }
        }
    })
}

/// Speed limit on the street at (x, y); see the module documentation.
#[no_mangle]
pub extern "C" fn tl_speed_limit(x: f64, y: f64, limit: f64) -> u32 {
    if !(x.is_finite() && y.is_finite() && limit.is_finite()) {
        return 0;
    }
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &mut s.run else { return 0 };
        match run.set_speed_limit_at(x, y, (limit >= 0.0).then_some(limit)) {
            Ok(l) => l.len() as u32,
            Err(e) => {
                s.out = serde_json::to_vec(&e).unwrap();
                0
            }
        }
    })
}

/// The plan of a signal, after `change` (see the module documentation).
fn signal_reply(
    node: impl FnOnce(&LiveRun) -> Result<usize, String>,
    change: impl FnOnce(&mut LiveRun, usize) -> Result<(), String>,
) -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &mut s.run else { return 2 };
        let info = node(run).and_then(|n| {
            change(run, n)?;
            run.signal(n)
        });
        let (code, out) = match &info {
            Ok(i) => (0, serde_json::to_vec(i)),
            Err(e) => (1, serde_json::to_vec(e)),
        };
        s.out = out.unwrap();
        code
    })
}

#[no_mangle]
pub extern "C" fn tl_signal_at(x: f64, y: f64) -> u32 {
    let near = |r: &LiveRun| {
        let at = r.city.sim.signal_at(Vec2::new(x, y), SIGNAL_REACH);
        at.ok_or_else(|| "no traffic light here".to_string())
    };
    signal_reply(near, |_, _| Ok(()))
}

#[no_mangle]
pub extern "C" fn tl_signal(node: u32) -> u32 {
    signal_reply(|_| Ok(node as usize), |_, _| Ok(()))
}

#[no_mangle]
pub extern "C" fn tl_signal_green(node: u32, phase: u32, seconds: f64) -> u32 {
    signal_reply(
        |_| Ok(node as usize),
        |r, n| {
            let plan = r.city.sim.signal_plan(n)?;
            let mut greens: Vec<f64> = plan.phases.iter().map(|p| p.green).collect();
            *greens.get_mut(phase as usize).ok_or("no such phase")? = seconds;
            // (A longest time as built can be above the limit.)
            for (g, p) in greens.iter_mut().zip(&plan.phases) {
                *g = g.clamp(p.least, p.most);
            }
            r.city.sim.set_signal_greens(n, &greens)
        },
    )
}

#[no_mangle]
pub extern "C" fn tl_signal_reset(node: u32) -> u32 {
    signal_reply(|_| Ok(node as usize), |r, n| r.city.sim.reset_signal(n))
}

fn junction_reply(info: impl FnOnce(&mut LiveRun) -> Result<JunctionInfo, String>) -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &mut s.run else { return 2 };
        let (code, out) = match &info(run) {
            Ok(i) => (0, serde_json::to_vec(i)),
            Err(e) => (1, serde_json::to_vec(e)),
        };
        s.out = out.unwrap();
        code
    })
}

#[no_mangle]
pub extern "C" fn tl_junction_at(x: f64, y: f64) -> u32 {
    junction_reply(|r| r.junction_at(Vec2::new(x, y)))
}

#[no_mangle]
pub extern "C" fn tl_junction_set(node: u32, kind: u32) -> u32 {
    junction_reply(|r| {
        r.set_junction(node as usize, kind)?;
        r.junction(node as usize)
    })
}

/// Lane ids of each link (JSON list of lists).
#[no_mangle]
pub extern "C" fn tl_link_lanes() -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &s.run else { return 2 };
        let out: Vec<&Vec<usize>> = run.city.sim.net.links.iter().map(|l| &l.lanes).collect();
        s.out = serde_json::to_vec(&out).unwrap();
        0
    })
}

/// Delay map values (JSON list by link id).
#[no_mangle]
pub extern "C" fn tl_heat() -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &s.run else { return 2 };
        s.out = serde_json::to_vec(&run.heat()).unwrap();
        0
    })
}

/// The near misses so far, for the page.
#[derive(serde::Serialize)]
pub struct NearMissMap {
    /// Time of the count (s).
    pub seconds: f64,
    /// Vehicle and person, crossing vehicles, one behind the other.
    pub counts: [u32; 3],
    /// Per cell with near misses: middle (m) and number.
    pub cells: Vec<(f64, f64, u32)>,
}

/// Count near misses from now on (1), or stop (0).
#[no_mangle]
pub extern "C" fn tl_watch_near_misses(on: u32) -> u32 {
    hand(|sim| {
        sim.watch_near_misses(on != 0);
        Ok(())
    })
}

/// The near misses since the start of the count ([`NearMissMap`] JSON).
#[no_mangle]
pub extern "C" fn tl_near_misses() -> u32 {
    hand(|sim| {
        let (counts, seconds) = sim.near_miss_counts();
        let cells = sim.near_miss_cells();
        Ok(NearMissMap {
            seconds,
            counts,
            cells: cells
                .iter()
                .map(|(p, n)| (p[0], p[1], n.iter().sum()))
                .collect(),
        })
    })
}

/// Lift road user `id` (a snapshot id; exact in an f64 below 2^53).
#[no_mangle]
pub extern "C" fn tl_pick_up(id: f64) -> u32 {
    if !(0.0..9.0e15).contains(&id) {
        return 1;
    }
    hand(|sim| sim.pick_up(id as u64))
}

/// Put held road user `id` down near (x, y).
#[no_mangle]
pub extern "C" fn tl_put_down(id: f64, x: f64, y: f64) -> u32 {
    if !((0.0..9.0e15).contains(&id) && x.is_finite() && y.is_finite()) {
        return 1;
    }
    hand(|sim| sim.put_down(id as u64, Vec2::new(x, y)))
}

/// Where held road user `id` goes.
#[no_mangle]
pub extern "C" fn tl_destination(id: f64) -> u32 {
    if !(0.0..9.0e15).contains(&id) {
        return bad_argument();
    }
    hand(|sim| sim.held_destination(id as u64).map(|p| [p.x, p.y]))
}

/// Send held road user `id` to the street or sidewalk near (x, y).
#[no_mangle]
pub extern "C" fn tl_set_destination(id: f64, x: f64, y: f64) -> u32 {
    if !((0.0..9.0e15).contains(&id) && x.is_finite() && y.is_finite()) {
        return bad_argument();
    }
    hand(|sim| {
        sim.set_destination(id as u64, Vec2::new(x, y))
            .map(|p| [p.x, p.y])
    })
}

/// Put held road user `id` back where it was picked up.
#[no_mangle]
pub extern "C" fn tl_put_back(id: f64) -> u32 {
    if !(0.0..9.0e15).contains(&id) {
        return 1;
    }
    hand(|sim| sim.put_back(id as u64))
}

/// Where held road user `id` would stand if it were put down near (x, y).
#[no_mangle]
pub extern "C" fn tl_check(id: f64, x: f64, y: f64) -> u32 {
    if !((0.0..9.0e15).contains(&id) && x.is_finite() && y.is_finite()) {
        return bad_argument();
    }
    hand(|sim| sim.check_put_down(id as u64, Vec2::new(x, y)))
}

/// Kinds of road users that the page can add.
fn new_user(kind: u32) -> Option<NewUser> {
    Some(match kind {
        0 => NewUser::Vehicle(VehicleClass::Car),
        1 => NewUser::Vehicle(VehicleClass::Truck),
        2 => NewUser::Vehicle(VehicleClass::Bicycle),
        3 => NewUser::Vehicle(VehicleClass::EScooter),
        4 => NewUser::Person,
        5 => NewUser::Ambulance,
        _ => return None,
    })
}

/// Status 1 with a reason in the output (the page reads it as JSON).
fn bad_argument() -> u32 {
    hand(|_| Err::<(), _>("bad argument".into()))
}

/// Add a new road user near (x, y); see the module documentation.
#[no_mangle]
pub extern "C" fn tl_place_new(kind: u32, x: f64, y: f64) -> u32 {
    match new_user(kind) {
        Some(k) if x.is_finite() && y.is_finite() => hand(|sim| sim.place_new(k, Vec2::new(x, y))),
        _ => bad_argument(),
    }
}

/// Where a new road user would stand near (x, y).
#[no_mangle]
pub extern "C" fn tl_check_new(kind: u32, x: f64, y: f64) -> u32 {
    match new_user(kind) {
        Some(k) if x.is_finite() && y.is_finite() => hand(|sim| sim.check_new(k, Vec2::new(x, y))),
        _ => bad_argument(),
    }
}

/// Lanes where a vehicle of this kind can be put.
#[no_mangle]
pub extern "C" fn tl_drop_lanes(kind: u32) -> u32 {
    match new_user(kind) {
        Some(NewUser::Vehicle(c)) => hand(|sim| Ok(sim.put_down_lanes(c))),
        Some(NewUser::Ambulance) => hand(|sim| Ok(sim.put_down_lanes(VehicleClass::Car))),
        Some(NewUser::Person) => hand(|_| Ok(Vec::<usize>::new())),
        None => bad_argument(),
    }
}

/// Run `seconds` more; returns the new time, or -1 without a run.
#[no_mangle]
pub extern "C" fn tl_advance(seconds: f64) -> f64 {
    STATE.with(|s| match &mut s.borrow_mut().run {
        Some(run) => run.advance(seconds),
        None => -1.0,
    })
}

#[no_mangle]
pub extern "C" fn tl_time() -> f64 {
    STATE.with(|s| s.borrow().run.as_ref().map_or(-1.0, |r| r.city.sim.time))
}

#[no_mangle]
pub extern "C" fn tl_frame() -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &s.run else { return 2 };
        let out = serde_json::to_vec(&run.frame()).unwrap();
        s.out = out;
        0
    })
}

#[no_mangle]
pub extern "C" fn tl_stats() -> u32 {
    STATE.with(|s| {
        let mut s = s.borrow_mut();
        let Some(run) = &s.run else { return 2 };
        let out = serde_json::to_vec(&run.stats()).unwrap();
        s.out = out;
        0
    })
}

#[no_mangle]
pub extern "C" fn tl_out_ptr() -> *const u8 {
    STATE.with(|s| s.borrow().out.as_ptr())
}

#[no_mangle]
pub extern "C" fn tl_out_len() -> usize {
    STATE.with(|s| s.borrow().out.len())
}

#[no_mangle]
pub extern "C" fn tl_panic_ptr() -> *const u8 {
    PANIC.with(|p| p.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn tl_panic_len() -> usize {
    PANIC.with(|p| p.borrow().len())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The live path gives the same run as a direct one, and a demand change
    /// takes effect while the run goes on.
    #[test]
    fn live_run_matches_direct_run_and_follows_the_demand() {
        let mut a = LiveRun::new(Scenario::DemoCity, 3);
        let mut b = scenarios::demo_city(Params::default(), 3, DEMAND_UNTIL);
        a.advance(120.0);
        while b.sim.time < 120.0 - 1e-9 {
            b.step();
        }
        assert_eq!(a.city.sim.state_hash(), b.sim.state_hash());
        let f = a.frame();
        assert!(!f.agents.is_empty());
        let before = a.stats().vehicles_spawned;
        a.city.sim.set_demand_scale(0.0);
        a.advance(120.0);
        let st = a.stats();
        assert!(
            st.vehicles_spawned - before < 10,
            "scale 0 stops generated demand"
        );
        assert_eq!(st.demand_scale, 0.0);
        // Demo city at scale 1: 2 x 900 freeway + 12 x 50 ramp trips + streets.
        assert!(
            st.base_vehicles_per_hour > 2400.0,
            "{}",
            st.base_vehicles_per_hour
        );
        assert!(st.base_peds_per_hour > 0.0);
        assert_eq!(a.city.sim.base_demand_at(DEMAND_UNTIL + 1.0), (0.0, 0.0));
        assert_eq!(
            (st.overlaps, st.conflict_overlaps, st.ped_conflicts),
            (0, 0, 0)
        );
    }

    /// A crowd that comes while the view stays (as in the warm-up of the
    /// Midtown page) avoids each other only on the screen.
    #[test]
    fn a_crowd_that_comes_later_walks_in_detail_only_in_the_view() {
        let mut run = LiveRun::new(Scenario::Midtown, 1);
        run.city.sim.set_walks(false);
        let far = Vec2::new(1e9, 1e9);
        run.set_view(Some((far, far)), true);
        run.advance(0.25);
        assert!(run.city.sim.ped_detail().is_none(), "nobody is there yet");
        run.city.sim.set_walks(true);
        run.advance(0.25);
        assert!(run.city.sim.active_peds() > MAX_PEOPLE);
        assert!(run.city.sim.ped_detail().is_some());
        run.set_view(Some((far, far)), false);
        assert!(
            run.city.sim.ped_detail().is_none(),
            "the full model is for everyone"
        );
    }

    /// An incident by position: one lane, then a whole street (closed).
    #[test]
    fn incidents_by_position() {
        let mut run = LiveRun::new(Scenario::DemoCity, 3);
        run.city.sim.set_demand_scale(0.0); // empty streets: room everywhere
        assert!(run.add_incident_at(1e6, 1e6, false).is_err());
        // Middle of the first car lane of a link with two car lanes.
        let sim = &run.city.sim;
        let car = traffic_sim::network::modes::CAR;
        let link = (0..sim.net.links.len())
            .find(|&k| {
                sim.net.links[k]
                    .lanes
                    .iter()
                    .filter(|&&q| sim.net.lanes[q].allows(car))
                    .count()
                    >= 2
                    && sim.net.links[k].length > 60.0
            })
            .unwrap();
        let lane = sim.net.links[link]
            .lanes
            .iter()
            .copied()
            .find(|&q| sim.net.lanes[q].allows(car))
            .unwrap();
        let (p, _) = sim
            .net
            .lane_pose(lane, sim.net.lanes[lane].length / 2.0, 0.0);
        let ids = run.add_incident_at(p.x, p.y, false).unwrap();
        assert_eq!(ids.len(), 1);
        assert!(!run.city.sim.link_closed(link));
        let st = run.stats();
        assert_eq!(st.incidents.len(), 1);
        assert!((st.incidents[0].x - p.x).hypot(st.incidents[0].y - p.y) < 1.0);
        run.city.sim.clear_incidents();
        let ids = run.add_incident_at(p.x, p.y, true).unwrap();
        assert!(ids.len() >= 2);
        assert!(run.city.sim.link_closed(link));
        assert!(run.stats().incidents.iter().all(|i| i.closed));
        // A second one at the same place stands beside the first one, as near
        // as there is room, until the street is full there.
        let n = ids.len();
        assert_eq!(run.add_incident_at(p.x, p.y, true).unwrap().len(), n);
        for i in run.stats().incidents {
            assert!((i.x - p.x).hypot(i.y - p.y) < 20.0);
        }
        while run.add_incident_at(p.x, p.y, true).is_ok() {}
        // A refused whole street adds nothing.
        let full = run.city.sim.incidents().len();
        assert_eq!(full % n, 0);
        assert!(run.add_incident_at(p.x, p.y, true).is_err());
        assert_eq!(run.city.sim.incidents().len(), full);
    }

    /// Where a bridge crosses a street, a click is for the bridge (it is
    /// drawn over the street).
    #[test]
    fn a_click_on_a_bridge_is_not_for_the_street_below() {
        let mut run = LiveRun::new(Scenario::Midtown, 3);
        run.city.sim.set_demand_scale(0.0);
        let car = traffic_sim::network::modes::CAR;
        let lanes: Vec<_> = run.city.sim.net.lanes.clone();
        let street = |l: &&traffic_sim::network::Lane| l.link.is_some() && l.allows(car);
        let mut tried = 0;
        for up in lanes.iter().filter(street) {
            let mut s = 20.0;
            while s < up.length - 20.0 && tried < 20 {
                let above = up.geom.point_at(s);
                // The click is nearer to the centre of the street below.
                let below = lanes.iter().filter(street).find_map(|l| {
                    let (q, _) = l.geom.project(above);
                    let at = l.geom.point_at(q);
                    let beside = (0.3..1.2).contains(&at.distance(above));
                    let inside = q > 20.0 && q < l.length - 20.0;
                    (up.z_at(s) - l.z_at(q) > 4.0 && beside && inside).then_some(at)
                });
                if let Some(p) = below {
                    tried += 1;
                    let ids = run.add_incident_at(p.x, p.y, false).unwrap();
                    let lane = run.city.sim.vehicles[ids[0]].lane;
                    assert!(
                        (lanes[lane].z_at(lanes[lane].geom.project(p).0) - up.z_at(s)).abs() < 1.0
                    );
                    run.city.sim.clear_incidents();
                    let links = run.set_speed_limit_at(p.x, p.y, Some(8.0)).unwrap();
                    assert!(links.contains(&lanes[lane].link.unwrap()));
                }
                s += 1.0;
            }
        }
        assert!(tried > 0, "no bridge over a street in Midtown");
    }

    #[test]
    fn abi_round_trip() {
        assert_eq!(tl_frame(), 2, "no run yet");
        assert_eq!(tl_start(9, 1), 1);
        assert_eq!(tl_start(0, 1), 0);
        assert_eq!(tl_network(), 0);
        let text = STATE.with(|s| String::from_utf8(s.borrow().out.clone()).unwrap());
        assert!(text.starts_with('{') && text.contains(r#""type":"network""#));
        assert_eq!(tl_set_demand(-1.0), 1);
        assert_eq!(tl_set_demand(1.5), 0);
        assert!((tl_advance(10.0) - 10.0).abs() < 1e-9);
        assert_eq!(tl_frame(), 0);
        assert_eq!(tl_stats(), 0);
        let st: serde_json::Value =
            STATE.with(|s| serde_json::from_slice(&s.borrow().out).unwrap());
        assert_eq!(st["demand_scale"], 1.5);
        assert_eq!(st["clock"], -1.0);
        assert_eq!(tl_time_of_day(2, 0.0, 1.0), 1);
        assert_eq!(tl_time_of_day(1, 17.0 * 3600.0, 60.0), 0);
        tl_advance(60.0);
        assert_eq!(tl_stats(), 0);
        let st: serde_json::Value =
            STATE.with(|s| serde_json::from_slice(&s.borrow().out).unwrap());
        let clock = st["clock"].as_f64().unwrap();
        assert!((clock - 18.0 * 3600.0).abs() < 60.0, "clock {clock}");
        let p = DemandProfile::manhattan();
        assert!((st["demand_factor"].as_f64().unwrap() - 1.5 * p.factor_at(clock)).abs() < 1e-9);
        assert_eq!(tl_profile(), 0);
        let prof: Vec<f64> = STATE.with(|s| serde_json::from_slice(&s.borrow().out).unwrap());
        assert_eq!(prof.len(), 24);
    }
}
