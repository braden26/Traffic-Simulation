//! Check a [`Scenario`] and turn it into a running [`Simulation`].
//!
//! The loader checks everything that would make the core panic (unknown ids,
//! lanes that do not allow a class, stops off a line route, routes that do not
//! exist) and reports each problem with the path of the field, for example
//! `roads[2].to`. It never panics on bad input.

use std::collections::{HashMap, HashSet};

use traffic_sim::geom::{Polyline, Vec2};
use traffic_sim::network::{
    CrossingControl, LaneSpec, LinkId, LinkSpec, NodeControl, Structure, LEVEL_SEPARATION,
};
use traffic_sim::rail::{RailLine as CoreRailLine, Signalling as CoreSignalling, Station};
use traffic_sim::routing;
use traffic_sim::signals::{auto_plan, ControlMode};
use traffic_sim::transit::{Fare as CoreFare, Line as CoreLine, LineId};
use traffic_sim::view::ViewBridge;
use traffic_sim::{NetworkBuilder, Params, Simulation};
use traffic_view_api::find_overlaps;

use crate::crossings::{without_junction, CLEARANCE};
use crate::format::*;

/// Largest height of a road above or below the ground (m).
const MAX_HEIGHT: f64 = 100.0;
/// Grade limits: over the first one trucks lose much speed (the usual design
/// limit of city streets and ramps); no road is steeper than the second one.
const STEEP_GRADE: f64 = 0.08;
const MAX_GRADE: f64 = 0.25;
/// Distance within which a pedestrian end point snaps to a sidewalk end (m).
pub const PED_SNAP: f64 = 40.0;
/// Distance between the centre lines of the two rail tracks (m).
pub const TRACK_SPACING: f64 = 4.0;
/// Largest seed that a JavaScript number (the editor) keeps exactly: 2^53 - 1.
pub const MAX_EXACT_SEED: u64 = (1 << 53) - 1;
/// More recorded frames than this get a warning: the recording may not fit
/// in the memory of a browser tab.
pub const MAX_FRAMES: f64 = 20_000.0;
/// Largest turn (degrees) at a point of a rail line. A sharper turn folds the
/// two tracks onto each other.
pub const MAX_RAIL_TURN_DEG: f64 = 150.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Severity {
    /// The scenario cannot run.
    Error,
    /// The scenario runs, but the result is probably not what was meant.
    Warning,
}

/// One problem in a scenario file.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Problem {
    pub severity: Severity,
    /// Path of the field, for example `roads[2].to`. Empty for the whole file.
    pub path: String,
    pub message: String,
}

impl std::fmt::Display for Problem {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let s = match self.severity {
            Severity::Error => "error",
            Severity::Warning => "warning",
        };
        if self.path.is_empty() {
            write!(f, "{s}: {}", self.message)
        } else {
            write!(f, "{s}: {}: {}", self.path, self.message)
        }
    }
}

#[derive(Default)]
struct Problems(Vec<Problem>);

impl Problems {
    fn error(&mut self, path: impl Into<String>, msg: impl Into<String>) {
        self.0.push(Problem {
            severity: Severity::Error,
            path: path.into(),
            message: msg.into(),
        });
    }
    fn warn(&mut self, path: impl Into<String>, msg: impl Into<String>) {
        self.0.push(Problem {
            severity: Severity::Warning,
            path: path.into(),
            message: msg.into(),
        });
    }
    fn has_errors(&self) -> bool {
        self.0.iter().any(|p| p.severity == Severity::Error)
    }
}

/// A loaded scenario: the simulation plus the timetables that the core does
/// not run by itself (transit dispatch, single pedestrian trips).
pub struct Loaded {
    pub sim: Simulation,
    /// Transit dispatch: (line, headway s, next departure s).
    pub schedule: Vec<(LineId, f64, f64)>,
    /// Pedestrian trips not yet started: (depart s, from walk node, to walk node), latest first.
    pub ped_trips: Vec<(f64, usize, usize)>,
    /// Core link of each road direction.
    pub links: HashMap<RoadRef, LinkId>,
    /// Warnings found while loading.
    pub warnings: Vec<Problem>,
    pub warm_up: f64,
    pub duration: f64,
    pub frame_interval: f64,
}

impl Loaded {
    /// Start due departures, then advance the simulation one step.
    pub fn step(&mut self) {
        let t = self.sim.time;
        for (line, headway, next) in &mut self.schedule {
            while t >= *next {
                self.sim.dispatch(*line);
                *next += *headway;
            }
        }
        while let Some(&(depart, from, to)) = self.ped_trips.last() {
            if depart > t {
                break;
            }
            self.ped_trips.pop();
            self.sim.spawn_ped(from, to, None);
        }
        self.sim.step();
    }

    /// End time of the run (warm-up + duration).
    pub fn end_time(&self) -> f64 {
        self.warm_up + self.duration
    }
}

/// Parse a scenario from JSON text.
pub fn parse(text: &str) -> Result<Scenario, Problem> {
    serde_json::from_str(text).map_err(|e| Problem {
        severity: Severity::Error,
        path: String::new(),
        message: format!("not a valid scenario file: {e}"),
    })
}

/// Check a scenario without keeping the result. Returns every problem found
/// (errors and warnings). An empty list means the scenario is clean.
pub fn check(s: &Scenario, params: &Params) -> Vec<Problem> {
    match load(s, params.clone()) {
        Ok(l) => l.warnings,
        Err(p) => p,
    }
}

fn lane_spec(l: &Lane) -> LaneSpec {
    let mut spec = match l.kind {
        LaneType::Road => LaneSpec::road(),
        LaneType::Motor => LaneSpec::motor(),
        LaneType::Bike => LaneSpec::bike(),
        LaneType::Bus => LaneSpec::bus(),
        LaneType::Tram => LaneSpec::tram(),
        LaneType::RoadTram => LaneSpec::road_tram(),
    };
    if let Some(v) = l.speed_kmh {
        spec = spec.with_speed(v / 3.6);
    }
    if let Some(w) = l.width {
        spec = spec.with_width(w);
    }
    spec
}

pub(crate) fn lane_width(l: &Lane) -> f64 {
    lane_spec(l).width
}

fn sign(s: Sign) -> traffic_sim::network::Sign {
    use traffic_sim::network::Sign as S;
    match s {
        Sign::None => S::None,
        Sign::Yield => S::Yield,
        Sign::Stop => S::Stop,
    }
}

fn finite(v: f64) -> bool {
    v.is_finite()
}

/// Largest coordinate (m): 10 000 km from the origin, far more than a city.
/// Larger values lose precision in the geometry (and overflow cell keys).
pub const MAX_COORD: f64 = 1e7;
const COORD_MSG: &str = "coordinates must be finite numbers within 10 000 km (1e7 m) of the origin";

fn coord(v: f64) -> bool {
    v.is_finite() && v.abs() <= MAX_COORD
}

fn v2(p: [f64; 2]) -> Vec2 {
    Vec2::new(p[0], p[1])
}

/// The point where segments a0-a1 and b0-b1 cross, if they do.
fn crossing(a0: Vec2, a1: Vec2, b0: Vec2, b1: Vec2) -> Option<Vec2> {
    let (r, q) = (a1 - a0, b1 - b0);
    let den = r.cross(q);
    if den.abs() < 1e-12 {
        return None;
    }
    let w = b0 - a0;
    let t = w.cross(q) / den;
    let u = w.cross(r) / den;
    ((0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u)).then(|| a0 + r * t)
}

/// Two nodes closer than this (m) are at the same place.
const SAME_PLACE: f64 = 0.5;

/// The points without consecutive repeats (closer than 1 mm).
fn distinct(pts: &[[f64; 2]]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        let p = v2(p);
        if out.last().is_none_or(|q| q.distance(p) > 1e-3) {
            out.push(p);
        }
    }
    out
}

fn ref_name(r: &RoadRef) -> String {
    match r.dir {
        Dir::Forward => format!("{} (forward)", r.road),
        Dir::Backward => format!("{} (backward)", r.road),
    }
}

/// Check and load a scenario. On failure, returns all problems (at least one
/// error). On success, warnings are in [`Loaded::warnings`].
pub fn load(s: &Scenario, params: Params) -> Result<Loaded, Vec<Problem>> {
    let mut pr = Problems::default();
    let param_problems = params.validate();
    if !param_problems.is_empty() {
        pr.error("", format!("invalid parameters: {param_problems:?}"));
        return Err(pr.0);
    }

    // ------------------------------------------------------------ header
    if s.format != FORMAT_NAME {
        pr.error("format", format!("must be \"{FORMAT_NAME}\""));
    }
    if s.version > FORMAT_VERSION {
        pr.error(
            "version",
            format!(
                "version {} is newer than this loader ({FORMAT_VERSION})",
                s.version
            ),
        );
    }
    if !(finite(s.duration) && s.duration > 0.0 && s.duration <= 24.0 * 3600.0) {
        pr.error("duration", "must be more than 0 and at most 86400 s");
    }
    if !(finite(s.warm_up) && s.warm_up >= 0.0 && s.warm_up <= 24.0 * 3600.0) {
        pr.error("warm_up", "must be 0 to 86400 s");
    }
    if !(finite(s.frame_interval) && s.frame_interval >= params.sim.dt) {
        pr.error(
            "frame_interval",
            format!("must be at least the time step ({} s)", params.sim.dt),
        );
    }
    let end = s.warm_up + s.duration;
    if s.seed > MAX_EXACT_SEED {
        pr.warn(
            "seed",
            format!("more than {MAX_EXACT_SEED} (2^53 - 1): the editor cannot keep this seed exactly and changes it when it saves the file"),
        );
    }
    if finite(s.frame_interval) && s.frame_interval >= params.sim.dt {
        let steps = s.frame_interval / params.sim.dt;
        if (steps - steps.round()).abs() > 1e-6 {
            pr.warn(
                "frame_interval",
                format!(
                    "not a whole number of time steps ({} s): frames are recorded every {} s",
                    params.sim.dt,
                    steps.round() * params.sim.dt
                ),
            );
        }
        if finite(s.duration) && s.duration > 0.0 && s.duration / s.frame_interval > MAX_FRAMES {
            pr.warn(
                "duration",
                format!(
                    "the recording has about {:.0} frames: it may not fit in the memory of a browser tab (use a longer frame_interval or a shorter duration)",
                    s.duration / s.frame_interval
                ),
            );
        }
    }

    // ------------------------------------------------------------ nodes
    let mut node_idx: HashMap<&str, usize> = HashMap::new();
    for (i, n) in s.nodes.iter().enumerate() {
        let path = format!("nodes[{i}]");
        if n.id.is_empty() {
            pr.error(format!("{path}.id"), "must not be empty");
        } else if node_idx.insert(&n.id, i).is_some() {
            pr.error(
                format!("{path}.id"),
                format!("duplicate node id \"{}\"", n.id),
            );
        }
        if !(coord(n.x) && coord(n.y)) {
            pr.error(&path, COORD_MSG);
        }
        if !(finite(n.z) && n.z.abs() <= MAX_HEIGHT) {
            pr.error(
                format!("{path}.z"),
                format!("must be -{MAX_HEIGHT} to {MAX_HEIGHT} m"),
            );
        }
        if n.crossings == Crossings::Signal && n.control != Control::Signal {
            pr.error(
                format!("{path}.crossings"),
                "signal crossings need a signal junction",
            );
        }
        if n.signal.is_some() && n.control != Control::Signal {
            pr.warn(
                format!("{path}.signal"),
                "ignored: the junction is not a signal junction",
            );
        }
        if let Some(sig) = n.signal {
            match sig {
                Signal::Actuated { passage_time }
                    if !(finite(passage_time) && passage_time > 0.0) =>
                {
                    pr.error(format!("{path}.signal.passage_time"), "must be more than 0");
                }
                Signal::MaxPressure {
                    decision_interval,
                    threshold,
                } if !(finite(decision_interval)
                    && decision_interval > 0.0
                    && finite(threshold)) =>
                {
                    pr.error(
                        format!("{path}.signal"),
                        "decision_interval must be more than 0",
                    );
                }
                _ => {}
            }
        }
    }

    // Two nodes at one place: their junctions would be one on top of the other.
    let mut cells: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, n) in s.nodes.iter().enumerate() {
        if !(coord(n.x) && coord(n.y)) {
            continue;
        }
        let c = (
            (n.x / SAME_PLACE).floor() as i64,
            (n.y / SAME_PLACE).floor() as i64,
        );
        let near = (-1..=1)
            .flat_map(|dx| (-1..=1).map(move |dy| (c.0.saturating_add(dx), c.1.saturating_add(dy))))
            .filter_map(|k| cells.get(&k))
            .flatten()
            .copied()
            .find(|&j| (s.nodes[j].x - n.x).hypot(s.nodes[j].y - n.y) < SAME_PLACE);
        if let Some(j) = near {
            pr.error(
                format!("nodes[{i}]"),
                format!(
                    "at the same place as node \"{}\" (closer than {SAME_PLACE} m): join the roads at one node",
                    s.nodes[j].id
                ),
            );
        }
        cells.entry(c).or_default().push(i);
    }

    // ------------------------------------------------------------ roads
    let mut road_idx: HashMap<&str, usize> = HashMap::new();
    let mut ends = vec![0usize; s.nodes.len()];
    for (i, r) in s.roads.iter().enumerate() {
        let path = format!("roads[{i}]");
        if r.id.is_empty() {
            pr.error(format!("{path}.id"), "must not be empty");
        } else if road_idx.insert(&r.id, i).is_some() {
            pr.error(
                format!("{path}.id"),
                format!("duplicate road id \"{}\"", r.id),
            );
        }
        let a = node_idx.get(r.from.as_str()).copied();
        let b = node_idx.get(r.to.as_str()).copied();
        if a.is_none() {
            pr.error(
                format!("{path}.from"),
                format!("unknown node \"{}\"", r.from),
            );
        }
        if b.is_none() {
            pr.error(format!("{path}.to"), format!("unknown node \"{}\"", r.to));
        }
        if a.is_some() && a == b {
            pr.error(&path, "a road must join two different nodes");
        }
        if let (Some(a), Some(b)) = (a, b) {
            if a != b {
                ends[a] += 1;
                ends[b] += 1;
            }
        }
        if r.forward.is_empty() {
            pr.error(
                format!("{path}.forward"),
                "a road needs at least one forward lane (draw a one-way road from start to end)",
            );
        }
        for (side, lanes) in [("forward", &r.forward), ("backward", &r.backward)] {
            for (k, l) in lanes.iter().enumerate() {
                let lp = format!("{path}.{side}[{k}]");
                if let Some(v) = l.speed_kmh {
                    if !(finite(v) && v > 0.0 && v <= 200.0) {
                        pr.error(
                            format!("{lp}.speed_kmh"),
                            "must be more than 0 and at most 200",
                        );
                    }
                }
                if let Some(w) = l.width {
                    if !(finite(w) && (0.8..=6.0).contains(&w)) {
                        pr.error(format!("{lp}.width"), "must be 0.8 to 6 m");
                    }
                }
            }
        }
        if !(finite(r.sidewalk) && (0.0..=10.0).contains(&r.sidewalk)) {
            pr.error(format!("{path}.sidewalk"), "must be 0 to 10 m");
        } else if r.sidewalk > 0.0 && r.sidewalk < 1.0 {
            pr.warn(
                format!("{path}.sidewalk"),
                "narrower than 1 m: pedestrians cannot pass each other",
            );
        }
        if r.shape.iter().any(|p| !(coord(p[0]) && coord(p[1]))) {
            pr.error(format!("{path}.shape"), COORD_MSG);
        } else if let (Some(a), Some(b)) = (a, b) {
            let (na, nb) = (&s.nodes[a], &s.nodes[b]);
            let mut pts = vec![[na.x, na.y]];
            pts.extend(r.shape.iter().copied());
            pts.push([nb.x, nb.y]);
            if a != b && pts.iter().all(|p| coord(p[0]) && coord(p[1])) && distinct(&pts).len() < 2
            {
                pr.error(
                    &path,
                    "the road has no length: its nodes and bend points are all at one place",
                );
            }
        }
    }
    for (i, n) in s.nodes.iter().enumerate() {
        let path = format!("nodes[{i}]");
        if ends[i] == 0 {
            pr.warn(&path, "no road uses this node");
        }
        if n.control == Control::Signal && ends[i] < 2 {
            pr.error(
                format!("{path}.control"),
                "a signal junction needs at least two roads",
            );
        }
        if n.crossings != Crossings::None && ends[i] < 2 {
            pr.warn(
                format!("{path}.crossings"),
                "ignored: crossings are made only at junctions of two or more roads",
            );
        }
    }

    // A road reference is valid when the road exists and has lanes that way.
    let lanes_of = |r: &RoadRef| -> Option<&Vec<Lane>> {
        let road = &s.roads[*road_idx.get(r.road.as_str())?];
        let lanes = match r.dir {
            Dir::Forward => &road.forward,
            Dir::Backward => &road.backward,
        };
        if lanes.is_empty() {
            None
        } else {
            Some(lanes)
        }
    };
    let check_ref = |pr: &mut Problems, path: String, r: &RoadRef| -> bool {
        if !road_idx.contains_key(r.road.as_str()) {
            pr.error(
                format!("{path}.road"),
                format!("unknown road \"{}\"", r.road),
            );
            false
        } else if lanes_of(r).is_none() {
            pr.error(
                format!("{path}.dir"),
                format!("road \"{}\" has no lanes in the backward direction", r.road),
            );
            false
        } else {
            true
        }
    };
    let class_ok = |lanes: &Vec<Lane>, c: VehicleClass| {
        lanes
            .iter()
            .any(|l| lane_spec(l).modes & c.to_core().mask() != 0)
    };

    // A lane of `r` allows class `c`; else an error at `path`.
    let check_class = |pr: &mut Problems, path: String, r: &RoadRef, c: VehicleClass| {
        if !class_ok(lanes_of(r).unwrap(), c) {
            pr.error(
                path,
                format!("no lane of {} allows a {}", ref_name(r), c.name()),
            );
        }
    };
    // Both ends of a flow or a trip.
    let check_od =
        |pr: &mut Problems, path: &str, c: VehicleClass, from: &RoadRef, to: &RoadRef| {
            for (end, r) in [("from", from), ("to", to)] {
                if check_ref(pr, format!("{path}.{end}"), r) {
                    check_class(pr, format!("{path}.class"), r, c);
                }
            }
        };
    // Rate and time window of a vehicle or pedestrian flow.
    let check_window =
        |pr: &mut Problems, path: &str, per_hour: f64, start: f64, stop: Option<f64>| {
            if !(finite(per_hour) && (0.0..=20000.0).contains(&per_hour)) {
                pr.error(format!("{path}.per_hour"), "must be 0 to 20000");
            }
            let stop = stop.unwrap_or(end.max(start));
            if !(finite(start) && finite(stop) && start >= 0.0 && stop >= start) {
                pr.error(
                    path,
                    "start must be 0 or more and end must not be before start",
                );
            } else if start >= end && finite(end) {
                pr.warn(
                    format!("{path}.start"),
                    format!("at or after the end of the run ({end} s): the flow sends no one"),
                );
            }
        };
    let check_depart = |pr: &mut Problems, path: &str, depart: f64| {
        if !(finite(depart) && depart >= 0.0) {
            pr.error(format!("{path}.depart"), "must be 0 or more");
        } else if depart >= end && finite(end) {
            pr.warn(
                format!("{path}.depart"),
                format!("at or after the end of the run ({end} s): the trip does not start"),
            );
        }
    };
    let check_point = |pr: &mut Problems, path: String, p: [f64; 2]| {
        if !(coord(p[0]) && coord(p[1])) {
            pr.error(path, COORD_MSG);
        }
    };

    for (i, f) in s.flows.iter().enumerate() {
        let path = format!("flows[{i}]");
        check_od(&mut pr, &path, f.class, &f.from, &f.to);
        check_window(&mut pr, &path, f.per_hour, f.start, f.end);
        if matches!(f.class, VehicleClass::Bus | VehicleClass::Tram) {
            pr.warn(
                format!("{path}.class"),
                "buses and trams in a flow do not stop; use a line for transit",
            );
        }
    }
    for (i, t) in s.trips.iter().enumerate() {
        let path = format!("trips[{i}]");
        check_od(&mut pr, &path, t.class, &t.from, &t.to);
        check_depart(&mut pr, &path, t.depart);
    }
    for (i, v) in s.vehicles.iter().enumerate() {
        let path = format!("vehicles[{i}]");
        if check_ref(&mut pr, format!("{path}.at"), &v.at) {
            let lanes = lanes_of(&v.at).unwrap();
            match lanes.get(v.lane) {
                None => pr.error(
                    format!("{path}.lane"),
                    format!("{} has only {} lanes", ref_name(&v.at), lanes.len()),
                ),
                Some(l) if lane_spec(l).modes & v.class.to_core().mask() == 0 => pr.error(
                    format!("{path}.lane"),
                    format!("lane {} does not allow a {}", v.lane, v.class.name()),
                ),
                _ => {}
            }
        }
        if let Some(to) = &v.to {
            if check_ref(&mut pr, format!("{path}.to"), to) {
                check_class(&mut pr, format!("{path}.class"), to, v.class);
            }
        }
        if !(finite(v.pos) && (0.0..=1.0).contains(&v.pos)) {
            pr.error(format!("{path}.pos"), "must be 0 to 1");
        }
        if !(finite(v.speed_kmh) && (0.0..=200.0).contains(&v.speed_kmh)) {
            pr.error(format!("{path}.speed_kmh"), "must be 0 to 200");
        }
    }
    for (i, f) in s.pedestrian_flows.iter().enumerate() {
        let path = format!("pedestrian_flows[{i}]");
        check_window(&mut pr, &path, f.per_hour, f.start, f.end);
        check_point(&mut pr, format!("{path}.from"), f.from);
        check_point(&mut pr, format!("{path}.to"), f.to);
    }
    for (i, t) in s.pedestrian_trips.iter().enumerate() {
        let path = format!("pedestrian_trips[{i}]");
        check_depart(&mut pr, &path, t.depart);
        check_point(&mut pr, format!("{path}.from"), t.from);
        check_point(&mut pr, format!("{path}.to"), t.to);
    }

    // Stops and lines (references only; route checks need the network).
    let mut stop_idx: HashMap<&str, usize> = HashMap::new();
    for (i, st) in s.stops.iter().enumerate() {
        let path = format!("stops[{i}]");
        if st.id.is_empty() {
            pr.error(format!("{path}.id"), "must not be empty");
        } else if stop_idx.insert(&st.id, i).is_some() {
            pr.error(
                format!("{path}.id"),
                format!("duplicate stop id \"{}\"", st.id),
            );
        }
        if check_ref(&mut pr, format!("{path}.at"), &st.at)
            && st.lane >= lanes_of(&st.at).unwrap().len()
        {
            pr.error(
                format!("{path}.lane"),
                format!(
                    "{} has only {} lanes",
                    ref_name(&st.at),
                    lanes_of(&st.at).unwrap().len()
                ),
            );
        }
        if !(finite(st.pos) && (0.0..=1.0).contains(&st.pos)) {
            pr.error(format!("{path}.pos"), "must be 0 to 1");
        }
    }
    let mut stop_users: Vec<usize> = vec![0; s.stops.len()];
    for (i, l) in s.lines.iter().enumerate() {
        let path = format!("lines[{i}]");
        if !matches!(l.class, VehicleClass::Bus | VehicleClass::Tram) {
            pr.error(format!("{path}.class"), "a line must be bus or tram");
        }
        if l.route.is_empty() {
            pr.error(format!("{path}.route"), "must have at least one road");
        }
        for (k, r) in l.route.iter().enumerate() {
            if check_ref(&mut pr, format!("{path}.route[{k}]"), r)
                && !class_ok(lanes_of(r).unwrap(), l.class)
            {
                pr.error(
                    format!("{path}.route[{k}]"),
                    format!("no lane of {} allows a {}", ref_name(r), l.class.name()),
                );
            }
        }
        for (k, sid) in l.stops.iter().enumerate() {
            match stop_idx.get(sid.as_str()) {
                None => pr.error(
                    format!("{path}.stops[{k}]"),
                    format!("unknown stop \"{sid}\""),
                ),
                Some(&si) => {
                    stop_users[si] += 1;
                    let st = &s.stops[si];
                    if !l.route.contains(&st.at) {
                        pr.error(
                            format!("{path}.stops[{k}]"),
                            format!(
                                "stop \"{sid}\" is on {}, which is not on the route",
                                ref_name(&st.at)
                            ),
                        );
                    } else if let Some(lane) = lanes_of(&st.at).and_then(|ls| ls.get(st.lane)) {
                        if lane_spec(lane).modes & l.class.to_core().mask() == 0 {
                            pr.error(
                                format!("{path}.stops[{k}]"),
                                format!(
                                    "stop \"{sid}\" is on a lane that does not allow a {}",
                                    l.class.name()
                                ),
                            );
                        }
                    }
                }
            }
        }
        if l.stops.is_empty() {
            pr.warn(
                format!("{path}.stops"),
                "the line has no stops: its vehicles carry no passengers",
            );
        } else if l.stops.len() == 1 {
            pr.warn(format!("{path}.stops"), "the last stop of a line is its terminus, where passengers only alight: with one stop, no one boards");
        }
        for k in 1..l.stops.len() {
            if l.stops[k] == l.stops[k - 1] {
                pr.warn(
                    format!("{path}.stops[{k}]"),
                    format!(
                        "stop \"{}\" is listed twice in a row: the second is ignored",
                        l.stops[k]
                    ),
                );
            }
        }
        if !(finite(l.headway) && l.headway >= 10.0) {
            pr.error(format!("{path}.headway"), "must be at least 10 s");
        }
        if !(finite(l.first_departure) && l.first_departure >= 0.0) {
            pr.error(format!("{path}.first_departure"), "must be 0 or more");
        } else if l.first_departure >= end && finite(end) {
            pr.warn(
                format!("{path}.first_departure"),
                format!("at or after the end of the run ({end} s): no vehicle departs"),
            );
        }
        if !(finite(l.demand_per_hour) && l.demand_per_hour >= 0.0) {
            pr.error(format!("{path}.demand_per_hour"), "must be 0 or more");
        }
        if l.door_streams == Some(0) {
            pr.error(format!("{path}.door_streams"), "must be at least 1");
        }
        if l.capacity == Some(0) {
            pr.error(format!("{path}.capacity"), "must be at least 1");
        }
        if let (Some(seats), Some(cap)) = (l.seats, l.capacity) {
            if seats > cap {
                pr.error(
                    format!("{path}.seats"),
                    "must not be more than the capacity",
                );
            }
        }
    }
    for (i, n) in stop_users.iter().enumerate() {
        if *n == 0 {
            pr.warn(format!("stops[{i}]"), "no line uses this stop");
        }
    }
    for (i, r) in s.rail_lines.iter().enumerate() {
        let path = format!("rail_lines[{i}]");
        if r.points.len() < 2 {
            pr.error(
                format!("{path}.points"),
                "a rail line needs at least two points",
            );
        }
        if r.points.iter().any(|p| !(coord(p[0]) && coord(p[1]))) {
            pr.error(format!("{path}.points"), COORD_MSG);
        } else if r.points.len() >= 2 {
            let pts = distinct(&r.points);
            if pts.len() < 2 {
                pr.error(
                    format!("{path}.points"),
                    "a rail line needs at least two different points",
                );
            }
            for k in 1..pts.len().saturating_sub(1) {
                let (a, b) = (pts[k] - pts[k - 1], pts[k + 1] - pts[k]);
                let cos = (a.dot(b) / (a.length() * b.length())).clamp(-1.0, 1.0);
                if cos.acos().to_degrees() > MAX_RAIL_TURN_DEG {
                    pr.error(
                        format!("{path}.points"),
                        format!(
                            "the line turns back on itself at ({:.0}, {:.0}): the two tracks would lie on each other",
                            pts[k].x, pts[k].y
                        ),
                    );
                }
            }
            for i in 0..pts.len().saturating_sub(1) {
                for j in i + 2..pts.len() - 1 {
                    if let Some(x) = crossing(pts[i], pts[i + 1], pts[j], pts[j + 1]) {
                        pr.warn(
                            format!("{path}.points"),
                            format!("the line crosses itself at ({:.0}, {:.0}). All rail lines are on one level, so trains that meet there overlap", x.x, x.y),
                        );
                    }
                }
            }
            for (k, o) in s.rail_lines.iter().enumerate().take(i) {
                if o.points.iter().any(|p| !(coord(p[0]) && coord(p[1]))) {
                    continue;
                }
                let q = distinct(&o.points);
                let hit = pts
                    .windows(2)
                    .find_map(|a| q.windows(2).find_map(|b| crossing(a[0], a[1], b[0], b[1])));
                if let Some(x) = hit {
                    pr.warn(
                        format!("{path}.points"),
                        format!("crosses rail line {} at ({:.0}, {:.0}). All rail lines are on one level, so trains that meet there overlap", k + 1, x.x, x.y),
                    );
                }
            }
        }
        if !(finite(r.speed_kmh) && r.speed_kmh > 0.0 && r.speed_kmh <= 350.0) {
            pr.error(
                format!("{path}.speed_kmh"),
                "must be more than 0 and at most 350",
            );
        }
        if let Signalling::FixedBlock { block_length } = r.signalling {
            if !(finite(block_length) && block_length >= 50.0) {
                pr.error(
                    format!("{path}.signalling.block_length"),
                    "must be at least 50 m",
                );
            }
        }
        if r.trains == 0 {
            pr.warn(format!("{path}.trains"), "no trains: the line is empty");
        }
        if !(finite(r.train_length) && r.train_length >= 10.0 && r.train_length <= 400.0) {
            pr.error(format!("{path}.train_length"), "must be 10 to 400 m");
        }
        if r.train_capacity == 0 || r.door_streams == 0 {
            pr.error(&path, "train_capacity and door_streams must be at least 1");
        }
        for (k, st) in r.stations.iter().enumerate() {
            if !(finite(st.pos) && (0.0..=1.0).contains(&st.pos)) {
                pr.error(format!("{path}.stations[{k}].pos"), "must be 0 to 1");
            }
            if !(finite(st.demand_per_hour) && st.demand_per_hour >= 0.0) {
                pr.error(
                    format!("{path}.stations[{k}].demand_per_hour"),
                    "must be 0 or more",
                );
            }
        }
    }
    if s.nodes.is_empty() && s.rail_lines.is_empty() {
        pr.warn("", "the scenario is empty");
    }
    if pr.has_errors() {
        return Err(pr.0);
    }
    let node_at = |id: &str| {
        let n = &s.nodes[node_idx[id]];
        [n.x, n.y]
    };
    let road_pts = s.roads.iter().map(|r| {
        let mut pts = vec![node_at(&r.from)];
        pts.extend(r.shape.iter().copied());
        pts.push(node_at(&r.to));
        distinct(&pts)
    });
    let road_pts: Vec<Vec<Vec2>> = road_pts.collect();
    let z_of = |id: &str| s.nodes[node_idx[id]].z;
    let road_z: Vec<[f64; 2]> = s
        .roads
        .iter()
        .map(|r| [z_of(&r.from), z_of(&r.to)])
        .collect();
    for (i, (pts, z)) in road_pts.iter().zip(&road_z).enumerate() {
        let length: f64 = pts.windows(2).map(|w| w[0].distance(w[1])).sum();
        let grade = (z[1] - z[0]).abs() / length;
        let path = format!("roads[{i}]");
        let text = format!(
            "the grade is {:.0} % ({:.1} m of height in {length:.0} m)",
            grade * 100.0,
            (z[1] - z[0]).abs()
        );
        if grade > MAX_GRADE {
            pr.error(
                path,
                format!("{text}: the limit is {:.0} %", MAX_GRADE * 100.0),
            );
        } else if grade > STEEP_GRADE + 1e-3 {
            pr.warn(
                path,
                format!(
                    "{text}: trucks go slowly on more than {:.0} %",
                    STEEP_GRADE * 100.0
                ),
            );
        }
    }
    if pr.has_errors() {
        return Err(pr.0);
    }
    for c in without_junction(&s.roads, road_pts, &road_z) {
        let more = match c.count - 1 {
            0 => String::new(),
            1 => " (and 1 more road)".into(),
            n => format!(" (and {n} more roads)"),
        };
        let what = if c.other == c.road {
            "itself".into()
        } else {
            format!("road \"{}\"", s.roads[c.other].id)
        };
        if c.dz >= 0.5 {
            pr.warn(
                format!("roads[{}]", c.road),
                format!(
                    "is only {:.1} m above or below {what} at ({:.0}, {:.0}){more}: a bridge or tunnel needs {CLEARANCE} m",
                    c.dz, c.at.x, c.at.y
                ),
            );
            continue;
        }
        pr.warn(
            format!("roads[{}]", c.road),
            format!(
                "meets {what} at ({:.0}, {:.0}){more} without a junction: road users drive through each other there. Use one node for both roads at that point",
                c.at.x, c.at.y
            ),
        );
    }

    // ------------------------------------------------------------ network
    let mut b = NetworkBuilder::new();
    for n in &s.nodes {
        let control = match n.control {
            Control::Priority => NodeControl::Priority,
            Control::Signal => NodeControl::Signal,
            Control::AllWayStop => NodeControl::AllWayStop,
            Control::Uncontrolled => NodeControl::Uncontrolled,
            Control::Roundabout => NodeControl::Roundabout,
        };
        let id = b.add_node(Vec2::new(n.x, n.y), control);
        if n.z != 0.0 {
            b.set_node_z(id, n.z);
        }
    }
    let mut links: HashMap<RoadRef, LinkId> = HashMap::new();
    let mut link_names: Vec<String> = Vec::new();
    for r in &s.roads {
        let (a, c) = (node_idx[r.from.as_str()], node_idx[r.to.as_str()]);
        let shape: Vec<Vec2> = r.shape.iter().map(|&p| v2(p)).collect();
        let mut f = LinkSpec::new(a, c, r.forward.iter().map(lane_spec).collect());
        f.shape = shape.clone();
        f.priority = r.priority;
        f.sign = sign(r.sign_forward);
        f.sidewalk = r.sidewalk;
        // A road that starts or ends near the ground is a ramp (an embankment
        // or an open cutting).
        let z = [s.nodes[a].z, s.nodes[c].z];
        f.structure = if z[0].min(z[1]) >= LEVEL_SEPARATION {
            Structure::Bridge
        } else if z[0].max(z[1]) <= -LEVEL_SEPARATION {
            Structure::Tunnel
        } else {
            Structure::AtGrade
        };
        let structure = f.structure;
        links.insert(
            RoadRef {
                road: r.id.clone(),
                dir: Dir::Forward,
            },
            b.add_link(f),
        );
        link_names.push(format!("road \"{}\" (forward)", r.id));
        if !r.backward.is_empty() {
            let mut k = LinkSpec::new(c, a, r.backward.iter().map(lane_spec).collect());
            k.shape = shape.into_iter().rev().collect();
            k.priority = r.priority;
            k.sign = sign(r.sign_backward);
            k.sidewalk = r.sidewalk;
            k.structure = structure;
            links.insert(
                RoadRef {
                    road: r.id.clone(),
                    dir: Dir::Backward,
                },
                b.add_link(k),
            );
            link_names.push(format!("road \"{}\" (backward)", r.id));
        }
    }
    for (i, n) in s.nodes.iter().enumerate() {
        if ends[i] < 2 {
            continue;
        }
        let ctl = match n.crossings {
            Crossings::None => continue,
            Crossings::Zebra => CrossingControl::Zebra,
            Crossings::Signal => CrossingControl::Signal,
            Crossings::Uncontrolled => CrossingControl::Uncontrolled,
        };
        b.add_crossings(i, ctl);
    }
    ban_turns(s, &links, &mut b, &mut pr);
    let mut net = match b.build(&params) {
        Ok(n) => n,
        Err(e) => {
            pr.error("roads", rename_links(&e.0, &link_names));
            return Err(pr.0);
        }
    };
    let mut controllers = Vec::new();
    for (i, n) in s.nodes.iter().enumerate() {
        if n.control != Control::Signal {
            continue;
        }
        if net.nodes[i].in_links.is_empty() {
            pr.error(
                format!("nodes[{i}].control"),
                "a signal junction needs at least one road that enters it",
            );
            continue;
        }
        let mode = match n.signal.unwrap_or_default() {
            Signal::FixedTime => ControlMode::FixedTime,
            Signal::Actuated { passage_time } => ControlMode::Actuated { passage_time },
            Signal::MaxPressure {
                decision_interval,
                threshold,
            } => ControlMode::MaxPressure {
                decision_interval,
                threshold,
            },
        };
        controllers.push(auto_plan(&mut net, i, mode, &params));
    }
    if pr.has_errors() {
        return Err(pr.0);
    }
    let mut sim = Simulation::new(net, params, s.seed);
    for c in controllers {
        sim.add_controller(c);
    }

    // Route check: the router must find a path for every flow and trip.
    let route = |sim: &Simulation, c: VehicleClass, from: LinkId, to: LinkId| {
        routing::route(
            &sim.net,
            &sim.travel_times,
            &sim.params.routing,
            c.to_core().mask(),
            from,
            to,
            sim.seed,
            0,
        )
    };
    // The two links of a flow or trip, if the router finds a path; else an error.
    let routed = |pr: &mut Problems,
                  sim: &Simulation,
                  path: String,
                  c: VehicleClass,
                  from: &RoadRef,
                  to: &RoadRef| {
        let (a, b) = (links[from], links[to]);
        if route(sim, c, a, b).is_some() {
            return Some((a, b));
        }
        pr.error(
            path,
            format!(
                "no route for a {} from {} to {}",
                c.name(),
                ref_name(from),
                ref_name(to)
            ),
        );
        None
    };
    for (i, f) in s.flows.iter().enumerate() {
        if let Some((a, b)) = routed(
            &mut pr,
            &sim,
            format!("flows[{i}]"),
            f.class,
            &f.from,
            &f.to,
        ) {
            sim.add_flow(
                f.class.to_core(),
                a,
                b,
                f.per_hour,
                f.start,
                f.end.unwrap_or(end),
            );
        }
        if f.class == VehicleClass::Truck {
            pr.warn(
                format!("flows[{i}].class"),
                "known limit: trucks longer than 8 m sweep outside their lane on tight turns",
            );
        }
    }
    for (i, t) in s.trips.iter().enumerate() {
        if let Some((a, b)) = routed(
            &mut pr,
            &sim,
            format!("trips[{i}]"),
            t.class,
            &t.from,
            &t.to,
        ) {
            sim.add_trip(t.class.to_core(), a, b, t.depart);
        }
    }

    // Transit stops and lines.
    let mut stop_core = vec![usize::MAX; s.stops.len()];
    for (i, st) in s.stops.iter().enumerate() {
        let link = links[&st.at];
        let lane = sim.net.links[link].lanes[st.lane];
        let (s_lane, inside) = lane_pos(&sim, link, lane, st.pos);
        if inside {
            pr.warn(
                format!("stops[{i}].pos"),
                "inside a junction area: moved to the end of the lane",
            );
        }
        let name = if st.name.is_empty() {
            st.id.clone()
        } else {
            st.name.clone()
        };
        stop_core[i] = sim.add_stop(&name, lane, s_lane, st.bay);
    }
    let mut schedule = Vec::new();
    for (i, l) in s.lines.iter().enumerate() {
        let path = format!("lines[{i}]");
        let route: Vec<LinkId> = l.route.iter().map(|r| links[r]).collect();
        let mask = l.class.to_core().mask();
        let mut ok = true;
        for k in 1..route.len() {
            if !sim
                .net
                .successor_links(route[k - 1], mask)
                .contains(&route[k])
            {
                pr.error(
                    format!("{path}.route[{k}]"),
                    format!(
                        "a {} cannot go from {} to {}",
                        l.class.name(),
                        ref_name(&l.route[k - 1]),
                        ref_name(&l.route[k])
                    ),
                );
                ok = false;
            }
        }
        if !ok {
            continue;
        }
        let tram = l.class == VehicleClass::Tram;
        let capacity = l.capacity.unwrap_or(if tram { 200 } else { 80 });
        let seats = l.seats.unwrap_or(if tram { 60 } else { 30 }).min(capacity);
        let doors = l.door_streams.unwrap_or(if tram { 4 } else { 1 });
        let fare = match l
            .fare
            .unwrap_or(if tram { Fare::Free } else { Fare::SmartCard })
        {
            Fare::SmartCard => CoreFare::SmartCard,
            Fare::Cash => CoreFare::Cash,
            Fare::Free => CoreFare::Free,
        };
        // Stops in route order (the core serves them in list order). A route
        // can use a road direction more than once (a loop), so each stop takes
        // the first route position at or after the previous stop's. A stop
        // listed twice in a row counts once.
        let mut listed: Vec<usize> = Vec::new();
        for sid in &l.stops {
            let si = stop_idx[sid.as_str()];
            if listed.last() != Some(&si) {
                listed.push(si);
            }
        }
        let mut order: Vec<(usize, f64, usize)> = Vec::new();
        let mut prev = (0usize, f64::NEG_INFINITY);
        for &si in &listed {
            let st = &s.stops[si];
            let k = (prev.0..l.route.len())
                .find(|&k| l.route[k] == st.at && (k > prev.0 || st.pos >= prev.1));
            match k {
                Some(k) => {
                    prev = (k, st.pos);
                    order.push((k, st.pos, stop_core[si]));
                }
                None => {
                    order.clear();
                    break;
                }
            }
        }
        if order.len() != listed.len() {
            pr.warn(
                format!("{path}.stops"),
                "stops are not in route order; they are sorted along the route",
            );
            order = listed
                .iter()
                .map(|&si| {
                    let st = &s.stops[si];
                    (
                        l.route.iter().position(|r| *r == st.at).unwrap(),
                        st.pos,
                        stop_core[si],
                    )
                })
                .collect();
            order.sort_by(|a, b| (a.0, a.1).partial_cmp(&(b.0, b.1)).unwrap());
        }
        let line = CoreLine {
            id: 0,
            name: if l.name.is_empty() {
                format!("line {}", i + 1)
            } else {
                l.name.clone()
            },
            class: l.class.to_core(),
            route,
            stops: order.iter().map(|x| x.2).collect(),
            fare,
            board_streams: doors,
            alight_streams: doors,
            capacity,
            seats,
            alight_share: if tram { 0.4 } else { 0.3 },
            signal_priority: l.signal_priority,
        };
        let id = sim.add_line(line);
        // Passengers arrive at every stop but the terminus, where no one boards.
        let last = order.len().saturating_sub(1);
        for &(_, _, st) in &order[..last] {
            sim.set_stop_demand(st, id, l.demand_per_hour);
        }
        schedule.push((id, l.headway, l.first_departure));
    }

    // Placed vehicles.
    let mut placed = Vec::new();
    for (i, v) in s.vehicles.iter().enumerate() {
        let path = format!("vehicles[{i}]");
        let link = links[&v.at];
        let dest = v.to.as_ref().map(|r| links[r]).unwrap_or(link);
        let Some(r) = route(&sim, v.class, link, dest) else {
            pr.error(
                &path,
                format!(
                    "no route for a {} to {}",
                    v.class.name(),
                    ref_name(v.to.as_ref().unwrap_or(&v.at))
                ),
            );
            continue;
        };
        let lane = sim.net.links[link].lanes[v.lane];
        let (s_lane, inside) = lane_pos(&sim, link, lane, v.pos);
        if inside {
            pr.warn(
                format!("{path}.pos"),
                "inside a junction area: moved to the end of the lane",
            );
        }
        let id = sim.spawn_vehicle_at(v.class.to_core(), r, lane, s_lane, v.speed_kmh / 3.6);
        placed.push((sim.vehicles[id].agent_key, i));
    }

    // Pedestrians: snap end points to the nearest node of the walking network
    // (the ends of sidewalk segments at junction corners and road ends, and
    // crossing ends).
    let ends_w: Vec<usize> = sim
        .net
        .walk_nodes
        .iter()
        .filter(|w| !w.edges.is_empty())
        .map(|w| w.id)
        .collect();
    let snap = |p: [f64; 2]| -> Option<usize> {
        let p = v2(p);
        ends_w
            .iter()
            .copied()
            .map(|w| (w, sim.net.walk_nodes[w].pos.distance(p)))
            .filter(|&(_, d)| d <= PED_SNAP)
            .min_by(|a, b| a.1.partial_cmp(&b.1).unwrap())
            .map(|x| x.0)
    };
    // Flows go to the simulation (after `snap`, which borrows it); single
    // trips wait in `ped_trips`.
    enum Walk<'a> {
        Flow(&'a PedFlow),
        Trip(&'a PedTrip),
    }
    let walks = s
        .pedestrian_flows
        .iter()
        .enumerate()
        .map(|(i, f)| {
            (
                format!("pedestrian_flows[{i}]"),
                f.from,
                f.to,
                Walk::Flow(f),
            )
        })
        .chain(s.pedestrian_trips.iter().enumerate().map(|(i, t)| {
            (
                format!("pedestrian_trips[{i}]"),
                t.from,
                t.to,
                Walk::Trip(t),
            )
        }));
    let mut ped_flows = Vec::new();
    let mut ped_trips = Vec::new();
    for (path, from, to, walk) in walks {
        let a = snap(from);
        let c = snap(to);
        for (end, w) in [("from", a), ("to", c)] {
            if w.is_none() {
                pr.error(
                    format!("{path}.{end}"),
                    format!("no sidewalk within {PED_SNAP} m"),
                );
            }
        }
        let (Some(a), Some(c)) = (a, c) else { continue };
        if a == c {
            pr.error(&path, "start and end snap to the same sidewalk point");
            continue;
        }
        if routing::walk_path(&sim.net, a, c).is_none() {
            pr.error(&path, "no walking path between the two points (to reach the other side of a road, pedestrians need crossings at a junction)");
            continue;
        }
        match walk {
            Walk::Flow(f) => ped_flows.push((a, c, f)),
            Walk::Trip(t) => ped_trips.push((t.depart, a, c)),
        }
    }
    for (a, c, f) in ped_flows {
        sim.add_ped_flow(a, c, f.per_hour, f.start, f.end.unwrap_or(end));
    }
    ped_trips.sort_by(|a, b| b.0.partial_cmp(&a.0).unwrap());

    // Rail lines.
    for (i, r) in s.rail_lines.iter().enumerate() {
        let path = format!("rail_lines[{i}]");
        let centre = Polyline::new(r.points.iter().map(|&p| v2(p)).collect());
        let l = centre.length();
        if l < 2.0 * r.train_length {
            pr.error(
                format!("{path}.points"),
                format!("line is {l:.0} m long; it must be at least twice the train length"),
            );
            continue;
        }
        // Outbound on the right of the drawn line, return on the left.
        let out = centre.offset(-TRACK_SPACING / 2.0);
        let back = centre.offset(TRACK_SPACING / 2.0).reversed();
        let (lo, lb) = (out.length(), back.length());
        let turn = TRACK_SPACING; // turnback joins at each end
        let length = lo + turn + lb + turn;
        let mut shape: Vec<Vec2> = out.points().to_vec();
        shape.extend_from_slice(back.points());
        shape.push(out.first());
        let mut stations = Vec::new();
        for st in &r.stations {
            let p = centre.point_at(st.pos * l);
            let rate = st.demand_per_hour / 3600.0;
            let name = if st.name.is_empty() {
                format!("station {}", stations.len() / 2 + 1)
            } else {
                st.name.clone()
            };
            // Stop the train centre at the station: front is half a train ahead.
            let so = (out.project(p).0 + r.train_length / 2.0)
                .clamp(r.train_length, lo.max(r.train_length));
            let sb = lo
                + turn
                + (back.project(p).0 + r.train_length / 2.0)
                    .clamp(r.train_length, lb.max(r.train_length));
            for pos in [so, sb] {
                stations.push(Station {
                    name: name.clone(),
                    pos,
                    waiting: 0,
                    arrival_rate: rate,
                    alight_share: 0.3,
                });
            }
        }
        let signalling = match r.signalling {
            Signalling::MovingBlock => CoreSignalling::MovingBlock,
            Signalling::FixedBlock { block_length } => CoreSignalling::FixedBlock { block_length },
        };
        let spacing = length / r.trains.max(1) as f64;
        if r.trains > 0 && spacing < 2.0 * r.train_length {
            pr.error(
                format!("{path}.trains"),
                format!("too many trains for a {length:.0} m loop"),
            );
            continue;
        }
        let name = if r.name.is_empty() {
            format!("rail {}", i + 1)
        } else {
            r.name.clone()
        };
        let id = sim.rail.add_line(CoreRailLine {
            name,
            length,
            signalling,
            speed_limit: r.speed_kmh / 3.6,
            stations,
            shape,
        });
        for k in 0..r.trains {
            sim.rail.add_train(
                id,
                k as f64 * spacing + r.train_length,
                r.train_length,
                r.train_capacity,
                r.door_streams,
            );
        }
    }
    if pr.has_errors() {
        return Err(pr.0);
    }

    // Placed vehicles must not overlap (independent check on the view footprints).
    if !placed.is_empty() {
        let bridge = ViewBridge::new(&sim);
        let frame = bridge.frame(&sim);
        let mut seen = std::collections::HashSet::new();
        for (a, c) in find_overlaps(&frame) {
            for id in [a, c] {
                if let Some(&(_, i)) = placed.iter().find(|(k, _)| *k == id) {
                    if seen.insert(i) {
                        pr.error(
                            format!("vehicles[{i}]"),
                            "this vehicle overlaps another agent at the start",
                        );
                    }
                }
            }
        }
        if pr.has_errors() {
            return Err(pr.0);
        }
    }

    Ok(Loaded {
        sim,
        schedule,
        ped_trips,
        links,
        warnings: pr.0,
        warm_up: s.warm_up,
        duration: s.duration,
        frame_interval: s.frame_interval,
    })
}

/// Lane position (m) for a fraction `pos` of the road as drawn (node to
/// node). Lanes start and end at the junction areas, so the drawn length is
/// the lane length plus both junction radii. Returns the position, clamped to
/// the lane, and true when it was inside a junction area.
fn lane_pos(sim: &Simulation, link: LinkId, lane: usize, pos: f64) -> (f64, bool) {
    let l = &sim.net.links[link];
    let (r_from, r_to) = (sim.net.nodes[l.from].radius, sim.net.nodes[l.to].radius);
    let len = sim.net.lanes[lane].length;
    let s = pos * (len + r_from + r_to) - r_from;
    let c = s.clamp(0.0, len);
    (c, (c - s).abs() > 1e-6)
}

/// Replace "link N" in a core build error with the road name.
/// The turn bans of the file. A ban that has no effect (a one-way road the
/// other way) is a warning; one that leaves no way on is an error.
fn ban_turns(
    s: &Scenario,
    links: &HashMap<RoadRef, LinkId>,
    b: &mut NetworkBuilder,
    pr: &mut Problems,
) {
    // The direction of a road into (or out of) a node, if it has lanes.
    let link = |road: &Road, node: &str, into: bool| {
        let dir = if (road.to == node) == into {
            Dir::Forward
        } else {
            Dir::Backward
        };
        links
            .get(&RoadRef {
                road: road.id.clone(),
                dir,
            })
            .copied()
    };
    let mut banned: HashMap<(&str, &str), HashSet<&str>> = HashMap::new();
    for (i, t) in s.turn_bans.iter().enumerate() {
        let path = format!("turn_bans[{i}]");
        let find = |id: &str| {
            s.roads
                .iter()
                .find(|r| r.id == id && (r.from == t.node || r.to == t.node))
        };
        let (Some(from), Some(to)) = (find(&t.from), find(&t.to)) else {
            pr.error(
                &path,
                format!(
                    "roads \"{}\" and \"{}\" do not meet at node \"{}\"",
                    t.from, t.to, t.node
                ),
            );
            continue;
        };
        if t.from == t.to {
            pr.warn(
                &path,
                "has no effect: vehicles do not turn back at a junction",
            );
            continue;
        }
        let (Some(a), Some(c)) = (link(from, &t.node, true), link(to, &t.node, false)) else {
            pr.warn(
                &path,
                format!(
                    "has no effect: one-way roads do not permit \"{}\" to \"{}\"",
                    t.from, t.to
                ),
            );
            continue;
        };
        b.ban_turn(a, c);
        banned.entry((&t.node, &t.from)).or_default().insert(&t.to);
    }
    for ((node, from), to) in &banned {
        let on = |r: &&Road| {
            r.id != *from && (r.from == *node || r.to == *node) && link(r, node, false).is_some()
        };
        if s.roads
            .iter()
            .filter(on)
            .all(|r| to.contains(r.id.as_str()))
        {
            pr.error(
                "turn_bans",
                format!(
                    "no way on from road \"{from}\" at node \"{node}\": all its turns are banned"
                ),
            );
        }
    }
}

fn rename_links(msg: &str, names: &[String]) -> String {
    // "links 3 and 4 meet" names two of them.
    let pair = msg
        .strip_prefix("links ")
        .map(|m| format!("link {}", m.replacen(" and ", " and link ", 1)));
    let msg = pair.as_deref().unwrap_or(msg);
    let mut out = String::new();
    let mut rest = msg;
    while let Some(i) = rest.find("link ") {
        out.push_str(&rest[..i]);
        let tail = &rest[i + 5..];
        let digits: String = tail.chars().take_while(|c| c.is_ascii_digit()).collect();
        match digits.parse::<usize>().ok().and_then(|n| names.get(n)) {
            Some(name) => out.push_str(name),
            None => {
                out.push_str("link ");
                out.push_str(&digits);
            }
        }
        rest = &tail[digits.len()..];
    }
    out.push_str(rest);
    out
}

#[cfg(test)]
mod tests {
    use super::rename_links;

    #[test]
    fn link_names_in_errors() {
        let names = vec![
            "road \"a\" (forward)".to_string(),
            "road \"a\" (backward)".to_string(),
        ];
        assert_eq!(
            rename_links("link 1: too short", &names),
            "road \"a\" (backward): too short"
        );
        assert_eq!(
            rename_links("manual connection 0->1", &names),
            "manual connection 0->1"
        );
        assert_eq!(rename_links("link 9: x", &names), "link 9: x");
        assert_eq!(
            rename_links("links 0 and 1 meet at node 2", &names),
            "road \"a\" (forward) and road \"a\" (backward) meet at node 2"
        );
    }
}
