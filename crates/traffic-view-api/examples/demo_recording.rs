//! Writes a SYNTHETIC demo recording for the debug viewer.
//!
//! This is NOT the traffic simulation. The motion rules here are deliberately
//! crude (a safe-speed follower and a fixed-time signal) and only exist so the
//! viewer can be tested before the real core exports frames. Do not use any
//! number in this file as a model parameter.
//!
//! Usage:
//!   cargo run --example demo_recording -- [seconds] [frame_interval_s] > demo.jsonl
//! Defaults: 120 s, one frame every 0.5 s (simulated with a 0.25 s step).

use std::f64::consts::{FRAC_PI_2, PI};
use std::io::{self, BufWriter};
use traffic_view_api::*;

const DT: f64 = 0.25;
const ARM: f64 = 150.0; // half length of each road arm, m
const ROAD_HALF: f64 = 3.5; // one 3.5 m lane per direction
const BIKE_C: f64 = 4.25; // bike lane centre offset
const WALK_C: f64 = 6.5; // sidewalk / crosswalk centre offset
const STOP_LINE: f64 = 9.0; // stop line distance from junction centre
const CROSS_IN: f64 = 5.0; // crosswalk inner edge (road + bike lane)

// Fixed-time plan, seconds: EW green, amber, all red, NS green, amber, all red.
const GREEN: f64 = 25.0;
const AMBER: f64 = 3.0;
const ALL_RED: f64 = 2.0;
const CYCLE: f64 = 2.0 * (GREEN + AMBER + ALL_RED);
const WALK: f64 = 14.0; // walk part of the parallel vehicle green
const FLASH: f64 = 8.0; // flashing part after walk

/// Tiny deterministic RNG (xorshift64*), so the demo needs no dependency.
struct Rng(u64);
impl Rng {
    fn next_f64(&mut self) -> f64 {
        self.0 ^= self.0 >> 12;
        self.0 ^= self.0 << 25;
        self.0 ^= self.0 >> 27;
        (self.0.wrapping_mul(0x2545_F491_4F6C_DD1D) >> 11) as f64 / (1u64 << 53) as f64
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Axis {
    EW,
    NS,
}

/// A straight one-way path: start point + unit direction + length.
#[derive(Clone, Copy)]
struct Path {
    lane_id: u32,
    origin: [f64; 2],
    dir: [f64; 2],
    len: f64,
    axis: Axis,
}
impl Path {
    fn at(&self, s: f64, offset: f64) -> (f64, f64) {
        // Left normal is (-dir.y, dir.x).
        (
            self.origin[0] + self.dir[0] * s - self.dir[1] * offset,
            self.origin[1] + self.dir[1] * s + self.dir[0] * offset,
        )
    }
    fn heading(&self) -> f64 {
        self.dir[1].atan2(self.dir[0])
    }
}

struct Mover {
    id: u64,
    kind: AgentKind,
    path: usize,
    s: f64,
    v: f64,
    v0: f64,
    length: f64,
    width: f64,
    offset: f64,
    dwell_left: f64,
    served_stop: bool,
    flags: u32,
    load: Option<u32>,
    capacity: Option<u32>,
}

fn vehicle_state(t: f64, axis: Axis) -> SignalState {
    let mut c = t.rem_euclid(CYCLE);
    if axis == Axis::NS {
        c = (c + CYCLE / 2.0).rem_euclid(CYCLE);
    }
    if c < GREEN {
        SignalState::Green
    } else if c < GREEN + AMBER {
        SignalState::Amber
    } else {
        SignalState::Red
    }
}

/// Pedestrian signal for crossing the road of `road_axis`. Pedestrians cross
/// a road while that road's vehicles have red, i.e. during the other green.
fn ped_state(t: f64, road_axis: Axis) -> SignalState {
    // c = 0 is the start of the other axis' green, when this road is red.
    let mut c = t.rem_euclid(CYCLE);
    if road_axis == Axis::EW {
        c = (c - CYCLE / 2.0).rem_euclid(CYCLE);
    }
    if c < WALK {
        SignalState::Walk
    } else if c < WALK + FLASH {
        SignalState::Flashing
    } else {
        SignalState::DontWalk
    }
}

struct Demo {
    net: NetworkView,
    paths: Vec<Path>,
    movers: Vec<Mover>,
    next_id: u64,
    rng: Rng,
    t: f64,
    /// Per path: time of next spawn attempt.
    next_spawn: Vec<f64>,
    signal_ids: Vec<(u32, Axis, SignalTarget)>,
}

impl Demo {
    fn new() -> Self {
        let mut net = NetworkView::default();
        let mut paths = Vec::new();
        let mut lane_id = 0u32;
        let mut add = |net: &mut NetworkView,
                       paths: &mut Vec<Path>,
                       kind: LaneKind,
                       width: f64,
                       a: [f64; 2],
                       b: [f64; 2],
                       axis: Axis,
                       crossing: Option<CrossingControl>| {
            lane_id += 1;
            net.lanes.push(LaneView {
                id: lane_id,
                kind,
                width,
                points: vec![a, b],
                crossing,
                connector: false,
                speed_limit: None,
                turn: None,
                elevation: None,
                structure: None,
                parking: Vec::new(),
            });
            let d = [b[0] - a[0], b[1] - a[1]];
            let len = d[0].hypot(d[1]);
            paths.push(Path {
                lane_id,
                origin: a,
                dir: [d[0] / len, d[1] / len],
                len,
                axis,
            });
        };
        let r = ROAD_HALF / 2.0;
        // Right-hand traffic: eastbound on the south side, etc.
        for (kind, w, off) in [(LaneKind::Road, 3.5, r), (LaneKind::Bike, 1.5, BIKE_C)] {
            add(
                &mut net,
                &mut paths,
                kind,
                w,
                [-ARM, -off],
                [ARM, -off],
                Axis::EW,
                None,
            );
            add(
                &mut net,
                &mut paths,
                kind,
                w,
                [ARM, off],
                [-ARM, off],
                Axis::EW,
                None,
            );
            add(
                &mut net,
                &mut paths,
                kind,
                w,
                [off, -ARM],
                [off, ARM],
                Axis::NS,
                None,
            );
            add(
                &mut net,
                &mut paths,
                kind,
                w,
                [-off, ARM],
                [-off, -ARM],
                Axis::NS,
                None,
            );
        }
        // Sidewalks (two-way, drawn as one lane each) split at the crosswalks.
        for side in [-1.0, 1.0] {
            let c = side * WALK_C;
            for (a, b) in [([-ARM, c], [-CROSS_IN, c]), ([CROSS_IN, c], [ARM, c])] {
                add(
                    &mut net,
                    &mut paths,
                    LaneKind::Sidewalk,
                    3.0,
                    a,
                    b,
                    Axis::EW,
                    None,
                );
            }
            for (a, b) in [([c, -ARM], [c, -CROSS_IN]), ([c, CROSS_IN], [c, ARM])] {
                add(
                    &mut net,
                    &mut paths,
                    LaneKind::Sidewalk,
                    3.0,
                    a,
                    b,
                    Axis::NS,
                    None,
                );
            }
        }
        // Crosswalks. The walkway along y = ±6.5 crosses the NS road, etc.
        for side in [-1.0, 1.0] {
            let c = side * WALK_C;
            add(
                &mut net,
                &mut paths,
                LaneKind::Crosswalk,
                3.0,
                [-CROSS_IN, c],
                [CROSS_IN, c],
                Axis::NS,
                Some(CrossingControl::Signalised),
            );
            add(
                &mut net,
                &mut paths,
                LaneKind::Crosswalk,
                3.0,
                [c, -CROSS_IN],
                [c, CROSS_IN],
                Axis::EW,
                Some(CrossingControl::Signalised),
            );
        }
        // Pedestrian walking paths: full straight lines along each sidewalk,
        // both directions. Not drawn (sidewalk + crosswalk lanes are drawn).
        for side in [-1.0, 1.0] {
            let c = side * WALK_C;
            for (a, b, axis) in [
                ([-ARM, c], [ARM, c], Axis::NS),
                ([ARM, c], [-ARM, c], Axis::NS),
                ([c, -ARM], [c, ARM], Axis::EW),
                ([c, ARM], [c, -ARM], Axis::EW),
            ] {
                // `axis` here is the road the walker crosses at the junction.
                let d = [b[0] - a[0], b[1] - a[1]];
                let len = d[0].hypot(d[1]);
                paths.push(Path {
                    lane_id: 0,
                    origin: a,
                    dir: [d[0] / len, d[1] / len],
                    len,
                    axis,
                });
            }
        }
        // Tram: segregated double track south-east, one stop.
        add(
            &mut net,
            &mut paths,
            LaneKind::Tram,
            3.0,
            [20.0, -58.0],
            [ARM, -58.0],
            Axis::EW,
            None,
        );
        add(
            &mut net,
            &mut paths,
            LaneKind::Tram,
            3.0,
            [ARM, -62.0],
            [20.0, -62.0],
            Axis::EW,
            None,
        );
        net.stops.push(StopView {
            id: 1,
            kind: StopKind::Tram,
            position: [85.0, -60.0],
            name: Some("Demo tram stop".into()),
            z: None,
        });
        // Subway: underground diagonal, two stations.
        add(
            &mut net,
            &mut paths,
            LaneKind::Rail,
            3.0,
            [-ARM, -ARM],
            [ARM, ARM],
            Axis::EW,
            None,
        );
        for (id, p, name) in [
            (2, [-75.0, -75.0], "Demo station A"),
            (3, [75.0, 75.0], "Demo station B"),
        ] {
            net.stops.push(StopView {
                id,
                kind: StopKind::Subway,
                position: p,
                name: Some(name.into()),
                z: None,
            });
        }
        // Bus stop on the eastbound road lane.
        net.stops.push(StopView {
            id: 4,
            kind: StopKind::Bus,
            position: [60.0, -ROAD_HALF / 2.0 - 2.5],
            name: Some("Demo bus stop".into()),
            z: None,
        });
        net.junctions.push(JunctionView {
            id: 1,
            polygon: vec![
                [-CROSS_IN, -CROSS_IN],
                [CROSS_IN, -CROSS_IN],
                [CROSS_IN, CROSS_IN],
                [-CROSS_IN, CROSS_IN],
            ],
        });
        // Signal heads: one per approach for vehicles, one per crosswalk end.
        let mut signal_ids = Vec::new();
        let mut sid = 0u32;
        for (pos, heading, axis) in [
            ([-STOP_LINE, -r], 0.0, Axis::EW),
            ([STOP_LINE, r], PI, Axis::EW),
            ([r, -STOP_LINE], FRAC_PI_2, Axis::NS),
            ([-r, STOP_LINE], -FRAC_PI_2, Axis::NS),
        ] {
            sid += 1;
            net.signals.push(SignalView {
                id: sid,
                position: pos,
                heading,
                controls: SignalTarget::Vehicle,
                z: None,
            });
            signal_ids.push((sid, axis, SignalTarget::Vehicle));
        }
        for side in [-1.0, 1.0] {
            let c = side * WALK_C;
            for (pos, heading, road) in [
                ([-CROSS_IN - 0.5, c], 0.0, Axis::NS),
                ([CROSS_IN + 0.5, c], PI, Axis::NS),
                ([c, -CROSS_IN - 0.5], FRAC_PI_2, Axis::EW),
                ([c, CROSS_IN + 0.5], -FRAC_PI_2, Axis::EW),
            ] {
                sid += 1;
                net.signals.push(SignalView {
                    id: sid,
                    position: pos,
                    heading,
                    controls: SignalTarget::Pedestrian,
                    z: None,
                });
                signal_ids.push((sid, road, SignalTarget::Pedestrian));
            }
        }
        net.conflicts.push(ConflictView {
            id: 1,
            position: [r, -r],
        });
        let n = paths.len();
        Self {
            net,
            paths,
            movers: Vec::new(),
            next_id: 1,
            rng: Rng(0x9E37_79B9_7F4A_7C15),
            t: 0.0,
            next_spawn: vec![0.0; n],
            signal_ids,
        }
    }

    fn path_kind(&self, i: usize) -> Option<LaneKind> {
        let id = self.paths[i].lane_id;
        if id == 0 {
            return None; // walking path
        }
        self.net.lanes.iter().find(|l| l.id == id).map(|l| l.kind)
    }

    fn spawn(&mut self) {
        for i in 0..self.paths.len() {
            if self.t < self.next_spawn[i] {
                continue;
            }
            let kind_l = self.path_kind(i);
            let u = self.rng.next_f64();
            let (kind, len, wid, v0, headway, offset) = match kind_l {
                Some(LaneKind::Road) => {
                    let eb = self.paths[i].dir[0] > 0.5;
                    if eb && u < 0.08 {
                        (AgentKind::Bus, 12.0, 2.55, 12.0, 6.0, 0.0)
                    } else if u < 0.15 {
                        (AgentKind::Truck, 8.0, 2.5, 12.0, 6.0, 0.0)
                    } else {
                        (AgentKind::Car, 4.5, 1.8, 13.9, 5.0, 0.0)
                    }
                }
                Some(LaneKind::Bike) => (AgentKind::Bike, 1.8, 0.6, 5.0, 9.0, 0.0),
                Some(LaneKind::Tram) => (AgentKind::Tram, 30.0, 2.65, 11.0, 90.0, 0.0),
                Some(LaneKind::Rail) => (AgentKind::Train, 100.0, 3.0, 20.0, 60.0, 0.0),
                None => {
                    // Walkers keep to the right of their direction.
                    (AgentKind::Pedestrian, 0.4, 0.5, 1.2 + 0.3 * u, 6.0, -0.7)
                }
                _ => {
                    self.next_spawn[i] = f64::INFINITY;
                    continue;
                }
            };
            // Exponential headway with a floor, so arrivals look irregular.
            let gap_t = headway * (0.5 - 0.5 * (1.0 - self.rng.next_f64()).ln());
            self.next_spawn[i] = self.t + gap_t;
            // Space check at the entry.
            let free = self
                .movers
                .iter()
                .filter(|m| m.path == i)
                .map(|m| m.s - m.length * 0.5)
                .fold(f64::INFINITY, f64::min);
            if free < len + 3.0 + v0 * 1.0 {
                continue;
            }
            let (load, capacity) = match kind {
                AgentKind::Bus => (Some(20 + (u * 40.0) as u32), Some(85)),
                AgentKind::Tram => (Some(60 + (u * 100.0) as u32), Some(210)),
                AgentKind::Train => (Some(300 + (u * 400.0) as u32), Some(1000)),
                _ => (None, None),
            };
            let flags = if kind == AgentKind::Train {
                flags::UNDERGROUND
            } else {
                0
            };
            self.movers.push(Mover {
                id: self.next_id,
                kind,
                path: i,
                s: len * 0.5,
                v: v0,
                v0,
                length: len,
                width: wid,
                offset,
                dwell_left: 0.0,
                served_stop: false,
                flags,
                load,
                capacity,
            });
            self.next_id += 1;
        }
    }

    /// Distance (along the path) of this path's stop line, if it has one.
    fn stop_line_s(&self, i: usize) -> Option<f64> {
        match self.path_kind(i) {
            Some(LaneKind::Road) | Some(LaneKind::Bike) => Some(ARM - STOP_LINE),
            None => Some(ARM - CROSS_IN - 0.3),
            _ => None,
        }
    }

    fn may_pass(&self, i: usize) -> bool {
        let p = &self.paths[i];
        match self.path_kind(i) {
            None => ped_state(self.t, p.axis) == SignalState::Walk,
            _ => vehicle_state(self.t, p.axis) == SignalState::Green,
        }
    }

    fn may_pass_amber(&self, i: usize) -> bool {
        self.path_kind(i).is_some()
            && vehicle_state(self.t, self.paths[i].axis) == SignalState::Amber
    }

    fn transit_stop_s(&self, m: &Mover) -> Option<f64> {
        match m.kind {
            AgentKind::Bus => Some(ARM + 60.0),
            AgentKind::Tram => {
                let p = &self.paths[m.path];
                Some((85.0 - p.origin[0]).abs())
            }
            AgentKind::Train => {
                let s = (75.0f64 * 75.0 * 2.0).sqrt();
                let half = self.paths[m.path].len * 0.5;
                // Station A first, then B.
                Some(if m.s < half - s + 1.0 {
                    half - s
                } else {
                    half + s
                })
            }
            _ => None,
        }
    }

    fn step(&mut self) {
        self.spawn();
        // Leaders: sort movers per path by s.
        let mut order: Vec<usize> = (0..self.movers.len()).collect();
        order.sort_by(|&a, &b| {
            let (ma, mb) = (&self.movers[a], &self.movers[b]);
            ma.path.cmp(&mb.path).then(mb.s.total_cmp(&ma.s))
        });
        let mut new_v = vec![0.0; self.movers.len()];
        for (k, &i) in order.iter().enumerate() {
            let m = &self.movers[i];
            let p = m.path;
            let is_ped = m.kind == AgentKind::Pedestrian;
            let mut limit = f64::INFINITY; // farthest s the front may reach
            let front = m.s + m.length * 0.5;
            // Leader on same path (pedestrians may pass each other).
            if !is_ped && k > 0 {
                let j = order[k - 1];
                if self.movers[j].path == p {
                    let l = &self.movers[j];
                    let rear = l.s - l.length * 0.5;
                    limit = limit.min(rear - 2.0);
                    // Do not block the junction: enter only if there is room
                    // for the whole vehicle behind the leader after the exit.
                    if let Some(sl) = self.stop_line_s(p) {
                        let exit = ARM + STOP_LINE;
                        if front <= sl + 0.01 && rear < exit + m.length + 2.0 {
                            limit = limit.min(sl);
                        }
                    }
                }
            }
            // Signal.
            if let Some(sl) = self.stop_line_s(p) {
                if front <= sl + 0.01 && !self.may_pass(p) {
                    let brake_d = m.v * m.v / (2.0 * 4.0);
                    let can_stop = sl - front >= brake_d;
                    if !(self.may_pass_amber(p) && !can_stop) {
                        limit = limit.min(sl);
                    }
                }
            }
            // Transit stop.
            if let Some(ss) = self.transit_stop_s(m) {
                if !m.served_stop && front <= ss + 0.01 {
                    limit = limit.min(ss);
                }
            }
            let v = if m.dwell_left > 0.0 {
                0.0
            } else {
                let a = if is_ped { 1.0 } else { 1.5 };
                let b = if is_ped { 2.0 } else { 4.0 };
                let room = (limit - front).max(0.0);
                // Speed that can still stop within `room` with deceleration b,
                // using the discrete step: v*DT + v^2/(2b) <= room.
                let v_safe = -b * DT + ((b * DT).powi(2) + 2.0 * b * room).sqrt();
                (m.v + a * DT).min(m.v0).min(v_safe).max(0.0).min(room / DT)
            };
            new_v[i] = v;
        }
        for (i, m) in self.movers.iter_mut().enumerate() {
            let v = new_v[i];
            m.s += v * DT;
            m.flags &= flags::UNDERGROUND;
            if v < m.v - 2.5 * DT {
                m.flags |= flags::BRAKING;
            }
            m.v = v;
        }
        // Stops and dwell.
        for idx in 0..self.movers.len() {
            let ss = self.transit_stop_s(&self.movers[idx]);
            let m = &mut self.movers[idx];
            if m.dwell_left > 0.0 {
                m.dwell_left -= DT;
                m.flags |= flags::DWELLING | flags::DOORS_OPEN;
                if m.dwell_left <= 0.0 {
                    m.dwell_left = 0.0;
                    m.served_stop = true;
                }
            } else if let Some(ss) = ss {
                if !m.served_stop && m.v == 0.0 && (m.s + m.length * 0.5 - ss).abs() < 0.5 {
                    m.dwell_left = if m.kind == AgentKind::Bus { 15.0 } else { 25.0 };
                    m.flags |= flags::DWELLING;
                }
            }
            if m.kind == AgentKind::Train && m.served_stop && m.dwell_left == 0.0 {
                // Re-arm for the second station once past the first.
                let half = self.paths[m.path].len * 0.5;
                let s = (75.0f64 * 75.0 * 2.0).sqrt();
                if m.s + m.length * 0.5 > half - s + 1.0 && m.s + m.length * 0.5 < half + s - 1.0 {
                    m.served_stop = false;
                }
            }
        }
        // Waiting flag and junction flag.
        for m in self.movers.iter_mut() {
            if m.v < 0.1 && m.dwell_left == 0.0 {
                m.flags |= flags::WAITING;
            }
        }
        let paths = &self.paths;
        // Agents leave the demo when their front reaches the end of the path.
        self.movers
            .retain(|m| m.s + m.length * 0.5 < paths[m.path].len);
        self.t += DT;
    }

    fn frame(&self) -> FrameView {
        let round = |x: f64| (x * 1000.0).round() / 1000.0;
        let agents = self
            .movers
            .iter()
            .map(|m| {
                let p = &self.paths[m.path];
                let (x, y) = p.at(m.s, m.offset);
                let mut fl = m.flags;
                if x.abs() < CROSS_IN && y.abs() < CROSS_IN && m.kind != AgentKind::Train {
                    fl |= flags::IN_JUNCTION;
                }
                AgentView {
                    id: m.id,
                    kind: m.kind,
                    x: round(x),
                    y: round(y),
                    heading: round(p.heading()),
                    length: m.length,
                    width: m.width,
                    speed: round(m.v),
                    flags: fl,
                    lane: if p.lane_id == 0 {
                        None
                    } else {
                        Some(p.lane_id)
                    },
                    s: Some(round(m.s)),
                    offset: if m.offset == 0.0 {
                        None
                    } else {
                        Some(m.offset)
                    },
                    load: m.load,
                    capacity: m.capacity,
                    accel: None,
                    z: None,
                }
            })
            .collect();
        let signals = self
            .signal_ids
            .iter()
            .map(|&(id, axis, target)| SignalStateView {
                id,
                state: match target {
                    SignalTarget::Pedestrian => ped_state(self.t, axis),
                    _ => vehicle_state(self.t, axis),
                },
            })
            .collect();
        FrameView {
            t: round(self.t),
            agents,
            signals,
        }
    }
}

/// Run the demo and return all recorded frames.
fn run(seconds: f64, interval: f64) -> (NetworkView, Vec<FrameView>) {
    let mut d = Demo::new();
    let every = (interval / DT).round().max(1.0) as u64;
    let steps = (seconds / DT).round() as u64;
    let mut frames = Vec::new();
    for k in 0..=steps {
        if k % every == 0 {
            frames.push(d.frame());
        }
        if k < steps {
            d.step();
        }
    }
    (d.net, frames)
}

fn main() -> io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let seconds: f64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(120.0);
    let interval: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0.5);
    let (net, frames) = run(seconds, interval);
    let stdout = io::stdout();
    let mut w = RecordingWriter::new(BufWriter::new(stdout.lock()), &net)?;
    for f in &frames {
        w.write_frame(f)?;
    }
    w.finish()?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn demo_has_no_overlaps_and_all_kinds_appear() {
        let (_, frames) = run(900.0, 0.25);
        let mut kinds = std::collections::HashSet::new();
        for f in &frames {
            let o = find_overlaps(f);
            assert!(o.is_empty(), "t={} overlaps {:?}", f.t, o);
            for a in &f.agents {
                kinds.insert(a.kind);
            }
        }
        for k in [
            AgentKind::Car,
            AgentKind::Truck,
            AgentKind::Bus,
            AgentKind::Bike,
            AgentKind::Pedestrian,
            AgentKind::Tram,
            AgentKind::Train,
        ] {
            assert!(kinds.contains(&k), "{k:?} never appears");
        }
    }

    #[test]
    fn signals_never_conflict() {
        let mut t = 0.0;
        while t < CYCLE * 2.0 {
            let ew = vehicle_state(t, Axis::EW);
            let ns = vehicle_state(t, Axis::NS);
            assert!(
                ew == SignalState::Red || ns == SignalState::Red,
                "t={t}: {ew:?} / {ns:?}"
            );
            // Walk across a road only while that road's vehicles are red.
            for road in [Axis::EW, Axis::NS] {
                if ped_state(t, road) != SignalState::DontWalk {
                    assert_eq!(vehicle_state(t, road), SignalState::Red, "t={t}");
                }
            }
            t += 0.25;
        }
    }
}
