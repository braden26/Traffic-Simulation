//! Read-only view of the simulation for rendering and debugging.
//!
//! This is the stable interface for the graphics workstream. Units are SI;
//! x east, y north; headings are radians counter-clockwise from +x.
//! Agent ids are unique for the whole run (never reused), so a viewer can
//! interpolate between frames by id.

use crate::network::{CrossingControl, LaneKind, Network, Structure};
use crate::pedestrian::PedState;
use crate::signals::Aspect;
use crate::sim::Simulation;
use crate::vehicle::VehicleClass;
use serde::{Deserialize, Serialize};

pub const FLAG_BRAKING: u32 = 1;
pub const FLAG_WAITING: u32 = 2;
pub const FLAG_LANE_CHANGE: u32 = 4;
pub const FLAG_DOORS_OPEN: u32 = 8;
pub const FLAG_IN_JUNCTION: u32 = 16;
pub const FLAG_UNDERGROUND: u32 = 32;
pub const FLAG_DWELLING: u32 = 64;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AgentKind {
    Car,
    Truck,
    Bus,
    Tram,
    Bicycle,
    EScooter,
    Pedestrian,
    Train,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LaneShape {
    pub id: usize,
    pub connector: bool,
    pub modes: u8,
    pub width: f64,
    pub speed_limit: f64,
    pub points: Vec<[f64; 2]>,
    /// Movement of a connector (None for other lanes).
    pub turn: Option<crate::network::Turn>,
    /// Surface elevation (m) at each point; empty: level at 0.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elevation: Vec<f64>,
    /// Structure the lane is on (connectors: at grade).
    #[serde(default)]
    pub structure: crate::network::Structure,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum SignShapeKind {
    Stop,
    AllWayStop,
    Yield,
    SpeedLimit,
}

/// A sign post for drawing. Signs are placed on the kerb side of the kerb
/// lane, 0.6 m beyond the lane edge (MUTCD 11th ed. lateral offset of at
/// least 2 ft from the kerb face).
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SignShape {
    pub kind: SignShapeKind,
    pub pos: [f64; 2],
    /// Travel direction of the traffic that the sign is for (rad).
    pub heading: f64,
    pub lane: usize,
    /// Speed limit (m/s) for `SpeedLimit`.
    pub value: Option<f64>,
    /// Elevation (m) of the road surface there.
    #[serde(default)]
    pub z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct CrossingShape {
    pub id: usize,
    pub control: CrossingControl,
    pub width: f64,
    pub points: Vec<[f64; 2]>,
    pub signal_group: Option<usize>,
    /// Elevation (m) at each point; empty: level at 0.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elevation: Vec<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WalkShape {
    pub id: usize,
    pub width: f64,
    pub points: Vec<[f64; 2]>,
    /// Elevation (m) at each point; empty: level at 0.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elevation: Vec<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SignalHead {
    /// Signal group shown by this head.
    pub group: usize,
    /// Head position (at the stop line of the approach lane) and heading.
    pub pos: [f64; 2],
    pub heading: f64,
    /// Connector lane ids that this head controls.
    pub controls: Vec<usize>,
    /// Elevation (m) of the road surface there.
    #[serde(default)]
    pub z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StopShape {
    pub id: usize,
    pub name: String,
    pub pos: [f64; 2],
    pub lane: usize,
    /// Elevation (m) of the road surface there.
    #[serde(default)]
    pub z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ConflictPoint {
    pub pos: [f64; 2],
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NetworkSnapshot {
    pub left_hand_traffic: bool,
    pub lanes: Vec<LaneShape>,
    pub crossings: Vec<CrossingShape>,
    pub walkways: Vec<WalkShape>,
    pub signal_heads: Vec<SignalHead>,
    pub stops: Vec<StopShape>,
    pub conflicts: Vec<ConflictPoint>,
    pub rail_lines: Vec<Vec<[f64; 2]>>,
    /// Track elevation (m) at each point of `rail_lines[i]`; empty: not
    /// given (a subway line, drawn at `view::SUBWAY_DEPTH`).
    #[serde(default)]
    pub rail_elevations: Vec<Vec<f64>>,
    pub signs: Vec<SignShape>,
    /// Roads that cross in plan without a junction or level separation
    /// (`Network::plan_crossings`): a network error to show.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub plan_crossings: Vec<[f64; 2]>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct AgentSnapshot {
    pub id: u64,
    pub kind: AgentKind,
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    pub length: f64,
    pub width: f64,
    pub speed: f64,
    pub accel: f64,
    pub lane: Option<usize>,
    pub s: f64,
    pub lateral: f64,
    pub flags: u32,
    pub load: Option<u32>,
    pub capacity: Option<u32>,
    /// Elevation (m) of the body's base (road users: mean of front and
    /// rear). None on a network without levels and for a train on a line
    /// without elevation (a subway line: `FLAG_UNDERGROUND`).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct FrameSnapshot {
    pub time: f64,
    pub agents: Vec<AgentSnapshot>,
    /// Aspect per signal group (index = group id).
    pub signals: Vec<Aspect>,
}

fn pts(p: &crate::geom::Polyline) -> Vec<[f64; 2]> {
    p.points().iter().map(|q| [q.x, q.y]).collect()
}

/// Static network geometry for drawing.
pub fn network_snapshot(sim: &Simulation) -> NetworkSnapshot {
    let net: &Network = &sim.net;
    let lanes = net
        .lanes
        .iter()
        .map(|l| LaneShape {
            id: l.id,
            connector: l.kind == LaneKind::Connector,
            modes: l.modes,
            width: l.width,
            speed_limit: l.speed_limit,
            points: pts(&l.geom),
            turn: if l.kind == LaneKind::Connector { Some(l.turn) } else { None },
            elevation: l.z.clone(),
            structure: l.link.map_or(Structure::AtGrade, |k| net.links[k].structure),
        })
        .collect();
    let crossings = net
        .crossings
        .iter()
        .map(|c| CrossingShape {
            id: c.id,
            control: c.control,
            width: c.width,
            points: pts(&c.geom),
            signal_group: c.signal_group,
            elevation: net.walk_edges[c.walk_edge].z.clone(),
        })
        .collect();
    let walkways = net
        .walk_edges
        .iter()
        .filter(|e| e.crossing.is_none())
        .map(|e| WalkShape { id: e.id, width: e.width, points: pts(&e.geom), elevation: e.z.clone() })
        .collect();
    // One head per (group, approach lane).
    let mut heads: Vec<SignalHead> = Vec::new();
    for g in &net.signal_groups {
        // (Not those that the player took away.)
        for &c in g.connectors.iter().filter(|&&c| net.lanes[c].signal_group == Some(g.id)) {
            let from = net.lanes[c].from_lane.unwrap();
            if let Some(h) = heads.iter_mut().find(|h| h.group == g.id && h.controls.iter().any(|&x| net.lanes[x].from_lane == Some(from)))
            {
                h.controls.push(c);
                continue;
            }
            let geom = &net.lanes[from].geom;
            let p = geom.last();
            let z = net.lanes[from].z_at(net.lanes[from].length);
            heads.push(SignalHead { group: g.id, pos: [p.x, p.y], heading: geom.end_dir().angle(), controls: vec![c], z });
        }
    }
    let stops = sim
        .stops
        .iter()
        .map(|s| {
            let p = net.lanes[s.lane].geom.point_at(s.pos);
            StopShape { id: s.id, name: s.name.clone(), pos: [p.x, p.y], lane: s.lane, z: net.lanes[s.lane].z_at(s.pos) }
        })
        .collect();
    let mut conflicts = Vec::new();
    for l in &net.lanes {
        for k in &l.conflicts {
            if let crate::network::PathRef::Lane(o) = k.other {
                if o < l.id {
                    continue; // each pair once
                }
            }
            let p = l.geom.point_at((k.my_begin + k.my_end) / 2.0);
            conflicts.push(ConflictPoint { pos: [p.x, p.y] });
        }
    }
    let rail_lines = sim.rail.lines.iter().map(|l| l.shape.iter().map(|p| [p.x, p.y]).collect()).collect();
    let rail_elevations = (0..sim.rail.lines.len()).map(|i| sim.rail.elevations.get(i).cloned().unwrap_or_default()).collect();
    let plan_crossings = net.plan_crossings().iter().map(|c| [c.pos.x, c.pos.y]).collect();
    let signs = sign_shapes(net);
    NetworkSnapshot {
        left_hand_traffic: net.left_hand_traffic,
        lanes,
        crossings,
        walkways,
        signal_heads: heads,
        stops,
        conflicts,
        rail_lines,
        rail_elevations,
        signs,
        plan_crossings,
    }
}

/// Stop, yield and speed limit signs, derived from node control, connector
/// signs and link speed limits.
fn sign_shapes(net: &Network) -> Vec<SignShape> {
    use crate::geom::Vec2;
    use crate::network::{modes, NodeControl, Sign};
    // Gap between a sign post and the edge of any vehicle lane.
    const CLEAR: f64 = 0.5;
    let mut out = Vec::new();
    // Point at distance `s` along the lane, `off` m outside its kerb-side edge.
    let kerb_point = |lane: usize, s: f64, off: f64| -> (Vec2, f64) {
        let l = &net.lanes[lane];
        let p = l.geom.point_at(s);
        let t = l.geom.tangent_at(s);
        let kerb = if net.left_hand_traffic { t.perp_left() } else { t.perp_left() * -1.0 };
        (p + kerb * (l.width / 2.0 + off), t.angle())
    };
    // A post must not stand on any vehicle lane (other links, ramps and
    // junction connectors included).
    let is_clear = |p: Vec2| net.lanes.iter().all(|l| l.geom.distance_to(p) >= l.width / 2.0 + CLEAR);
    // First clear point among the candidates (distance along, kerb offset).
    let place = |lane: usize, cands: &mut dyn Iterator<Item = (f64, f64)>| -> Option<(Vec2, f64)> {
        cands.map(|(s, off)| kerb_point(lane, s, off)).find(|&(p, _)| is_clear(p))
    };
    // Speed limits of the motor links into each node.
    let mut in_limits: Vec<Vec<f64>> = vec![Vec::new(); net.nodes.len()];
    for link in &net.links {
        if link.lanes.iter().any(|&l| net.lanes[l].modes & modes::MOTOR != 0) {
            in_limits[link.to].push(link.speed_limit);
        }
    }
    for link in &net.links {
        // The kerb lane of this link that carries motor traffic.
        let Some(&kerb_lane) = link.lanes.iter().find(|&&l| net.lanes[l].modes & modes::MOTOR != 0) else {
            continue;
        };
        let lane = &net.lanes[kerb_lane];
        let node = &net.nodes[link.to];
        // Strongest sign on any motor connector out of this link.
        let mut sign = Sign::None;
        for &l in &link.lanes {
            for &c in &net.lanes[l].next {
                let cl = &net.lanes[c];
                if !cl.is_connector() || cl.modes & modes::MOTOR == 0 {
                    continue;
                }
                sign = match (sign, cl.sign) {
                    (_, Sign::Stop) | (Sign::Stop, _) => Sign::Stop,
                    (_, Sign::Yield) | (Sign::Yield, _) => Sign::Yield,
                    _ => Sign::None,
                };
            }
        }
        let kind = match (node.control, sign) {
            (NodeControl::AllWayStop, _) => Some(SignShapeKind::AllWayStop),
            (NodeControl::Signal, _) => None,
            (_, Sign::Stop) => Some(SignShapeKind::Stop),
            (_, Sign::Yield) => Some(SignShapeKind::Yield),
            _ => None,
        };
        if let Some(kind) = kind {
            if !node.boundary {
                // At the stop line (the viewer pairs a sign with a lane end
                // within 2 m along the road), up to 3 m out from the kerb.
                let len = lane.length;
                let mut cands = [0.0, 1.0, 2.0].into_iter().flat_map(|b| [0.6, 1.2, 2.0, 3.0].map(|o| ((len - b).max(0.0), o)));
                if let Some((p, h)) = place(kerb_lane, &mut cands) {
                    let z = lane.z_at(lane.length);
                    out.push(SignShape { kind, pos: [p.x, p.y], heading: h, lane: kerb_lane, value: None, z });
                }
            }
        }
        // Speed limit sign (MUTCD R2-1) where the limit changes: on a link
        // that enters the area or that a road with another limit leads into.
        // (A sign on every block of a city grid with one limit hides the
        // map.) Only on links long enough to need one.
        let ins = &in_limits[link.from];
        let change = net.nodes[link.from].boundary || ins.is_empty() || ins.iter().any(|&v| (v - link.speed_limit).abs() > 0.01);
        if lane.length >= 40.0 && change {
            // Near the start; further along where a ramp or another lane is
            // in the way.
            let len = lane.length;
            let mut cands = (0..).map(|i| 10.0f64.min(len / 4.0) + 10.0 * i as f64).take_while(|&s| s <= len / 2.0).map(|s| (s, 0.6));
            if let Some((p, h)) = place(kerb_lane, &mut cands) {
                let z = lane.z_at(lane.geom.project(p).0);
                out.push(SignShape {
                    z,
                    kind: SignShapeKind::SpeedLimit,
                    pos: [p.x, p.y],
                    heading: h,
                    lane: kerb_lane,
                    value: Some(link.speed_limit),
                });
            }
        }
    }
    out
}

/// Point at `back` metres behind the front of vehicle `v`, on its path: the
/// current lane, then up to two previous lanes (tails), then straight back
/// along the tangent at the start of the oldest known lane.
fn point_behind_front(sim: &Simulation, v: &crate::vehicle::Vehicle, back: f64) -> crate::geom::Vec2 {
    let net = &sim.net;
    let lat = draw_lat(sim, v);
    let mut s = v.s - back;
    let mut lane = v.lane;
    for t in v.tail.iter().flatten() {
        if s >= 0.0 {
            break;
        }
        s += net.lanes[*t].length;
        lane = *t;
    }
    if s >= 0.0 {
        net.lane_pose(lane, s, lat).0
    } else {
        let (p0, h0) = net.lane_pose(lane, 0.0, lat);
        p0 + crate::geom::Vec2::new(h0.cos(), h0.sin()) * s
    }
}

/// Lateral offset to draw a vehicle at. A bus in a bay has left the travel
/// lane (it is not in the lane's occupancy index): draw it one lane width
/// further to the kerb side, so it does not seem to block the lane. (The walk
/// network does not yet narrow the sidewalk at a bay.)
pub fn draw_lat(sim: &Simulation, v: &crate::vehicle::Vehicle) -> f64 {
    if v.transit.as_ref().is_some_and(|t| t.in_bay) {
        let w = sim.net.lanes[v.lane].width;
        return v.lat - (w / 2.0 + v.driver.width / 2.0);
    }
    v.lat
}

/// Elevation (m) at `back` metres behind the front of vehicle `v` on its
/// path (current lane, then the tails; level beyond the oldest known lane).
fn z_behind_front(sim: &Simulation, v: &crate::vehicle::Vehicle, back: f64) -> f64 {
    let net = &sim.net;
    let mut s = v.s - back;
    let mut lane = v.lane;
    for t in v.tail.iter().flatten() {
        if s >= 0.0 {
            break;
        }
        s += net.lanes[*t].length;
        lane = *t;
    }
    net.lanes[lane].z_at(s.max(0.0))
}

/// Elevation (m) of a road vehicle: mean of its front and rear.
pub fn vehicle_z(sim: &Simulation, v: &crate::vehicle::Vehicle) -> f64 {
    0.5 * (sim.net.lanes[v.lane].z_at(v.s) + z_behind_front(sim, v, v.driver.length))
}

/// Centre and heading of a vehicle body. Front and rear are points on the
/// path one body length apart; the body lies along the chord between them
/// (centre at the chord midpoint, heading from rear to front). On a turn the
/// middle of a long vehicle so cuts the inside of the curve a little, as the
/// rear axle of a real one does, and the ends stay on the path: no outward
/// swing into the next lane. (The real rear end tracks further inside.)
pub fn vehicle_pose(sim: &Simulation, v: &crate::vehicle::Vehicle) -> (crate::geom::Vec2, f64) {
    let lat = draw_lat(sim, v);
    let (front, h_front) = sim.net.lane_pose(v.lane, v.s, lat);
    let rear = point_behind_front(sim, v, v.driver.length);
    let centre = (front + rear) * 0.5;
    let d = front - rear;
    let heading = if d.length() > 1e-6 { d.y.atan2(d.x) } else { h_front };
    (centre, heading)
}

/// Dynamic state of all agents.
pub fn frame_snapshot(sim: &Simulation) -> FrameSnapshot {
    let mut agents = Vec::new();
    for v in &sim.vehicles {
        if !v.alive {
            continue;
        }
        let (p, heading) = vehicle_pose(sim, v);
        let kind = match v.class {
            VehicleClass::Car => AgentKind::Car,
            VehicleClass::Truck => AgentKind::Truck,
            VehicleClass::Bus => AgentKind::Bus,
            VehicleClass::Tram => AgentKind::Tram,
            VehicleClass::Bicycle => AgentKind::Bicycle,
            VehicleClass::EScooter => AgentKind::EScooter,
        };
        let mut flags = 0;
        if v.a < -0.5 {
            flags |= FLAG_BRAKING;
        }
        if v.wait_time > 0.0 {
            flags |= FLAG_WAITING;
        }
        if v.lc_from.is_some() {
            flags |= FLAG_LANE_CHANGE;
        }
        if sim.net.lanes[v.lane].is_connector() {
            flags |= FLAG_IN_JUNCTION;
        }
        let z = sim.net.has_levels.then(|| vehicle_z(sim, v));
        // Underground: below the street level by a full level. A tunnel link
        // without an elevation profile counts as underground all along. (A
        // vehicle on a tunnel approach still at street level is not: viewers
        // check overlaps only between agents with the same flag.)
        let lane = &sim.net.lanes[v.lane];
        let flat_tunnel = lane.z.is_empty() && lane.link.is_some_and(|l| sim.net.links[l].structure == Structure::Tunnel);
        if flat_tunnel || z.is_some_and(|z| z <= -crate::network::LEVEL_SEPARATION) {
            flags |= FLAG_UNDERGROUND;
        }
        let (mut load, mut cap) = (None, None);
        if let Some(t) = &v.transit {
            load = Some(t.load);
            cap = Some(t.capacity);
            if let Some(d) = &t.dwell {
                flags |= FLAG_DWELLING;
                if matches!(d.phase, crate::vehicle::DwellPhase::Exchange) {
                    flags |= FLAG_DOORS_OPEN;
                }
            }
        }
        agents.push(AgentSnapshot {
            id: v.agent_key,
            kind,
            x: p.x,
            y: p.y,
            heading,
            length: v.driver.length,
            width: v.driver.width,
            speed: v.v,
            accel: v.a,
            lane: Some(v.lane),
            s: v.s,
            lateral: draw_lat(sim, v),
            flags,
            load,
            capacity: cap,
            z,
        });
    }
    for p in &sim.peds {
        if !p.alive {
            continue;
        }
        let z = sim.net.has_levels.then(|| sim.ped_z(p.id));
        let heading = if p.vel.length() > 0.05 { p.vel.angle() } else { 0.0 };
        let mut flags = 0;
        if matches!(p.state, PedState::Waiting { .. }) {
            flags |= FLAG_WAITING;
        }
        agents.push(AgentSnapshot {
            id: (1u64 << 40) + p.key,
            kind: AgentKind::Pedestrian,
            x: p.pos.x,
            y: p.pos.y,
            heading,
            length: 2.0 * p.radius,
            width: 2.0 * p.radius,
            speed: p.vel.length(),
            accel: 0.0,
            lane: None,
            s: 0.0,
            lateral: 0.0,
            flags,
            load: None,
            capacity: None,
            z,
        });
    }
    for t in &sim.rail.trains {
        let line = &sim.rail.lines[t.line];
        let (x, y, heading, z) = if line.shape.len() >= 2 {
            let poly = crate::geom::Polyline::new(line.shape.clone());
            let s = (t.pos - t.length / 2.0).rem_euclid(line.length) / line.length * poly.length();
            let q = poly.point_at(s);
            (q.x, q.y, poly.tangent_at(s).angle(), sim.rail.line_z_at(t.line, s))
        } else {
            (0.0, 0.0, 0.0, None)
        };
        // A line without elevation is a subway line.
        let mut flags = if z.is_none_or(|z| z <= -crate::network::LEVEL_SEPARATION) { FLAG_UNDERGROUND } else { 0 };
        if matches!(t.state, crate::rail::TrainState::Dwelling { .. }) {
            flags |= FLAG_DWELLING | FLAG_DOORS_OPEN;
        }
        agents.push(AgentSnapshot {
            id: (2u64 << 40) + t.id as u64,
            kind: AgentKind::Train,
            x,
            y,
            heading,
            length: t.length,
            width: 3.0,
            speed: t.v,
            accel: t.a,
            lane: None,
            s: t.pos,
            lateral: 0.0,
            flags,
            load: Some(t.load),
            capacity: Some(t.capacity),
            z,
        });
    }
    FrameSnapshot { time: sim.time, agents, signals: sim.signals.aspects.clone() }
}
