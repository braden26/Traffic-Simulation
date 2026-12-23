//! Bridge from the simulation to `traffic-view-api`, the renderer-neutral
//! view data that the debug viewer (`viewer/`) and a game engine read.
//!
//! Read only: nothing here changes the simulation. It maps the types in
//! [`crate::snapshot`] to the view types, so `snapshot` stays the single
//! place that reads simulation internals.

use crate::network::{modes, CrossingControl as CoreCrossing, Structure, Turn};
use crate::signals::Aspect;
use crate::sim::Simulation;
use crate::snapshot::{self, AgentKind as CoreKind, SignShapeKind};
use traffic_view_api as v;

/// Id ranges, so that lanes, crossings, walkways and rail lines of the core
/// (each numbered from 0) get distinct [`v::LaneView`] ids.
pub const CROSSING_ID_BASE: u32 = 1_000_000;
pub const WALKWAY_ID_BASE: u32 = 2_000_000;
pub const RAIL_ID_BASE: u32 = 3_000_000;
/// Stop ids of rail and subway stations.
pub const SUBWAY_STOP_ID_BASE: u32 = 4_000_000;
/// Elevation given to core rail (subway) lines and trains, metres.
pub const SUBWAY_DEPTH: f64 = -12.0;

/// A core elevation list as a view elevation: None when empty, all zero,
/// or not one value per point.
fn elevation(z: &[f64], points: usize) -> Option<Vec<f64>> {
    (z.len() == points && z.iter().any(|z| *z != 0.0)).then(|| z.to_vec())
}

fn nonzero(z: f64) -> Option<f64> {
    (z != 0.0).then_some(z)
}

fn lane_kind(m: u8) -> v::LaneKind {
    if m == modes::TRAM {
        v::LaneKind::Tram
    } else if m & modes::MOTOR == 0 && m & modes::MICRO != 0 {
        v::LaneKind::Bike
    } else if m & modes::MOTOR == modes::BUS {
        v::LaneKind::Bus
    } else {
        v::LaneKind::Road
    }
}

fn signal_target(m: u8) -> v::SignalTarget {
    match lane_kind(m) {
        v::LaneKind::Tram => v::SignalTarget::Tram,
        v::LaneKind::Bike => v::SignalTarget::Bike,
        _ => v::SignalTarget::Vehicle,
    }
}

fn vehicle_state(a: Aspect) -> v::SignalState {
    match a {
        Aspect::Red => v::SignalState::Red,
        Aspect::RedAmber => v::SignalState::RedAmber,
        Aspect::Amber => v::SignalState::Amber,
        Aspect::Green => v::SignalState::Green,
    }
}

/// Core turns are relative to the kerb side; the view uses left and right.
fn turn_kind(t: Turn, left_hand_traffic: bool) -> v::TurnKind {
    match (t, left_hand_traffic) {
        (Turn::Straight, _) => v::TurnKind::Straight,
        (Turn::UTurn, _) => v::TurnKind::UTurn,
        (Turn::Near, false) | (Turn::Far, true) => v::TurnKind::Right,
        (Turn::Near, true) | (Turn::Far, false) => v::TurnKind::Left,
    }
}

/// Pedestrian aspect shown for a crossing whose signal group has aspect `a`.
fn ped_state(a: Aspect) -> v::SignalState {
    match a {
        Aspect::Green => v::SignalState::Walk,
        Aspect::Amber => v::SignalState::Flashing,
        Aspect::Red | Aspect::RedAmber => v::SignalState::DontWalk,
    }
}

/// Builds view data from a simulation. Signal ids are assigned once, in
/// [`ViewBridge::new`], so keep one bridge per simulation.
pub struct ViewBridge {
    network: v::NetworkView,
    /// For each `network.signals[i]`: (signal group, is pedestrian head).
    signal_groups: Vec<(usize, bool)>,
}

/// Road area in a junction where the line of a turn lane goes on straight: no
/// connector is there, but the ground is road. One four-sided area for each
/// straight connector of the lane beside the turn lane.
fn areas_beside_turn_lanes(net: &crate::network::Network) -> Vec<v::JunctionView> {
    let mut areas = Vec::new();
    for bay in net.lanes.iter().filter(|l| !l.is_full()) {
        let Some(link) = bay.link else { continue };
        let beside = net.links[link].lanes.iter().map(|&q| &net.lanes[q]).filter(|l| l.is_full() && l.index.abs_diff(bay.index) == 1);
        for lane in beside {
            for c in net.lanes.iter().filter(|c| c.is_connector() && c.turn == crate::network::Turn::Straight) {
                let side = match (c.from_lane == Some(lane.id), c.to_lane == Some(lane.id)) {
                    (true, _) => bay.geom.last() - lane.geom.last(),
                    (_, true) => bay.geom.first() - lane.geom.first(),
                    _ => continue,
                };
                let half = side.normalized() * (bay.width / 2.0);
                let (p, q) = (c.geom.first() + side, c.geom.last() + side);
                let polygon = [p - half, p + half, q + half, q - half].map(|p| [p.x, p.y]).to_vec();
                areas.push(v::JunctionView { id: areas.len() as u32, polygon });
            }
        }
    }
    areas
}

/// Space (m) without parked vehicles at a corner, before a turn bay, and
/// upstream and downstream of a bus stop.
const PARKING_CORNER: f64 = 6.0;
const PARKING_BAY: f64 = 4.0;
const PARKING_STOP: (f64, f64) = (24.0, 6.0);

/// Where vehicles stand parked on lane `l`: the part that traffic cannot use
/// (a parking lane, or the road before a turn bay).
fn parked_ranges(sim: &Simulation, l: usize) -> Vec<[f64; 2]> {
    let lane = &sim.net.lanes[l];
    let Some(link) = lane.link.filter(|_| !lane.is_full()) else { return Vec::new() };
    let end = if lane.opens < lane.length { lane.opens - PARKING_BAY } else { lane.length - PARKING_CORNER };
    let mut free = vec![[PARKING_CORNER, end]];
    if lane.index == 0 {
        for s in sim.stops.iter().filter(|s| sim.net.lanes[s.lane].link == Some(link)) {
            let (a, b) = (s.pos - PARKING_STOP.0, s.pos + PARKING_STOP.1);
            free = free.iter().flat_map(|&[p, q]| [[p, q.min(a)], [p.max(b), q]]).collect();
        }
    }
    free.retain(|r| r[1] - r[0] > 6.0);
    free
}

fn scenery(s: &crate::scenery::Scenery, net: &mut v::NetworkView) {
    use crate::scenery::{BuildingKind as B, GroundKind as G};
    // Centimetres are enough, and keep the text short.
    let outline = |p: &[crate::geom::Vec2]| -> Vec<v::Point> {
        p.iter().map(|p| [(p.x * 100.0).round() / 100.0, (p.y * 100.0).round() / 100.0]).collect()
    };
    let ground = |g: &crate::scenery::Ground| v::GroundView {
        kind: match g.kind {
            G::Paved => v::GroundKind::Paved,
            G::Park => v::GroundKind::Park,
            G::Water => v::GroundKind::Water,
        },
        polygon: outline(&g.polygon),
    };
    net.grounds = s.grounds.iter().map(ground).collect();
    let building = |(i, b): (usize, &crate::scenery::Building)| v::BuildingView {
        id: i as u32,
        kind: match b.kind {
            B::Shop => v::BuildingKind::Shop,
            B::Apartment => v::BuildingKind::Apartment,
            B::Office => v::BuildingKind::Office,
            B::Civic => v::BuildingKind::Civic,
        },
        footprint: outline(&b.footprint),
        height: b.height.round(),
        roof: Some(v::RoofKind::Flat),
        name: None,
    };
    net.buildings = s.buildings.iter().enumerate().map(building).collect();
    net.taxi_share = (s.taxi_share > 0.0).then_some(s.taxi_share);
}

impl ViewBridge {
    pub fn new(sim: &Simulation) -> Self {
        let ns = snapshot::network_snapshot(sim);
        let mut net = v::NetworkView { left_hand_traffic: ns.left_hand_traffic, ..Default::default() };
        for l in &ns.lanes {
            net.lanes.push(v::LaneView {
                id: l.id as u32,
                kind: lane_kind(l.modes),
                width: l.width,
                points: l.points.clone(),
                crossing: None,
                connector: l.connector,
                speed_limit: Some(l.speed_limit),
                turn: l.turn.map(|t| turn_kind(t, ns.left_hand_traffic)),
                elevation: elevation(&l.elevation, l.points.len()),
                structure: match l.structure {
                    Structure::AtGrade => None,
                    Structure::Bridge => Some(v::StructureKind::Bridge),
                    Structure::Tunnel => Some(v::StructureKind::Tunnel),
                },
                parking: parked_ranges(sim, l.id),
            });
        }
        let mut signal_groups = Vec::new();
        for c in &ns.crossings {
            net.lanes.push(v::LaneView {
                id: CROSSING_ID_BASE + c.id as u32,
                kind: v::LaneKind::Crosswalk,
                width: c.width,
                points: c.points.clone(),
                crossing: Some(match c.control {
                    CoreCrossing::Zebra => v::CrossingControl::Zebra,
                    CoreCrossing::Signal => v::CrossingControl::Signalised,
                    CoreCrossing::Uncontrolled => v::CrossingControl::Uncontrolled,
                }),
                connector: false,
                speed_limit: None,
                turn: None,
                elevation: elevation(&c.elevation, c.points.len()),
                structure: None,
                parking: Vec::new(),
            });
            // One pedestrian head at each end of a signalised crossing.
            if let (Some(g), Some(first), Some(last)) = (c.signal_group, c.points.first(), c.points.last()) {
                let h = (last[1] - first[1]).atan2(last[0] - first[0]);
                let (z0, z1) = (c.elevation.first().copied(), c.elevation.last().copied());
                for (p, heading, z) in [(*first, h, z0), (*last, h + std::f64::consts::PI, z1)] {
                    net.signals.push(v::SignalView {
                        id: net.signals.len() as u32,
                        position: p,
                        heading,
                        controls: v::SignalTarget::Pedestrian,
                        z: z.filter(|z| *z != 0.0),
                    });
                    signal_groups.push((g, true));
                }
            }
        }
        for w in &ns.walkways {
            net.lanes.push(v::LaneView {
                id: WALKWAY_ID_BASE + w.id as u32,
                kind: v::LaneKind::Sidewalk,
                width: w.width,
                points: w.points.clone(),
                crossing: None,
                connector: false,
                speed_limit: None,
                turn: None,
                elevation: elevation(&w.elevation, w.points.len()),
                structure: None,
                parking: Vec::new(),
            });
        }
        net.junctions = areas_beside_turn_lanes(&sim.net);
        for (i, r) in ns.rail_lines.iter().enumerate() {
            if r.len() >= 2 {
                net.lanes.push(v::LaneView {
                    id: RAIL_ID_BASE + i as u32,
                    kind: v::LaneKind::Rail,
                    width: 3.0,
                    points: r.clone(),
                    crossing: None,
                    connector: false,
                    speed_limit: None,
                    turn: None,
                    // A line without elevation is a subway line (its trains
                    // carry the UNDERGROUND flag); 12 m is a typical
                    // cut-and-cover depth.
                    elevation: ns
                        .rail_elevations
                        .get(i)
                        .filter(|z| z.len() == r.len())
                        .cloned()
                        .or_else(|| Some(vec![SUBWAY_DEPTH; r.len()])),
                    structure: None,
                    parking: Vec::new(),
                });
            }
        }
        for h in &ns.signal_heads {
            let m = h.controls.first().map(|&c| ns.lanes[c].modes).unwrap_or(modes::MOTOR);
            net.signals.push(v::SignalView {
                id: net.signals.len() as u32,
                position: h.pos,
                heading: h.heading,
                controls: signal_target(m),
                z: nonzero(h.z),
            });
            signal_groups.push((h.group, false));
        }
        for s in &ns.stops {
            let kind = if ns.lanes[s.lane].modes == modes::TRAM { v::StopKind::Tram } else { v::StopKind::Bus };
            net.stops.push(v::StopView { id: s.id as u32, kind, position: s.pos, name: Some(s.name.clone()), z: nonzero(s.z) });
        }
        // Rail stations: the platform centre on the line's drawn loop. On a
        // line without elevation (or below ground) they are subway stations;
        // at ground level or above, rail stations (the viewer draws a
        // platform). A loop passes each station twice
        // (outbound and return), so stations closer than 30 m with the same
        // name are one station.
        for (li, line) in sim.rail.lines.iter().enumerate() {
            if line.shape.len() < 2 || line.length <= 0.0 {
                continue;
            }
            let shape = crate::geom::Polyline::new(line.shape.clone());
            // `pos` is where the train front stops; the platform centre is
            // half a train behind it.
            let train_len = sim.rail.trains.iter().find(|t| t.line == li).map_or(0.0, |t| t.length);
            for st in &line.stations {
                let s = (st.pos - train_len / 2.0).rem_euclid(line.length);
                let sd = s / line.length * shape.length();
                let p = shape.point_at(sd);
                let z = sim.rail.line_z_at(li, sd);
                let kind = if z.is_some_and(|z| z > -crate::network::LEVEL_SEPARATION) { v::StopKind::Rail } else { v::StopKind::Subway };
                let dup = net.stops.iter().any(|q| {
                    q.kind == kind && q.name.as_deref() == Some(&st.name) && (q.position[0] - p.x).hypot(q.position[1] - p.y) < 30.0
                });
                if !dup {
                    net.stops.push(v::StopView {
                        id: SUBWAY_STOP_ID_BASE + net.stops.len() as u32,
                        kind,
                        position: [p.x, p.y],
                        name: Some(st.name.clone()),
                        z: z.and_then(nonzero),
                    });
                }
            }
        }
        for (i, sg) in ns.signs.iter().enumerate() {
            net.signs.push(v::SignView {
                id: i as u32,
                kind: match sg.kind {
                    SignShapeKind::Stop => v::SignKind::Stop,
                    SignShapeKind::AllWayStop => v::SignKind::AllWayStop,
                    SignShapeKind::Yield => v::SignKind::Yield,
                    SignShapeKind::SpeedLimit => v::SignKind::SpeedLimit,
                },
                position: sg.pos,
                heading: sg.heading,
                lane: Some(sg.lane as u32),
                value: sg.value,
                z: nonzero(sg.z),
            });
        }
        scenery(&sim.net.scenery, &mut net);
        net.plan_crossings = ns.plan_crossings.clone();
        for (i, c) in ns.conflicts.iter().enumerate() {
            net.conflicts.push(v::ConflictView { id: i as u32, position: c.pos });
        }
        Self { network: net, signal_groups }
    }

    pub fn network(&self) -> &v::NetworkView {
        &self.network
    }

    /// Fill `out` with the current state of `sim`.
    pub fn fill_frame(&self, sim: &Simulation, out: &mut v::FrameView) {
        let fs = snapshot::frame_snapshot(sim);
        // Core `lateral` follows Network::lane_pose (left offset =
        // -kerb_sign * lateral); the view offset is positive to the left.
        let to_left = -sim.net.kerb_sign();
        out.t = fs.time;
        out.agents.clear();
        out.agents.extend(fs.agents.iter().map(|a| {
            let lane = a.lane.map(|l| l as u32);
            v::AgentView {
                id: a.id,
                kind: match a.kind {
                    CoreKind::Car => v::AgentKind::Car,
                    CoreKind::Truck => v::AgentKind::Truck,
                    CoreKind::Bus => v::AgentKind::Bus,
                    CoreKind::Tram => v::AgentKind::Tram,
                    CoreKind::Bicycle => v::AgentKind::Bike,
                    CoreKind::EScooter => v::AgentKind::EScooter,
                    CoreKind::Pedestrian => v::AgentKind::Pedestrian,
                    CoreKind::Train => v::AgentKind::Train,
                },
                x: a.x,
                y: a.y,
                heading: a.heading,
                length: a.length,
                width: a.width,
                speed: a.speed,
                // Snapshot flag bits are the same as `traffic_view_api::flags`.
                flags: a.flags,
                lane,
                s: lane.map(|_| a.s),
                offset: lane.map(|_| a.lateral * to_left),
                load: a.load,
                capacity: a.capacity,
                accel: Some(a.accel),
                // Core height when the network has levels (or the train's line
                // has an elevation); else subway trains at SUBWAY_DEPTH.
                z: a.z.or((a.flags & snapshot::FLAG_UNDERGROUND != 0).then_some(SUBWAY_DEPTH)),
            }
        }));
        out.signals.clear();
        for (i, &(g, ped)) in self.signal_groups.iter().enumerate() {
            if let Some(&a) = fs.signals.get(g) {
                out.signals.push(v::SignalStateView { id: i as u32, state: if ped { ped_state(a) } else { vehicle_state(a) } });
            }
        }
    }

    pub fn frame(&self, sim: &Simulation) -> v::FrameView {
        let mut f = v::FrameView::default();
        self.fill_frame(sim, &mut f);
        f
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::snapshot;

    #[test]
    fn flag_bits_match_view_api() {
        assert_eq!(snapshot::FLAG_BRAKING, v::flags::BRAKING);
        assert_eq!(snapshot::FLAG_WAITING, v::flags::WAITING);
        assert_eq!(snapshot::FLAG_LANE_CHANGE, v::flags::LANE_CHANGE);
        assert_eq!(snapshot::FLAG_DOORS_OPEN, v::flags::DOORS_OPEN);
        assert_eq!(snapshot::FLAG_IN_JUNCTION, v::flags::IN_JUNCTION);
        assert_eq!(snapshot::FLAG_UNDERGROUND, v::flags::UNDERGROUND);
        assert_eq!(snapshot::FLAG_DWELLING, v::flags::DWELLING);
    }

    fn seg_dist(p: [f64; 2], pts: &[[f64; 2]]) -> f64 {
        let mut best = f64::INFINITY;
        for w in pts.windows(2) {
            let (a, b) = (w[0], w[1]);
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let l2 = (dx * dx + dy * dy).max(1e-12);
            let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2).clamp(0.0, 1.0);
            best = best.min((p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t));
        }
        best
    }

    #[test]
    fn demo_city_subway_stations_lie_on_the_rail_lines() {
        let city = crate::scenarios::demo_city(crate::Params::default(), 1, 10.0);
        let b = ViewBridge::new(&city.sim);
        let net = b.network();
        let rails: Vec<_> = net.lanes.iter().filter(|l| l.kind == v::LaneKind::Rail).collect();
        assert!(!rails.is_empty());
        for r in &rails {
            assert_eq!(r.elevation.as_deref(), Some(&vec![SUBWAY_DEPTH; r.points.len()][..]));
        }
        let subway: Vec<_> = net.stops.iter().filter(|s| s.kind == v::StopKind::Subway).collect();
        assert!(!subway.is_empty(), "demo city has subway stations");
        for s in &subway {
            let d = rails.iter().map(|r| seg_dist(s.position, &r.points)).fold(f64::INFINITY, f64::min);
            assert!(d < 1e-6, "station {:?} is {d} m from the line", s.name);
        }
        // One stop per station name and place (the loop passes each twice).
        let mut names: Vec<_> = subway.iter().map(|s| s.name.clone().unwrap()).collect();
        names.sort();
        names.dedup();
        assert_eq!(names.len(), subway.len());
        // Ids do not clash with bus and tram stops.
        let mut ids: Vec<_> = net.stops.iter().map(|s| s.id).collect();
        ids.sort();
        ids.dedup();
        assert_eq!(ids.len(), net.stops.len());
    }

    #[test]
    fn demo_city_signs_are_off_the_carriageway_and_turns_match_geometry() {
        for lht in [false, true] {
            let mut p = crate::Params::default();
            p.sim.left_hand_traffic = lht;
            let city = crate::scenarios::demo_city(p, 1, 10.0);
            let b = ViewBridge::new(&city.sim);
            let net = b.network();
            let count = |k: v::SignKind| net.signs.iter().filter(|s| s.kind == k).count();
            assert!(count(v::SignKind::AllWayStop) > 0, "demo city has all-way stops");
            assert!(count(v::SignKind::SpeedLimit) > 0);
            for s in &net.signs {
                // No sign post may stand on a vehicle lane.
                for l in net
                    .lanes
                    .iter()
                    .filter(|l| matches!(l.kind, v::LaneKind::Road | v::LaneKind::Bus | v::LaneKind::Bike | v::LaneKind::Tram))
                {
                    let d = seg_dist(s.position, &l.points);
                    assert!(d > l.width / 2.0 + 0.3, "lht {lht}: sign {} ({:?}) is {d:.2} m from lane {} centre", s.id, s.kind, l.id);
                }
                if s.kind == v::SignKind::SpeedLimit {
                    assert!(s.value.unwrap() > 0.0);
                }
            }
            // Turn direction from geometry: sign of the cross product of the
            // start and end directions (positive = left).
            let mut checked = 0;
            for l in net.lanes.iter().filter(|l| l.connector) {
                let t = l.turn.expect("connectors have a turn");
                let n = l.points.len();
                if n < 3 {
                    continue;
                }
                let d0 = [l.points[1][0] - l.points[0][0], l.points[1][1] - l.points[0][1]];
                let d1 = [l.points[n - 1][0] - l.points[n - 2][0], l.points[n - 1][1] - l.points[n - 2][1]];
                let cross = d0[0] * d1[1] - d0[1] * d1[0];
                let dot = d0[0] * d1[0] + d0[1] * d1[1];
                let sin = cross / (d0[0].hypot(d0[1]) * d1[0].hypot(d1[1]));
                if dot > 0.0 && sin.abs() < 0.3 {
                    continue; // nearly straight
                }
                match t {
                    v::TurnKind::Left => assert!(sin > 0.3, "lht {lht}: lane {} marked left, sin {sin:.2}", l.id),
                    v::TurnKind::Right => assert!(sin < -0.3, "lht {lht}: lane {} marked right, sin {sin:.2}", l.id),
                    _ => {}
                }
                checked += 1;
            }
            assert!(checked > 10, "checked {checked} turning connectors");
        }
    }

    #[test]
    fn lateral_offset_is_positive_to_the_left_in_both_traffic_rules() {
        use crate::geom::Vec2;
        use crate::network::{LaneSpec, LinkSpec, NetworkBuilder, NodeControl};
        for lht in [false, true] {
            let mut p = crate::Params::default();
            p.sim.left_hand_traffic = lht;
            let mut b = NetworkBuilder::new();
            let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
            let c = b.add_node(Vec2::new(100.0, 0.0), NodeControl::Priority);
            let link = b.add_link(LinkSpec::new(a, c, vec![LaneSpec::road()]));
            let net = b.build(&p).expect("road builds");
            let lane = net.links[link].lanes[0];
            let mut sim = Simulation::new(net, p, 1);
            let id = sim.spawn_vehicle_at(crate::vehicle::VehicleClass::Bicycle, vec![link], lane, 20.0, 0.0);
            sim.vehicles[id].lat = -0.5; // towards the kerb
            let bridge = ViewBridge::new(&sim);
            let mut fv = v::FrameView::default();
            bridge.fill_frame(&sim, &mut fv);
            let ag = &fv.agents[0];
            let off = ag.offset.expect("bicycle has a lane offset");
            // The lane runs east, so "left" is +y: the drawn position and
            // the offset must agree, and the kerb is on the right (RHT) or
            // the left (LHT).
            let centre_y = sim.net.lanes[lane].geom.point_at(20.0).y;
            assert!((ag.y - centre_y - off).abs() < 0.05, "lht {lht}: y {} centre {centre_y} offset {off}", ag.y);
            assert_eq!(off > 0.0, lht, "lht {lht}: offset {off}");
        }
    }
}
