//! Ready-made test networks. Used by the tests, the validation harness and
//! as examples of the building API.

use crate::geom::Vec2;
use crate::network::{CrossingControl, LaneSpec, LinkId, LinkSpec, NetworkBuilder, NodeControl, NodeId, Sign, Structure};
use crate::params::Params;
use crate::signals::{auto_plan, ControlMode};
use crate::sim::Simulation;

/// A grid city: `nx` x `ny` junctions spaced `block` m apart, two-way roads,
/// sidewalks, crossings at every junction, and boundary stubs on all sides.
pub struct Grid {
    pub sim: Simulation,
    pub nodes: Vec<Vec<NodeId>>,
    /// Links that enter the grid from a boundary stub.
    pub entries: Vec<LinkId>,
    /// Links that leave the grid to a boundary stub.
    pub exits: Vec<LinkId>,
    /// Walk nodes at the network edge (for pedestrian demand).
    pub walk_nodes: Vec<usize>,
}

pub fn grid(
    nx: usize,
    ny: usize,
    block: f64,
    control: NodeControl,
    lanes: Vec<LaneSpec>,
    signal_mode: ControlMode,
    params: Params,
    seed: u64,
) -> Grid {
    let mut b = NetworkBuilder::new();
    let mut nodes = vec![vec![0; ny]; nx];
    for (i, col) in nodes.iter_mut().enumerate() {
        for (j, n) in col.iter_mut().enumerate() {
            *n = b.add_node(Vec2::new(i as f64 * block, j as f64 * block), control);
        }
    }
    let sw = 2.5;
    for i in 0..nx {
        for j in 0..ny {
            if i + 1 < nx {
                b.add_road(nodes[i][j], nodes[i + 1][j], lanes.clone(), 0, sw);
            }
            if j + 1 < ny {
                b.add_road(nodes[i][j], nodes[i][j + 1], lanes.clone(), 0, sw);
            }
        }
    }
    // Boundary stubs.
    let stub = block * 0.75;
    let mut stub_pairs = Vec::new();
    let mut add_stub = |b: &mut NetworkBuilder, n: NodeId, dir: Vec2, pos: Vec2| {
        let e = b.add_node(pos + dir * stub, NodeControl::Priority);
        let (into, out) = b.add_road(e, n, lanes.clone(), 0, sw);
        stub_pairs.push((into, out));
    };
    for i in 0..nx {
        let p0 = Vec2::new(i as f64 * block, 0.0);
        add_stub(&mut b, nodes[i][0], Vec2::new(0.0, -1.0), p0);
        let p1 = Vec2::new(i as f64 * block, (ny - 1) as f64 * block);
        add_stub(&mut b, nodes[i][ny - 1], Vec2::new(0.0, 1.0), p1);
    }
    for j in 0..ny {
        let p0 = Vec2::new(0.0, j as f64 * block);
        add_stub(&mut b, nodes[0][j], Vec2::new(-1.0, 0.0), p0);
        let p1 = Vec2::new((nx - 1) as f64 * block, j as f64 * block);
        add_stub(&mut b, nodes[nx - 1][j], Vec2::new(1.0, 0.0), p1);
    }
    let crossing = if control == NodeControl::Signal { CrossingControl::Signal } else { CrossingControl::Zebra };
    for col in &nodes {
        for &n in col {
            b.add_crossings(n, crossing);
        }
    }
    let mut net = b.build(&params).expect("grid builds");
    let mut controllers = Vec::new();
    if control == NodeControl::Signal {
        for col in &nodes {
            for &n in col {
                controllers.push(auto_plan(&mut net, n, signal_mode, &params));
            }
        }
    }
    let walk_nodes: Vec<usize> = net.walk_nodes.iter().filter(|w| w.edges.len() == 1).map(|w| w.id).collect();
    let mut sim = Simulation::new(net, params, seed);
    for c in controllers {
        sim.add_controller(c);
    }
    let entries = stub_pairs.iter().map(|p| p.0).collect();
    let exits = stub_pairs.iter().map(|p| p.1).collect();
    Grid { sim, nodes, entries, exits, walk_nodes }
}

/// One signalised approach: boundary -> signal node -> boundary, straight
/// through. Returns (sim, approach link, exit link).
pub fn signal_approach(length: f64, lanes: usize, green: f64, red: f64, params: Params, seed: u64) -> (Simulation, LinkId, LinkId) {
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let s = b.add_node(Vec2::new(length, 0.0), NodeControl::Signal);
    let e = b.add_node(Vec2::new(length + 300.0, 0.0), NodeControl::Priority);
    let spec = vec![LaneSpec::motor(); lanes];
    let l1 = b.add_link(LinkSpec::new(a, s, spec.clone()));
    let l2 = b.add_link(LinkSpec::new(s, e, spec));
    let mut net = b.build(&params).expect("approach builds");
    let conns = net.nodes[s].connectors.clone();
    let g = net.add_signal_group(s, conns, vec![]);
    let dummy = net.add_signal_group(s, vec![], vec![]);
    let c = crate::signals::Controller {
        node: s,
        phases: vec![
            crate::signals::Phase { groups: vec![g], green, min_green: green, max_green: green },
            crate::signals::Phase { groups: vec![dummy], green: red, min_green: red, max_green: red },
        ],
        mode: ControlMode::FixedTime,
        yellow: 0.0,
        all_red: 0.0,
        red_amber: 0.0,
        ped_clearance: vec![],
        tsp_extension: 0.0,
        current: 1,
        next: 0,
        stage: crate::signals::Stage::Green,
        stage_time: 0.0,
        green_time: 0.0,
        since_detection: 0.0,
        since_decision: 0.0,
    };
    let mut sim = Simulation::new(net, params, seed);
    sim.add_controller(c);
    (sim, l1, l2)
}

/// A single-lane ring road (two half circles) of circumference `length`.
/// Returns (sim, [link0, link1]).
pub fn ring(length: f64, params: Params, seed: u64) -> (Simulation, [LinkId; 2]) {
    let r = length / (2.0 * std::f64::consts::PI);
    let mut b = NetworkBuilder::new();
    let n0 = b.add_node(Vec2::new(r, 0.0), NodeControl::Priority);
    let n1 = b.add_node(Vec2::new(-r, 0.0), NodeControl::Priority);
    let arc = |a0: f64, a1: f64| -> Vec<Vec2> {
        (1..48)
            .map(|k| {
                let t = a0 + (a1 - a0) * k as f64 / 48.0;
                Vec2::new(r * t.cos(), r * t.sin())
            })
            .collect()
    };
    let mut s0 = LinkSpec::new(n0, n1, vec![LaneSpec::motor().with_speed(120.0 / 3.6)]);
    s0.shape = arc(0.0, std::f64::consts::PI);
    let mut s1 = LinkSpec::new(n1, n0, vec![LaneSpec::motor().with_speed(120.0 / 3.6)]);
    s1.shape = arc(std::f64::consts::PI, 2.0 * std::f64::consts::PI);
    let l0 = b.add_link(s0);
    let l1 = b.add_link(s1);
    let net = b.build(&params).expect("ring builds");
    (Simulation::new(net, params, seed), [l0, l1])
}

/// A priority T-junction: a two-way major road (west-east) and a minor road
/// from the south with a stop or yield sign. Returns (sim, major west entry,
/// major east exit, major east entry, major west exit, minor entry, minor exit).
pub struct TJunction {
    pub sim: Simulation,
    pub west_in: LinkId,
    pub west_out: LinkId,
    pub east_in: LinkId,
    pub east_out: LinkId,
    pub south_in: LinkId,
    pub south_out: LinkId,
}

pub fn t_junction(sign: Sign, params: Params, seed: u64) -> TJunction {
    let mut b = NetworkBuilder::new();
    let c = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let w = b.add_node(Vec2::new(-300.0, 0.0), NodeControl::Priority);
    let e = b.add_node(Vec2::new(300.0, 0.0), NodeControl::Priority);
    let s = b.add_node(Vec2::new(0.0, -300.0), NodeControl::Priority);
    let (west_in, west_out) = b.add_road(w, c, vec![LaneSpec::motor()], 1, 0.0);
    let (east_out, east_in) = b.add_road(c, e, vec![LaneSpec::motor()], 1, 0.0);
    let (south_in, south_out) = b.add_road(s, c, vec![LaneSpec::motor()], 0, 0.0);
    b.link_spec_mut(south_in).sign = sign;
    let net = b.build(&params).expect("T builds");
    TJunction { sim: Simulation::new(net, params, seed), west_in, west_out, east_in, east_out, south_in, south_out }
}

/// A small mixed city for demonstrations, with every mode of the core.
///
/// - A signalised arterial (west-east, two lanes each way, cars, trucks off)
///   with a bus line and kerb stops (no bays: the walk network does not yet
///   narrow the sidewalk at a bay).
/// - A residential street to the north with all-way stops and zebra crossings.
/// - A north-south tram street in the middle (segregated track beside a
///   general lane) with a tram line and stops.
/// - A subway loop under the arterial (moving block, two stations).
/// - Cars, bicycles, e-scooters and pedestrians on every street.
///
/// The demand has no trucks. A truck that the player adds
/// (`Simulation::place_new`) is a delivery truck of 6.5-10 m, as in Midtown:
/// a longer one has no room between the entries of the small roundabout, so
/// it waits there for good (the "do not block the box" rule).
pub struct DemoCity {
    pub sim: Simulation,
    pub entries: Vec<LinkId>,
    pub exits: Vec<LinkId>,
    pub walk_nodes: Vec<usize>,
    /// Transit dispatch schedule: (line, headway s, next dispatch time s).
    pub schedule: Vec<(crate::transit::LineId, f64, f64)>,
}

impl DemoCity {
    /// Dispatch transit vehicles that are due, then advance one step.
    pub fn step(&mut self) {
        for (line, headway, next) in &mut self.schedule {
            if self.sim.time >= *next {
                self.sim.dispatch(*line);
                *next += *headway;
            }
        }
        self.sim.step();
    }
}

/// Build the demonstration city with demand from time 0 to `until` s.
pub fn demo_city(params: Params, seed: u64, until: f64) -> DemoCity {
    demo_city_scaled(params, seed, until, 1.0)
}

/// The demonstration city with all road and pedestrian demand multiplied by
/// `demand_scale` (1.0 = normal: 300 veh/h into each arterial end, 70 veh/h
/// into each other street, 900 veh/h each way on the freeway). Transit
/// timetables do not change.
///
/// Layout (4 x 3 blocks of 160 m): a signalised arterial with bus line 10
/// (row 0), a tram street (column 1), all-way stops, a T junction with a stop
/// sign, a street that meets the grid at 30 degrees, a Y junction, a
/// single-lane roundabout, and a freeway in the north with an off-ramp
/// (deceleration lane) and an on-ramp (acceleration lane) each way. The
/// ramps meet a street that crosses the freeway on a bridge (the freeway
/// dips into a cut under it).
pub fn demo_city_scaled(params: Params, seed: u64, until: f64, demand_scale: f64) -> DemoCity {
    demo_city_with(params, seed, until, demand_scale, &[(3, 1)])
}

/// Size (m) of a block of the demonstration city, and its (column, row)
/// junctions that have room for a roundabout: no signal, tram or arterial,
/// and no street that meets the grid at 30 degrees.
const DEMO_BLOCK: f64 = 160.0;
pub const DEMO_ROUNDABOUTS: [(usize, usize); 5] = [(3, 1), (2, 1), (2, 2), (3, 2), (0, 2)];

/// Centre of junction (column, row) of the demonstration city.
pub fn demo_junction((i, j): (usize, usize)) -> Vec2 {
    Vec2::new(i as f64 * DEMO_BLOCK, j as f64 * DEMO_BLOCK)
}

/// The demonstration city with roundabouts at these junctions (from
/// [`DEMO_ROUNDABOUTS`]); the others of them have stop signs.
pub fn demo_city_with(mut params: Params, seed: u64, until: f64, demand_scale: f64, roundabouts: &[(usize, usize)]) -> DemoCity {
    use crate::rail::{RailLine, Signalling, Station};
    use crate::transit::{Fare, Line};
    use crate::vehicle::VehicleClass;
    use std::f64::consts::FRAC_PI_2;
    assert!(demand_scale >= 0.0, "demand_scale must not be negative");
    params.truck.length = crate::params::Normal::new(8.0, 1.0, 6.5, 10.0);
    assert!(roundabouts.iter().all(|r| DEMO_ROUNDABOUTS.contains(r)), "no room for a roundabout");
    let k = demand_scale;

    let block = DEMO_BLOCK;
    let stub = 120.0;
    let (cols, rows) = (4usize, 3usize);
    let mut b = NetworkBuilder::new();
    let p = |i: usize, j: usize| Vec2::new(i as f64 * block, j as f64 * block);
    // Row 0 = arterial (signals); column 1 = tram street (signals); node
    // (0, 2) = T junction (priority, stop sign on the minor road); some are
    // roundabouts; others = all-way stops.
    let control = |i: usize, j: usize| match (i, j) {
        (_, 0) | (1, _) => NodeControl::Signal,
        (0, 2) => NodeControl::Priority,
        _ => NodeControl::AllWayStop,
    };
    let is_round = |i: usize, j: usize| roundabouts.contains(&(i, j));
    let mut nodes = vec![vec![usize::MAX; rows]; cols];
    for (i, col) in nodes.iter_mut().enumerate() {
        for (j, n) in col.iter_mut().enumerate() {
            if !is_round(i, j) {
                *n = b.add_node(p(i, j), control(i, j));
            }
        }
    }
    let arterial = vec![LaneSpec::road(), LaneSpec::motor()];
    let street = vec![LaneSpec::road().with_speed(40.0 / 3.6)];
    let tram_street = vec![LaneSpec::road().with_speed(40.0 / 3.6), LaneSpec::tram().with_speed(40.0 / 3.6)];
    // Roundabouts: legs east, north, west, south, as the junction has them.
    let legs_of = |at: (usize, usize)| -> Vec<(usize, f64)> {
        let square = |k: usize| (k, k as f64 * FRAC_PI_2);
        match at {
            (0, 2) => [0, 2, 3].map(square).to_vec(),
            // (The street from the north-east is its leg "north".)
            (3, 2) => vec![(1, FRAC_PI_2 / 2.0), square(2), square(3)],
            _ => [0, 1, 2, 3].map(square).to_vec(),
        }
    };
    let mut splits = std::collections::BTreeMap::new();
    for &(i, j) in roundabouts {
        let legs = legs_of((i, j));
        let angles: Vec<f64> = legs.iter().map(|l| l.1).collect();
        let rb = add_roundabout(&mut b, p(i, j), 30.0, &angles, street.clone(), street.clone(), &params);
        for ((leg, _), split) in legs.iter().zip(rb.split_nodes) {
            splits.insert((i, j, *leg), split);
        }
    }
    let node_or_leg = |i: usize, j: usize, leg: usize| splits.get(&(i, j, leg)).copied().unwrap_or(nodes[i][j]);
    // Where a street from outside meets the junction.
    let edge_of = |i: usize, j: usize, dir: Vec2| if is_round(i, j) { p(i, j) + dir * (30.0 + 30.0) } else { p(i, j) };
    let sidewalk = |j: usize| if j == 0 { 3.0 } else { 2.5 };
    // Horizontal roads (west to east).
    let mut art = Vec::new();
    let mut row2 = Vec::new();
    for j in 0..rows {
        for i in 0..cols - 1 {
            let lanes = if j == 0 { arterial.clone() } else { street.clone() };
            let (f, r) = b.add_road(node_or_leg(i, j, 0), node_or_leg(i + 1, j, 2), lanes, 0, sidewalk(j));
            if j == 0 {
                art.push((f, r));
            }
            if j == 2 {
                row2.push((f, r));
            }
        }
    }
    // Vertical roads (south to north).
    let mut tram_mid = Vec::new();
    let mut col0 = Vec::new();
    for i in 0..cols {
        for j in 0..rows - 1 {
            let lanes = if i == 1 { tram_street.clone() } else { street.clone() };
            let (f, r) = b.add_road(node_or_leg(i, j, 1), node_or_leg(i, j + 1, 3), lanes, 0, 2.5);
            if i == 1 {
                tram_mid.push((f, r));
            }
            if i == 0 {
                col0.push((f, r));
            }
        }
    }

    // Boundary stubs: (link into the city, link out of it).
    let mut entries = Vec::new();
    let mut exits = Vec::new();
    let mut add_stub = |b: &mut NetworkBuilder, n: NodeId, at: Vec2, dir: Vec2, lanes: Vec<LaneSpec>, sw: f64| -> (LinkId, LinkId) {
        let e = b.add_node(at + dir * stub, NodeControl::Priority);
        let (into, out) = b.add_road(e, n, lanes, 0, sw);
        entries.push(into);
        exits.push(out);
        (into, out)
    };
    let west = Vec2::new(-1.0, 0.0);
    let east = Vec2::new(1.0, 0.0);
    let art_w = add_stub(&mut b, nodes[0][0], p(0, 0), west, arterial.clone(), 3.0);
    let art_e = add_stub(&mut b, nodes[3][0], p(3, 0), east, arterial.clone(), 3.0);
    // A street that meets the grid at 30 degrees.
    add_stub(&mut b, nodes[0][1], p(0, 1), Vec2::new(-(30f64.to_radians().cos()), 30f64.to_radians().sin()), street.clone(), 2.5);
    let t_west = add_stub(&mut b, node_or_leg(0, 2, 2), edge_of(0, 2, west), west, street.clone(), 2.5);
    let north_east = Vec2::new(1.0, 1.0).normalized();
    // A Y junction: the street from the north-east meets at 135 degrees.
    add_stub(&mut b, node_or_leg(3, 2, 1), edge_of(3, 2, north_east), north_east, street.clone(), 2.5);
    add_stub(&mut b, node_or_leg(3, 1, 0), edge_of(3, 1, east), east, street.clone(), 2.5);
    let mut tram_s = (0, 0);
    let mut tram_n = (0, 0);
    for i in 0..cols {
        let lanes = if i == 1 { tram_street.clone() } else { street.clone() };
        let s = add_stub(&mut b, nodes[i][0], p(i, 0), Vec2::new(0.0, -1.0), lanes.clone(), 2.5);
        if i == 1 {
            tram_s = s;
            tram_n = add_stub(&mut b, nodes[i][2], p(i, 2), Vec2::new(0.0, 1.0), lanes, 2.5);
        }
    }
    // T junction: the east-west road has priority, the road from the south
    // has a stop sign.
    if !is_round(0, 2) {
        for l in [t_west.0, row2[0].1] {
            b.link_spec_mut(l).priority = 1;
        }
        b.link_spec_mut(col0[1].0).sign = Sign::Stop;
    }

    // Freeway (90 km/h, 3.5 m lanes) in the north. Eastbound: a deceleration
    // lane before the off-ramp and an acceleration lane after the on-ramp,
    // each a third lane on the kerb side (manual lane connections). The
    // reference lines of the two-lane parts and of the ramps are offset at
    // the joints so that the lanes line up.
    let fw = LaneSpec::motor().with_width(3.5).with_speed(90.0 / 3.6);
    let ramp = vec![LaneSpec::motor().with_width(3.5).with_speed(50.0 / 3.6)];
    let (fw2, fw3) = (vec![fw.clone(); 2], vec![fw; 3]);
    let y3 = 470.0; // centre line of the three-lane parts (eastbound)
    let (xu, xd, xm, xa) = (30.0, 180.0, 470.0, 720.0);
    let pr = |x: f64, y: f64| Vec2::new(x, y);
    let f0 = b.add_node(pr(-300.0, y3), NodeControl::Priority);
    let u = b.add_node(pr(xu, y3), NodeControl::Priority);
    let d = b.add_node(pr(xd, y3), NodeControl::Priority);
    let m = b.add_node(pr(xm, y3), NodeControl::Priority);
    let a = b.add_node(pr(xa, y3), NodeControl::Priority);
    let f1 = b.add_node(pr(1000.0, y3), NodeControl::Priority);
    let rs = b.add_node(pr(320.0, 420.0), NodeControl::Priority);
    let link = |b: &mut NetworkBuilder, from: NodeId, to: NodeId, lanes: Vec<LaneSpec>, shape: Vec<Vec2>| -> LinkId {
        let mut s = LinkSpec::new(from, to, lanes);
        s.shape = shape;
        b.add_link(s)
    };
    let eb1 = link(&mut b, f0, u, fw2.clone(), vec![]);
    let eb2 = link(&mut b, u, d, fw3.clone(), vec![]);
    let eb3 = link(&mut b, d, m, fw2.clone(), vec![]);
    let eb4 = link(&mut b, m, a, fw3.clone(), vec![]);
    let eb5 = link(&mut b, a, f1, fw2.clone(), vec![]);
    let off = link(&mut b, d, rs, ramp.clone(), vec![pr(xd + 70.0, y3 - 3.5), pr(275.0, 461.0), pr(298.0, 448.0), pr(311.0, 434.0)]);
    let on = link(&mut b, rs, m, ramp, vec![pr(331.0, 434.0), pr(344.0, 448.0), pr(367.0, 461.0), pr(xm - 70.0, y3 - 3.5)]);
    for l in [eb1, eb3, eb5] {
        b.set_end_offsets(l, 1.75, 1.75);
    }
    b.set_end_offsets(off, -3.5, 0.0);
    b.set_end_offsets(on, 0.0, -3.5);
    b.link_spec_mut(off).sign = Sign::Stop;
    b.connect(eb1, 0, eb2, 1);
    b.connect(eb1, 1, eb2, 2);
    b.connect(eb2, 0, off, 0);
    b.connect(eb2, 1, eb3, 0);
    b.connect(eb2, 2, eb3, 1);
    b.connect(eb3, 0, eb4, 1);
    b.connect(eb3, 1, eb4, 2);
    b.connect(on, 0, eb4, 0);
    b.connect(eb4, 1, eb5, 0);
    b.connect(eb4, 2, eb5, 1);
    // Street from the ramp junction to the grid (it has priority there).
    let (to_rs, from_rs) = b.add_road(node_or_leg(2, 2, 1), rs, street.clone(), 1, 2.5);
    let _ = (to_rs, from_rs);
    // Westbound: the mirror image (4 m median), with its ramps on the north
    // side: a deceleration lane and off-ramp at x 470, an on-ramp and
    // acceleration lane at x 180. Its three-lane parts are centred 1.75 m
    // north of the two-lane centre line (the kerb side).
    let ywb = y3 + 1.75 + 11.0;
    let yw3 = ywb + 1.75;
    let g0 = b.add_node(pr(1000.0, yw3), NodeControl::Priority);
    let wa = b.add_node(pr(xa, yw3), NodeControl::Priority);
    let wd = b.add_node(pr(xm, yw3), NodeControl::Priority);
    let wm = b.add_node(pr(xd, yw3), NodeControl::Priority);
    let wu = b.add_node(pr(xu, yw3), NodeControl::Priority);
    let g1 = b.add_node(pr(-300.0, yw3), NodeControl::Priority);
    let rn = b.add_node(pr(320.0, yw3 + 50.0), NodeControl::Priority);
    let wb1 = link(&mut b, g0, wa, fw2.clone(), vec![]);
    let wb2 = link(&mut b, wa, wd, fw3.clone(), vec![]);
    let wb3 = link(&mut b, wd, wm, fw2.clone(), vec![]);
    let wb4 = link(&mut b, wm, wu, fw3, vec![]);
    let wb5 = link(&mut b, wu, g1, fw2, vec![]);
    let ramp_w = vec![LaneSpec::motor().with_width(3.5).with_speed(50.0 / 3.6)];
    let w_off = link(
        &mut b,
        wd,
        rn,
        ramp_w.clone(),
        vec![pr(xm - 70.0, yw3 + 3.5), pr(365.0, yw3 + 9.0), pr(342.0, yw3 + 22.0), pr(329.0, yw3 + 36.0)],
    );
    let w_on =
        link(&mut b, rn, wm, ramp_w, vec![pr(311.0, yw3 + 36.0), pr(296.0, yw3 + 22.0), pr(273.0, yw3 + 9.0), pr(xd + 70.0, yw3 + 3.5)]);
    for l in [wb1, wb3, wb5] {
        b.set_end_offsets(l, 1.75, 1.75);
    }
    b.set_end_offsets(w_off, -3.5, 0.0);
    b.set_end_offsets(w_on, 0.0, -3.5);
    b.link_spec_mut(w_off).sign = Sign::Stop;
    b.connect(wb1, 0, wb2, 1);
    b.connect(wb1, 1, wb2, 2);
    b.connect(wb2, 0, w_off, 0);
    b.connect(wb2, 1, wb3, 0);
    b.connect(wb2, 2, wb3, 1);
    b.connect(wb3, 0, wb4, 1);
    b.connect(wb3, 1, wb4, 2);
    b.connect(w_on, 0, wb4, 0);
    b.connect(wb4, 1, wb5, 0);
    b.connect(wb4, 2, wb5, 1);
    // Overpass: a street on a bridge joins the two ramp junctions over the
    // freeway, which dips into a cut under it. 5.0 m from road to road
    // (4.3 m clear plus the deck) [D]; grades up to 3.8 % on the freeway
    // and 5.7 % on the overpass.
    const FREEWAY_CUT: f64 = -3.5;
    const OVERPASS_DECK: f64 = 1.5;
    for (l, y) in [(eb3, y3 + 1.75), (wb3, ywb)] {
        let (x0, x1) = if l == eb3 { (280.0, 360.0) } else { (360.0, 280.0) };
        let spec = b.link_spec_mut(l);
        spec.shape = vec![pr(x0, y), pr(x1, y)];
        spec.z = vec![FREEWAY_CUT; 2];
    }
    // No sidewalks: the ramp terminal north of the freeway has none to
    // join (the walk network stays as it was).
    let (over_n, over_s) = b.add_road(rs, rn, street.clone(), 1, 0.0);
    for (l, pts) in [(over_n, [pr(320.0, 455.0), pr(320.0, 498.0)]), (over_s, [pr(320.0, 498.0), pr(320.0, 455.0)])] {
        let spec = b.link_spec_mut(l);
        spec.shape = pts.to_vec();
        spec.z = vec![OVERPASS_DECK; 2];
        spec.structure = Structure::Bridge;
    }

    for (i, col) in nodes.iter().enumerate() {
        for (j, &n) in col.iter().enumerate() {
            if is_round(i, j) {
                continue;
            }
            let ctl = if control(i, j) == NodeControl::Signal { CrossingControl::Signal } else { CrossingControl::Zebra };
            b.add_crossings(n, ctl);
        }
    }
    let mut net = b.build(&params).expect("demo city builds");
    let mut controllers = Vec::new();
    for (i, col) in nodes.iter().enumerate() {
        for (j, &n) in col.iter().enumerate() {
            if !is_round(i, j) && control(i, j) == NodeControl::Signal {
                controllers.push(auto_plan(&mut net, n, ControlMode::Actuated { passage_time: 3.0 }, &params));
            }
        }
    }
    let walk_nodes: Vec<usize> = net.walk_nodes.iter().filter(|w| w.edges.len() == 1).map(|w| w.id).collect();
    let mut sim = Simulation::new(net, params, seed);
    for c in controllers {
        sim.add_controller(c);
    }

    // Bus line 10 along the arterial, both ways (kerb lane, index 0).
    let mut schedule = Vec::new();
    let kerb = |sim: &Simulation, l: LinkId| sim.net.links[l].lanes[0];
    let bus = |name: &str, route: Vec<LinkId>, stops: Vec<usize>| Line {
        id: 0,
        name: name.into(),
        class: VehicleClass::Bus,
        route,
        stops,
        fare: Fare::SmartCard,
        board_streams: 1,
        alight_streams: 1,
        capacity: 80,
        seats: 30,
        alight_share: 0.3,
        signal_priority: true,
    };
    let len_of = |sim: &Simulation, l: LinkId| sim.net.lanes[kerb(sim, l)].length;
    let names = ["Market", "Park", "Harbour"];
    let mut east_stops = Vec::new();
    let mut west_stops = Vec::new();
    for (q, &(f, _)) in art.iter().enumerate() {
        east_stops.push(sim.add_stop(&format!("{} (E)", names[q]), kerb(&sim, f), len_of(&sim, f) * 0.6, false));
    }
    for (q, &(_, r)) in art.iter().enumerate().rev() {
        west_stops.push(sim.add_stop(&format!("{} (W)", names[q]), kerb(&sim, r), len_of(&sim, r) * 0.6, false));
    }
    let mut east_route = vec![art_w.0];
    east_route.extend(art.iter().map(|x| x.0));
    east_route.push(art_e.1);
    let mut west_route = vec![art_e.0];
    west_route.extend(art.iter().rev().map(|x| x.1));
    west_route.push(art_w.1);
    let line_e = sim.add_line(bus("10 east", east_route, east_stops.clone()));
    let line_w = sim.add_line(bus("10 west", west_route, west_stops.clone()));
    for (&se, &sw) in east_stops.iter().zip(&west_stops) {
        sim.set_stop_demand(se, line_e, 240.0);
        sim.set_stop_demand(sw, line_w, 240.0);
    }
    schedule.push((line_e, 240.0, 5.0));
    schedule.push((line_w, 240.0, 125.0));

    // Tram line T1 on the tram street, both ways (tram track, lane index 1).
    let track = |sim: &Simulation, l: LinkId| sim.net.links[l].lanes[1];
    let tram = |name: &str, route: Vec<LinkId>, stops: Vec<usize>| Line {
        id: 0,
        name: name.into(),
        class: VehicleClass::Tram,
        route,
        stops,
        fare: Fare::Free,
        board_streams: 4,
        alight_streams: 4,
        capacity: 200,
        seats: 60,
        alight_share: 0.4,
        signal_priority: true,
    };
    let tlen = |sim: &Simulation, l: LinkId| sim.net.lanes[track(sim, l)].length;
    let t_sq_n = sim.add_stop("Tram Square (N)", track(&sim, tram_mid[0].0), tlen(&sim, tram_mid[0].0) * 0.65, false);
    let t_lib_n = sim.add_stop("Library (N)", track(&sim, tram_mid[1].0), tlen(&sim, tram_mid[1].0) * 0.65, false);
    let t_end_n = sim.add_stop("Tram North", track(&sim, tram_n.1), tlen(&sim, tram_n.1) * 0.5, false);
    let t_lib_s = sim.add_stop("Library (S)", track(&sim, tram_mid[1].1), tlen(&sim, tram_mid[1].1) * 0.65, false);
    let t_sq_s = sim.add_stop("Tram Square (S)", track(&sim, tram_mid[0].1), tlen(&sim, tram_mid[0].1) * 0.65, false);
    let t_end_s = sim.add_stop("Tram South", track(&sim, tram_s.1), tlen(&sim, tram_s.1) * 0.5, false);
    let north = sim.add_line(tram("T1 north", vec![tram_s.0, tram_mid[0].0, tram_mid[1].0, tram_n.1], vec![t_sq_n, t_lib_n, t_end_n]));
    let south = sim.add_line(tram("T1 south", vec![tram_n.0, tram_mid[1].1, tram_mid[0].1, tram_s.1], vec![t_lib_s, t_sq_s, t_end_s]));
    for (st, line) in [(t_sq_n, north), (t_lib_n, north), (t_lib_s, south), (t_sq_s, south)] {
        sim.set_stop_demand(st, line, 360.0);
    }
    schedule.push((north, 200.0, 20.0));
    schedule.push((south, 200.0, 110.0));

    // Subway M1: a loop under the arterial, three stations each way.
    let (x0, x1, y0, y1) = (-stub, (cols - 1) as f64 * block + stub, -22.0, -32.0);
    let shape = vec![Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1), Vec2::new(x0, y0)];
    let loop_len = 2.0 * (x1 - x0) + 2.0 * (y0 - y1).abs();
    let station = |name: &str, x: f64, outbound: bool| Station {
        name: name.into(),
        pos: if outbound { x - x0 } else { (x1 - x0) + (y0 - y1).abs() + (x1 - x) },
        waiting: 0,
        arrival_rate: 0.1,
        alight_share: 0.3,
    };
    // Station positions are the stop points of the train front.
    let mut stations = Vec::new();
    for (q, name) in names.iter().enumerate() {
        stations.push(station(name, (q as f64 + 0.5) * block + 40.0, true));
    }
    for (q, name) in names.iter().enumerate().rev() {
        stations.push(station(name, (q as f64 + 0.5) * block - 40.0, false));
    }
    let m1 = sim.rail.add_line(RailLine {
        name: "M1".into(),
        length: loop_len,
        signalling: Signalling::MovingBlock,
        speed_limit: 60.0 / 3.6,
        stations,
        shape,
    });
    for q in 0..3 {
        sim.rail.add_train(m1, q as f64 * loop_len / 3.0, 75.0, 600, 12);
    }

    // Street demand: every city entry to three city exits.
    let n = entries.len();
    for (i, &e) in entries.iter().enumerate() {
        let arterial_entry = e == art_w.0 || e == art_e.0;
        let car_rate = k * if arterial_entry { 300.0 } else { 70.0 };
        for (j, off) in [3usize, 5, 7].into_iter().enumerate() {
            let x = exits[(i + off) % n];
            if exits.iter().position(|&q| q == x) == Some(i) {
                continue; // no U-turn trips
            }
            sim.add_flow(VehicleClass::Car, e, x, car_rate / 3.0, 0.0, until);
            let (class, rate) = match j {
                0 => (VehicleClass::Bicycle, 24.0),
                1 => (VehicleClass::EScooter, 10.0),
                _ => continue,
            };
            // Riders keep to the kerb lane, so from the arterial's west end
            // they cannot turn left: they go to the next exit in reach.
            let reach = (0..n).map(|q| exits[(i + off + 4 * q) % n]).find(|&x| {
                Some(x) != sim.net.links[e].reverse
                    && crate::routing::route(&sim.net, &sim.travel_times, &sim.params.routing, class.mask(), e, x, seed, 0).is_some()
            });
            if let Some(x) = reach {
                sim.add_flow(class, e, x, k * rate, 0.0, until);
            }
        }
    }
    // Freeway demand: through traffic both ways, and eastbound traffic that
    // leaves for the city or joins from it.
    sim.add_flow(VehicleClass::Car, eb1, eb5, k * 900.0, 0.0, until);
    sim.add_flow(VehicleClass::Car, wb1, wb5, k * 900.0, 0.0, until);
    for q in 0..3 {
        sim.add_flow(VehicleClass::Car, eb1, exits[(q * 3) % n], k * 50.0, 0.0, until);
        sim.add_flow(VehicleClass::Car, entries[(q * 3 + 1) % n], eb5, k * 50.0, 0.0, until);
        sim.add_flow(VehicleClass::Car, wb1, exits[(q * 3 + 2) % n], k * 50.0, 0.0, until);
        sim.add_flow(VehicleClass::Car, entries[(q * 3) % n], wb5, k * 50.0, 0.0, until);
    }
    let w = walk_nodes.len();
    for i in 0..w {
        sim.add_ped_flow(walk_nodes[i], walk_nodes[(i + w / 2) % w], k * 30.0, 0.0, until);
    }
    entries.extend([eb1, wb1]);
    exits.extend([eb5, wb5]);
    DemoCity { sim, entries, exits, walk_nodes, schedule }
}

/// A roundabout added by [`add_roundabout`]: per leg, the entry link (into
/// the ring) and the exit link (out of it), both one-way, and the split node
/// where the two-way leg road begins.
pub struct RoundaboutLegs {
    pub split_nodes: Vec<NodeId>,
    pub entry_links: Vec<LinkId>,
    pub exit_links: Vec<LinkId>,
}

/// Add a roundabout to a builder. The ring (radius `radius` around `centre`)
/// is a loop of one-way circulating links of priority 1 in the driving
/// direction (counter-clockwise in right-hand traffic), with a speed limit of
/// sqrt(a_lat R). Each leg (directions `leg_angles`, radians from +x) has a
/// splitter island: a one-way exit link that leaves the ring and a one-way
/// entry link that joins it a little further on, both at about 30 degrees to
/// the ring, so entry and exit paths are not tight right-angle turns. Entries
/// yield (roundabout gaps). The legs meet at a split node at `radius + 30` m;
/// join it to the network with a two-way road.
pub fn add_roundabout(
    b: &mut NetworkBuilder,
    centre: Vec2,
    radius: f64,
    leg_angles: &[f64],
    ring_lanes: Vec<LaneSpec>,
    leg_lanes: Vec<LaneSpec>,
    params: &Params,
) -> RoundaboutLegs {
    use std::f64::consts::TAU;
    assert!(leg_angles.len() >= 3, "a roundabout needs at least 3 legs");
    let lht = params.sim.left_hand_traffic;
    let rot = if lht { -1.0 } else { 1.0 }; // circulation sense (+1 = counter-clockwise)
    let at = |a: f64| centre + Vec2::new(a.cos(), a.sin()) * radius;
    let unit = |a: f64| Vec2::new(a.cos(), a.sin());
    let v_ring = (params.junction.turn_lateral_accel * radius).sqrt();
    let ring_lanes: Vec<LaneSpec> = ring_lanes
        .into_iter()
        .map(|l| {
            let v = l.speed_limit.min(v_ring);
            l.with_speed(v)
        })
        .collect();
    // Exit before entry along the circulation, separated by 2 delta. Every
    // ring link must store at least two cars (14 m) beyond the junction
    // areas of its end nodes (about w/2 + 1.5 m each), or the "do not block
    // the box" rule would never let a vehicle onto it. The ring segment from
    // an exit to the next entry meets both legs at the acute angle phi and
    // is set back further at both ends.
    let phi = 45f64.to_radians();
    let w_ring = ring_lanes.iter().map(|l| l.width).sum::<f64>();
    let w_leg = leg_lanes.iter().map(|l| l.width).sum::<f64>();
    let r_node = w_ring / 2.0 + 1.5;
    let min_arc = 2.0 * r_node + 14.0;
    let leg_arc = 2.0 * crate::network::acute_end_setback(phi.cos(), w_ring / 2.0, w_leg / 2.0).max(r_node) + 14.0;
    let delta = leg_arc / 2.0 / radius;
    let mut sorted = leg_angles.to_vec();
    sorted.sort_by(|x, y| x.partial_cmp(y).unwrap());
    for i in 0..sorted.len() {
        let gap = (sorted[(i + 1) % sorted.len()] - sorted[i]).rem_euclid(TAU);
        assert!(gap * radius - 2.0 * delta * radius >= min_arc - 1e-6, "roundabout radius {radius} m is too small for these legs");
    }
    let mut ring: Vec<(f64, NodeId, bool, usize)> = Vec::new(); // (angle, node, is_entry, leg)
    for (k, &a) in leg_angles.iter().enumerate() {
        let (ax, ae) = (a - rot * delta, a + rot * delta);
        ring.push((ax.rem_euclid(TAU), b.add_node(at(ax), NodeControl::Roundabout), false, k));
        ring.push((ae.rem_euclid(TAU), b.add_node(at(ae), NodeControl::Roundabout), true, k));
    }
    ring.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    let n = ring.len();
    for i in 0..n {
        // Counter-clockwise: i -> i+1; clockwise: i+1 -> i.
        let (from, to) = if lht { ((i + 1) % n, i) } else { (i, (i + 1) % n) };
        let (a0, mut a1) = (ring[from].0, ring[to].0);
        if rot > 0.0 && a1 <= a0 {
            a1 += TAU;
        }
        if rot < 0.0 && a1 >= a0 {
            a1 -= TAU;
        }
        let steps = (((a1 - a0).abs() * radius) / 3.0).ceil().max(2.0) as usize;
        let mut spec = LinkSpec::new(ring[from].1, ring[to].1, ring_lanes.clone());
        spec.shape = (1..steps).map(|k| at(a0 + (a1 - a0) * k as f64 / steps as f64)).collect();
        spec.priority = 1;
        b.add_link(spec);
    }
    let mut legs = RoundaboutLegs { split_nodes: vec![], entry_links: vec![], exit_links: vec![] };
    for (k, &a) in leg_angles.iter().enumerate() {
        let node_of = |entry: bool| ring.iter().find(|r| r.3 == k && r.2 == entry).unwrap();
        let (ae, en) = (node_of(true).0, node_of(true).1);
        let (ax, xn) = (node_of(false).0, node_of(false).1);
        let split = b.add_node(centre + unit(a) * (radius + 30.0), NodeControl::Priority);
        // Tangent in the circulation direction and outward normal.
        let tan = |q: f64| Vec2::new(-q.sin(), q.cos()) * rot;
        let d_in = tan(ae) * phi.cos() - unit(ae) * phi.sin();
        let d_out = tan(ax) * phi.cos() + unit(ax) * phi.sin();
        let side = tan(a); // from the exit side towards the entry side
        let half = leg_lanes.iter().map(|l| l.width).sum::<f64>() / 2.0 + 1.0;
        let mid = centre + unit(a) * (radius + 16.0);
        // At the split node the two one-way links must sit side by side like
        // the two directions of the leg road (lane centres w/2 either side of
        // its axis), or their bodies would overlap where they leave the node.
        let near_split = centre + unit(a) * (radius + 29.5);
        let mut entry = LinkSpec::new(split, en, leg_lanes.clone());
        entry.shape = vec![near_split + side * (w_leg / 2.0), mid + side * half, at(ae) - d_in * 7.0];
        entry.sidewalk = 2.0;
        let mut exit = LinkSpec::new(xn, split, leg_lanes.clone());
        exit.shape = vec![at(ax) + d_out * 7.0, mid - side * half, near_split - side * (w_leg / 2.0)];
        exit.sidewalk = 2.0;
        legs.entry_links.push(b.add_link(entry));
        legs.exit_links.push(b.add_link(exit));
        legs.split_nodes.push(split);
    }
    legs
}

/// A single-lane four-leg roundabout (radius `radius`) with 200 m legs.
/// Returns (sim, entry links, exit links), legs in the order E, N, W, S.
pub fn roundabout(radius: f64, params: Params, seed: u64) -> (Simulation, Vec<LinkId>, Vec<LinkId>) {
    use std::f64::consts::FRAC_PI_2;
    let mut b = NetworkBuilder::new();
    let angles = [0.0, FRAC_PI_2, 2.0 * FRAC_PI_2, 3.0 * FRAC_PI_2];
    let lane = vec![LaneSpec::road().with_speed(30.0 / 3.6)];
    let legs = add_roundabout(&mut b, Vec2::new(0.0, 0.0), radius, &angles, lane.clone(), lane, &params);
    let (mut entries, mut exits) = (Vec::new(), Vec::new());
    for (k, &a) in angles.iter().enumerate() {
        let far = b.add_node(Vec2::new(a.cos(), a.sin()) * (radius + 230.0), NodeControl::Priority);
        let (into, out) = b.add_road(far, legs.split_nodes[k], vec![LaneSpec::road()], 0, 2.0);
        entries.push(into);
        exits.push(out);
    }
    let net = b.build(&params).expect("roundabout builds");
    (Simulation::new(net, params, seed), entries, exits)
}
