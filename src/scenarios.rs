//! Ready-made test networks. Used by the tests, the validation harness and
//! as examples of the building API.

use crate::geom::Vec2;
use crate::network::{CrossingControl, LaneSpec, LinkId, LinkSpec, NetworkBuilder, NodeControl, NodeId, Sign};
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
