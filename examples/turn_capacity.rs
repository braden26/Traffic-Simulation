//! Turns through people on the crosswalk, at one signal of Midtown type:
//! turning vehicles per hour of one full lane against the HCM.
//!
//! cargo run --release --example turn_capacity
use traffic_sim::geom::Vec2;
use traffic_sim::network::{CrossingControl, LaneSpec, LinkSpec, NetworkBuilder, NodeControl};
use traffic_sim::signals::{auto_plan, ControlMode};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{Params, Simulation};

fn run(people: f64, in_lanes: usize, out_lanes: usize, green: f64) -> (f64, f64, f64) {
    let mut params = Params::default();
    // As in New York City.
    params.signal.turn_on_red = false;
    let mut b = NetworkBuilder::new();
    let v = 25.0 * 0.44704;
    let (o, s, n, e, w) = (
        b.add_node(Vec2::ZERO, NodeControl::Signal),
        b.add_node(Vec2::new(0.0, -300.0), NodeControl::Uncontrolled),
        b.add_node(Vec2::new(0.0, 300.0), NodeControl::Uncontrolled),
        b.add_node(Vec2::new(300.0, 0.0), NodeControl::Uncontrolled),
        b.add_node(Vec2::new(-300.0, 0.0), NodeControl::Uncontrolled),
    );
    let lanes = |n: usize| vec![LaneSpec::motor().with_speed(v); n];
    let north_in = b.add_link(LinkSpec { sidewalk: 4.0, ..LinkSpec::new(s, o, lanes(in_lanes)) });
    b.add_link(LinkSpec { sidewalk: 4.0, ..LinkSpec::new(o, n, lanes(in_lanes)) });
    b.add_link(LinkSpec { sidewalk: 4.0, ..LinkSpec::new(w, o, lanes(out_lanes)) });
    let east_out = b.add_link(LinkSpec { sidewalk: 4.0, ..LinkSpec::new(o, e, lanes(out_lanes)) });
    b.add_crossings(o, CrossingControl::Signal);
    let mut net = b.build(&params).unwrap();
    let mut c = auto_plan(&mut net, o, ControlMode::FixedTime, &params);
    // Main road (the full lane): 47 s of green with its clearance, of 90 s.
    let main = (0..c.phases.len())
        .max_by_key(|&i| {
            c.phases[i]
                .groups
                .iter()
                .filter(|&&g| {
                    net.signal_groups[g].connectors.iter().any(|&q| net.lanes[net.lanes[q].from_lane.unwrap()].link == Some(north_in))
                })
                .count()
        })
        .unwrap();
    let clear: Vec<f64> = (0..c.phases.len()).map(|i| c.phase_clearance(i)).collect();
    for (i, (phase, clear)) in c.phases.iter_mut().zip(&clear).enumerate() {
        phase.green = if i == main { green } else { 80.0 - green } - clear;
    }
    let g: Vec<(f64, f64)> = c.phases.iter().enumerate().map(|(i, p)| (p.green, c.phase_clearance(i))).collect();
    let cycle = c.cycle_time();
    let near = |p: Vec2| {
        net.walk_nodes.iter().filter(|w| w.edges.len() == 1).min_by(|a, b| a.pos.distance(p).total_cmp(&b.pos.distance(p))).unwrap().id
    };
    let (a, z) = (near(Vec2::new(10.0, -300.0)), near(Vec2::new(10.0, 300.0)));
    let mut sim = Simulation::new(net, params, 3);
    sim.add_controller(c);
    sim.add_flow(VehicleClass::Car, north_in, east_out, 1500.0, 0.0, 1e6);
    if people > 0.0 {
        sim.add_ped_flow(a, z, people / 2.0, 0.0, 1e6);
        sim.add_ped_flow(z, a, people / 2.0, 0.0, 1e6);
    }
    sim.run_for(600.0);
    // Count the turns: a driver who misses the turn arrives elsewhere.
    let turns = sim.net.connectors_between(north_in, east_out);
    let mut turned = std::collections::HashSet::new();
    let p0 = sim.stats.ped_arrived;
    let end = sim.time + 1800.0;
    while sim.time < end {
        sim.step();
        for &q in &turns {
            turned.extend(sim.lane_vehicles(q).iter().map(|x| sim.vehicles[x.0].agent_key));
        }
    }
    if sim.stats.ped_conflicts > 0 {
        println!("  {} steps with a person and a vehicle at one place", sim.stats.ped_conflicts);
    }
    if people == 0.0 {
        println!("phases (green, clearance) {g:?}, cycle {cycle:.0} s");
    }
    (2.0 * turned.len() as f64, 2.0 * (sim.stats.ped_arrived - p0) as f64, cycle)
}

fn main() {
    let only = std::env::args().nth(1).and_then(|a| a.parse::<f64>().ok());
    // (road, entry lanes, exit lanes, green with its clearance)
    let cases = [("avenue into street", 4, 1, 47.0), ("avenue into street", 4, 2, 47.0), ("street into avenue", 1, 4, 33.0)];
    for people in [0.0, 500.0, 1000.0, 1500.0, 2500.0, 4000.0] {
        if only.is_some_and(|o| o != people) {
            continue;
        }
        for (name, a, b, g) in cases {
            let (cars, peds, _) = run(people, a, b, g);
            println!("{name}, {b} exit lane(s), {people:5.0} people/h ({peds:5.0} crossed): {cars:5.0} turning veh/h");
        }
    }
}
