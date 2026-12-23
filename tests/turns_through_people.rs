//! Cars that turn through people on a crosswalk, and short turn lanes.

use traffic_sim::geom::Vec2;
use traffic_sim::manhattan::midtown_scaled;
use traffic_sim::network::{CrossingControl, LaneSpec, LinkSpec, NetworkBuilder, NodeControl, Turn};
use traffic_sim::signals::{auto_plan, ControlMode};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::{Params, Simulation};
use traffic_view_api::find_overlaps;

/// One-way street (south to north) into a one-way road to the east, with
/// signals and crossings. The last lane of `lanes` is at the left side.
fn junction(lanes: Vec<LaneSpec>, west: bool) -> (Simulation, usize, usize, [usize; 2]) {
    let mut params = Params::default();
    params.signal.turn_on_red = false;
    let mut b = NetworkBuilder::new();
    let o = b.add_node(Vec2::ZERO, NodeControl::Signal);
    let mut end = |x: f64, y: f64| b.add_node(Vec2::new(x, y), NodeControl::Uncontrolled);
    let (s, n, e, w) = (end(0.0, -300.0), end(0.0, 300.0), end(300.0, 0.0), end(-300.0, 0.0));
    let (from, to) = if west { (e, w) } else { (w, e) };
    let walk = |l: LinkSpec| LinkSpec { sidewalk: 4.0, ..l };
    let through = lanes.iter().filter(|l| l.bay == 0.0).count();
    let into = b.add_link(walk(LinkSpec::new(s, o, lanes)));
    b.add_link(walk(LinkSpec::new(o, n, vec![LaneSpec::motor(); through])));
    b.add_link(walk(LinkSpec::new(from, o, vec![LaneSpec::motor()])));
    let out = b.add_link(walk(LinkSpec::new(o, to, vec![LaneSpec::motor()])));
    b.add_crossings(o, CrossingControl::Signal);
    let mut net = b.build(&params).unwrap();
    let c = auto_plan(&mut net, o, ControlMode::FixedTime, &params);
    let near = |p: Vec2| {
        net.walk_nodes.iter().filter(|w| w.edges.len() == 1).min_by(|a, b| a.pos.distance(p).total_cmp(&b.pos.distance(p))).unwrap().id
    };
    let x = if west { -10.0 } else { 10.0 };
    let walk = [near(Vec2::new(x, -300.0)), near(Vec2::new(x, 300.0))];
    let mut sim = Simulation::new(net, params, 3);
    sim.add_controller(c);
    (sim, into, out, walk)
}

#[test]
fn cars_turn_in_the_gaps_between_people() {
    // A car waits at the crosswalk and uses the gaps: more turns than with
    // the wait at the stop line (71 before, 92 now), and no body touches a
    // person.
    let (mut sim, into, out, [a, z]) = junction(vec![LaneSpec::motor(); 2], false);
    sim.add_flow(VehicleClass::Car, into, out, 1500.0, 0.0, 1e6);
    sim.add_ped_flow(a, z, 500.0, 0.0, 1e6);
    sim.add_ped_flow(z, a, 500.0, 0.0, 1e6);
    let turns = sim.net.connectors_between(into, out);
    let bridge = ViewBridge::new(&sim);
    sim.run_for(300.0);
    let (mut turned, mut waited) = (std::collections::HashSet::new(), false);
    while sim.time < 2100.0 {
        sim.step();
        for &q in &turns {
            for (id, ..) in sim.lane_vehicles(q) {
                let v = &sim.vehicles[id];
                waited |= v.v < 0.1 && v.lane == q && v.s > 5.0;
                turned.insert(v.agent_key);
            }
        }
        let o = find_overlaps(&bridge.frame(&sim));
        assert!(o.is_empty(), "{:.2} s: {o:?}", sim.time);
    }
    println!("{} turns", turned.len());
    assert!(waited, "a car waits at the crosswalk");
    assert!(turned.len() >= 80, "{} turns in 30 min", turned.len());
    assert_eq!(sim.stats.overlaps + sim.stats.conflict_overlaps, 0);
}

#[test]
fn a_turn_lane_is_only_for_the_turn_and_only_at_its_end() {
    let lanes = vec![LaneSpec::motor(), LaneSpec::motor(), LaneSpec::motor().with_bay(40.0)];
    let (mut sim, into, out, _) = junction(lanes, true);
    let bay = *sim.net.links[into].lanes.last().unwrap();
    let l = &sim.net.lanes[bay];
    assert!(!l.is_full() && (l.length - l.opens - 40.0).abs() < 1e-6, "opens at {:.1} of {:.1}", l.opens, l.length);
    let turns = |sim: &Simulation, q: usize| sim.net.lanes[q].next.iter().map(|&c| sim.net.lanes[c].turn).collect::<Vec<_>>();
    assert_eq!(turns(&sim, bay), [Turn::Far]);
    let opens = l.opens;
    sim.add_flow(VehicleClass::Car, into, out, 200.0, 0.0, 900.0);
    let north = sim.net.links.iter().position(|k| k.from == sim.net.links[into].to && k.id != out).unwrap();
    sim.add_flow(VehicleClass::Car, into, north, 600.0, 0.0, 900.0);
    let mut used = std::collections::HashSet::new();
    while sim.time < 1200.0 {
        sim.step();
        for (id, ..) in sim.lane_vehicles(bay) {
            let v = &sim.vehicles[id];
            if v.lane == bay {
                assert!(v.s - v.driver.length >= opens - 0.01, "s {:.1}", v.s);
                assert_eq!(v.route.last(), Some(&out), "only cars that turn");
                used.insert(v.agent_key);
            }
        }
    }
    assert!(used.len() > 20, "{} cars used the turn lane", used.len());
    assert_eq!(sim.active_vehicles(), 0);
    assert_eq!(sim.stats.overlaps + sim.stats.conflict_overlaps, 0);
}

#[test]
fn midtown_avenues_have_turn_lanes_and_straight_traffic_does_not_use_them() {
    let city = midtown_scaled(Params::default(), 1, 1.0, 1.0);
    let net = &city.sim.net;
    let bays: Vec<_> = net.lanes.iter().filter(|l| l.opens > 0.0).collect();
    let open = bays.iter().filter(|l| l.opens < l.length).count();
    assert!(open > 50, "{open} turn lanes");
    // The view has road (not ground) where their lines cross the junctions.
    let view = ViewBridge::new(&city.sim);
    assert!(view.network().junctions.len() > open);
    for l in bays {
        assert!(l.next.iter().all(|&c| net.lanes[c].turn != Turn::Straight), "lane {}", l.id);
        assert!(l.opens < l.length || l.next.is_empty(), "lane {}", l.id);
    }
}
