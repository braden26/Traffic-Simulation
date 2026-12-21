//! Roads on more than one level: a bridge over a street, grades and tunnels.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, LinkSpec, NetworkBuilder, NodeControl, Structure, LEVEL_SEPARATION};
use traffic_sim::snapshot::{frame_snapshot, network_snapshot, AgentKind};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::{scenarios, Params, Simulation};
use traffic_view_api::find_overlaps;

/// Deck height of the test bridge (m).
const DECK: f64 = 6.5;

/// A two-way street (west-east, at grade, with sidewalks) and a two-way
/// road (south-north) that crosses it on a bridge: it rises from 0 to the
/// deck between y = -180 and -60 (5.4 %), is level over the street and
/// comes down again. `bridge` false: the same road with no elevation.
fn bridge_over_street(bridge: bool) -> (NetworkBuilder, [usize; 4]) {
    let mut b = NetworkBuilder::new();
    let w = b.add_node(Vec2::new(-200.0, 0.0), NodeControl::Priority);
    let e = b.add_node(Vec2::new(200.0, 0.0), NodeControl::Priority);
    let s = b.add_node(Vec2::new(0.0, -300.0), NodeControl::Priority);
    let n = b.add_node(Vec2::new(0.0, 300.0), NodeControl::Priority);
    let (we, ew) = b.add_road(w, e, vec![LaneSpec::road()], 0, 2.0);
    let (sn, ns) = b.add_road(s, n, vec![LaneSpec::road()], 0, 2.0);
    let shape = [-180.0, -60.0, 60.0, 180.0].map(|y| Vec2::new(0.0, y));
    for l in [sn, ns] {
        let spec = b.link_spec_mut(l);
        spec.shape = if l == sn { shape.to_vec() } else { shape.iter().rev().copied().collect() };
    }
    if bridge {
        // Only one direction gets values: the other takes them reversed.
        let spec = b.link_spec_mut(sn);
        spec.z = vec![0.0, DECK, DECK, 0.0];
        spec.structure = Structure::Bridge;
        b.link_spec_mut(ns).structure = Structure::Bridge;
    }
    (b, [we, ew, sn, ns])
}

#[test]
fn bridge_builds_with_elevation_and_no_plan_crossing() {
    let p = Params::default();
    let (b, [_, _, sn, ns]) = bridge_over_street(true);
    let net = b.build(&p).unwrap();
    assert!(net.has_levels);
    assert!(net.plan_crossings().is_empty(), "{:?}", net.plan_crossings());
    for l in [sn, ns] {
        let link = &net.links[l];
        // Over the street (y = 0) the deck is at full height.
        let (s0, _) = link.reference.project(Vec2::new(0.0, 0.0));
        assert!((link.z_at(s0) - DECK).abs() < 1e-9, "link {l}: z {}", link.z_at(s0));
        for &lane in &link.lanes {
            let ln = &net.lanes[lane];
            assert_eq!(ln.z.len(), ln.geom.points().len());
            assert_eq!(ln.z_at(0.0), 0.0);
            assert_eq!(ln.z_at(ln.length), 0.0);
            let (sm, _) = ln.geom.project(Vec2::new(0.0, 0.0));
            assert!((ln.z_at(sm) - DECK).abs() < 1e-6);
            // Grade on the ramps: 6.5 m over 120 m.
            let g = DECK / 120.0;
            let up = if l == sn { ln.geom.project(Vec2::new(0.0, -120.0)).0 } else { ln.geom.project(Vec2::new(0.0, 120.0)).0 };
            assert!((ln.grade_at(up) - g).abs() < 1e-6, "grade {}", ln.grade_at(up));
        }
    }
    // The street and its junction-free sidewalks stay at grade; the bridge
    // sidewalks rise with the deck.
    let max_walk = net.walk_edges.iter().flat_map(|e| e.z.iter().copied()).fold(0.0, f64::max);
    assert!((max_walk - DECK).abs() < 1e-6, "sidewalk top {max_walk}");
    // Snapshot carries the elevation.
    let sim = Simulation::new(net, p, 1);
    let ns_snap = network_snapshot(&sim);
    assert!(ns_snap.lanes.iter().any(|l| l.elevation.iter().any(|&z| (z - DECK).abs() < 1e-6)));
    assert!(ns_snap.lanes.iter().any(|l| l.structure == Structure::Bridge));
    assert!(ns_snap.walkways.iter().any(|w| !w.elevation.is_empty()));
    assert!(ns_snap.plan_crossings.is_empty());
}

#[test]
fn roads_that_cross_at_one_level_without_a_junction_are_reported() {
    let p = Params::default();
    let (b, [we, _, sn, _]) = bridge_over_street(false);
    let net = b.build(&p).unwrap();
    assert!(!net.has_levels);
    let pc = net.plan_crossings();
    assert_eq!(pc.len(), 1, "{pc:?}");
    assert_eq!((pc[0].a, pc[0].b), (we.min(sn), we.max(sn)));
    assert!(pc[0].pos.distance(Vec2::new(0.0, 0.0)) < 1e-6);
    // A deck too low to be another level is also reported.
    let (mut b, [_, _, sn, _]) = bridge_over_street(true);
    b.link_spec_mut(sn).z = vec![0.0, 2.0, 2.0, 0.0];
    let net = b.build(&p).unwrap();
    assert_eq!(net.plan_crossings().len(), 1);
}

#[test]
fn bad_elevation_input_is_an_error() {
    let p = Params::default();
    let (mut b, [_, _, sn, _]) = bridge_over_street(true);
    b.link_spec_mut(sn).z = vec![0.0, DECK];
    assert!(b.build(&p).is_err());
    let (mut b, [_, _, sn, _]) = bridge_over_street(true);
    b.link_spec_mut(sn).z = vec![0.0, f64::NAN, DECK, 0.0];
    assert!(b.build(&p).is_err());
}

#[test]
fn traffic_on_the_bridge_and_below_does_not_interact() {
    let p = Params::default();
    let (b, [we, ew, sn, ns]) = bridge_over_street(true);
    let net = b.build(&p).unwrap();
    let mut sim = Simulation::new(net, p, 5);
    for (a, c) in [(we, we), (ew, ew), (sn, sn), (ns, ns)] {
        sim.add_flow(VehicleClass::Car, a, c, 700.0, 0.0, 600.0);
        sim.add_flow(VehicleClass::Bicycle, a, c, 100.0, 0.0, 600.0);
    }
    // Walkers along the street sidewalks and along the bridge sidewalks
    // (they pass over each other at the crossing point).
    let near =
        |sim: &Simulation, p: Vec2| sim.net.walk_nodes.iter().min_by(|a, b| a.pos.distance(p).total_cmp(&b.pos.distance(p))).unwrap().id;
    for (from, to) in [
        ((-200.0, 4.25), (200.0, 4.25)),
        ((200.0, -4.25), (-200.0, -4.25)),
        ((4.25, -300.0), (4.25, 300.0)),
        ((-4.25, 300.0), (-4.25, -300.0)),
    ] {
        let (a, c) = (near(&sim, Vec2::new(from.0, from.1)), near(&sim, Vec2::new(to.0, to.1)));
        sim.add_ped_flow(a, c, 400.0, 0.0, 400.0);
    }
    let bridge = ViewBridge::new(&sim);
    let (mut seen_high, mut seen_low_under) = (false, false);
    let mut faults = 0;
    let mut peds_at_crossing = [false; 2];
    while sim.time < 720.0 {
        sim.step();
        let snap = frame_snapshot(&sim);
        let f = bridge.frame(&sim);
        for (av, a) in f.agents.iter().zip(&snap.agents) {
            assert_eq!(av.id, a.id);
            assert_eq!(av.z, a.z, "view z of agent {}", a.id);
            if a.kind == AgentKind::Pedestrian && a.x.abs() < 5.0 && a.y.abs() < 5.0 {
                peds_at_crossing[(a.z.unwrap() > DECK - 0.1) as usize] = true;
            }
            if a.kind == AgentKind::Car {
                let z = a.z.unwrap();
                seen_high |= z > DECK - 0.1 && a.x.abs() < 3.0;
                seen_low_under |= z.abs() < 0.1 && a.x.abs() < 3.0 && a.y.abs() < 3.0;
            }
        }
        faults += find_overlaps(&f).len();
    }
    assert!(seen_high && seen_low_under, "cars were not on both levels at the crossing");
    assert!(peds_at_crossing[0] && peds_at_crossing[1], "walkers were not on both levels at the crossing");
    assert!(sim.stats.ped_arrived > 0);
    assert_eq!(faults, 0);
    let st = &sim.stats;
    assert_eq!(st.overlaps + st.conflict_overlaps + st.ped_conflicts, 0, "{st:?}");
    assert!(st.arrived as f64 > 0.9 * st.spawned as f64 - 60.0, "{st:?}");
}

/// Mean speed (m/s) of vehicles of `class` over the last 100 m of a 600 m
/// climb at `grade` (in plan), released one at a time from standstill.
fn speed_at_top(class: VehicleClass, grade: f64, limit_kmh: f64) -> f64 {
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let m = b.add_node(Vec2::new(600.0, 0.0), NodeControl::Priority);
    let c = b.add_node(Vec2::new(700.0, 0.0), NodeControl::Priority);
    b.set_node_z(m, grade * 600.0);
    b.set_node_z(c, grade * 600.0);
    let lane = if class.is_micro() { LaneSpec::bike() } else { LaneSpec::motor() }.with_speed(limit_kmh / 3.6);
    let l1 = b.add_link(LinkSpec::new(a, m, vec![lane.clone()]));
    let l2 = b.add_link(LinkSpec::new(m, c, vec![lane]));
    let net = b.build(&p).unwrap();
    let mut sim = Simulation::new(net, p, 11);
    let (mut sum, mut n) = (0.0, 0usize);
    for k in 0..20 {
        let lane0 = sim.net.links[l1].lanes[0];
        let id = sim.spawn_vehicle_at(class, vec![l1, l2], lane0, 10.0, 0.0);
        let key = sim.vehicles[id].agent_key;
        let _ = k;
        loop {
            sim.step();
            let v = sim.vehicles.iter().find(|v| v.alive && v.agent_key == key);
            let Some(v) = v else { break };
            if v.lane == lane0 && v.s > sim.net.lanes[lane0].length - 100.0 {
                sum += v.v;
                n += 1;
            }
            if sim.time > 20_000.0 {
                panic!("vehicle did not arrive");
            }
        }
    }
    sum / n as f64
}

#[test]
fn trucks_slow_on_an_upgrade_cars_barely() {
    let flat_truck = speed_at_top(VehicleClass::Truck, 0.0, 80.0);
    let up_truck = speed_at_top(VehicleClass::Truck, 0.05, 80.0);
    let flat_car = speed_at_top(VehicleClass::Car, 0.0, 80.0);
    let up_car = speed_at_top(VehicleClass::Car, 0.05, 80.0);
    // Doc 09 Section 2.2: cars barely notice 3-5 %; trucks slow down.
    assert!(up_car > 0.95 * flat_car, "car {up_car:.1} vs {flat_car:.1} m/s");
    assert!(up_truck < 0.85 * flat_truck, "truck {up_truck:.1} vs {flat_truck:.1} m/s");
    assert!(up_truck > 5.0, "truck crawls at {up_truck:.1} m/s");
}

#[test]
fn riders_climb_at_the_speeds_of_parkin_and_rotheram() {
    let flat = speed_at_top(VehicleClass::Bicycle, 0.0, 30.0);
    let at3 = speed_at_top(VehicleClass::Bicycle, 0.03, 30.0);
    let at7 = speed_at_top(VehicleClass::Bicycle, 0.07, 30.0);
    // Parkin and Rotheram (2010): 6.0 m/s level, 4.8 at 3 %, 3.2 at 7 %
    // (their riders are faster on the level than the default 18 km/h).
    assert!(at3 <= flat + 1e-9 && at7 < at3, "{flat:.2} {at3:.2} {at7:.2}");
    assert!((2.6..=3.9).contains(&at7), "7 %: {at7:.2} m/s");
}

#[test]
fn tunnel_and_flat_networks() {
    // A link marked as a tunnel with elevation: the run works and the
    // snapshot marks vehicles as underground only where they are a full
    // level below the street (not on the portal ramps).
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let c = b.add_node(Vec2::new(600.0, 0.0), NodeControl::Priority);
    let mut spec = LinkSpec::new(a, c, vec![LaneSpec::motor(), LaneSpec::motor()]);
    spec.shape = vec![Vec2::new(150.0, 0.0), Vec2::new(450.0, 0.0)];
    spec.z = vec![-8.0, -8.0];
    spec.structure = Structure::Tunnel;
    let l = b.add_link(spec);
    let net = b.build(&p).unwrap();
    let mut sim = Simulation::new(net, p, 2);
    sim.add_flow(VehicleClass::Car, l, l, 1500.0, 0.0, 300.0);
    let (mut low, mut high) = (false, false);
    while sim.time < 400.0 {
        sim.step();
        for a in frame_snapshot(&sim).agents {
            let z = a.z.unwrap();
            let under = a.flags & traffic_sim::snapshot::FLAG_UNDERGROUND != 0;
            assert_eq!(under, z <= -LEVEL_SEPARATION, "z {z:.2}");
            low |= under;
            high |= !under;
        }
    }
    assert!(low && high);
    assert_eq!(sim.stats.overlaps, 0);
    assert!(sim.stats.arrived > 0);
}

#[test]
fn flat_tunnel_counts_as_levels() {
    // A tunnel with no elevation profile: the network still has levels (the
    // tunnel time gap applies) and its vehicles are underground.
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let c = b.add_node(Vec2::new(400.0, 0.0), NodeControl::Priority);
    let mut spec = LinkSpec::new(a, c, vec![LaneSpec::motor()]);
    spec.structure = Structure::Tunnel;
    let l = b.add_link(spec);
    let net = b.build(&p).unwrap();
    assert!(net.has_levels);
    let mut sim = Simulation::new(net, p, 3);
    sim.add_flow(VehicleClass::Car, l, l, 900.0, 0.0, 120.0);
    let mut seen = 0;
    while sim.time < 200.0 {
        sim.step();
        for a in frame_snapshot(&sim).agents {
            assert_ne!(a.flags & traffic_sim::snapshot::FLAG_UNDERGROUND, 0);
            seen += 1;
        }
    }
    assert!(seen > 0);
    assert!(sim.stats.arrived > 0);
}

#[test]
fn rail_line_elevation() {
    let p = Params::default();
    let mut city = traffic_sim::scenarios::demo_city(p, 1, 60.0);
    let n = city.sim.rail.lines[0].shape.len();
    assert!(city.sim.rail.set_line_elevation(0, vec![1.0; n - 1]).is_err());
    city.sim.rail.set_line_elevation(0, vec![8.0; n]).unwrap();
    assert_eq!(city.sim.rail.line_z_at(0, 10.0), Some(8.0));
    while city.sim.time < 30.0 {
        city.sim.step();
    }
    let trains: Vec<_> = frame_snapshot(&city.sim).agents.into_iter().filter(|a| a.kind == AgentKind::Train).collect();
    assert!(!trains.is_empty());
    for t in trains {
        assert_eq!(t.z, Some(8.0));
        assert_eq!(t.flags & traffic_sim::snapshot::FLAG_UNDERGROUND, 0);
    }
    assert_eq!(network_snapshot(&city.sim).rail_elevations[0], vec![8.0; n]);
}

/// The demo city: the ramp street crosses the freeway on a bridge, the
/// freeway dips into a cut under it, and traffic uses both levels.
#[test]
fn demo_city_overpass_carries_ramp_traffic_over_the_freeway() {
    let mut c = scenarios::demo_city_scaled(Params::default(), 2026, 400.0, 1.0);
    let net = &c.sim.net;
    assert!(net.has_levels);
    assert!(net.plan_crossings().is_empty(), "{:?}", net.plan_crossings());
    assert_eq!(net.links.iter().filter(|l| l.structure == Structure::Bridge).count(), 2);
    let (mut high, mut low) = (0.0f64, 0.0f64);
    while c.sim.time < 400.0 {
        c.step();
        for v in c.sim.vehicles.iter().filter(|v| v.alive) {
            let z = traffic_sim::snapshot::vehicle_z(&c.sim, v);
            high = high.max(z);
            low = low.min(z);
        }
    }
    assert!(high > 1.4, "no vehicle on the overpass (highest {high:.2} m)");
    assert!(low < -3.4, "no vehicle in the freeway cut (lowest {low:.2} m)");
}

/// A helix ramp (like the Lincoln Tunnel approach) passes the same place in
/// plan twice at different heights. Every shape point keeps its elevation:
/// the link and lane profiles rise steadily all the way round.
#[test]
fn helix_keeps_all_elevation_knots() {
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    // 1.5 turns in steps of 10 degrees: the points of the second turn lie
    // exactly above those of the first.
    let (r, turns, rise) = (40.0, 1.5, 10.0);
    let n = 53;
    let at = |k: usize| {
        let a = turns * std::f64::consts::TAU * k as f64 / (n + 1) as f64;
        Vec2::new(r * a.sin(), r * (1.0 - a.cos()))
    };
    let a = b.add_node(Vec2::new(-150.0, 0.0), NodeControl::Priority);
    let start = b.add_node(at(0), NodeControl::Priority);
    let end = b.add_node(at(n + 1), NodeControl::Priority);
    b.set_node_z(end, rise);
    let c = b.add_node(at(n + 1) - Vec2::new(150.0, 0.0), NodeControl::Priority);
    b.set_node_z(c, rise);
    b.add_link(LinkSpec::new(a, start, vec![LaneSpec::motor()]));
    let mut spec = LinkSpec::new(start, end, vec![LaneSpec::motor()]);
    spec.shape = (1..=n).map(at).collect();
    spec.z = (1..=n).map(|k| rise * k as f64 / (n + 1) as f64).collect();
    spec.structure = Structure::Bridge;
    let helix = b.add_link(spec);
    b.add_link(LinkSpec::new(end, c, vec![LaneSpec::motor()]));
    let net = b.build(&p).expect("helix builds");
    let knots = &net.links[helix].z;
    // Shape points inside the end trims are dropped by design; all others stay.
    assert!(knots.len() >= n, "{} knots for {n} shape points", knots.len());
    for w in knots.windows(2) {
        assert!(w[1].0 > w[0].0 && w[1].1 >= w[0].1 - 1e-9, "profile must rise steadily: {w:?}");
    }
    // The lane profile rises steadily too (no jump to the other turn).
    let lane = net.links[helix].lanes[0];
    let z = &net.lanes[lane].z;
    for w in z.windows(2) {
        assert!(w[1] >= w[0] - 1e-9 && w[1] - w[0] < 1.0, "lane profile jumps: {w:?}");
    }
}
