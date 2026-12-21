//! The view mapping (src/view.rs) of roads on more than one level.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, LinkSpec, NetworkBuilder, NodeControl, Structure};
use traffic_sim::snapshot::frame_snapshot;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::{ViewBridge, SUBWAY_DEPTH};
use traffic_sim::{Params, Simulation};
use traffic_view_api::{find_overlaps, AgentKind, LaneKind, StopKind, StructureKind};

const DECK: f64 = 6.5;

/// A street (west-east) and a road (south-north) that crosses it on a
/// bridge (deck 6.5 m), or at the same level when `bridge` is false.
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
        b.link_spec_mut(sn).z = vec![0.0, DECK, DECK, 0.0];
        b.link_spec_mut(sn).structure = Structure::Bridge;
        b.link_spec_mut(ns).structure = Structure::Bridge;
    }
    (b, [we, ew, sn, ns])
}

#[test]
fn bridge_network_maps_heights_and_structures() {
    let p = Params::default();
    let (b, _) = bridge_over_street(true);
    let sim = Simulation::new(b.build(&p).unwrap(), p, 1);
    let net = ViewBridge::new(&sim).network().clone();
    let decks: Vec<_> = net.lanes.iter().filter(|l| l.structure == Some(StructureKind::Bridge)).collect();
    assert!(!decks.is_empty());
    for l in &decks {
        let z = l.elevation.as_ref().expect("bridge lane has elevation");
        assert_eq!(z.len(), l.points.len());
        assert!(z.iter().any(|z| (z - DECK).abs() < 1e-6));
    }
    // The street stays at ground level (no elevation written for it).
    assert!(net.lanes.iter().any(|l| l.kind == LaneKind::Road && l.elevation.is_none()));
    // Sidewalks on the bridge rise with it.
    assert!(net
        .lanes
        .iter()
        .any(|l| l.kind == LaneKind::Sidewalk && l.elevation.as_ref().is_some_and(|z| z.iter().any(|z| *z > DECK - 0.1))));
    assert!(net.plan_crossings.is_empty());
    // A sign or signal at deck height carries it.
    for s in &net.signs {
        assert!(s.z.is_none_or(|z| z.is_finite() && z != 0.0));
    }
}

#[test]
fn roads_crossing_at_one_level_are_marked() {
    let p = Params::default();
    let (b, _) = bridge_over_street(false);
    let sim = Simulation::new(b.build(&p).unwrap(), p, 1);
    let net = ViewBridge::new(&sim).network().clone();
    assert_eq!(net.plan_crossings.len(), 1);
    let q = net.plan_crossings[0];
    assert!(q[0].hypot(q[1]) < 1e-6);
    assert!(net.lanes.iter().all(|l| l.elevation.is_none() && l.structure.is_none()));
}

#[test]
fn agent_heights_come_from_the_core_and_levels_do_not_overlap() {
    let p = Params::default();
    let (b, [we, ew, sn, ns]) = bridge_over_street(true);
    let mut sim = Simulation::new(b.build(&p).unwrap(), p, 5);
    for l in [we, ew, sn, ns] {
        sim.add_flow(VehicleClass::Car, l, l, 700.0, 0.0, 300.0);
    }
    let bridge = ViewBridge::new(&sim);
    let (mut high, mut faults, mut checked) = (false, 0, 0);
    while sim.time < 400.0 {
        sim.step();
        let snap = frame_snapshot(&sim);
        let f = bridge.frame(&sim);
        for (av, a) in f.agents.iter().zip(&snap.agents) {
            assert_eq!(av.id, a.id);
            // The network has levels: every road user has a core height.
            assert!(a.z.is_some());
            assert_eq!(av.z, a.z);
            if let Some(z) = av.z {
                high |= z > DECK - 0.1;
                checked += 1;
            }
        }
        faults += find_overlaps(&f).len();
    }
    assert!(high && checked > 100);
    assert_eq!(faults, 0, "cars on the deck and below must not count as overlaps");
}

#[test]
fn tunnel_lanes_are_marked_and_their_cars_are_low() {
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let c = b.add_node(Vec2::new(600.0, 0.0), NodeControl::Priority);
    let mut spec = LinkSpec::new(a, c, vec![LaneSpec::motor()]);
    spec.shape = vec![Vec2::new(150.0, 0.0), Vec2::new(450.0, 0.0)];
    spec.z = vec![-8.0, -8.0];
    spec.structure = Structure::Tunnel;
    let l = b.add_link(spec);
    let mut sim = Simulation::new(b.build(&p).unwrap(), p, 2);
    sim.add_flow(VehicleClass::Car, l, l, 900.0, 0.0, 200.0);
    let bridge = ViewBridge::new(&sim);
    assert!(bridge.network().lanes.iter().any(|l| l.structure == Some(StructureKind::Tunnel)));
    let mut low = false;
    while sim.time < 120.0 {
        sim.step();
        for a in bridge.frame(&sim).agents {
            low |= a.z.is_some_and(|z| z < -4.0);
        }
    }
    assert!(low);
}

#[test]
fn rail_line_heights_and_stations() {
    let p = Params::default();
    // Without elevation: subway lines and subway stations, as before.
    let city = traffic_sim::scenarios::demo_city(p.clone(), 1, 60.0);
    let net = ViewBridge::new(&city.sim).network().clone();
    let rail: Vec<_> = net.lanes.iter().filter(|l| l.kind == LaneKind::Rail).collect();
    assert!(!rail.is_empty());
    for l in &rail {
        assert!(l.elevation.as_ref().unwrap().iter().all(|z| *z == SUBWAY_DEPTH));
    }
    assert!(net.stops.iter().any(|s| s.kind == StopKind::Subway));
    // An elevated line: rail stations at deck height, trains above ground.
    let mut city = traffic_sim::scenarios::demo_city(p, 1, 60.0);
    let n = city.sim.rail.lines[0].shape.len();
    city.sim.rail.set_line_elevation(0, vec![8.0; n]).unwrap();
    let bridge = ViewBridge::new(&city.sim);
    let net = bridge.network();
    assert!(net.lanes.iter().any(|l| l.kind == LaneKind::Rail && l.elevation.as_deref() == Some(&vec![8.0; n][..])));
    let el: Vec<_> = net.stops.iter().filter(|s| s.kind == StopKind::Rail).collect();
    assert!(!el.is_empty());
    assert!(el.iter().all(|s| s.z == Some(8.0)));
    while city.sim.time < 30.0 {
        city.sim.step();
    }
    let f = bridge.frame(&city.sim);
    // Trains of line 0 are at 8 m; other lines (if any) stay subway lines.
    let trains: Vec<_> = f.agents.iter().filter(|a| a.kind == AgentKind::Train).collect();
    assert!(trains.iter().any(|a| a.z == Some(8.0)));
    assert!(trains.iter().all(|a| a.z == Some(8.0) || a.z == Some(SUBWAY_DEPTH)));
}
