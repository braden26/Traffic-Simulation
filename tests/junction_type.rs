//! The player changes a junction between stop signs and traffic lights.

use traffic_sim::manhattan::midtown_scaled;
use traffic_sim::network::{CrossingControl, Network, NodeControl};
use traffic_sim::scenarios::{demo_city_scaled, demo_city_with, DemoCity, DEMO_ROUNDABOUTS};
use traffic_sim::signals::Aspect;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

/// All of the network but the list of signal groups.
fn text(net: &Network) -> String {
    let mut n = net.clone();
    n.signal_groups.clear();
    serde_json::to_string(&n).unwrap()
}

fn other(c: NodeControl) -> NodeControl {
    if c == NodeControl::Signal {
        NodeControl::AllWayStop
    } else {
        NodeControl::Signal
    }
}

/// Run and check that nobody touches anybody.
fn run(city: &mut DemoCity, seconds: f64, what: &str) {
    let bridge = ViewBridge::new(&city.sim);
    let end = city.sim.time + seconds;
    while city.sim.time < end {
        city.step();
        let touch = find_overlaps(&bridge.frame(&city.sim));
        assert!(touch.is_empty(), "{what} t={}: {touch:?}", city.sim.time);
    }
    let s = &city.sim.stats;
    assert_eq!((s.overlaps, s.conflict_overlaps, s.ped_conflicts, s.red_runs), (0, 0, 0, 0), "{what}");
}

#[test]
fn as_built_again_after_a_change() {
    for (name, mut city) in
        [("demo", demo_city_scaled(Params::default(), 1, 1e6, 1.0)), ("midtown", midtown_scaled(Params::default(), 1, 1e6, 1.0))]
    {
        let sim = &mut city.sim;
        let before = text(&sim.net);
        let nodes: Vec<_> = (0..sim.net.nodes.len()).filter(|&n| sim.can_change_junction(n)).collect();
        println!("{name}: {} junctions can change", nodes.len());
        assert!(nodes.len() >= 10);
        for &n in &nodes {
            let built = sim.net.nodes[n].control;
            sim.set_junction_control(n, other(built)).unwrap();
            assert_eq!(sim.changed_junctions(), [n]);
            assert_ne!(text(&sim.net), before);
            sim.set_junction_control(n, built).unwrap();
            assert!(sim.changed_junctions().is_empty());
            assert!(text(&sim.net) == before, "{name}: junction {n} is not as built");
        }
        assert!(sim.set_junction_control(nodes[0], NodeControl::Roundabout).is_err());
    }
}

#[test]
fn traffic_goes_on_with_the_new_control() {
    let mut city = demo_city_scaled(Params::default(), 2, 1e6, 1.0);
    run(&mut city, 200.0, "as built");
    let nodes: Vec<_> = (0..city.sim.net.nodes.len()).filter(|&n| city.sim.can_change_junction(n)).collect();
    // Two times: the lights become stop signs and the other way round, then
    // back again, all in moving traffic.
    for turn in 0..2 {
        for &n in &nodes {
            let sim = &mut city.sim;
            let new = other(sim.net.nodes[n].control);
            sim.set_junction_control(n, new).unwrap();
            let lights = new == NodeControl::Signal;
            assert_eq!(sim.signal_plan(n).is_ok(), lights);
            for &x in &sim.net.nodes[n].crossings {
                assert_eq!(sim.net.crossings[x].control == CrossingControl::Signal, lights);
                assert_eq!(sim.net.crossings[x].signal_group.is_some(), lights);
            }
            for &c in &sim.net.nodes[n].connectors {
                assert_eq!(sim.net.lanes[c].signal_group.is_some(), lights);
            }
            let at = sim.net.nodes[n].pos;
            let view = ViewBridge::new(sim);
            let heads = view.network().signals.iter().filter(|s| (s.position[0] - at.x).hypot(s.position[1] - at.y) < 25.0).count();
            assert_eq!(heads > 0, lights, "lights on the map at {at:?}");
            run(&mut city, 10.0, "change");
        }
        let arrived = city.sim.stats.arrived;
        run(&mut city, 400.0, "after the changes");
        assert!(city.sim.stats.arrived > arrived + 60, "turn {turn}: {} trips end", city.sim.stats.arrived - arrived);
    }
}

#[test]
fn new_lights_change_and_a_green_wave_comes_back() {
    let mut city = midtown_scaled(Params::default(), 1, 1e6, 0.0);
    let mut same = midtown_scaled(Params::default(), 1, 1e6, 0.0);
    let n = city.sim.signals.controllers[40].node;
    let group = city.sim.net.lanes[city.sim.net.nodes[n].connectors[0]].signal_group.unwrap();
    let step = |a: &mut DemoCity, b: &mut DemoCity, seconds: f64| {
        a.sim.run_for(seconds);
        b.sim.run_for(seconds);
    };
    step(&mut city, &mut same, 33.0);
    city.sim.set_junction_control(n, NodeControl::AllWayStop).unwrap();
    step(&mut city, &mut same, 77.0);
    city.sim.set_junction_control(n, NodeControl::Signal).unwrap();
    let mut greens = 0;
    for _ in 0..120 {
        step(&mut city, &mut same, 1.0);
        let a = city.sim.signals.aspect(group);
        assert_eq!(a, same.sim.signals.aspect(group), "t={}", city.sim.time);
        greens += (a == Aspect::Green) as usize;
    }
    assert!((10..110).contains(&greens), "{greens} s of green");
}

#[test]
fn the_demo_city_with_other_roundabouts() {
    for round in
        [&[][..], &DEMO_ROUNDABOUTS[..], &DEMO_ROUNDABOUTS[1..2], &DEMO_ROUNDABOUTS[2..3], &DEMO_ROUNDABOUTS[3..4], &DEMO_ROUNDABOUTS[4..]]
    {
        let mut city = demo_city_with(Params::default(), 1, 1e6, 1.0, round);
        let rings = city.sim.net.nodes.iter().filter(|n| n.control == NodeControl::Roundabout).count();
        let legs: usize = round.iter().map(|r| if [(3, 2), (0, 2)].contains(r) { 3 } else { 4 }).sum();
        assert_eq!(rings, 2 * legs);
        run(&mut city, 900.0, &format!("{round:?}"));
        let s = &city.sim.stats;
        println!("{round:?}: {} trips, {} end, {} without a route", s.spawned, s.arrived, s.unroutable);
        assert_eq!(s.unroutable, 0);
        assert!(s.arrived as f64 > 0.6 * s.spawned as f64, "{round:?}: {} of {} trips end", s.arrived, s.spawned);
    }
}
