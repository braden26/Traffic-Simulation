//! Scenario loader tests: the sample files run clean, and each kind of bad
//! input gives an error at the right path instead of a panic.

use traffic_scenario::format::*;
use traffic_scenario::{check, load, parse, Recorder, Scenario, Severity};
use traffic_sim::Params;

fn samples() -> Vec<(String, String)> {
    let dir = concat!(env!("CARGO_MANIFEST_DIR"), "/../../scenarios");
    let mut out = vec![];
    for e in std::fs::read_dir(dir).expect("scenarios/ exists") {
        let p = e.unwrap().path();
        if p.extension().and_then(|x| x.to_str()) == Some("json") {
            out.push((
                p.display().to_string(),
                std::fs::read_to_string(&p).unwrap(),
            ));
        }
    }
    assert!(!out.is_empty());
    out
}

#[test]
fn sample_scenarios_load_and_run_clean() {
    for (name, text) in samples() {
        let s = parse(&text).unwrap_or_else(|e| panic!("{name}: {e}"));
        let problems = check(&s, &Params::default());
        assert!(problems.is_empty(), "{name}: {problems:?}");
        let mut run = load(&s, Params::default()).unwrap();
        run.warm_up = 0.0;
        run.duration = 90.0;
        let mut rec = Recorder::new(run, Vec::new());
        while !rec.done() {
            rec.advance(30.0).unwrap();
        }
        let (bytes, sum) = rec.finish().unwrap();
        assert!(!bytes.is_empty());
        assert_eq!(sum.overlap_faults, 0, "{name}: {sum:?}");
        assert_eq!(sum.conflict_overlaps, 0, "{name}: {sum:?}");
        assert!(sum.vehicles_spawned > 0, "{name}: {sum:?}");
    }
}

#[test]
fn same_file_same_result() {
    let (_, text) = samples().remove(0);
    let s = parse(&text).unwrap();
    let hash = || {
        let mut run = load(&s, Params::default()).unwrap();
        while run.sim.time < 60.0 {
            run.step();
        }
        run.sim.state_hash()
    };
    assert_eq!(hash(), hash());
}

#[test]
fn round_trip_keeps_the_scenario() {
    for (name, text) in samples() {
        let s = parse(&text).unwrap();
        let again = parse(&serde_json::to_string(&s).unwrap()).unwrap();
        assert_eq!(s, again, "{name}");
    }
}

/// Two nodes and one two-way road "r" from "a" (0,0) to "b" (200,0).
fn base() -> Scenario {
    let lane = |kind| Lane {
        kind,
        speed_kmh: None,
        width: None,
    };
    Scenario {
        nodes: vec![
            Node {
                id: "a".into(),
                x: 0.0,
                y: 0.0,
                z: 0.0,
                control: Control::Priority,
                signal: None,
                crossings: Crossings::None,
            },
            Node {
                id: "b".into(),
                x: 200.0,
                y: 0.0,
                z: 0.0,
                control: Control::Priority,
                signal: None,
                crossings: Crossings::None,
            },
        ],
        roads: vec![Road {
            id: "r".into(),
            from: "a".into(),
            to: "b".into(),
            shape: vec![],
            forward: vec![lane(LaneType::Road)],
            backward: vec![lane(LaneType::Road)],
            priority: 0,
            sign_forward: Sign::Yield,
            sign_backward: Sign::Yield,
            sidewalk: 2.0,
        }],
        ..Scenario::default()
    }
}

fn fwd(road: &str) -> RoadRef {
    RoadRef {
        road: road.into(),
        dir: Dir::Forward,
    }
}

fn errors(s: &Scenario) -> Vec<(String, String)> {
    check(s, &Params::default())
        .into_iter()
        .filter(|p| p.severity == Severity::Error)
        .map(|p| (p.path, p.message))
        .collect()
}

fn assert_error(s: &Scenario, path: &str, contains: &str) {
    let e = errors(s);
    assert!(
        e.iter().any(|(p, m)| p == path && m.contains(contains)),
        "expected error at {path} with \"{contains}\", got {e:?}"
    );
}

#[test]
fn base_is_clean() {
    assert!(errors(&base()).is_empty());
}

#[test]
fn unknown_and_duplicate_ids() {
    let mut s = base();
    s.roads[0].to = "zz".into();
    assert_error(&s, "roads[0].to", "unknown node");
    let mut s = base();
    s.nodes[1].id = "a".into();
    assert_error(&s, "nodes[1].id", "duplicate");
}

#[test]
fn one_way_has_no_backward_direction() {
    let mut s = base();
    s.roads[0].backward.clear();
    s.flows.push(Flow {
        class: VehicleClass::Car,
        from: RoadRef {
            road: "r".into(),
            dir: Dir::Backward,
        },
        to: fwd("r"),
        per_hour: 100.0,
        start: 0.0,
        end: None,
    });
    assert_error(
        &s,
        "flows[0].from.dir",
        "no lanes in the backward direction",
    );
}

#[test]
fn class_must_fit_a_lane() {
    let mut s = base();
    s.flows.push(Flow {
        class: VehicleClass::Tram,
        from: fwd("r"),
        to: fwd("r"),
        per_hour: 10.0,
        start: 0.0,
        end: None,
    });
    assert_error(&s, "flows[0].class", "allows a tram");
}

#[test]
fn signal_crossings_need_a_signal_junction() {
    let mut s = base();
    s.nodes[0].crossings = Crossings::Signal;
    assert_error(&s, "nodes[0].crossings", "signal junction");
}

#[test]
fn no_route_is_an_error() {
    // Second road not connected to the first.
    let mut s = base();
    s.nodes.push(Node {
        id: "c".into(),
        x: 0.0,
        y: 300.0,
        z: 0.0,
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    });
    s.nodes.push(Node {
        id: "d".into(),
        x: 200.0,
        y: 300.0,
        z: 0.0,
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    });
    let mut r2 = s.roads[0].clone();
    r2.id = "r2".into();
    r2.from = "c".into();
    r2.to = "d".into();
    s.roads.push(r2);
    s.flows.push(Flow {
        class: VehicleClass::Car,
        from: fwd("r"),
        to: fwd("r2"),
        per_hour: 100.0,
        start: 0.0,
        end: None,
    });
    assert_error(&s, "flows[0]", "no route");
}

#[test]
fn stop_must_be_on_the_route() {
    let mut s = base();
    s.stops.push(Stop {
        id: "s".into(),
        name: String::new(),
        at: RoadRef {
            road: "r".into(),
            dir: Dir::Backward,
        },
        lane: 0,
        pos: 0.5,
        bay: false,
    });
    s.lines.push(Line {
        name: "1".into(),
        class: VehicleClass::Bus,
        route: vec![fwd("r")],
        stops: vec!["s".into()],
        headway: 120.0,
        first_departure: 0.0,
        demand_per_hour: 60.0,
        capacity: None,
        seats: None,
        door_streams: None,
        fare: None,
        signal_priority: true,
    });
    assert_error(&s, "lines[0].stops[0]", "not on the route");
}

#[test]
fn pedestrians_need_a_sidewalk_nearby() {
    let mut s = base();
    s.pedestrian_flows.push(PedFlow {
        from: [0.0, 500.0],
        to: [200.0, 4.0],
        per_hour: 60.0,
        start: 0.0,
        end: None,
    });
    assert_error(&s, "pedestrian_flows[0].from", "no sidewalk");
    let mut s = base();
    s.pedestrian_flows.push(PedFlow {
        from: [0.0, 4.0],
        to: [200.0, 4.0],
        per_hour: 60.0,
        start: 0.0,
        end: None,
    });
    assert!(errors(&s).is_empty(), "{:?}", errors(&s));
}

#[test]
fn overlapping_placed_vehicles_are_errors() {
    let mut s = base();
    for _ in 0..2 {
        s.vehicles.push(PlacedVehicle {
            class: VehicleClass::Car,
            at: fwd("r"),
            lane: 0,
            pos: 0.5,
            speed_kmh: 0.0,
            to: None,
        });
    }
    assert_error(&s, "vehicles[0]", "overlaps");
    s.vehicles[1].pos = 0.8;
    assert!(errors(&s).is_empty(), "{:?}", errors(&s));
}

#[test]
fn short_road_error_names_the_road() {
    let mut s = base();
    s.nodes[1].x = 3.0;
    s.nodes[1].control = Control::Signal;
    s.nodes.push(Node {
        id: "c".into(),
        x: 3.0,
        y: 100.0,
        z: 0.0,
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    });
    s.nodes.push(Node {
        id: "d".into(),
        x: 100.0,
        y: 0.0,
        z: 0.0,
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    });
    for (id, to) in [("r2", "c"), ("r3", "d")] {
        let mut r = s.roads[0].clone();
        r.id = id.into();
        r.from = "b".into();
        r.to = to.into();
        s.roads.push(r);
    }
    let e = errors(&s);
    assert!(
        e.iter()
            .any(|(_, m)| m.contains("road \"r\"") && m.contains("too short")),
        "{e:?}"
    );
}

#[test]
fn bad_files_are_errors_not_panics() {
    assert!(parse("{").is_err());
    assert!(parse(r#"{"nodes": [], "rodes": []}"#)
        .unwrap_err()
        .message
        .contains("rodes"));
    let mut s = base();
    s.version = 99;
    assert_error(&s, "version", "newer");
    let mut s = base();
    s.duration = f64::NAN;
    assert_error(&s, "duration", "more than 0");
}

#[test]
fn rail_line_needs_room_for_its_trains() {
    let mut s = base();
    s.rail_lines.push(RailLine {
        name: "M".into(),
        points: vec![[0.0, -50.0], [100.0, -50.0]],
        signalling: Signalling::MovingBlock,
        speed_kmh: 60.0,
        stations: vec![],
        trains: 2,
        train_length: 75.0,
        train_capacity: 600,
        door_streams: 12,
    });
    assert_error(&s, "rail_lines[0].points", "twice the train length");
    s.rail_lines[0].points[1] = [600.0, -50.0];
    assert!(errors(&s).is_empty(), "{:?}", errors(&s));
}

#[test]
fn opposite_sidewalks_need_a_crossing() {
    let mut s = base();
    s.pedestrian_flows.push(PedFlow {
        from: [0.0, 4.0],
        to: [200.0, -4.0],
        per_hour: 60.0,
        start: 0.0,
        end: None,
    });
    assert_error(&s, "pedestrian_flows[0]", "no walking path");
}

fn warnings(s: &Scenario) -> Vec<(String, String)> {
    check(s, &Params::default())
        .into_iter()
        .filter(|p| p.severity == Severity::Warning)
        .map(|p| (p.path, p.message))
        .collect()
}

fn assert_warning(s: &Scenario, path: &str, contains: &str) {
    let w = warnings(s);
    assert!(
        w.iter().any(|(p, m)| p == path && m.contains(contains)),
        "expected warning at {path} with \"{contains}\", got {w:?}"
    );
}

fn node(id: &str, x: f64, y: f64) -> Node {
    Node {
        id: id.into(),
        x,
        y,
        z: 0.0,
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    }
}

fn rail(points: Vec<[f64; 2]>) -> RailLine {
    RailLine {
        name: String::new(),
        points,
        signalling: Signalling::MovingBlock,
        speed_kmh: 60.0,
        stations: vec![],
        trains: 1,
        train_length: 50.0,
        train_capacity: 600,
        door_streams: 12,
    }
}

#[test]
fn nodes_at_one_place_are_errors_not_panics() {
    // A road between two nodes at one place used to panic in the core.
    let mut s = base();
    s.nodes[1].x = 0.0;
    assert_error(&s, "nodes[1]", "same place");
    assert_error(&s, "roads[0]", "no length");
    // Also without a road between them.
    let mut s = base();
    s.nodes.push(node("c", 200.2, 0.1));
    assert_error(&s, "nodes[2]", "same place as node \"b\"");
}

#[test]
fn rail_line_geometry_is_checked() {
    let mut s = base();
    s.rail_lines.push(rail(vec![[0.0, -50.0], [0.0, -50.0]]));
    assert_error(&s, "rail_lines[0].points", "two different points");
    // Repeated points (a double-click) are dropped: this line is fine.
    s.rail_lines[0] = rail(vec![
        [0.0, -50.0],
        [300.0, -50.0],
        [300.0, -50.0],
        [600.0, -50.0],
    ]);
    assert!(errors(&s).is_empty(), "{:?}", errors(&s));
    // Out and back on itself: the two tracks would lie on each other.
    s.rail_lines[0] = rail(vec![[0.0, -50.0], [300.0, -50.0], [0.0, -50.5]]);
    assert_error(&s, "rail_lines[0].points", "turns back");
    // A figure of eight crosses itself; two lines cross each other.
    s.rail_lines[0] = rail(vec![
        [0.0, -100.0],
        [300.0, -400.0],
        [300.0, -100.0],
        [0.0, -400.0],
    ]);
    assert_warning(&s, "rail_lines[0].points", "crosses itself");
    s.rail_lines[0] = rail(vec![[0.0, -100.0], [600.0, -100.0]]);
    s.rail_lines
        .push(rail(vec![[300.0, 100.0], [300.0, -400.0]]));
    assert_warning(&s, "rail_lines[1].points", "crosses rail line 1");
}

/// Square loop a-b-c-d of two-way roads with a short road out of each
/// corner, and stops "s1" on a-b and "s2" on c-d.
fn square() -> Scenario {
    let mut s = Scenario::default();
    for (id, x, y) in [
        ("a", 0.0, 0.0),
        ("b", 200.0, 0.0),
        ("c", 200.0, 200.0),
        ("d", 0.0, 200.0),
        ("a2", -60.0, -60.0),
        ("b2", 260.0, -60.0),
        ("c2", 260.0, 260.0),
        ("d2", -60.0, 260.0),
    ] {
        s.nodes.push(node(id, x, y));
    }
    let mut road = base().roads.remove(0);
    road.sidewalk = 0.0;
    for (id, from, to) in [
        ("ab", "a", "b"),
        ("bc", "b", "c"),
        ("cd", "c", "d"),
        ("da", "d", "a"),
        ("a2", "a2", "a"),
        ("b2", "b2", "b"),
        ("c2", "c2", "c"),
        ("d2", "d2", "d"),
    ] {
        let mut r = road.clone();
        r.id = id.into();
        r.from = from.into();
        r.to = to.into();
        s.roads.push(r);
    }
    for (id, at) in [("s1", "ab"), ("s2", "cd")] {
        s.stops.push(Stop {
            id: id.into(),
            name: String::new(),
            at: fwd(at),
            lane: 0,
            pos: 0.5,
            bay: false,
        });
    }
    s
}

fn bus_line(route: &[&str], stops: &[&str]) -> Line {
    Line {
        name: String::new(),
        class: VehicleClass::Bus,
        route: route.iter().map(|r| fwd(r)).collect(),
        stops: stops.iter().map(|x| x.to_string()).collect(),
        headway: 60.0,
        first_departure: 0.0,
        demand_per_hour: 360.0,
        capacity: None,
        seats: None,
        door_streams: None,
        fare: None,
        signal_priority: true,
    }
}

#[test]
fn loop_route_keeps_the_stop_order() {
    // Twice round the loop: the stops are served on both passes, in list
    // order (review finding E6: they were sorted into the first pass).
    let mut s = square();
    s.lines.push(bus_line(
        &["ab", "bc", "cd", "da", "ab", "bc", "cd"],
        &["s1", "s2", "s1", "s2"],
    ));
    assert!(warnings(&s).is_empty(), "{:?}", warnings(&s));
    let run = load(&s, Params::default()).unwrap();
    let names: Vec<&str> = run.sim.lines[0]
        .stops
        .iter()
        .map(|&k| run.sim.stops[k].name.as_str())
        .collect();
    assert_eq!(names, ["s1", "s2", "s1", "s2"]);
    // Out of order: a warning, and the stops are sorted along the route.
    s.lines[0].stops = vec!["s2".into(), "s1".into()];
    s.lines[0].route.truncate(3);
    assert_warning(&s, "lines[0].stops", "not in route order");
}

#[test]
fn line_stop_lists_are_checked() {
    let mut s = square();
    s.lines.push(bus_line(&["ab", "bc", "cd"], &[]));
    assert_warning(&s, "lines[0].stops", "no stops");
    s.lines[0].stops = vec!["s1".into(), "s1".into(), "s2".into()];
    assert_warning(&s, "lines[0].stops[1]", "twice in a row");
    // The repeat counts once; the terminus (s2) gets no waiting passengers.
    let run = load(&s, Params::default()).unwrap();
    assert_eq!(run.sim.lines[0].stops.len(), 2);
    let s2 = run.sim.lines[0].stops[1];
    assert!(
        run.sim.stops[s2].arrival_rate.is_empty(),
        "{:?}",
        run.sim.stops[s2].arrival_rate
    );
    let s1 = run.sim.lines[0].stops[0];
    assert_eq!(run.sim.stops[s1].arrival_rate.len(), 1);
}

#[test]
fn times_after_the_end_of_the_run_are_warnings() {
    let mut s = base();
    s.duration = 100.0;
    s.flows.push(Flow {
        class: VehicleClass::Car,
        from: fwd("r"),
        to: fwd("r"),
        per_hour: 100.0,
        start: 150.0,
        end: None,
    });
    s.trips.push(Trip {
        class: VehicleClass::Car,
        from: fwd("r"),
        to: fwd("r"),
        depart: 100.0,
    });
    assert!(errors(&s).is_empty(), "{:?}", errors(&s));
    assert_warning(&s, "flows[0].start", "after the end of the run");
    assert_warning(&s, "trips[0].depart", "after the end of the run");
}

#[test]
fn header_warnings() {
    let mut s = base();
    s.seed = traffic_scenario::MAX_EXACT_SEED + 1;
    s.frame_interval = 0.6;
    assert_warning(&s, "seed", "2^53");
    assert_warning(&s, "frame_interval", "every 0.5 s");
    let mut s = base();
    s.duration = 86400.0;
    s.frame_interval = 0.25;
    assert_warning(&s, "duration", "memory");
}

#[test]
fn bad_points_in_code_are_errors_not_panics() {
    // JSON cannot hold NaN, but the Rust API can.
    let mut s = base();
    s.pedestrian_trips.push(PedTrip {
        from: [f64::NAN, 0.0],
        to: [200.0, 4.0],
        depart: 0.0,
    });
    assert_error(&s, "pedestrian_trips[0].from", "finite");
}

#[test]
fn huge_coordinates_are_errors_not_panics() {
    // Finite but huge: the same-place check cast these to cell keys and
    // overflowed (a panic in debug builds).
    let mut s = base();
    s.nodes[0].x = 1e19;
    s.nodes[1].x = 1e19;
    assert_error(&s, "nodes[0]", "within 10 000 km");
    let mut s = base();
    s.rail_lines.push(rail(vec![[0.0, -50.0], [1e300, -50.0]]));
    assert_error(&s, "rail_lines[0].points", "within 10 000 km");
}

#[test]
fn roads_that_meet_without_a_junction_are_warnings() {
    let road = |id: &str, from: &str, to: &str| Road {
        id: id.into(),
        from: from.into(),
        to: to.into(),
        ..base().roads[0].clone()
    };
    let with = |x0: f64, y0: f64, x1: f64, y1: f64| {
        let mut s = base();
        s.nodes.push(node("c", x0, y0));
        s.nodes.push(node("d", x1, y1));
        s.roads.push(road("q", "c", "d"));
        s
    };
    // The street crosses "r" (y = 0, two lanes of 3.25 m on each side).
    assert_warning(
        &with(100.0, -80.0, 100.0, 80.0),
        "roads[1]",
        "meets road \"r\" at (100, 0)",
    );
    // It ends on the near lane of "r".
    assert_warning(
        &with(100.0, -80.0, 100.0, -2.0),
        "roads[1]",
        "without a junction",
    );
    // It ends beside "r", or passes its end.
    for s in [
        with(100.0, -80.0, 100.0, -9.0),
        with(230.0, -80.0, 230.0, 80.0),
    ] {
        assert_eq!(warnings(&s), vec![], "no road is crossed");
    }
    // A junction at the crossing.
    let mut s = with(100.0, -80.0, 100.0, 80.0);
    s.nodes.push(node("m", 100.0, 0.0));
    s.roads = vec![
        road("r", "a", "m"),
        road("r2", "m", "b"),
        road("q", "c", "m"),
        road("q2", "m", "d"),
    ];
    assert_eq!(warnings(&s), vec![]);
    // Two streets of the same grid: one message with the number of roads.
    let mut s = with(100.0, -80.0, 100.0, 80.0);
    s.nodes.push(node("e", 0.0, 40.0));
    s.nodes.push(node("f", 200.0, 40.0));
    s.roads.insert(0, road("t", "e", "f"));
    assert_warning(&s, "roads[2]", "(and 1 more road)");
    // A road that goes round and crosses itself.
    let mut s = base();
    s.roads[0].shape = vec![
        [120.0, 0.0],
        [120.0, 60.0],
        [60.0, 60.0],
        [60.0, -60.0],
        [200.0, -60.0],
    ];
    assert_warning(&s, "roads[0]", "meets itself at (60, 0)");
}

/// Two streets that cross at the origin; the second one is `z` m high there.
fn over(z: f64) -> Scenario {
    let text = format!(
        r#"{{"nodes":[{{"id":"a","x":-300,"y":0}},{{"id":"b","x":300,"y":0}},
        {{"id":"c","x":0,"y":-200}},{{"id":"d","x":0,"y":-50,"z":{z}}},{{"id":"e","x":0,"y":50,"z":{z}}},{{"id":"f","x":0,"y":200}}],
        "roads":[{{"id":"r1","from":"a","to":"b","forward":[{{}}],"backward":[{{}}],"sidewalk":2}},
        {{"id":"r2","from":"c","to":"d","forward":[{{}}],"backward":[{{}}],"sidewalk":2}},
        {{"id":"r3","from":"d","to":"e","forward":[{{}}],"backward":[{{}}],"sidewalk":2}},
        {{"id":"r4","from":"e","to":"f","forward":[{{}}],"backward":[{{}}],"sidewalk":2}}],
        "flows":[{{"from":{{"road":"r1"}},"to":{{"road":"r1"}},"per_hour":600}},
        {{"from":{{"road":"r2"}},"to":{{"road":"r4"}},"per_hour":600}}]}}"#
    );
    parse(&text).unwrap()
}

#[test]
fn bridges_and_tunnels_cross_without_a_junction() {
    use traffic_sim::network::Structure;
    for (z, structure) in [(6.0, Structure::Bridge), (-6.0, Structure::Tunnel)] {
        let run = load(&over(z), Params::default()).unwrap();
        assert!(run.warnings.is_empty(), "{:?}", run.warnings);
        assert!(run.sim.net.plan_crossings().is_empty());
        let of = |road: &str| {
            let (_, &l) = run.links.iter().find(|(r, _)| r.road == road).unwrap();
            run.sim.net.links[l].structure
        };
        assert_eq!(of("r3"), structure);
        assert_eq!(
            (of("r1"), of("r2")),
            (Structure::AtGrade, Structure::AtGrade)
        );
        let mut r = Recorder::new(run, Vec::new());
        while !r.done() {
            r.advance(60.0).unwrap();
        }
        let s = r.finish().unwrap().1;
        assert!(s.vehicles_arrived > 50, "{s:?}");
        assert_eq!((s.overlap_faults, s.junctions.len()), (0, 0), "{s:?}");
    }
    // Too low for a truck below it, and on the ground.
    for (z, text) in [(3.0, "needs 4.5 m"), (0.0, "without a junction")] {
        let run = load(&over(z), Params::default()).unwrap();
        assert!(
            run.warnings.iter().any(|p| p.message.contains(text)),
            "{:?}",
            run.warnings
        );
    }
    // Grades: 14 m in 150 m is steep, 40 m is refused.
    let steep = load(&over(14.0), Params::default()).unwrap();
    assert!(steep
        .warnings
        .iter()
        .any(|p| p.message.contains("trucks go slowly")));
    let e = load(&over(40.0), Params::default()).err().unwrap();
    assert!(
        e.iter().any(|p| p.message.contains("the limit is 25 %")),
        "{e:?}"
    );
}

#[test]
fn turn_bans() {
    // A crossroads: west, east, north and south roads, all towards "m".
    let mut s = base();
    s.nodes[1].id = "m".into();
    s.roads.clear();
    for (id, x, y) in [
        ("w", 0.0, 0.0),
        ("e", 400.0, 0.0),
        ("n", 200.0, 200.0),
        ("s", 200.0, -200.0),
    ] {
        let mut n = base().nodes.remove(0);
        (n.id, n.x, n.y) = (format!("end_{id}"), x, y);
        s.nodes.push(n);
        let mut r = base().roads.remove(0);
        (r.id, r.from, r.to) = (id.into(), format!("end_{id}"), "m".into());
        s.roads.push(r);
    }
    s.nodes.remove(0);
    let ban = |from: &str, to: &str| TurnBan {
        node: "m".into(),
        from: from.into(),
        to: to.into(),
    };
    let back = |road: &str| RoadRef {
        road: road.into(),
        dir: Dir::Backward,
    };
    let flow = |class| Flow {
        class,
        from: fwd("w"),
        to: back("n"),
        per_hour: 60.0,
        start: 0.0,
        end: None,
    };
    s.flows = vec![flow(VehicleClass::Car), flow(VehicleClass::Bicycle)];
    assert_eq!(errors(&s), vec![]);
    s.turn_bans = vec![ban("w", "n")];
    let e = errors(&s);
    assert!(
        e.len() == 1 && e[0].0 == "flows[0]",
        "cars have no route, bicycles have one: {e:?}"
    );
    s.flows.clear();
    assert_eq!(errors(&s), vec![]);
    // The file keeps them.
    let text = serde_json::to_string(&s).unwrap();
    assert_eq!(parse(&text).unwrap().turn_bans, s.turn_bans);

    s.turn_bans = vec![ban("w", "n"), ban("w", "x")];
    assert_error(&s, "turn_bans[1]", "do not meet");
    s.turn_bans = vec![ban("w", "n"), ban("w", "e"), ban("w", "s")];
    assert_error(&s, "turn_bans", "no way on");
    // No effect: a warning.
    s.turn_bans = vec![ban("w", "w"), ban("n", "s")];
    s.roads[3].backward.clear();
    let p = check(&s, &Params::default());
    let at: Vec<_> = p.iter().map(|p| (p.severity, p.path.as_str())).collect();
    assert_eq!(
        at,
        [
            (Severity::Warning, "turn_bans[0]"),
            (Severity::Warning, "turn_bans[1]")
        ],
        "{p:?}"
    );
}
