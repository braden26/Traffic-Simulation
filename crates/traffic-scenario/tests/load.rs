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
                control: Control::Priority,
                signal: None,
                crossings: Crossings::None,
            },
            Node {
                id: "b".into(),
                x: 200.0,
                y: 0.0,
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
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    });
    s.nodes.push(Node {
        id: "d".into(),
        x: 200.0,
        y: 300.0,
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
        control: Control::Priority,
        signal: None,
        crossings: Crossings::None,
    });
    s.nodes.push(Node {
        id: "d".into(),
        x: 100.0,
        y: 0.0,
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

#[test]
fn degenerate_geometry_and_non_finite_coords_return_errors() {
    // Coincident road nodes should return a build error, not panic.
    let mut s = base();
    s.nodes[1].x = s.nodes[0].x;
    s.nodes[1].y = s.nodes[0].y;
    assert!(!errors(&s).is_empty());

    // Duplicate rail line points should return an error, not panic.
    let mut s = base();
    s.rail_lines.push(RailLine {
        name: "M".into(),
        points: vec![[10.0, 10.0], [10.0, 10.0]],
        signalling: Signalling::MovingBlock,
        speed_kmh: 60.0,
        stations: vec![],
        trains: 1,
        train_length: 75.0,
        train_capacity: 600,
        door_streams: 12,
    });
    assert!(!errors(&s).is_empty());

    // Non-finite pedestrian flow coordinates should return an error.
    let mut s = base();
    s.pedestrian_flows.push(PedFlow {
        from: [f64::NAN, 4.0],
        to: [200.0, 4.0],
        per_hour: 60.0,
        start: 0.0,
        end: None,
    });
    assert_error(&s, "pedestrian_flows[0].from", "finite");
}
