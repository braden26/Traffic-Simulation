//! The delay and queue table: known cases.

use traffic_scenario::{level_of_service, load, parse, JunctionReport, Live, Recorder};
use traffic_sim::Params;

/// A plus junction with 300 m arms; `per_hour` cars on each arm go straight on.
fn cross(control: &str, per_hour: [f64; 4]) -> String {
    let road = |id: &str| {
        format!(
            r#"{{"id":"{id}","from":"{id}0","to":"c","forward":[{{}}],"backward":[{{}}],"priority":{}}}"#,
            (id == "w" || id == "e") as i32
        )
    };
    let flow = |a: &str, b: &str, n: f64| {
        format!(
            r#"{{"from":{{"road":"{a}"}},"to":{{"road":"{b}","dir":"backward"}},"per_hour":{n}}}"#
        )
    };
    let [w, e, s, n] = per_hour;
    format!(
        r#"{{"duration":900,"warm_up":120,"nodes":[{{"id":"c","x":0,"y":0,"control":"{control}"}},
        {{"id":"w0","x":-300,"y":0}},{{"id":"e0","x":300,"y":0}},{{"id":"s0","x":0,"y":-300}},{{"id":"n0","x":0,"y":300}}],
        "roads":[{},{},{},{}],"flows":[{},{},{},{}]}}"#,
        road("w"),
        road("e"),
        road("s"),
        road("n"),
        flow("w", "e", w),
        flow("e", "w", e),
        flow("s", "n", s),
        flow("n", "s", n)
    )
}

fn table(text: &str) -> Vec<JunctionReport> {
    let run = load(&parse(text).unwrap(), Params::default()).unwrap();
    let mut r = Recorder::new(run, Vec::new());
    while !r.done() {
        r.advance(60.0).unwrap();
    }
    r.finish().unwrap().1.junctions
}

#[test]
fn major_road_has_no_delay_and_the_stop_waits() {
    let t = table(&cross("priority", [300.0, 300.0, 100.0, 100.0]));
    // Only the centre is a junction, with four approaches.
    assert_eq!(t.len(), 1);
    assert_eq!((t[0].node, t[0].approaches.len()), (0, 4));
    let of = |r: &str| &t[0].approaches.iter().find(|a| a.road.road == r).unwrap().m;
    // About 75 cars in 15 minutes on the major arms.
    assert!((50..110).contains(&of("w").vehicles), "{:?}", of("w"));
    assert!(of("w").delay.unwrap() < 5.0, "{:?}", of("w"));
    assert!(
        of("s").delay.unwrap() > of("w").delay.unwrap() + 1.0,
        "{:?}",
        of("s")
    );
    // The junction row is the sum and the mean of its approaches.
    let n: u64 = t[0].approaches.iter().map(|a| a.m.vehicles).sum();
    let d: f64 = t[0]
        .approaches
        .iter()
        .map(|a| a.m.delay.unwrap() * a.m.vehicles as f64)
        .sum();
    assert_eq!(t[0].m.vehicles, n);
    assert!((t[0].m.delay.unwrap() - d / n as f64).abs() < 0.2);
}

#[test]
fn an_overloaded_arm_has_a_long_queue_and_level_f() {
    let quiet = table(&cross("all_way_stop", [60.0; 4]));
    let full = table(&cross("all_way_stop", [900.0, 900.0, 900.0, 900.0]));
    let (q, f) = (&quiet[0].m, &full[0].m);
    assert!(q.delay.unwrap() < 15.0 && q.queue_mean < 1.0, "{q:?}");
    assert_eq!(f.level, Some('F'), "{f:?}");
    assert!(f.queue_max > 200.0 && f.queue_mean > 40.0, "{f:?}");
    assert!(full[0].approaches.iter().any(|a| a.full));
    assert!(!quiet[0].approaches.iter().any(|a| a.full));
}

#[test]
fn live_table_starts_after_the_warm_up_and_keeps_ten_minutes() {
    let s = parse(&cross("signal", [300.0; 4])).unwrap();
    let mut l = Live::new(&s, Params::default()).unwrap();
    l.advance(120.0);
    assert_eq!(l.junctions().time, 0.0);
    l.advance(300.0);
    let t = l.junctions();
    assert!((t.time - 300.0).abs() < 0.5, "{}", t.time);
    let rate = t.junctions[0].m.vehicles_per_hour;
    assert!((800.0..1600.0).contains(&rate), "{rate}");
    l.set_demand(0.0);
    l.advance(1200.0);
    let t = l.junctions();
    assert!(t.time <= 600.5 && t.junctions[0].m.vehicles == 0);
    assert_eq!(t.junctions[0].m.queue_now, 0);
}

#[test]
fn levels() {
    let l = |d, s| level_of_service(d, s);
    assert_eq!(
        [l(10.0, true), l(10.1, true), l(80.1, true)],
        ['A', 'B', 'F']
    );
    assert_eq!([l(35.0, false), l(50.1, false)], ['D', 'F']);
}

#[test]
fn a_roundabout_is_one_junction_with_its_streets_as_approaches() {
    let text = include_str!("../../../scenarios/roundabout.json");
    let t = table(text);
    assert_eq!(
        t.len(),
        1,
        "{:?}",
        t.iter().map(|j| j.node).collect::<Vec<_>>()
    );
    let mut roads: Vec<&str> = t[0]
        .approaches
        .iter()
        .map(|a| a.road.road.as_str())
        .collect();
    roads.sort();
    assert_eq!(roads, ["east", "north", "south", "west"]);
    assert!(
        t[0].approaches.iter().all(|a| a.m.vehicles > 10),
        "{:?}",
        t[0]
    );
    // It is not over capacity, but the entries give way.
    let d = t[0].m.delay.unwrap();
    assert!((1.0..35.0).contains(&d), "{:?}", t[0].m);
}
