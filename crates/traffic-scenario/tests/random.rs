//! Random scenarios: the loader must return problems, never panic, and a
//! scenario that loads must run without a panic in the core. The scenarios
//! are small and often wrong on purpose (nodes on top of each other, short
//! roads, sharp corners and fold-backs, lanes that do not fit a class, rail
//! lines that turn back), the kind of file a person makes by hand or by
//! mistake in the editor. A failure prints the scenario as JSON.

use std::panic::{catch_unwind, AssertUnwindSafe};

use traffic_scenario::format::*;
use traffic_scenario::{check, load, Scenario};
use traffic_sim::Params;

/// SplitMix64: small, deterministic, no dependency.
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n as u64) as usize
    }
    fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    fn chance(&mut self, p: f64) -> bool {
        self.unit() < p
    }
    fn pick<T: Copy>(&mut self, xs: &[T]) -> T {
        xs[self.below(xs.len())]
    }
}

const LANES: [LaneType; 6] = [
    LaneType::Road,
    LaneType::Motor,
    LaneType::Bike,
    LaneType::Bus,
    LaneType::Tram,
    LaneType::RoadTram,
];
const CLASSES: [VehicleClass; 6] = [
    VehicleClass::Car,
    VehicleClass::Truck,
    VehicleClass::Bus,
    VehicleClass::Tram,
    VehicleClass::Bicycle,
    VehicleClass::Escooter,
];

fn lanes(g: &mut Rng, max: usize) -> Vec<Lane> {
    (0..g.below(max + 1))
        .map(|_| Lane {
            kind: g.pick(&LANES),
            speed_kmh: g.chance(0.2).then(|| 10.0 + 60.0 * g.unit()),
            width: g.chance(0.2).then(|| 1.0 + 3.0 * g.unit()),
        })
        .collect()
}

fn road_ref(g: &mut Rng, s: &Scenario, careful: bool) -> RoadRef {
    if s.roads.is_empty() || !careful && g.chance(0.03) {
        return RoadRef {
            road: "nope".into(),
            dir: Dir::Forward,
        };
    }
    let r = &s.roads[g.below(s.roads.len())];
    let back = !r.backward.is_empty() && g.chance(0.5) || !careful && g.chance(0.03);
    RoadRef {
        road: r.id.clone(),
        dir: if back { Dir::Backward } else { Dir::Forward },
    }
}

fn point(g: &mut Rng, s: &Scenario) -> [f64; 2] {
    if !s.nodes.is_empty() && g.chance(0.7) {
        let n = &s.nodes[g.below(s.nodes.len())];
        [n.x + 8.0 * (g.unit() - 0.5), n.y + 8.0 * (g.unit() - 0.5)]
    } else {
        [300.0 * g.unit() - 50.0, 300.0 * g.unit() - 50.0]
    }
}

/// A small random scenario. A careful one has nodes on distinct points of
/// an 80 m grid and roads only between neighbours, so that it often loads.
/// Otherwise positions are on a coarse grid, so that nodes often coincide or
/// roads are very short.
fn scenario(g: &mut Rng) -> Scenario {
    let careful = g.chance(0.6);
    let mut s = Scenario {
        duration: 20.0,
        ..Scenario::default()
    };
    let grid = if careful {
        80.0
    } else {
        g.pick(&[5.0, 20.0, 60.0])
    };
    let mut cells: Vec<(usize, usize)> = (0..16).map(|k| (k % 4, k / 4)).collect();
    for i in 0..2 + g.below(6) {
        let (cx, cy) = if careful {
            cells.swap_remove(g.below(cells.len()))
        } else {
            (g.below(5), g.below(5))
        };
        s.nodes.push(Node {
            id: format!("n{i}"),
            x: grid * cx as f64,
            y: grid * cy as f64,
            // At most 15 % between neighbours of a careful scenario.
            z: g.pick(&[0.0, 0.0, 0.0, 6.0, -6.0]),
            control: g.pick(&[
                Control::Priority,
                Control::Signal,
                Control::AllWayStop,
                Control::Uncontrolled,
                Control::Roundabout,
            ]),
            signal: None,
            crossings: g.pick(&[
                Crossings::None,
                Crossings::Zebra,
                Crossings::Signal,
                Crossings::Uncontrolled,
            ]),
        });
    }
    for i in 0..1 + g.below(7) {
        let a = g.below(s.nodes.len());
        let mut b = g.below(s.nodes.len());
        if careful {
            // The nearest other node that no road joins to `a` yet.
            let (ax, ay) = (s.nodes[a].x, s.nodes[a].y);
            let joined = |b: usize| {
                s.roads.iter().any(|r: &Road| {
                    (r.from == s.nodes[a].id && r.to == s.nodes[b].id)
                        || (r.to == s.nodes[a].id && r.from == s.nodes[b].id)
                })
            };
            let Some(nb) = (0..s.nodes.len())
                .filter(|&k| k != a && !joined(k))
                .min_by(|&p, &q| {
                    let d = |k: usize| (s.nodes[k].x - ax).hypot(s.nodes[k].y - ay);
                    d(p).partial_cmp(&d(q)).unwrap()
                })
            else {
                continue;
            };
            b = nb;
        }
        let mut shape = vec![];
        for _ in 0..if careful { 0 } else { g.pick(&[0, 0, 0, 1, 2]) } {
            shape.push(point(g, &s));
        }
        if !careful && g.chance(0.1) {
            // A bend point on top of an end node.
            shape.push([s.nodes[b].x, s.nodes[b].y]);
        }
        s.roads.push(Road {
            id: format!("r{i}"),
            from: s.nodes[a].id.clone(),
            to: s.nodes[b].id.clone(),
            shape,
            forward: {
                let mut l = if careful { vec![] } else { lanes(g, 3) };
                if l.is_empty() && (careful || g.chance(0.9)) {
                    l.push(Lane::default());
                }
                l
            },
            backward: if careful && g.chance(0.7) {
                vec![Lane::default()]
            } else {
                lanes(g, 2)
            },
            priority: g.below(3) as i32,
            sign_forward: g.pick(&[Sign::None, Sign::Yield, Sign::Stop]),
            sign_backward: g.pick(&[Sign::None, Sign::Yield, Sign::Stop]),
            sidewalk: g.pick(&[0.0, 0.0, 2.0, 3.0]),
        });
    }
    if careful {
        // Signal junctions need two roads; signal crossings need signals.
        let ends = |id: &str| {
            s.roads
                .iter()
                .filter(|r| r.from == id || r.to == id)
                .count()
        };
        let counts: Vec<usize> = s.nodes.iter().map(|n| ends(&n.id)).collect();
        for (n, c) in s.nodes.iter_mut().zip(counts) {
            if n.control == Control::Signal && c < 2 {
                n.control = Control::Priority;
            }
            if n.crossings == Crossings::Signal && n.control != Control::Signal {
                n.crossings = Crossings::Zebra;
            }
        }
    }
    let classes: &[VehicleClass] = if careful { &CLASSES[..1] } else { &CLASSES };
    for _ in 0..g.below(3) {
        let (from, to) = (road_ref(g, &s, careful), road_ref(g, &s, careful));
        s.flows.push(Flow {
            class: g.pick(classes),
            from,
            to,
            per_hour: g.pick(&[0.0, 300.0, 1500.0]),
            start: 0.0,
            end: None,
        });
    }
    for _ in 0..g.below(3) {
        let at = road_ref(g, &s, careful);
        let to = g.chance(0.5).then(|| road_ref(g, &s, careful));
        s.vehicles.push(PlacedVehicle {
            class: g.pick(classes),
            at,
            lane: if careful { 0 } else { g.below(3) },
            pos: g.unit(),
            speed_kmh: 30.0 * g.unit(),
            to,
        });
    }
    for _ in 0..g.below(2) {
        let (from, to) = (point(g, &s), point(g, &s));
        s.pedestrian_flows.push(PedFlow {
            from,
            to,
            per_hour: 200.0,
            start: 0.0,
            end: None,
        });
    }
    for i in 0..g.below(3) {
        let at = road_ref(g, &s, careful);
        s.stops.push(Stop {
            id: format!("s{i}"),
            name: String::new(),
            at,
            lane: if careful { 0 } else { g.below(2) },
            pos: g.unit(),
            bay: g.chance(0.3),
        });
    }
    if g.chance(0.4) {
        let route: Vec<RoadRef> = (0..1 + g.below(3))
            .map(|_| road_ref(g, &s, careful))
            .collect();
        let mut stops: Vec<String> = s
            .stops
            .iter()
            .map(|x| x.id.clone())
            .filter(|_| g.chance(0.7))
            .collect();
        if g.chance(0.2) && !stops.is_empty() {
            stops.push(stops[0].clone());
        }
        s.lines.push(Line {
            name: String::new(),
            class: if careful {
                VehicleClass::Bus
            } else {
                g.pick(&[VehicleClass::Bus, VehicleClass::Tram])
            },
            route,
            stops,
            headway: 60.0,
            first_departure: 0.0,
            demand_per_hour: 300.0,
            capacity: None,
            seats: None,
            door_streams: None,
            fare: None,
            signal_priority: true,
        });
    }
    if g.chance(0.3) {
        let mut points = vec![];
        for _ in 0..2 + g.below(3) {
            let p = if g.chance(0.2) && !points.is_empty() {
                *points.last().unwrap()
            } else {
                [600.0 * g.unit(), -100.0 - 400.0 * g.unit()]
            };
            points.push(p);
        }
        s.rail_lines.push(RailLine {
            name: String::new(),
            points,
            signalling: Signalling::MovingBlock,
            speed_kmh: 60.0,
            stations: vec![RailStation {
                name: String::new(),
                pos: g.unit(),
                demand_per_hour: 360.0,
            }],
            trains: g.below(4) as u32,
            train_length: g.pick(&[10.0, 75.0, 150.0]),
            train_capacity: 600,
            door_streams: 12,
        });
    }
    // Turn bans: also of roads that do not meet.
    for _ in 0..g.below(4) {
        if s.roads.len() < 2 {
            break;
        }
        let (a, b) = (g.below(s.roads.len()), g.below(s.roads.len()));
        s.turn_bans.push(TurnBan {
            node: s.roads[a].to.clone(),
            from: s.roads[a].id.clone(),
            to: s.roads[b].id.clone(),
        });
    }
    s
}

/// 2000 cases (under a second); set TRAFFIC_RANDOM_CASES for a longer search.
fn cases() -> usize {
    std::env::var("TRAFFIC_RANDOM_CASES")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(2000)
}

#[test]
fn random_scenarios_never_panic_the_loader() {
    let params = Params::default();
    let mut g = Rng(20261220);
    let mut loaded = 0;
    for case in 0..cases() {
        let s = scenario(&mut g);
        let result = catch_unwind(AssertUnwindSafe(|| check(&s, &params)));
        let problems = result.unwrap_or_else(|_| {
            panic!(
                "case {case}: the loader panicked on:\n{}",
                serde_json::to_string(&s).unwrap()
            )
        });
        if problems
            .iter()
            .all(|p| p.severity == traffic_scenario::Severity::Warning)
        {
            loaded += 1;
        }
    }
    // The generator must also make scenarios that load, or the test checks
    // only the first error paths.
    eprintln!("{loaded} of {} random scenarios loaded", cases());
    assert!(loaded >= 20, "only {loaded} random scenarios loaded");
}

/// Scenarios that load also run a few seconds without a panic in the core.
#[test]
fn random_scenarios_that_load_also_run() {
    let mut g = Rng(7);
    let mut ran = 0;
    for case in 0..cases() {
        let s = scenario(&mut g);
        let loaded = catch_unwind(AssertUnwindSafe(|| load(&s, Params::default())));
        let Ok(loaded) = loaded else {
            panic!(
                "case {case}: the loader panicked on:\n{}",
                serde_json::to_string(&s).unwrap()
            )
        };
        let Ok(mut run) = loaded else {
            continue;
        };
        let result = catch_unwind(AssertUnwindSafe(|| {
            while run.sim.time < 20.0 {
                run.step();
            }
        }));
        assert!(
            result.is_ok(),
            "case {case}: the core panicked while running:\n{}",
            serde_json::to_string(&s).unwrap()
        );
        ran += 1;
    }
    eprintln!("{ran} of {} random scenarios ran", cases());
    assert!(ran >= 20, "only {ran} random scenarios ran");
}
