//! Mesoscopic level of detail: vehicles in meso links leave the micro model
//! and come back near the link end. Checks: no footprint overlap in any
//! frame (the hand-over places vehicles only where there is room), every
//! vehicle is counted (spawned = arrived + on the road), throughput and
//! travel time close to the all-micro run, determinism, and hand-over when
//! the view moves.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios::{self, Grid};
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

const SECONDS: f64 = 1200.0;

fn city(seed: u64) -> Grid {
    let mut g = scenarios::grid(
        4,
        4,
        180.0,
        NodeControl::Signal,
        vec![LaneSpec::road(), LaneSpec::road()],
        ControlMode::Actuated { passage_time: 3.0 },
        Params::default(),
        seed,
    );
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        for k in [3, 5, 8] {
            g.sim.add_flow(VehicleClass::Car, e, exits[(i + k) % exits.len()], 110.0, 0.0, SECONDS);
        }
        g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 6) % exits.len()], 15.0, 0.0, SECONDS);
    }
    g
}

/// Bounding box of all lane points.
fn bounds(g: &Grid) -> (Vec2, Vec2) {
    let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
    for l in &g.sim.net.lanes {
        for p in l.geom.points() {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
    }
    (lo, hi)
}

struct Run {
    arrived: u64,
    mean_tt: f64,
    max_meso: usize,
    hash: u64,
}

/// `views`: (start time, view rectangle as fractions of the bounds).
fn run(seed: u64, views: &[(f64, Option<[f64; 4]>)]) -> Run {
    let mut g = city(seed);
    let (lo, hi) = bounds(&g);
    let bridge = ViewBridge::new(&g.sim);
    let mut faults = Vec::new();
    let mut max_meso = 0;
    let mut next = 0;
    while g.sim.time < SECONDS {
        if next < views.len() && g.sim.time >= views[next].0 {
            let r = views[next].1.map(|f| {
                let at = |fx: f64, fy: f64| Vec2::new(lo.x + fx * (hi.x - lo.x), lo.y + fy * (hi.y - lo.y));
                (at(f[0], f[1]), at(f[2], f[3]))
            });
            g.sim.set_meso_view(r, 30.0);
            next += 1;
        }
        g.sim.step();
        max_meso = max_meso.max(g.sim.meso_vehicles());
        let f = bridge.frame(&g.sim);
        for (a, b) in find_overlaps(&f) {
            if faults.len() < 6 {
                faults.push(format!("t={:.2} {a} {b}", g.sim.time));
            }
        }
        let s = &g.sim.stats;
        assert_eq!(s.spawned, s.arrived + g.sim.active_vehicles() as u64 + s.teleported, "t={:.2}: vehicles lost", g.sim.time);
    }
    assert!(faults.is_empty(), "footprint overlaps: {faults:?}");
    assert_eq!(g.sim.stats.overlaps, 0);
    let s = &g.sim.stats;
    Run { arrived: s.arrived, mean_tt: s.total_travel_time / s.arrived.max(1) as f64, max_meso, hash: g.sim.state_hash() }
}

#[test]
fn meso_far_area_matches_micro() {
    let micro = run(4, &[]);
    // View on the lower left quarter: the rest is meso.
    let meso = run(4, &[(0.0, Some([0.0, 0.0, 0.45, 0.45]))]);
    eprintln!(
        "micro: {} arrived, mean {:.0} s; meso: {} arrived, mean {:.0} s, up to {} in meso",
        micro.arrived, micro.mean_tt, meso.arrived, meso.mean_tt, meso.max_meso
    );
    assert!(meso.max_meso > 50, "meso used: {}", meso.max_meso);
    let ra = meso.arrived as f64 / micro.arrived as f64;
    let rt = meso.mean_tt / micro.mean_tt;
    assert!((0.9..=1.1).contains(&ra), "arrived ratio {ra:.3}");
    assert!((0.85..=1.15).contains(&rt), "travel time ratio {rt:.3}");
}

#[test]
fn meso_view_moves_without_overlaps_and_is_deterministic() {
    let views = [
        (0.0, Some([0.0, 0.0, 0.4, 0.4])),
        (200.0, Some([0.5, 0.5, 1.0, 1.0])),
        (400.0, Some([0.3, 0.0, 0.7, 1.0])),
        (600.0, None),
        (800.0, Some([0.0, 0.6, 0.3, 1.0])),
        (1000.0, Some([0.0, 0.0, 0.0, 0.0])),
    ];
    let a = run(9, &views);
    let b = run(9, &views);
    assert_eq!(a.hash, b.hash);
    assert!(a.max_meso > 50);
}

#[test]
fn incident_on_a_meso_link_brings_it_back_to_micro() {
    let mut g = city(5);
    let far = Vec2::new(1e9, 1e9);
    g.sim.set_meso_view(Some((far, far)), 0.0);
    g.sim.run_for(300.0);
    assert!(g.sim.meso_vehicles() > 0);
    // A link with a free stretch in its middle.
    let lane = g.sim.net.links[g.entries[0]].lanes[0];
    let link = g.entries[0];
    assert!(g.sim.is_meso(link));
    let len = g.sim.net.lanes[lane].length;
    let placed = (0..40).map(|k| 20.0 + k as f64 * (len - 30.0) / 40.0).any(|s| g.sim.add_incident(lane, s).is_ok());
    assert!(placed);
    assert!(!g.sim.is_meso(link));
    assert!(!g.sim.meso_eligible(link));
    g.sim.run_for(120.0);
    assert!(!g.sim.is_meso(link), "a link with an incident stays micro");
    assert_eq!(g.sim.stats.overlaps, 0);
}
