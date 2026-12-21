//! Midtown Manhattan demo (`manhattan::midtown_scaled`): the network builds,
//! traffic of every mode runs, and the view crate's footprint scan finds no
//! overlap. A short run, so that it stays fast in a debug build; the long
//! runs (one hour at four demand levels) are in `examples/manhattan.rs`.

use traffic_sim::manhattan;
use traffic_sim::network::Structure;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::{find_overlaps, AgentKind};

#[test]
fn midtown_runs_without_overlaps() {
    let seconds = 150.0;
    let mut city = manhattan::midtown_scaled(Params::default(), 2026, seconds, 0.7);
    let net = &city.sim.net;
    assert!(net.nodes.len() > 300 && net.links.len() > 600 && net.crossings.len() > 1000, "Midtown network is too small");
    let bridge = ViewBridge::new(&city.sim);
    let mut faults = Vec::new();
    let mut kinds = std::collections::HashSet::new();
    let mut k = 0u64;
    while city.sim.time < seconds {
        city.step();
        k += 1;
        if !k.is_multiple_of(4) {
            continue;
        }
        let mut f = bridge.frame(&city.sim);
        {
            // Elevation from the snapshot (until view.rs maps AgentSnapshot.z).
            for (av, a) in f.agents.iter_mut().zip(traffic_sim::snapshot::frame_snapshot(&city.sim).agents) {
                if a.z.is_some() {
                    av.z = a.z;
                }
            }
        }
        for a in &f.agents {
            kinds.insert(format!("{:?}", a.kind));
        }
        for (a, b) in find_overlaps(&f) {
            if faults.len() < 6 {
                let ag = |id: u64| f.agents.iter().find(|x| x.id == id).unwrap();
                let (p, q) = (ag(a), ag(b));
                faults.push(format!(
                    "t={:.2} {:?} {a} ({:.1},{:.1}) | {:?} {b} ({:.1},{:.1})",
                    city.sim.time, p.kind, p.x, p.y, q.kind, q.x, q.y
                ));
            }
        }
    }
    assert!(faults.is_empty(), "footprint overlaps: {faults:#?}");
    let st = &city.sim.stats;
    assert_eq!(st.red_runs, 0, "red-light runs");
    assert_eq!(st.conflict_overlaps, 0, "conflict-area overlaps");
    assert_eq!(st.ped_conflicts, 0, "pedestrian conflicts");
    assert!(st.arrived > 0, "no vehicle arrived");
    for kind in [AgentKind::Car, AgentKind::Bus, AgentKind::Bike, AgentKind::EScooter, AgentKind::Pedestrian, AgentKind::Train] {
        assert!(kinds.contains(&format!("{kind:?}")), "no {kind:?} in the frames");
    }
}

/// The Park Avenue Viaduct: bridges at deck height, no road crosses another
/// at one level without a junction, and the legs come down to the street.
#[test]
fn park_avenue_viaduct_is_a_bridge_over_the_streets() {
    let city = manhattan::midtown_scaled(Params::default(), 2026, 60.0, 0.7);
    let net = &city.sim.net;
    assert!(net.has_levels);
    let crossings = net.plan_crossings();
    assert!(crossings.is_empty(), "roads that cross without a junction: {crossings:?}");
    let bridges: Vec<_> = net.links.iter().filter(|l| l.structure == Structure::Bridge).collect();
    assert_eq!(bridges.len(), 4, "ramp (both ways) and two legs");
    let top = net.lanes.iter().flat_map(|l| l.z.iter().copied()).fold(0.0f64, f64::max);
    assert!((6.5..=7.5).contains(&top), "deck height {top:.2} m");
    // Grades stay below 9 % (the ramp from 40th St climbs at about 8.4 %
    // to clear 41st St).
    for b in &bridges {
        for &lane in &b.lanes {
            let l = &net.lanes[lane];
            let mut s = 0.0;
            while s < l.length {
                assert!(l.grade_at(s).abs() < 0.09, "grade {:.3} on lane {lane} at {s:.1} m", l.grade_at(s));
                s += 1.0;
            }
        }
    }
}
