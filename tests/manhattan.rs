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
        let on = |v: &&traffic_sim::vehicle::Vehicle| v.alive && city.sim.net.lanes[v.lane].modes == 0;
        assert_eq!(city.sim.vehicles.iter().find(on).map(|v| v.id), None, "a vehicle on a parking lane");
        if !k.is_multiple_of(4) {
            continue;
        }
        let f = bridge.frame(&city.sim);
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

/// The picture of Midtown: buildings beside the streets and not on them,
/// parks, rivers and parked vehicles.
#[test]
fn blocks_stand_between_the_streets() {
    use traffic_sim::scenery::{polygon_area, strip_touches, Strip};
    let city = manhattan::midtown_scaled(Params::default(), 1, 60.0, 0.0);
    let net = &city.sim.net;
    let buildings = &net.scenery.buildings;
    assert!(buildings.len() > 3000, "{} buildings", buildings.len());
    let ways = net.lanes.iter().map(|l| (&l.geom, l.width)).chain(net.walk_edges.iter().map(|e| (&e.geom, e.width)));
    let strips: Vec<Strip> = ways
        .flat_map(|(line, width)| line.points().windows(2).map(move |w| Strip { a: w[0], b: w[1], half: width / 2.0 }))
        .filter(|s| s.a.distance(s.b) > 0.05)
        .collect();
    for b in buildings {
        assert!(polygon_area(&b.footprint) >= 60.0 && b.height >= 10.0, "{b:?}");
        let (c, r) = (b.footprint[0], b.footprint.iter().map(|p| p.distance(b.footprint[0])).fold(0.0, f64::max));
        let near = |s: &&Strip| s.a.distance(c).min(s.b.distance(c)) < r + s.a.distance(s.b) + s.half;
        assert!(!strips.iter().filter(near).any(|s| strip_touches(&b.footprint, s)), "on a road: {b:?}");
    }
    let built: f64 = buildings.iter().map(|b| polygon_area(&b.footprint)).sum();
    assert!((3.0e6..4.5e6).contains(&built), "{built} m2 of the 6.6 km2");
    let view = ViewBridge::new(&city.sim);
    let parked: f64 = view.network().lanes.iter().flat_map(|l| &l.parking).map(|r| r[1] - r[0]).sum();
    assert!(parked > 50e3, "{parked} m of parked vehicles");
    assert_eq!(view.network().buildings.len(), buildings.len());
}
