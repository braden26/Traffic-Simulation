//! Single-lane roundabout: safety with cars and bicycles on all movements,
//! and entry capacity against the HCM 7 curve.
use std::collections::HashSet;
use traffic_sim::network::NodeControl;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::{scenarios, Params};
use traffic_view_api::find_overlaps;

#[test]
fn roundabout_all_movements_are_safe_and_clear() {
    let (mut sim, en, ex) = scenarios::roundabout(30.0, Params::default(), 3);
    for i in 0..4 {
        for (j, &exit) in ex.iter().enumerate() {
            if i != j {
                sim.add_flow(VehicleClass::Car, en[i], exit, 150.0, 0.0, 900.0);
            }
        }
        sim.add_flow(VehicleClass::Bicycle, en[i], ex[(i + 2) % 4], 30.0, 0.0, 900.0);
    }
    let bridge = ViewBridge::new(&sim);
    let mut faults = Vec::new();
    while sim.time < 1200.0 {
        sim.step();
        for (a, b) in find_overlaps(&bridge.frame(&sim)) {
            faults.push((sim.time, a, b));
        }
    }
    let s = &sim.stats;
    assert!(faults.is_empty(), "footprint overlaps {:?}", &faults[..faults.len().min(6)]);
    assert_eq!((s.overlaps, s.conflict_overlaps), (0, 0), "{s:?}");
    assert!(s.spawned > 450 && s.arrived == s.spawned, "the roundabout must not lock up: {s:?}");
}

#[test]
fn roundabout_entry_capacity_is_near_hcm() {
    // Light circulating flow: the model gives 0.8 to 0.95 of the HCM value
    // (docs/ARCHITECTURE.md, known limits: lower at heavy circulating flow).
    let vc = 150.0;
    let (mut sim, en, ex) = scenarios::roundabout(30.0, Params::default(), 11);
    sim.add_flow(VehicleClass::Car, en[3], ex[1], vc, 0.0, 2400.0);
    sim.add_flow(VehicleClass::Car, en[0], ex[2], 2000.0, 0.0, 2400.0);
    let entry: Vec<usize> = sim
        .net
        .lanes
        .iter()
        .filter(|l| l.is_connector() && l.node.is_some_and(|n| sim.net.nodes[n].control == NodeControl::Roundabout))
        .filter(|l| l.from_lane.is_some_and(|f| sim.net.lanes[f].link.is_some_and(|k| sim.net.links[k].priority == 0)))
        .map(|l| l.id)
        .collect();
    let mut seen = HashSet::new();
    while sim.time < 2400.0 {
        sim.step();
        if sim.time >= 600.0 {
            for v in sim.vehicles.iter().filter(|v| v.alive && v.route[0] == en[0] && entry.contains(&v.lane)) {
                seen.insert(v.agent_key);
            }
        }
    }
    let cap = seen.len() as f64 / 0.5;
    let hcm = 1380.0 * (-1.02e-3 * vc).exp();
    let ratio = cap / hcm;
    assert!((0.75..=1.15).contains(&ratio), "entry capacity {cap:.0} veh/h vs HCM {hcm:.0} (ratio {ratio:.2})");
}
