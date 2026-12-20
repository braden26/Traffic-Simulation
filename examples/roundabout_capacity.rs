//! Single-lane roundabout entry capacity against the HCM 7 curve
//! c = 1380 exp(-1.02e-3 v_c) (pc/h). Arguments: circulating flows v_c
//! (veh/h) in front of the east entry, for example `0 150 300 600 900`.
use std::collections::HashSet;
use traffic_sim::network::NodeControl;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{scenarios, Params};

fn main() {
    let flows: Vec<f64> = std::env::args().skip(1).map(|a| a.parse().expect("flow in veh/h")).collect();
    for vc in flows {
        let (cap, hcm) = entry_capacity(vc, 600.0, 3600.0);
        println!("v_c {vc:>4}: entry capacity {cap:>5.0} veh/h, HCM {hcm:>5.0}, ratio {:.2}", cap / hcm);
    }
}

/// Measured entry capacity of the saturated east entry and the HCM value.
fn entry_capacity(vc: f64, t0: f64, t1: f64) -> (f64, f64) {
    let (mut sim, en, ex) = scenarios::roundabout(30.0, Params::default(), 11);
    sim.add_flow(VehicleClass::Car, en[3], ex[1], vc, 0.0, t1); // south to north: passes the east entry
    sim.add_flow(VehicleClass::Car, en[0], ex[2], 2000.0, 0.0, t1); // east to west: saturated
    let entry_connectors: Vec<usize> = sim
        .net
        .lanes
        .iter()
        .filter(|l| l.is_connector() && l.node.is_some_and(|n| sim.net.nodes[n].control == NodeControl::Roundabout))
        .filter(|l| l.from_lane.is_some_and(|f| sim.net.lanes[f].link.is_some_and(|k| sim.net.links[k].priority == 0)))
        .map(|l| l.id)
        .collect();
    let mut seen = HashSet::new();
    while sim.time < t1 {
        sim.step();
        if sim.time < t0 {
            continue;
        }
        for v in sim.vehicles.iter().filter(|v| v.alive && v.route[0] == en[0] && entry_connectors.contains(&v.lane)) {
            seen.insert(v.agent_key);
        }
    }
    (seen.len() as f64 / ((t1 - t0) / 3600.0), 1380.0 * (-1.02e-3 * vc).exp())
}
