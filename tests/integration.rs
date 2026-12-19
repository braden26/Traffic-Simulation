//! Integration tests: emergent behaviour against the validation targets in
//! `docs/research/00-baseline.md` Section 9.

use traffic_sim::network::{LaneSpec, NodeControl, Sign};
use traffic_sim::params::Params;
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;

fn ring_sim(n: usize, length: f64, seed: u64) -> traffic_sim::Simulation {
    let mut p = Params::default();
    p.routing.reroute_probability = 0.0; // the looping test route must not be re-planned
    let (mut sim, links) = scenarios::ring(length, p, seed);
    let route: Vec<usize> = (0..4000).map(|k| links[k % 2]).collect();
    let lane0 = sim.net.links[links[0]].lanes[0];
    let len0 = sim.net.lanes[lane0].length;
    for k in 0..n {
        // Place vehicles evenly on the first half; the rest of the route covers the loop.
        let s = len0 - k as f64 * (len0 / n as f64);
        sim.spawn_vehicle_at(VehicleClass::Car, route.clone(), lane0, s, 5.0);
    }
    sim
}

#[test]
fn ring_road_no_collisions_and_deterministic() {
    let mut a = ring_sim(25, 1500.0, 11);
    let mut b = ring_sim(25, 1500.0, 11);
    for _ in 0..(600.0 / 0.25) as usize {
        a.step();
        b.step();
    }
    assert_eq!(a.state_hash(), b.state_hash(), "same seed must give the same state");
    assert_eq!(a.stats.overlaps, 0);
    assert_eq!(a.active_vehicles(), 25);
    // Vehicles move.
    let mean_v: f64 = a.vehicles.iter().filter(|v| v.alive).map(|v| v.v).sum::<f64>() / 25.0;
    assert!(mean_v > 5.0, "mean speed {mean_v}");
}

#[test]
fn different_seed_gives_different_state() {
    let mut a = ring_sim(20, 1500.0, 1);
    let mut b = ring_sim(20, 1500.0, 2);
    a.run_for(60.0);
    b.run_for(60.0);
    assert_ne!(a.state_hash(), b.state_hash());
}

/// Queue discharge at a signal: the saturation flow must be near the HCM
/// base value (baseline Section 9: 1,800-2,000 veh/h/ln, about 1.9 s headway).
#[test]
fn signal_saturation_flow() {
    let (sat, h) = measure_saturation(5);
    eprintln!("saturation {sat:.0} veh/h, headway {h:.2} s");
    assert!((1700.0..=2100.0).contains(&sat), "saturation flow {sat:.0} veh/h");
}

pub fn measure_saturation(seed: u64) -> (f64, f64) {
    let green = 40.0;
    let red = 40.0;
    let (mut sim, l1, l2) = scenarios::signal_approach(400.0, 1, green, red, Params::default(), seed);
    sim.add_flow(VehicleClass::Car, l1, l2, 1500.0, 0.0, 3600.0);
    let conn = sim.net.nodes[sim.net.links[l1].to].connectors[0];
    let mut entries: Vec<f64> = Vec::new();
    let mut prev_on: Vec<usize> = Vec::new();
    for _ in 0..(1800.0 / 0.25) as usize {
        sim.step();
        let on: Vec<usize> = sim.vehicles.iter().filter(|v| v.alive && (v.route_idx == 1 || v.lane == conn)).map(|v| v.agent_key as usize).collect();
        for id in &on {
            if !prev_on.contains(id) {
                entries.push(sim.time);
            }
        }
        prev_on = on;
    }
    assert_eq!(sim.stats.overlaps, 0);
    // Headways between consecutive entries in the same green, skipping the
    // first 4 vehicles of each green (start-up lost time, HCM method).
    let cycle = green + red;
    let mut heads = Vec::new();
    let mut idx_in_green = 0;
    for w in entries.windows(2) {
        let same_green = ((w[0] - red) / cycle).floor() == ((w[1] - red) / cycle).floor() && w[1] - w[0] < 5.0;
        if same_green {
            idx_in_green += 1;
            if idx_in_green >= 4 {
                heads.push(w[1] - w[0]);
            }
        } else {
            idx_in_green = 0;
        }
    }
    let h = heads.iter().sum::<f64>() / heads.len().max(1) as f64;
    (3600.0 / h, h)
}

#[test]
fn signal_grid_runs_without_collisions_or_gridlock() {
    let mut p = Params::default();
    p.junction.teleport_after = 0.0;
    let mut g = scenarios::grid(3, 3, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::Actuated { passage_time: 3.0 }, p, 7);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        let x = exits[(i + 5) % exits.len()];
        g.sim.add_flow(VehicleClass::Car, e, x, 120.0, 0.0, 1800.0);
        let x2 = exits[(i + 7) % exits.len()];
        g.sim.add_flow(VehicleClass::Bicycle, e, x2, 20.0, 0.0, 1800.0);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(8) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, 1800.0);
    }
    g.sim.run_for(2400.0);
    let st = &g.sim.stats;
    eprintln!("{st:?} active {}", g.sim.active_vehicles());
    assert_eq!(st.overlaps, 0, "vehicle overlaps");
    assert_eq!(st.conflict_overlaps, 0, "two vehicles inside one conflict area");
    assert_eq!(st.ped_conflicts, 0, "vehicle and pedestrian inside one conflict area");
    assert!(st.arrived as f64 > 0.8 * st.spawned as f64, "arrived {} of {}", st.arrived, st.spawned);
    assert!(st.ped_arrived > 0);
    let stuck = g.sim.vehicles.iter().filter(|v| v.alive && v.stuck_time > 300.0).count();
    assert_eq!(stuck, 0, "vehicles stuck for 5 minutes");
}

#[test]
fn priority_junction_minor_road_yields_safely() {
    let mut t = scenarios::t_junction(Sign::Stop, Params::default(), 3);
    t.sim.add_flow(VehicleClass::Car, t.west_in, t.east_out, 500.0, 0.0, 1800.0);
    t.sim.add_flow(VehicleClass::Car, t.east_in, t.west_out, 500.0, 0.0, 1800.0);
    t.sim.add_flow(VehicleClass::Car, t.south_in, t.west_out, 150.0, 0.0, 1800.0);
    t.sim.add_flow(VehicleClass::Car, t.south_in, t.east_out, 150.0, 0.0, 1800.0);
    t.sim.add_flow(VehicleClass::Car, t.west_in, t.south_out, 100.0, 0.0, 1800.0);
    t.sim.run_for(2100.0);
    let st = &t.sim.stats;
    eprintln!("{st:?}");
    assert_eq!(st.overlaps, 0);
    assert_eq!(st.conflict_overlaps, 0);
    assert!(st.arrived as f64 > 0.9 * st.spawned as f64, "arrived {} of {}", st.arrived, st.spawned);
}

#[test]
fn all_way_stop_and_uncontrolled_resolve_without_deadlock() {
    for control in [NodeControl::AllWayStop, NodeControl::Uncontrolled] {
        let mut g = scenarios::grid(2, 2, 120.0, control, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 9);
        let entries = g.entries.clone();
        let exits = g.exits.clone();
        for (i, &e) in entries.iter().enumerate() {
            g.sim.add_flow(VehicleClass::Car, e, exits[(i + 3) % exits.len()], 150.0, 0.0, 1200.0);
        }
        g.sim.run_for(1800.0);
        let st = &g.sim.stats;
        eprintln!("{control:?}: {st:?}");
        assert_eq!(st.overlaps, 0, "{control:?}");
        assert_eq!(st.conflict_overlaps, 0, "{control:?}");
        assert!(st.arrived as f64 > 0.9 * st.spawned as f64, "{control:?}: arrived {} of {}", st.arrived, st.spawned);
    }
}
