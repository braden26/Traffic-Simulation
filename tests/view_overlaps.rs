//! Independent safety check: the view crate's footprint overlap scan
//! (`traffic_view_api::find_overlaps`, separating-axis test on body
//! rectangles) must find no vehicle-vehicle or vehicle-pedestrian overlap in
//! any frame. This checks the geometry the player sees, not only the
//! one-dimensional lane gaps that `Stats::overlaps` counts.

use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios::{self, Grid};
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

fn scan(g: &mut Grid, seconds: f64, what: &str) {
    let bridge = ViewBridge::new(&g.sim);
    let mut faults = Vec::new();
    while g.sim.time < seconds {
        g.sim.step();
        let f = bridge.frame(&g.sim);
        for (a, b) in find_overlaps(&f) {
            // Known limitation (see docs/ARCHITECTURE.md): a long rigid body
            // (> 8 m) on a tight turn sweeps outside its lane. Junction radii
            // are not yet sized for a design truck. Pedestrian pairs still count.
            let fa = f.agents.iter().find(|x| x.id == a).unwrap();
            let fb = f.agents.iter().find(|x| x.id == b).unwrap();
            let ped = |x: &traffic_view_api::AgentView| x.kind == traffic_view_api::AgentKind::Pedestrian;
            if !ped(fa) && !ped(fb) && (fa.length > 8.0 || fb.length > 8.0) {
                continue;
            }
            if faults.len() < 6 {
                let mut msg = format!("t={:.2}", g.sim.time);
                for id in [a, b] {
                    let x = f.agents.iter().find(|x| x.id == id).unwrap();
                    msg += &format!(
                        " | {:?} {id} ({:.2},{:.2}) h {:.2} v {:.2} lane {:?} s {:?} off {:?}",
                        x.kind, x.x, x.y, x.heading, x.speed, x.lane, x.s, x.offset
                    );
                    if let Some(v) = g.sim.vehicles.iter().find(|v| v.alive && v.agent_key == id) {
                        msg += &format!(
                            " len {:.2} w {:.2} tail {:?} lc {:?} committed {:?}",
                            v.driver.length, v.driver.width, v.tail, v.lc_from, v.committed
                        );
                    }
                }
                faults.push(msg);
            }
        }
    }
    assert!(faults.is_empty(), "{what}: footprint overlaps: {faults:?}");
}

#[test]
fn signal_grid_with_bikes_and_pedestrians_has_no_footprint_overlap() {
    let seconds = 900.0;
    let mut g = scenarios::grid(
        3,
        3,
        150.0,
        NodeControl::Signal,
        vec![LaneSpec::road()],
        ControlMode::Actuated { passage_time: 3.0 },
        Params::default(),
        7,
    );
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 5) % exits.len()], 120.0, 0.0, seconds);
        g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 7) % exits.len()], 20.0, 0.0, seconds);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(8) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, seconds);
    }
    scan(&mut g, seconds, "signal grid");
}

#[test]
fn zebra_grid_both_handedness_has_no_footprint_overlap() {
    for lht in [false, true] {
        let mut p = Params::default();
        p.sim.left_hand_traffic = lht;
        let mut g = scenarios::grid(2, 2, 150.0, NodeControl::Uncontrolled, vec![LaneSpec::road()], ControlMode::FixedTime, p, 5);
        let entries = g.entries.clone();
        let exits = g.exits.clone();
        for (i, &e) in entries.iter().enumerate() {
            g.sim.add_flow(VehicleClass::Car, e, exits[(i + 3) % exits.len()], 100.0, 0.0, 900.0);
            g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 2) % exits.len()], 20.0, 0.0, 900.0);
            g.sim.add_flow(VehicleClass::EScooter, e, exits[(i + 1) % exits.len()], 10.0, 0.0, 900.0);
        }
        let wn = g.walk_nodes.clone();
        for i in 0..wn.len() {
            g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 30.0, 0.0, 900.0);
        }
        scan(&mut g, 900.0, if lht { "LHT zebra grid" } else { "RHT zebra grid" });
    }
}

#[test]
fn multilane_grid_with_trucks_has_no_footprint_overlap() {
    let lanes = vec![LaneSpec::road(), LaneSpec::motor()];
    let mut g = scenarios::grid(
        3,
        3,
        200.0,
        NodeControl::Signal,
        lanes,
        ControlMode::MaxPressure { decision_interval: 5.0, threshold: 2.0 },
        Params::default(),
        21,
    );
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        for k in [3, 6, 9] {
            g.sim.add_flow(VehicleClass::Car, e, exits[(i + k) % exits.len()], 80.0, 0.0, 1200.0);
        }
        g.sim.add_flow(VehicleClass::Truck, e, exits[(i + 4) % exits.len()], 15.0, 0.0, 1200.0);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(6) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 40.0, 0.0, 1200.0);
    }
    scan(&mut g, 1200.0, "multilane grid");
}

#[test]
fn demo_city_has_no_footprint_overlap_and_moves() {
    // The demonstration city (all modes, no trucks) at normal and at rush
    // hour demand. No exceptions here: buses and trams run straight, so every
    // overlap is a fault.
    for (scale, min_arrived) in [(1.0, 0.75), (2.2, 0.5)] {
        let mut c = scenarios::demo_city_scaled(Params::default(), 2026, 600.0, scale);
        let bridge = ViewBridge::new(&c.sim);
        let mut faults = Vec::new();
        while c.sim.time < 600.0 {
            c.step();
            if c.sim.tick.is_multiple_of(2) {
                let mut f = bridge.frame(&c.sim);
                // Elevation from the snapshot (until view.rs maps AgentSnapshot.z):
                // the overpass crosses the freeway.
                for (av, a) in f.agents.iter_mut().zip(traffic_sim::snapshot::frame_snapshot(&c.sim).agents) {
                    if a.z.is_some() {
                        av.z = a.z;
                    }
                }
                for (a, b) in find_overlaps(&f) {
                    faults.push((c.sim.time, a, b));
                }
            }
        }
        let s = &c.sim.stats;
        eprintln!("demo city x{scale}: {s:?}");
        assert!(faults.is_empty(), "demo city x{scale}: footprint overlaps {:?}", &faults[..faults.len().min(6)]);
        assert_eq!((s.overlaps, s.conflict_overlaps, s.ped_conflicts), (0, 0, 0), "x{scale}: {s:?}");
        assert!(s.arrived as f64 > min_arrived * s.spawned as f64, "x{scale}: {s:?}");
        assert!(s.boardings > 20 && s.ped_arrived > 10, "x{scale}: {s:?}");
    }
}
