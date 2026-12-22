//! Kerb deliveries: trucks double-park in the kerb lane for their delivery
//! and go on after it; the traffic behind changes lanes around them. No
//! footprint overlap, no vehicle lost.

use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

#[test]
fn delivery_trucks_double_park_and_go_on() {
    let mut p = Params::default();
    p.truck.length = traffic_sim::params::Normal::new(8.0, 1.0, 6.5, 10.0);
    let mut g = scenarios::grid(3, 3, 200.0, NodeControl::Signal, vec![LaneSpec::road(), LaneSpec::road()], ControlMode::FixedTime, p, 6);
    g.sim.set_kerb_deliveries(1.0);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 5) % exits.len()], 100.0, 0.0, 2400.0);
        g.sim.add_flow(VehicleClass::Truck, e, exits[(i + 6) % exits.len()], 12.0, 0.0, 2400.0);
    }
    let bridge = ViewBridge::new(&g.sim);
    let mut max_now = 0;
    let mut faults = Vec::new();
    // Demand to 2,400 s; dwells are at most 60 min: by 6,600 s every
    // vehicle has finished its trip.
    while g.sim.time < 6600.0 {
        g.sim.step();
        max_now = max_now.max(g.sim.deliveries_now().len());
        for (a, b) in find_overlaps(&bridge.frame(&g.sim)) {
            if faults.len() < 5 {
                faults.push(format!("t {:.2}: {a} {b}", g.sim.time));
            }
        }
    }
    let s = &g.sim.stats;
    eprintln!("deliveries {} (up to {max_now} at once), arrived {}, now on road {}", s.deliveries, s.arrived, g.sim.active_vehicles());
    assert!(faults.is_empty(), "{faults:?}");
    assert!(s.deliveries >= 20, "deliveries: {}", s.deliveries);
    assert!(max_now >= 2);
    assert_eq!(s.overlaps, 0);
    assert_eq!(s.spawned, s.arrived + g.sim.active_vehicles() as u64 + s.teleported);
    assert_eq!(g.sim.active_vehicles(), 0, "every vehicle finished (no jam left by the deliveries)");
}

/// A truck whose route is one link (it starts on its destination link) gets
/// no delivery: the delivery link is never the first or the last link.
#[test]
fn a_truck_with_a_one_link_route_is_fine() {
    let mut g = scenarios::grid(
        2,
        2,
        200.0,
        NodeControl::Signal,
        vec![LaneSpec::road(), LaneSpec::road()],
        ControlMode::FixedTime,
        Params::default(),
        3,
    );
    g.sim.set_kerb_deliveries(1.0);
    let e = g.entries[0];
    let lane = g.sim.net.links[e].lanes[0];
    let id = g.sim.spawn_vehicle_at(VehicleClass::Truck, vec![e], lane, 20.0, 0.0);
    assert!(g.sim.vehicles[id].delivery.is_none());
    g.sim.run_for(60.0);
    assert_eq!(g.sim.stats.arrived, 1);
}

/// The truck leaves room for a long vehicle behind it on the link (else that
/// vehicle stands in the junction for the whole delivery) and for the
/// drivers who turn at the end of the street ahead of it.
#[test]
fn deliveries_leave_room_at_both_ends_of_the_block() {
    let mut p = Params::default();
    p.truck.length = traffic_sim::params::Normal::new(8.0, 1.0, 6.5, 10.0);
    // Short blocks, about as between two streets of Manhattan.
    let mut g = scenarios::grid(3, 3, 80.0, NodeControl::Signal, vec![LaneSpec::road(), LaneSpec::road()], ControlMode::FixedTime, p, 6);
    g.sim.set_kerb_deliveries(1.0);
    let (entries, exits) = (g.entries.clone(), g.exits.clone());
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Truck, e, exits[(i + 6) % exits.len()], 60.0, 0.0, 900.0);
    }
    let mut planned = 0;
    while g.sim.time < 900.0 {
        g.sim.step();
        for v in g.sim.vehicles.iter().filter(|v| v.alive) {
            let Some(d) = &v.delivery else { continue };
            let len = g.sim.net.lanes[g.sim.net.links[d.link].lanes[0]].length;
            planned += 1;
            assert!(
                d.s - v.driver.length >= 20.0 - 1e-9 && len - d.s >= 20.0 - 1e-9,
                "front {:.1} of {len:.1} m, truck {:.1} m",
                d.s,
                v.driver.length
            );
        }
    }
    assert!(planned > 0 && g.sim.stats.deliveries > 0);
}
