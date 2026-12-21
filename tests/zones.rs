//! Speed signs and slow zones: a lower limit on a street slows the drivers
//! on it (each keeps their own speed factor), and putting back the limit of
//! the network as built restores the speeds.

use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

#[test]
fn slow_zone_slows_the_street_and_reset_restores_it() {
    let mut g = scenarios::grid(3, 3, 300.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 8);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 4) % exits.len()], 200.0, 0.0, 2000.0);
    }
    // The street: the longest inner link.
    let link =
        (0..g.sim.net.links.len()).max_by(|&a, &b| g.sim.net.links[a].length.partial_cmp(&g.sim.net.links[b].length).unwrap()).unwrap();
    let lane = g.sim.net.links[link].lanes[0];
    let len = g.sim.net.lanes[lane].length;
    let limit0 = g.sim.net.lanes[lane].speed_limit;
    // Mean speed of cars in the middle part of the street over `secs`.
    let mean = |sim: &mut traffic_sim::Simulation, secs: f64| {
        let (mut sum, mut n) = (0.0, 0);
        let end = sim.time + secs;
        while sim.time < end {
            sim.step();
            for v in sim.vehicles.iter().filter(|v| v.alive && v.lane == lane && v.s > 0.4 * len && v.s < 0.7 * len) {
                sum += v.v;
                n += 1;
            }
        }
        sum / n.max(1) as f64
    };
    g.sim.run_for(200.0);
    let before = mean(&mut g.sim, 500.0);
    let zone = 20.0 * 0.44704; // 20 mph
    assert!(g.sim.set_speed_limit(link, Some(100.0)).is_err());
    g.sim.set_speed_limit(link, Some(zone)).unwrap();
    assert_eq!(g.sim.speed_zones(), &[(link, zone)]);
    g.sim.run_for(60.0);
    let slow = mean(&mut g.sim, 500.0);
    g.sim.set_speed_limit(link, None).unwrap();
    assert!(g.sim.speed_zones().is_empty());
    assert_eq!(g.sim.net.lanes[lane].speed_limit, limit0);
    g.sim.run_for(60.0);
    let after = mean(&mut g.sim, 500.0);
    eprintln!("limit {:.1} -> {zone:.1} m/s: mean {before:.2} -> {slow:.2} -> {after:.2} m/s", limit0);
    // Drivers keep their speed factor (mean about 1.04 x the limit).
    assert!(slow < zone * 1.2 && slow > zone * 0.8, "slow zone mean {slow:.2}");
    assert!(before > slow * 1.3 && after > slow * 1.3);
    assert_eq!(g.sim.stats.overlaps, 0);
}
