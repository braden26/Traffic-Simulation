//! Lane choice for a turn: early enough on short blocks, and in behind the
//! vehicle beside (`sim::lane_plan`, `Simulation::path_accel`).

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, LinkId, LinkSpec, NetworkBuilder, NodeControl};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{Params, Simulation};

/// A one-way avenue of `lanes` lanes and `blocks` blocks of 80 m (as in
/// Manhattan) to the north, with a one-way street to the west (the far side) after each block.
fn avenue(lanes: usize, blocks: usize) -> (Simulation, Vec<LinkId>, Vec<LinkId>) {
    let mut b = NetworkBuilder::new();
    let nodes: Vec<_> = (0..=blocks + 1).map(|i| b.add_node(Vec2::new(0.0, 80.0 * i as f64), NodeControl::Priority)).collect();
    let spec = || vec![LaneSpec::motor(); lanes];
    let blocks: Vec<_> = nodes.windows(2).map(|w| b.add_link(LinkSpec { priority: 1, ..LinkSpec::new(w[0], w[1], spec()) })).collect();
    let streets = nodes[1..nodes.len() - 1]
        .iter()
        .enumerate()
        .map(|(i, &n)| {
            let end = b.add_node(Vec2::new(-150.0, 80.0 * (i + 1) as f64), NodeControl::Priority);
            b.add_link(LinkSpec::new(n, end, vec![LaneSpec::motor()]))
        })
        .collect();
    let net = b.build(&Params::default()).expect("valid network");
    (Simulation::new(net, Params::default(), 1), blocks, streets)
}

/// A driver in the kerb lane who turns left from the far lane in four blocks
/// moves over on the way, not only on the last block.
#[test]
fn a_driver_moves_over_some_blocks_before_the_turn() {
    let (mut sim, blocks, streets) = avenue(4, 4);
    let mut route = blocks[..4].to_vec();
    route.push(streets[3]);
    let lane = sim.net.links[blocks[0]].lanes[0];
    let car = sim.spawn_vehicle_at(VehicleClass::Car, route, lane, 10.0, 8.0);
    let mut at_last_block = None;
    while sim.stats.arrived == 0 && sim.time < 120.0 {
        sim.step();
        let v = &sim.vehicles[car];
        if v.alive && sim.net.lanes[v.lane].link == Some(blocks[3]) && at_last_block.is_none() {
            at_last_block = Some(sim.net.lanes[v.lane].index);
        }
    }
    assert_eq!((sim.stats.arrived, sim.stats.stranded_reroutes), (1, 0));
    assert!(at_last_block >= Some(2), "lane at the start of the last block: {at_last_block:?}");
}

/// Two cars drive side by side at the same speed, and the one at the kerb
/// must turn from the lane of the other: one of them falls back.
#[test]
fn a_driver_goes_in_behind_the_car_beside() {
    for (mine, other) in [(12.0, 12.5), (12.5, 12.0), (12.0, 12.0)] {
        let (mut sim, blocks, streets) = avenue(2, 3);
        let mut route = blocks[..3].to_vec();
        route.push(streets[2]);
        let lanes = sim.net.links[blocks[0]].lanes.clone();
        let car = sim.spawn_vehicle_at(VehicleClass::Car, route, lanes[0], mine, 8.0);
        let beside = sim.spawn_vehicle_at(VehicleClass::Car, blocks.clone(), lanes[1], other, 8.0);
        // The same driver: they stay side by side for ever if nobody yields.
        sim.vehicles[beside].driver = sim.vehicles[car].driver.clone();
        sim.run_for(90.0);
        assert_eq!((sim.stats.arrived, sim.stats.stranded_reroutes), (2, 0), "at {mine} and {other}");
        assert_eq!(sim.stats.overlaps, 0);
    }
}
