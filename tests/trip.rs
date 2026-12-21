//! Follow camera data (`Simulation::trip`): the path left starts at the
//! road user and ends at its destination, and gets shorter as it goes.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::sim::PED_ID_BASE;
use traffic_sim::snapshot::frame_snapshot;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

#[test]
fn trip_path_runs_from_the_road_user_to_its_destination() {
    let mut g = scenarios::grid(3, 3, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 4);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 4) % exits.len()], 120.0, 0.0, 900.0);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(6) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, 900.0);
    }
    g.sim.run_for(120.0);
    let frame = frame_snapshot(&g.sim);
    let car = frame.agents.iter().find(|a| a.id < PED_ID_BASE && a.speed > 3.0).expect("a moving car");
    let person = frame.agents.iter().find(|a| a.id >= PED_ID_BASE).expect("a person");
    for a in [car, person] {
        let t = g.sim.trip(a.id).expect("on the road");
        let first = Vec2::new(t.path[0][0], t.path[0][1]);
        assert!(first.distance(Vec2::new(a.x, a.y)) < 10.0, "{}: path starts at the road user", t.kind);
        assert!(t.remaining > 0.0 && t.trip_time > 0.0 && t.path.len() >= 2);
        // The end: the destination node (person) or the end of the last
        // link of the route (vehicle).
        let last = Vec2::new(t.path[t.path.len() - 1][0], t.path[t.path.len() - 1][1]);
        if a.id >= PED_ID_BASE {
            let p = g.sim.peds.iter().find(|p| p.alive && p.key == a.id - PED_ID_BASE).unwrap();
            assert!(last.distance(g.sim.net.walk_nodes[p.dest].pos) < 1e-6);
        } else {
            let v = g.sim.vehicles.iter().find(|v| v.alive && v.agent_key == a.id).unwrap();
            let end = g.sim.net.links[*v.route.last().unwrap()].reference.last();
            assert!(last.distance(end) < 8.0, "vehicle path ends {:.1} m from its exit", last.distance(end));
        }
    }
    let r0 = g.sim.trip(car.id).unwrap().remaining;
    g.sim.run_for(10.0);
    if let Some(t) = g.sim.trip(car.id) {
        assert!(t.remaining < r0, "{} !< {r0}", t.remaining);
    }
    assert!(g.sim.trip(1 << 39).is_none());
}
