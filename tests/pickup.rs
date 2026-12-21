//! Pick-up tool: lift a car and a pedestrian out of the traffic, put them
//! down elsewhere; they go on to their destinations. No footprint overlap,
//! no road user lost.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::sim::PED_ID_BASE;
use traffic_sim::snapshot::frame_snapshot;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

#[test]
fn pick_up_and_put_down_a_car_and_a_person() {
    let mut g = scenarios::grid(3, 3, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 3);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 4) % exits.len()], 120.0, 0.0, 600.0);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(6) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, 600.0);
    }
    g.sim.run_for(120.0);
    let frame = frame_snapshot(&g.sim);
    let car = frame.agents.iter().find(|a| a.id < PED_ID_BASE && a.speed > 3.0).expect("a moving car").id;
    let person = frame.agents.iter().find(|a| a.id >= PED_ID_BASE).expect("a person").id;
    let (veh0, ped0) = (g.sim.active_vehicles(), g.sim.active_peds());
    g.sim.pick_up(car).unwrap();
    g.sim.pick_up(person).unwrap();
    assert!(g.sim.pick_up(car).is_err(), "twice");
    assert_eq!((g.sim.active_vehicles(), g.sim.active_peds()), (veh0, ped0), "held road users still count");
    g.sim.step();
    let f = frame_snapshot(&g.sim);
    assert!(!f.agents.iter().any(|a| a.id == car || a.id == person), "held road users are not on the map");
    // Far from every street: refused, still in the hand.
    assert!(g.sim.put_down(car, Vec2::new(1e6, 1e6)).is_err());
    assert_eq!(g.sim.held().len(), 2);
    // Put the car on the middle of another street: the lane of an entry link
    // at its middle, and the person on a sidewalk near there.
    let lane = g.sim.net.links[entries[2]].lanes[0];
    let mut put = false;
    for k in 0..20 {
        let s = g.sim.net.lanes[lane].length * (0.3 + 0.03 * k as f64);
        let (p, _) = g.sim.net.lane_pose(lane, s, 0.0);
        if g.sim.put_down(car, p).is_ok() {
            put = true;
            break;
        }
    }
    assert!(put, "car put down");
    let (p, _) = g.sim.net.lane_pose(lane, g.sim.net.lanes[lane].length * 0.5, 0.0);
    g.sim.put_down(person, p + Vec2::new(0.0, 8.0)).or_else(|_| g.sim.put_back(person)).unwrap();
    assert!(g.sim.held().is_empty());
    assert_eq!((g.sim.active_vehicles(), g.sim.active_peds()), (veh0, ped0));
    // Both go on: they leave the map at their destinations.
    let bridge = ViewBridge::new(&g.sim);
    let mut gone = (false, false);
    while g.sim.time < 900.0 && !(gone.0 && gone.1) {
        g.sim.step();
        let f = bridge.frame(&g.sim);
        assert!(find_overlaps(&f).is_empty(), "t={:.2}", g.sim.time);
        gone = (!f.agents.iter().any(|a| a.id == car), !f.agents.iter().any(|a| a.id == person));
    }
    assert!(gone.0 && gone.1, "both reach their destinations: {gone:?}");
    let s = &g.sim.stats;
    assert_eq!(s.spawned, s.arrived + g.sim.active_vehicles() as u64 + s.teleported);
    assert_eq!(s.overlaps, 0);
}

/// Braden's report: a person put down appeared far from the tap. The lateral
/// offset to a walk edge's line was used as the distance, so a tap far
/// beyond the end of an edge along its line chose that edge. Now the person
/// lands within reach of the tap, or the put-down is refused.
#[test]
fn a_person_lands_near_the_tap() {
    let mut city = scenarios::demo_city(Params::default(), 1, 3600.0);
    let sim = &mut city.sim;
    sim.run_for(200.0);
    let mut placed = 0;
    for trial in 0..30usize {
        let peds: Vec<(u64, Vec2)> = sim.peds.iter().filter(|p| p.alive).map(|p| (p.key, p.pos)).collect();
        let (key, _) = peds[(trial * 7919) % peds.len()];
        let (_, target) = peds[(trial * 104_729 + 3) % peds.len()];
        let id = PED_ID_BASE + key;
        sim.pick_up(id).unwrap();
        let at = target + Vec2::new(1.0, 0.5);
        if sim.put_down(id, at).is_err() {
            sim.put_back(id).unwrap();
        } else {
            placed += 1;
            let p = sim.peds.iter().find(|p| p.alive && p.key == key).unwrap();
            assert!(p.pos.distance(at) < 15.0, "trial {trial}: put down {:.1} m from the tap", p.pos.distance(at));
        }
        sim.run_for(10.0);
    }
    assert!(placed >= 20, "only {placed} put down");
}

/// Review: a put-down at the end of the trip made the road user arrive (and
/// go from the map) on the next step. It is refused now.
#[test]
fn no_put_down_at_the_destination() {
    let mut city = scenarios::demo_city(Params::default(), 1, 3600.0);
    let sim = &mut city.sim;
    sim.run_for(200.0);
    let mut refused = 0;
    let keys: Vec<u64> = sim.peds.iter().filter(|p| p.alive).map(|p| p.key).take(20).collect();
    for key in keys {
        let Some(p) = sim.peds.iter().find(|p| p.alive && p.key == key) else { continue };
        let dest = sim.net.walk_nodes[p.dest].pos;
        let id = PED_ID_BASE + key;
        sim.pick_up(id).unwrap();
        match sim.put_down(id, dest) {
            Err(_) => {
                refused += 1;
                sim.put_back(id).unwrap();
            }
            Ok(()) => {
                // Put down near (not at) the destination: still on the map.
                sim.run_for(0.5);
                assert!(sim.peds.iter().any(|q| q.alive && q.key == key), "the person went from the map at once");
            }
        }
    }
    assert!(refused > 0);
}
