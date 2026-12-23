//! Pick-up tool: lift a car and a pedestrian out of the traffic, put them
//! down elsewhere; they go on to their destinations. No footprint overlap,
//! no road user lost.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::sim::{NewUser, PED_ID_BASE};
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
    // (A car can come or go in this step.)
    let (veh0, ped0) = (g.sim.active_vehicles(), g.sim.active_peds());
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
            Ok(_) => {
                // Put down near (not at) the destination: still on the map.
                sim.run_for(0.5);
                assert!(sim.peds.iter().any(|q| q.alive && q.key == key), "the person went from the map at once");
            }
        }
    }
    assert!(refused > 0);
}

/// The mark at the pointer: the check gives the same answer as the put-down
/// (place or reason), and changes nothing.
#[test]
fn the_check_is_the_put_down() {
    let mut city = scenarios::demo_city(Params::default(), 2, 3600.0);
    let sim = &mut city.sim;
    sim.run_for(200.0);
    let (mut ok, mut refused) = (0, 0);
    for trial in 0..60usize {
        let f = frame_snapshot(sim);
        let road: Vec<_> =
            f.agents.iter().filter(|a| a.id >= PED_ID_BASE || a.lane.is_some_and(|l| !sim.net.lanes[l].is_connector())).collect();
        let a = road[(trial * 7919) % road.len()];
        let b = road[(trial * 104_729 + 3) % road.len()];
        let (id, at) = (a.id, Vec2::new(b.x + 9.0, b.y + 1.0));
        if sim.pick_up(id).is_err() {
            continue; // a bus
        }
        let hash = sim.state_hash();
        let check = sim.check_put_down(id, at);
        assert_eq!(hash, sim.state_hash(), "a check changes nothing");
        assert_eq!(check, sim.put_down(id, at), "trial {trial}");
        match check {
            Err(_) => {
                refused += 1;
                // No room now (traffic behind): it goes back a little later.
                let mut n = 0;
                while sim.put_back(id).is_err() {
                    sim.run_for(1.0);
                    n += 1;
                    assert!(n < 60, "trial {trial}: {id} finds no room");
                }
            }
            Ok(spot) => {
                ok += 1;
                let f = frame_snapshot(sim);
                let me = f.agents.iter().find(|a| a.id == id).expect("on the map");
                assert!(Vec2::new(me.x, me.y).distance(Vec2::new(spot.x, spot.y)) < 0.05, "trial {trial}: stands at the mark");
                if id < PED_ID_BASE {
                    assert!((me.heading - spot.heading).sin().abs() < 0.01, "trial {trial}: heading");
                }
            }
        }
        sim.run_for(3.0);
    }
    // Enough of both answers (24 seeds give 12 to 31 put down).
    assert!(ok >= 10 && refused >= 5, "{ok} put down, {refused} refused");
}

/// New road users of each kind: they stand where the check says, overlap
/// nobody, go to a destination and leave; the counts stay right.
#[test]
fn new_road_users_join_the_traffic() {
    let mut city = scenarios::demo_city(Params::default(), 4, 3600.0);
    city.sim.run_for(120.0);
    let kinds = [
        NewUser::Vehicle(VehicleClass::Car),
        NewUser::Vehicle(VehicleClass::Truck),
        NewUser::Vehicle(VehicleClass::Bicycle),
        NewUser::Vehicle(VehicleClass::EScooter),
        NewUser::Person,
        NewUser::Ambulance,
    ];
    let sim = &mut city.sim;
    assert!(sim.place_new(NewUser::Vehicle(VehicleClass::Bus), Vec2::new(0.0, 0.0)).is_err());
    assert!(sim.place_new(kinds[0], Vec2::new(1e6, 1e6)).is_err());
    let bridge = ViewBridge::new(sim);
    let mut ids = Vec::new();
    for (k, &kind) in kinds.iter().enumerate() {
        let mut placed = 0;
        for n in 0..200usize {
            // Points spread over the lanes (or sidewalks) of this kind.
            let at = match kind {
                NewUser::Vehicle(_) | NewUser::Ambulance => {
                    let c = if let NewUser::Vehicle(c) = kind { c } else { VehicleClass::Car };
                    let l = sim.put_down_lanes(c);
                    let q = l[(n * 7919 + k) % l.len()];
                    sim.net.lane_pose(q, sim.net.lanes[q].length * 0.5, 0.0).0
                }
                NewUser::Person => {
                    let e = &sim.net.walk_edges[(n * 7919) % sim.net.walk_edges.len()];
                    e.geom.point_at(e.geom.length() * 0.5)
                }
            };
            let hash = sim.state_hash();
            let check = sim.check_new(kind, at);
            assert_eq!(hash, sim.state_hash(), "a check changes nothing");
            let got = sim.place_new(kind, at);
            assert_eq!(check, got.clone().map(|g| g.1));
            if let Ok((id, spot)) = got {
                let f = bridge.frame(sim);
                let me = f.agents.iter().find(|a| a.id == id).expect("on the map");
                assert!(Vec2::new(me.x, me.y).distance(Vec2::new(spot.x, spot.y)) < 0.05);
                ids.push(id);
                placed += 1;
            }
            assert!(find_overlaps(&bridge.frame(sim)).is_empty(), "overlap after a new {kind:?}");
            sim.run_for(1.0);
            assert!(find_overlaps(&bridge.frame(sim)).is_empty(), "overlap with a new {kind:?}");
            if placed == 12 {
                break;
            }
        }
        assert_eq!(placed, 12, "{kind:?}");
    }
    sim.set_demand_scale(0.0);
    for _ in 0..900 {
        sim.run_for(1.0);
        assert!(find_overlaps(&bridge.frame(sim)).is_empty());
    }
    let left = frame_snapshot(sim).agents.iter().filter(|a| ids.contains(&a.id)).count();
    assert!(left <= 2, "{left} of {} are still on the way", ids.len());
    let st = &sim.stats;
    assert_eq!(st.spawned, st.arrived + st.teleported + sim.active_vehicles() as u64);
    assert_eq!((st.overlaps, st.conflict_overlaps, st.ped_conflicts, st.red_runs), (0, 0, 0, 0));
}

/// Esc puts a road user back on the street or sidewalk where it was: not on
/// the bridge above it, and not on the crossing street.
#[test]
fn put_back_keeps_the_street_and_the_level() {
    let mut city = scenarios::demo_city(Params::default(), 1, 3600.0);
    let sim = &mut city.sim;
    let (mut tried, mut waited) = (0, 0);
    for _ in 0..450 {
        sim.run_for(2.0);
        // Vehicles on a street, at a place that another street covers too.
        let at: Vec<(u64, usize, Vec2)> = sim
            .vehicles
            .iter()
            .filter(|v| v.alive && v.transit.is_none() && sim.net.lanes[v.lane].link.is_some())
            .map(|v| (v.agent_key, sim.net.lanes[v.lane].link.unwrap(), sim.net.lane_pose(v.lane, v.s - v.driver.length / 2.0, v.lat).0))
            .collect();
        for (id, link, p) in at {
            let covered = sim.net.lanes.iter().any(|l| {
                l.link.is_some_and(|k| k != link) && {
                    let (s, _) = l.geom.project(p);
                    s > 0.0 && s < l.length && l.geom.point_at(s).distance(p) < l.width / 2.0
                }
            });
            if !covered {
                continue;
            }
            tried += 1;
            sim.pick_up(id).unwrap();
            let mut n = 0;
            while sim.put_back(id).is_err() {
                sim.run_for(1.0); // no room now (a fast car behind)
                n += 1;
                assert!(n < 60, "vehicle {id} finds no room");
            }
            let v = sim.vehicles.iter().find(|v| v.alive && v.agent_key == id).unwrap();
            assert_eq!(sim.net.lanes[v.lane].link, Some(link), "vehicle {id}");
            waited += (n > 0) as usize;
            if n > 0 {
                break; // the list is out of date
            }
        }
    }
    assert!(tried > 100 && waited * 5 < tried, "{waited} of {tried} waited");
}

/// A held car and a held person go to the destination that the player chose.
#[test]
fn a_new_destination() {
    let mut city = scenarios::demo_city(Params::default(), 6, 3600.0);
    city.sim.run_for(150.0);
    let sim = &mut city.sim;
    let f = frame_snapshot(sim);
    let car = f.agents.iter().find(|a| a.id < PED_ID_BASE && a.speed > 3.0 && sim.pick_up(a.id).is_ok()).unwrap().id;
    let person = f.agents.iter().find(|a| a.id >= PED_ID_BASE).unwrap().id;
    sim.pick_up(person).unwrap();
    assert!(sim.set_destination(car, Vec2::new(1e6, 1e6)).is_err());
    assert!(sim.set_destination(person, Vec2::new(1e6, 1e6)).is_err());
    assert!(sim.set_destination(1, Vec2::new(0.0, 0.0)).is_err(), "not in the hand");
    for &x in &city.exits[..6] {
        let l = sim.net.lanes[sim.net.links[x].lanes[0]].clone();
        let to = sim.set_destination(car, l.geom.point_at(l.length / 2.0)).unwrap();
        assert!(to.distance(l.geom.last()) < 6.0);
        assert_eq!(sim.held_destination(car).unwrap(), to);
    }
    // (Not every sidewalk of the city joins the others.)
    let walks: Vec<Vec2> = city.walk_nodes.iter().map(|&n| sim.net.walk_nodes[n].pos).collect();
    let walk = *walks.iter().rev().find(|&&w| sim.set_destination(person, w).is_ok()).unwrap();
    assert!(sim.held_destination(person).unwrap().distance(walk) < 1e-9);
    let goal = [(car, sim.held_destination(car).unwrap()), (person, walk)];
    sim.put_back(car).unwrap();
    sim.put_back(person).unwrap();
    // Each goes from the map at its new destination.
    let mut last = [Vec2::new(0.0, 0.0); 2];
    let mut here = [true; 2];
    while here != [false; 2] {
        city.step();
        assert!(city.sim.time < 1500.0, "{here:?}");
        let f = frame_snapshot(&city.sim);
        for (k, (id, _)) in goal.iter().enumerate() {
            match f.agents.iter().find(|a| a.id == *id) {
                Some(a) => last[k] = Vec2::new(a.x, a.y),
                None => here[k] = false,
            }
        }
    }
    for (k, (_, to)) in goal.iter().enumerate() {
        assert!(last[k].distance(*to) < 12.0, "{k}: {:?} {to:?}", last[k]);
    }
}
