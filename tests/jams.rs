//! Jams must end: no rule may make road users wait for each other for good.
//! Each test here was a permanent jam (or a missed stop) before it was fixed.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{modes, LaneSpec, LinkSpec, NetworkBuilder, NodeControl};
use traffic_sim::rng::SplitMix64;
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::sim::NewUser;
use traffic_sim::transit::{Fare, Line};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::{Params, Simulation};
use traffic_view_api::find_overlaps;

/// `n` x `n` junctions with traffic from every side (also trucks and riders).
fn grid(n: usize, lanes: usize, control: NodeControl, per_hour: f64, seed: u64, end: f64) -> scenarios::Grid {
    let spec = vec![LaneSpec::road(); lanes];
    let mut g = scenarios::grid(n, n, 160.0, control, spec, ControlMode::Actuated { passage_time: 3.0 }, Params::default(), seed);
    let (entries, exits) = (g.entries.clone(), g.exits.clone());
    let classes = [VehicleClass::Car, VehicleClass::Car, VehicleClass::Car, VehicleClass::Truck, VehicleClass::Bicycle];
    for (i, &e) in entries.iter().enumerate() {
        for k in 1..6 {
            let to = exits[(i + 2 * k) % exits.len()];
            g.sim.add_flow(classes[(i + k) % 5], e, to, per_hour, 0.0, end);
        }
    }
    let walk = g.walk_nodes.clone();
    for i in 0..walk.len() {
        g.sim.add_ped_flow(walk[i], walk[(i + walk.len() / 2) % walk.len()], 30.0, 0.0, end);
    }
    g
}

/// Vehicles that are still there, without the trucks that make a delivery.
fn left(sim: &Simulation) -> usize {
    sim.vehicles.iter().filter(|v| v.alive && !v.delivering()).count()
}

/// The all-way stop grid fills up in ten minutes of heavy traffic. When no
/// new traffic comes, it must clear. (The turn at an all-way stop went to
/// vehicles that could not use it: a full street, a truck with somebody in
/// its turn, a rider that has to let the one beside it go first.)
#[test]
fn a_full_grid_clears_when_the_demand_ends() {
    let (mut all, mut stay) = (0, 0);
    for seed in 1..=4 {
        let mut g = grid(3, 2, NodeControl::AllWayStop, 120.0, seed, 600.0);
        g.sim.run_for(600.0);
        g.sim.set_demand_scale(0.0);
        g.sim.run_for(1200.0);
        let st = &g.sim.stats;
        eprintln!("seed {seed}: spawned {} arrived {} left {}", st.spawned, st.arrived, left(&g.sim));
        assert_eq!(st.overlaps + st.conflict_overlaps, 0, "seed {seed}: overlaps");
        all += st.spawned;
        stay += left(&g.sim);
    }
    assert!(all > 3000, "the grid must be full: {all}");
    assert!(stay * 50 < all as usize, "{stay} of {all} vehicles stay in a jam");
}

/// A car put down at the very end of a lane stood exactly at the start of its
/// connector and counted as inside the junction: everybody waited for it.
#[test]
fn a_car_put_down_at_the_stop_line_does_not_lock_the_junction() {
    for seed in 1..=3 {
        let mut g = grid(1, 1, NodeControl::AllWayStop, 60.0, seed, 700.0);
        g.sim.run_for(60.0);
        let lane = g.sim.net.links[g.entries[0]].lanes[0];
        let (at, _) = g.sim.net.lane_pose(lane, g.sim.net.lanes[lane].length - 1.0, 0.0);
        let mut placed = false;
        for _ in 0..400 {
            let empty = g.sim.lane_vehicles(lane).first().is_none_or(|&(_, s)| s < g.sim.net.lanes[lane].length - 30.0);
            if empty && g.sim.place_new(NewUser::Vehicle(VehicleClass::Car), at).is_ok() {
                placed = true;
                break;
            }
            g.sim.step();
        }
        assert!(placed, "seed {seed}: no room for the car");
        g.sim.set_demand_scale(0.0);
        g.sim.run_for(400.0);
        assert_eq!(left(&g.sim), 0, "seed {seed}: vehicles stay at the junction");
    }
}

/// An incident near the start of a lane is refused while a fast vehicle that
/// goes there is on the connector, or before it, and cannot stop in time.
#[test]
fn an_incident_after_a_junction_needs_room_for_the_vehicles_before_it() {
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let n: Vec<_> = (0..3).map(|i| b.add_node(Vec2::new(400.0 * i as f64, 0.0), NodeControl::Priority)).collect();
    let fast = LaneSpec { speed_limit: 25.0, ..LaneSpec::motor() };
    let l1 = b.add_link(LinkSpec::new(n[0], n[1], vec![fast.clone()]));
    let l2 = b.add_link(LinkSpec::new(n[1], n[2], vec![fast]));
    let net = b.build(&p).unwrap();
    let mut sim = Simulation::new(net, p, 3);
    let (first, second) = (sim.net.links[l1].lanes[0], sim.net.links[l2].lanes[0]);
    let car = sim.spawn_vehicle_at(VehicleClass::Car, vec![l1, l2], first, 100.0, 25.0);
    let (mut refused, mut placed) = (0, 0);
    while sim.vehicles[car].alive && sim.vehicles[car].lane != second {
        match sim.add_incident(second, 8.0) {
            Ok(_) => {
                sim.clear_incidents();
                placed += 1;
            }
            Err(_) => refused += 1,
        }
        sim.step();
    }
    assert!(placed > 0, "from far away the car can stop");
    let v = sim.vehicles[car].v;
    let need = v * v / (2.0 * sim.vehicles[car].driver.max_decel);
    assert!(refused as f64 * v * sim.dt() > need, "refused for {refused} steps at {v:.1} m/s only");
}

/// Two riders side by side at the stop line: the outer one turns to the kerb
/// side, the inner one turns across. Their paths cross, so one of them goes
/// first; it does not matter which one, but both must go.
#[test]
fn two_riders_whose_turns_cross_both_go() {
    for control in [NodeControl::AllWayStop, NodeControl::Signal] {
        for first in [0, 1] {
            let mut g = grid(1, 1, control, 0.0, 5, 1.0);
            let sim = &mut g.sim;
            let from = g.entries[0];
            let lane = sim.net.links[from].lanes[0];
            let turn_to = |sim: &Simulation, t: traffic_sim::network::Turn| {
                let c = *sim.net.lanes[lane].next.iter().find(|&&c| sim.net.lanes[c].turn == t).expect("the turn exists");
                sim.net.lanes[sim.net.lanes[c].to_lane.unwrap()].link.unwrap()
            };
            let (near, far) = (turn_to(sim, traffic_sim::network::Turn::Near), turn_to(sim, traffic_sim::network::Turn::Far));
            let s = sim.net.lanes[lane].length - 4.0;
            // (route, place in the lane): the lower id decides ties.
            let mut riders = [(near, 0.0), (far, -1.05)];
            riders.rotate_left(first);
            for (to, lat) in riders {
                let id = sim.spawn_vehicle_at(VehicleClass::Bicycle, vec![from, to], lane, s, 0.0);
                sim.vehicles[id].lat = lat;
            }
            sim.run_for(150.0);
            assert_eq!(left(sim), 0, "{control:?}, first {first}: a rider waits for good");
            assert_eq!(sim.stats.overlaps, 0);
        }
    }
}

/// A bus on a free road asked for the junction so early that it could not
/// change to the lane of its stop any more, and drove past the stop.
#[test]
fn a_bus_changes_to_the_lane_of_its_stop() {
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let n: Vec<_> = (0..5).map(|i| b.add_node(Vec2::new(150.0 * i as f64, 0.0), NodeControl::Priority)).collect();
    let road = || vec![LaneSpec::road(), LaneSpec::motor()];
    let links: Vec<_> = n.windows(2).map(|w| b.add_link(LinkSpec::new(w[0], w[1], road()))).collect();
    let net = b.build(&p).unwrap();
    let mut sim = Simulation::new(net, p, 8);
    // The stop is at 80 m on the third link; the bus starts in the inner lane
    // because a car stands in the kerb lane of the first two links.
    let stop = sim.add_stop("A", sim.net.links[links[2]].lanes[0], 80.0, false);
    let line = sim.add_line(Line {
        id: 0,
        name: "10".into(),
        class: VehicleClass::Bus,
        route: links.clone(),
        stops: vec![stop],
        fare: Fare::SmartCard,
        board_streams: 1,
        alight_streams: 1,
        capacity: 80,
        seats: 30,
        alight_share: 0.3,
        signal_priority: false,
    });
    sim.add_incident(sim.net.links[links[0]].lanes[0], 100.0).unwrap();
    sim.add_incident(sim.net.links[links[1]].lanes[0], 100.0).unwrap();
    // Cars beside the bus in the kerb lane.
    sim.add_flow(VehicleClass::Car, links[0], links[3], 500.0, 0.0, 1200.0);
    for _ in 0..12 {
        sim.dispatch(line);
        sim.run_for(100.0);
    }
    sim.run_for(200.0);
    assert_eq!(sim.stats.missed_stops, 0, "buses drove past their stop");
    assert_eq!(left(&sim), 2, "only the two broken-down cars stay");
}

/// Random actions of a player for some minutes. After that the incidents are
/// cleared, no new traffic comes, and everybody must get to the end of the
/// trip. No two footprints may overlap at any time.
fn play(seed: u64) {
    let mut sim = scenarios::demo_city_scaled(Params::default(), seed, 500.0, 1.2).sim;
    let bridge = ViewBridge::new(&sim);
    let mut r = SplitMix64::keyed(&[seed, 99]);
    let pick = |r: &mut SplitMix64, n: usize| ((r.unit() * n as f64) as usize).min(n - 1);
    let lanes: Vec<usize> =
        (0..sim.net.lanes.len()).filter(|&l| sim.net.lanes[l].link.is_some() && sim.net.lanes[l].allows(modes::CAR)).collect();
    let classes = [VehicleClass::Car, VehicleClass::Truck, VehicleClass::Bicycle, VehicleClass::EScooter];
    let mut done = [0; 6];
    while sim.time < 500.0 {
        for _ in 0..2 {
            let lane = lanes[pick(&mut r, lanes.len())];
            let s = sim.net.lanes[lane].length * r.unit();
            let at = sim.net.lane_pose(lane, s, 0.0).0;
            match pick(&mut r, 32) {
                0..=3 if sim.incidents().len() < 14 => done[0] += sim.add_incident(lane, s).is_ok() as usize,
                4..=6 if !sim.incidents().is_empty() => {
                    let all = sim.incidents();
                    done[1] += sim.clear_incident(all[pick(&mut r, all.len())].0) as usize;
                }
                7..=12 if sim.held().is_empty() => {
                    let free = |v: &&traffic_sim::vehicle::Vehicle| v.alive && !v.disabled && v.transit.is_none();
                    let ids: Vec<u64> = sim.vehicles.iter().filter(free).map(|v| v.agent_key).collect();
                    done[2] += (!ids.is_empty() && sim.pick_up(ids[pick(&mut r, ids.len())]).is_ok()) as usize;
                }
                13..=24 if !sim.held().is_empty() => {
                    let id = sim.held()[0].id;
                    done[3] += sim.put_down(id, at).is_ok() as usize;
                }
                25..=28 => done[4] += sim.place_new(NewUser::Vehicle(classes[pick(&mut r, 4)]), at).is_ok() as usize,
                29..=31 => {
                    let half = Vec2::new(1.0, 1.0) * (80.0 + 400.0 * r.unit());
                    sim.set_meso_view((r.unit() < 0.7).then(|| (at - half, at + half)), 60.0);
                    done[5] += 1;
                }
                _ => {}
            }
        }
        sim.run_for(1.0);
        let overlaps = find_overlaps(&bridge.frame(&sim));
        assert!(overlaps.is_empty(), "seed {seed}, {:.0} s: {overlaps:?} overlap", sim.time);
    }
    assert!(done.iter().all(|&n| n > 10), "seed {seed}: actions {done:?}");
    sim.clear_incidents();
    sim.set_meso_view(None, 0.0);
    sim.set_demand_scale(0.0);
    sim.run_for(900.0);
    let stay: Vec<_> = sim.vehicles.iter().filter(|v| v.alive && !v.delivering()).map(|v| (v.agent_key, v.class, v.lane, v.s)).collect();
    assert!(stay.is_empty(), "seed {seed}: {} vehicles stay: {:?}", stay.len(), &stay[..stay.len().min(5)]);
}

#[test]
fn everybody_arrives_after_random_actions_of_a_player() {
    (1..=6).for_each(play);
}

#[test]
fn everybody_arrives_after_more_random_actions() {
    (7..=12).for_each(play);
}

/// Four roads meet without signs, and somebody stands at each line. The turn
/// to go first is for a driver who can go: not for the one with the longest
/// wait who stands behind another car.
#[test]
fn the_turn_goes_to_the_first_car_of_a_queue() {
    let mut g =
        scenarios::grid(1, 1, 120.0, NodeControl::Uncontrolled, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 1);
    let straight_on = |sim: &Simulation, e: usize| {
        let d = sim.net.links[e].reference.end_dir();
        *g.exits.iter().find(|&&x| sim.net.links[x].reference.start_dir().dot(d) > 0.9).unwrap()
    };
    let routes: Vec<_> = g.entries.iter().map(|&e| vec![e, straight_on(&g.sim, e)]).collect();
    let mut behind = Vec::new();
    for r in &routes {
        let lane = g.sim.net.links[r[0]].lanes[0];
        let line = g.sim.net.lanes[lane].length - g.sim.net.lanes[lane].stop_back;
        let first = g.sim.spawn_vehicle_at(VehicleClass::Car, r.clone(), lane, line - 0.5, 0.0);
        let rear = line - 0.5 - g.sim.vehicles[first].driver.length;
        behind.push(g.sim.spawn_vehicle_at(VehicleClass::Car, r.clone(), lane, rear - 1.0, 0.0));
    }
    for id in behind {
        g.sim.vehicles[id].wait_time = 100.0;
    }
    g.sim.run_for(120.0);
    assert_eq!(g.sim.stats.arrived, 8);
}

/// Two trucks have the right to go, and the path of each sweeps the end of
/// the lane of the other: one of them goes first.
#[test]
fn two_trucks_do_not_wait_for_each_other() {
    let new =
        || scenarios::grid(1, 1, 120.0, NodeControl::Uncontrolled, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 1);
    let net = new().sim.net;
    let from = |c: usize| net.lanes[c].from_lane.unwrap();
    let sweeps = |c: usize, lane: usize| net.lanes[c].swept.iter().any(|z| z.other == lane);
    let turns: Vec<usize> = (0..net.lanes.len()).filter(|&c| net.lanes[c].is_connector()).collect();
    let mut pairs = 0;
    for &a in &turns {
        for &b in turns.iter().filter(|&&b| b > a && sweeps(a, from(b)) && sweeps(b, from(a))) {
            let mut g = new();
            for c in [a, b] {
                let l = &net.lanes[from(c)];
                let to = net.lanes[net.lanes[c].to_lane.unwrap()].link.unwrap();
                let id = g.sim.spawn_vehicle_at(VehicleClass::Truck, vec![l.link.unwrap(), to], from(c), l.length - l.stop_back - 0.5, 0.0);
                g.sim.vehicles[id].plan_next = Some(c);
                g.sim.vehicles[id].committed = Some(c);
            }
            g.sim.run_for(90.0);
            assert_eq!(g.sim.stats.arrived, 2, "turns {a} and {b}");
            assert_eq!(g.sim.stats.overlaps + g.sim.stats.conflict_overlaps, 0);
            pairs += 1;
        }
    }
    assert!(pairs > 0, "no such pair of turns");
}

/// A side road meets a street whose queue stands back from the next signal.
/// Nobody in the queue has to give way to the side road, but after a while a
/// driver lets the first car in (it waited until the queue had gone).
#[test]
fn a_slow_queue_lets_a_driver_in_from_a_side_road() {
    let params = Params::default();
    let mut b = NetworkBuilder::new();
    let at = |x: f64, y: f64| Vec2::new(x, y);
    let west = b.add_node(at(-400.0, 0.0), NodeControl::Uncontrolled);
    let merge = b.add_node(at(0.0, 0.0), NodeControl::Priority);
    let side = b.add_node(at(0.0, -200.0), NodeControl::Uncontrolled);
    let signal = b.add_node(at(120.0, 0.0), NodeControl::Signal);
    let [south, north, east] =
        [(120.0, -200.0), (120.0, 200.0), (400.0, 0.0)].map(|(x, y)| b.add_node(at(x, y), NodeControl::Uncontrolled));
    let mut road = |from, to, priority| b.add_link(LinkSpec { priority, ..LinkSpec::new(from, to, vec![LaneSpec::motor()]) });
    let (main_in, ramp) = (road(west, merge, 2), road(side, merge, 1));
    road(merge, signal, 2);
    let (out, cross_in, cross_out) = (road(signal, east, 1), road(south, signal, 1), road(signal, north, 1));
    let mut net = b.build(&params).unwrap();
    let c = traffic_sim::signals::auto_plan(&mut net, signal, ControlMode::FixedTime, &params);
    let ramp_lane = net.links[ramp].lanes[0];
    let mut sim = Simulation::new(net, params, 5);
    sim.add_controller(c);
    sim.add_flow(VehicleClass::Car, main_in, out, 1600.0, 0.0, 1e6);
    sim.add_flow(VehicleClass::Car, cross_in, cross_out, 300.0, 0.0, 1e6);
    sim.add_flow(VehicleClass::Car, ramp, out, 120.0, 0.0, 1e6);
    let mut longest: f64 = 0.0;
    while sim.time < 1800.0 {
        sim.step();
        let first = sim.lane_vehicles(ramp_lane).first().map_or(0.0, |x| sim.vehicles[x.0].wait_time);
        longest = longest.max(first);
    }
    eprintln!("longest wait {longest:.0} s, arrived {}", sim.stats.arrived);
    assert_eq!(sim.stats.overlaps + sim.stats.conflict_overlaps, 0);
    assert!(longest < 180.0, "the first car of the side road waited {longest:.0} s");
}
