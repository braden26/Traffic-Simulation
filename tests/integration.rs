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
        let on: Vec<usize> =
            sim.vehicles.iter().filter(|v| v.alive && (v.route_idx == 1 || v.lane == conn)).map(|v| v.agent_key as usize).collect();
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
    let mut g =
        scenarios::grid(3, 3, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::Actuated { passage_time: 3.0 }, p, 7);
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

#[test]
fn saturated_all_way_stop_capacity() {
    // Four single-lane approaches, all full, 80 % straight on: 375-525
    // vehicles per hour and approach (research pass 11, doc 08 Section 3.3).
    let mut g =
        scenarios::grid(1, 1, 200.0, NodeControl::AllWayStop, vec![LaneSpec::motor()], ControlMode::FixedTime, Params::default(), 1);
    let (entries, exits) = (g.entries.clone(), g.exits.clone());
    assert_eq!(entries.len(), 4);
    for &a in &entries {
        let da = g.sim.net.links[a].reference.start_dir();
        for &b in &exits {
            let along = da.dot(g.sim.net.links[b].reference.start_dir());
            if along > -0.5 {
                g.sim.add_flow(VehicleClass::Car, a, b, if along > 0.5 { 720.0 } else { 90.0 }, 0.0, 5000.0);
            }
        }
    }
    g.sim.run_for(600.0);
    let before = g.sim.stats.arrived;
    g.sim.run_for(3600.0);
    let per_approach = (g.sim.stats.arrived - before) as f64 / 4.0;
    assert!((375.0..=525.0).contains(&per_approach), "{per_approach:.0} veh/h per approach");
    assert_safe(&g.sim, "saturated all-way stop");
}

fn assert_safe(sim: &traffic_sim::Simulation, what: &str) {
    let st = &sim.stats;
    assert_eq!(st.overlaps, 0, "{what}: vehicle overlaps");
    assert_eq!(st.conflict_overlaps, 0, "{what}: two vehicles inside one conflict area");
    assert_eq!(st.ped_conflicts, 0, "{what}: vehicle and pedestrian inside one conflict area");
    let stuck = sim.vehicles.iter().filter(|v| v.alive && v.stuck_time > 300.0).count();
    assert_eq!(stuck, 0, "{what}: vehicles stuck for 5 minutes");
}

#[test]
fn multilane_max_pressure_grid_with_lane_changes() {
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
            g.sim.add_flow(VehicleClass::Car, e, exits[(i + k) % exits.len()], 80.0, 0.0, 1800.0);
        }
        g.sim.add_flow(VehicleClass::Truck, e, exits[(i + 4) % exits.len()], 15.0, 0.0, 1800.0);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(6) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 40.0, 0.0, 1800.0);
    }
    g.sim.run_for(2700.0);
    eprintln!("{:?} active {}", g.sim.stats, g.sim.active_vehicles());
    assert_safe(&g.sim, "max-pressure grid");
    assert!(g.sim.stats.lane_changes > 100, "lane changes {}", g.sim.stats.lane_changes);
    assert!(g.sim.stats.arrived as f64 > 0.95 * g.sim.stats.spawned as f64);
}

#[test]
fn zebra_crossings_with_pedestrians_and_left_hand_traffic() {
    for lht in [false, true] {
        let mut p = Params::default();
        p.sim.left_hand_traffic = lht;
        let mut g = scenarios::grid(2, 2, 150.0, NodeControl::Uncontrolled, vec![LaneSpec::road()], ControlMode::FixedTime, p, 5);
        let entries = g.entries.clone();
        let exits = g.exits.clone();
        for (i, &e) in entries.iter().enumerate() {
            g.sim.add_flow(VehicleClass::Car, e, exits[(i + 3) % exits.len()], 100.0, 0.0, 1500.0);
            g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 2) % exits.len()], 20.0, 0.0, 1500.0);
        }
        let wn = g.walk_nodes.clone();
        for i in 0..wn.len() {
            g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 30.0, 0.0, 1500.0);
        }
        g.sim.run_for(2100.0);
        eprintln!("lht={lht}: {:?}", g.sim.stats);
        assert_safe(&g.sim, if lht { "LHT zebra grid" } else { "RHT zebra grid" });
        assert!(g.sim.stats.ped_arrived as f64 > 0.9 * g.sim.stats.ped_spawned as f64);
        assert!(g.sim.stats.arrived as f64 > 0.9 * g.sim.stats.spawned as f64);
    }
}

#[test]
fn bus_line_boards_passengers_and_traffic_passes_the_stop() {
    use traffic_sim::geom::Vec2;
    use traffic_sim::network::{LinkSpec, NetworkBuilder};
    use traffic_sim::transit::{Fare, Line};
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let m = b.add_node(Vec2::new(600.0, 0.0), NodeControl::Priority);
    let e = b.add_node(Vec2::new(1200.0, 0.0), NodeControl::Priority);
    let l1 = b.add_link(LinkSpec::new(a, m, vec![LaneSpec::road(), LaneSpec::motor()]));
    let l2 = b.add_link(LinkSpec::new(m, e, vec![LaneSpec::road(), LaneSpec::motor()]));
    let net = b.build(&p).unwrap();
    let mut sim = traffic_sim::Simulation::new(net, p, 4);
    let s1 = sim.add_stop("A", sim.net.links[l1].lanes[0], 300.0, false);
    let s2 = sim.add_stop("B", sim.net.links[l2].lanes[0], 300.0, true);
    let line = sim.add_line(Line {
        id: 0,
        name: "10".into(),
        class: VehicleClass::Bus,
        route: vec![l1, l2],
        stops: vec![s1, s2],
        fare: Fare::SmartCard,
        board_streams: 1,
        alight_streams: 1,
        capacity: 80,
        seats: 30,
        alight_share: 0.3,
        signal_priority: false,
    });
    sim.set_stop_demand(s1, line, 120.0);
    sim.set_stop_demand(s2, line, 60.0);
    sim.add_flow(VehicleClass::Car, l1, l2, 600.0, 0.0, 1800.0);
    let mut t_next = 0.0;
    while sim.time < 2400.0 {
        if sim.time >= t_next && sim.time < 1800.0 {
            sim.dispatch(line);
            t_next += 300.0;
        }
        sim.step();
    }
    eprintln!("{:?}", sim.stats);
    assert_safe(&sim, "bus corridor");
    assert!(sim.stats.boardings > 30, "boardings {}", sim.stats.boardings);
    assert!(sim.stats.alightings > 0);
    assert!(sim.stats.lane_changes > 0, "cars must pass the stopped bus");
    assert!(sim.stats.arrived as f64 > 0.95 * sim.stats.spawned as f64);
}

#[test]
fn bus_that_starts_past_a_stop_serves_the_later_stops() {
    use traffic_sim::geom::Vec2;
    use traffic_sim::network::{LinkSpec, NetworkBuilder};
    use traffic_sim::transit::{Fare, Line};
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let m = b.add_node(Vec2::new(600.0, 0.0), NodeControl::Priority);
    let e = b.add_node(Vec2::new(1200.0, 0.0), NodeControl::Priority);
    let l1 = b.add_link(LinkSpec::new(a, m, vec![LaneSpec::road(), LaneSpec::motor()]));
    let l2 = b.add_link(LinkSpec::new(m, e, vec![LaneSpec::road(), LaneSpec::motor()]));
    let net = b.build(&p).unwrap();
    let mut sim = traffic_sim::Simulation::new(net, p, 4);
    // The bus enters with its front at its own length (12 m): it is past
    // stop A at once and can never dwell there.
    let s0 = sim.add_stop("A", sim.net.links[l1].lanes[0], 3.0, false);
    let s1 = sim.add_stop("B", sim.net.links[l1].lanes[0], 300.0, false);
    let s2 = sim.add_stop("C", sim.net.links[l2].lanes[0], 300.0, false);
    let line = sim.add_line(Line {
        id: 0,
        name: "11".into(),
        class: VehicleClass::Bus,
        route: vec![l1, l2],
        stops: vec![s0, s1, s2],
        fare: Fare::SmartCard,
        board_streams: 1,
        alight_streams: 1,
        capacity: 80,
        seats: 30,
        alight_share: 0.3,
        signal_priority: false,
    });
    sim.set_stop_demand(s1, line, 120.0);
    let mut buses = 0;
    let mut t_next = 0.0;
    while sim.time < 1500.0 {
        if sim.time >= t_next && sim.time < 1200.0 {
            sim.dispatch(line);
            buses += 1;
            t_next += 300.0;
        }
        sim.step();
    }
    eprintln!("{:?}", sim.stats);
    assert_safe(&sim, "bus past first stop");
    assert_eq!(sim.stats.missed_stops, buses);
    assert!(sim.stats.boardings > 0, "stop B must be served");
    assert_eq!(sim.stats.alightings, sim.stats.boardings, "all riders leave at the last stop");
}

#[test]
fn turn_on_red_only_where_allowed() {
    use traffic_sim::geom::Vec2;
    use traffic_sim::network::NetworkBuilder;
    use traffic_sim::signals::auto_plan;
    let run = |allowed: bool| -> u64 {
        let mut p = Params::default();
        p.signal.turn_on_red = allowed;
        let mut b = NetworkBuilder::new();
        let c = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Signal);
        let w = b.add_node(Vec2::new(-300.0, 0.0), NodeControl::Priority);
        let e = b.add_node(Vec2::new(300.0, 0.0), NodeControl::Priority);
        let s = b.add_node(Vec2::new(0.0, -300.0), NodeControl::Priority);
        let n = b.add_node(Vec2::new(0.0, 300.0), NodeControl::Priority);
        let (wi, _wo) = b.add_road(w, c, vec![LaneSpec::motor()], 0, 0.0);
        let (_eo, ei) = b.add_road(c, e, vec![LaneSpec::motor()], 0, 0.0);
        let (si, _so) = b.add_road(s, c, vec![LaneSpec::motor()], 0, 0.0);
        let (no, _ni) = b.add_road(c, n, vec![LaneSpec::motor()], 0, 0.0);
        let _ = (ei, no);
        let mut net = b.build(&p).unwrap();
        // East-west first (phase A), so the southern approach starts on red.
        let mut ctl = auto_plan(&mut net, c, ControlMode::FixedTime, &p);
        for ph in &mut ctl.phases {
            ph.green = 40.0;
        }
        let mut sim = traffic_sim::Simulation::new(net, p, 8);
        sim.add_controller(ctl);
        // Southern approach turning right (near side, RHT) towards the east.
        sim.add_flow(VehicleClass::Car, si, _eo, 300.0, 0.0, 600.0);
        sim.add_flow(VehicleClass::Car, wi, _eo, 300.0, 0.0, 600.0);
        // Count right-turners that enter during red. A vehicle that decided
        // at amber to go (it was too close to stop) and reaches the line just
        // after the change to red is a late amber entry, not a turn on red:
        // it is counted apart and must enter close to the start of the red.
        let mut entered_on_red = 0;
        let mut prev: Vec<u64> = vec![];
        let mut amber_goers: Vec<u64> = vec![];
        let g = sim
            .net
            .lanes
            .iter()
            .find(|l| l.is_connector() && sim.net.lanes[l.from_lane.unwrap()].link == Some(si))
            .unwrap()
            .signal_group
            .unwrap();
        let mut red_since = 0.0;
        let mut was_red = false;
        for _ in 0..(900.0 / 0.25) as usize {
            sim.step();
            let red = sim.signals.aspect(g).is_red();
            if red && !was_red {
                red_since = sim.time - 0.25;
            }
            was_red = red;
            let mut now = vec![];
            let mut goers = vec![];
            for v in sim.vehicles.iter().filter(|v| v.alive) {
                let l = &sim.net.lanes[v.lane];
                if l.link == Some(si) && v.amber_go == Some(true) {
                    goers.push(v.agent_key);
                }
                if l.is_connector() && sim.net.lanes[l.from_lane.unwrap()].link == Some(si) {
                    now.push(v.agent_key);
                    if !prev.contains(&v.agent_key) && red {
                        if amber_goers.contains(&v.agent_key) {
                            let late = sim.time - red_since;
                            assert!(late <= 1.0, "late amber entry {late:.2} s after the start of red");
                        } else {
                            entered_on_red += 1;
                        }
                    }
                }
            }
            prev = now;
            amber_goers = goers;
        }
        assert_safe(&sim, "turn on red");
        entered_on_red
    };
    assert_eq!(run(false), 0, "no turn on red when the region prohibits it");
    assert!(run(true) > 5, "turn on red after a stop where allowed");
}

/// Pass 7 validation (06 Section 2.9): mean acceleration from 0 to 40 km/h of
/// vehicles that start from a standing queue at a signal is about 1.4-1.5 m/s^2
/// (Long 2000: 1.44; Akcelik & Besley 2001: 1.53). Measured here for the
/// first vehicle of the queue (1.47 m/s^2 at calibration). Accept 1.3-1.7.
#[test]
fn queue_start_acceleration_matches_field_data() {
    let mut samples = Vec::new();
    for seed in 1..=4 {
        let (mut sim, l1, l2) = scenarios::signal_approach(400.0, 1, 40.0, 40.0, Params::default(), seed);
        sim.add_flow(VehicleClass::Car, l1, l2, 1500.0, 0.0, 3600.0);
        // Per vehicle key: time it last stood still, and whether it was measured.
        let mut stood: std::collections::HashMap<u64, f64> = std::collections::HashMap::new();
        let mut done: std::collections::HashSet<u64> = std::collections::HashSet::new();
        let v40 = 40.0 / 3.6;
        for _ in 0..(1200.0 / 0.25) as usize {
            sim.step();
            for v in sim.vehicles.iter().filter(|v| v.alive && v.class == VehicleClass::Car) {
                // Standing at the head of the queue (within 6 m of the stop
                // line): the first vehicle, whose start no leader limits.
                // (Vehicles further back are limited by their leaders: the
                // second vehicle gives about 1.1 m/s^2 here.)
                let head = v.route_idx == 0 && sim.net.lanes[v.lane].length - v.s < 6.0;
                if v.v < 0.1 {
                    if head {
                        stood.insert(v.agent_key, sim.time);
                    } else {
                        stood.remove(&v.agent_key);
                    }
                } else if v.v >= v40 && !done.contains(&v.agent_key) {
                    if let Some(t0) = stood.get(&v.agent_key) {
                        let dt = sim.time - t0;
                        // Only uninterrupted starts (no second stop, no long cruise).
                        if dt < 20.0 {
                            samples.push(v40 / dt);
                        }
                        done.insert(v.agent_key);
                    }
                }
            }
        }
    }
    let mean = samples.iter().sum::<f64>() / samples.len() as f64;
    eprintln!("queue start: {} samples, mean acceleration 0-40 km/h {mean:.2} m/s^2", samples.len());
    assert!(samples.len() > 20);
    assert!((1.3..=1.7).contains(&mean), "mean acceleration {mean:.2} m/s^2");
}

#[test]
fn stop_sign_full_stop_share_without_conflicts() {
    // Research pass 11: with no other road user present, about a quarter of
    // drivers stop fully at a stop sign (a few more here: a car close behind
    // another waits for it).
    let mut t = scenarios::t_junction(Sign::Stop, Params::default(), 5);
    t.sim.add_flow(VehicleClass::Car, t.south_in, t.east_out, 120.0, 0.0, 3600.0);
    let stop_speed = t.sim.params.junction.stop_speed;
    let mut min_speed: std::collections::HashMap<u64, f64> = Default::default();
    while t.sim.time < 3700.0 {
        t.sim.step();
        for v in t.sim.vehicles.iter().filter(|v| v.alive) {
            let l = &t.sim.net.lanes[v.lane];
            // Within 3 m of the stop line (set back for swept paths, see
            // `Lane::stop_back`).
            let near_line = !l.is_connector() && l.link == Some(t.south_in) && l.length - l.stop_back - v.s < 3.0;
            if near_line {
                let m = min_speed.entry(v.agent_key).or_insert(f64::INFINITY);
                *m = m.min(v.v);
            }
        }
    }
    let n = min_speed.len() as f64;
    let full = min_speed.values().filter(|&&m| m < stop_speed).count() as f64 / n;
    assert!(n > 80.0, "too few vehicles: {n}");
    assert!((0.15..=0.40).contains(&full), "full-stop share {full:.2} of {n}");
    assert_eq!(t.sim.stats.conflict_overlaps, 0);
}

#[test]
fn flow_that_starts_mid_route_leaves_room_for_upstream_traffic() {
    use traffic_sim::geom::Vec2;
    use traffic_sim::network::{LinkSpec, NetworkBuilder};
    use traffic_sim::view::ViewBridge;
    use traffic_view_api::find_overlaps;
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let w = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let c = b.add_node(Vec2::new(300.0, 0.0), NodeControl::Priority);
    let e = b.add_node(Vec2::new(600.0, 0.0), NodeControl::Priority);
    let wc = b.add_link(LinkSpec::new(w, c, vec![LaneSpec::road()]));
    let ce = b.add_link(LinkSpec::new(c, e, vec![LaneSpec::road()]));
    let net = b.build(&p).unwrap();
    let mut sim = traffic_sim::Simulation::new(net, p, 5);
    sim.add_flow(VehicleClass::Car, wc, ce, 1200.0, 0.0, 900.0);
    // Vehicles that enter the network on the middle link, into the stream.
    sim.add_flow(VehicleClass::Car, ce, ce, 600.0, 0.0, 900.0);
    let bridge = ViewBridge::new(&sim);
    let mut faults = 0;
    while sim.time < 900.0 {
        sim.step();
        faults += find_overlaps(&bridge.frame(&sim)).len();
    }
    eprintln!("{:?}", sim.stats);
    assert_eq!(faults, 0, "footprint overlaps");
    assert_safe(&sim, "spawn into a stream");
}

#[test]
fn riders_who_pass_in_the_traffic_lane_return_to_the_cycle_lane() {
    // A 1.5 m cycle lane beside a mixed traffic lane: riders pass each other
    // by swinging out into the traffic lane and then go back (review finding
    // R2: without the cycle lane preference they stayed out and held cars up).
    use traffic_sim::geom::Vec2;
    use traffic_sim::network::{LinkSpec, NetworkBuilder};
    use traffic_sim::Simulation;
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let c = b.add_node(Vec2::new(800.0, 0.0), NodeControl::Priority);
    let l = b.add_link(LinkSpec::new(a, c, vec![LaneSpec::bike().with_width(1.5), LaneSpec::road()]));
    let net = b.build(&p).unwrap();
    let mut sim = Simulation::new(net, p, 3);
    sim.add_flow(VehicleClass::Car, l, l, 500.0, 0.0, 1500.0);
    sim.add_flow(VehicleClass::Bicycle, l, l, 600.0, 0.0, 1500.0);
    let (mut sum, mut n) = (0.0, 0u64);
    while sim.time < 1500.0 {
        sim.step();
        if sim.time > 300.0 {
            for v in sim.vehicles.iter().filter(|v| v.alive && v.class == VehicleClass::Car) {
                sum += v.v;
                n += 1;
            }
        }
    }
    let mean = 3.6 * sum / n as f64;
    assert!(mean > 32.0, "car mean speed {mean:.1} km/h");
    assert_eq!(sim.stats.overlaps + sim.stats.conflict_overlaps, 0, "{:?}", sim.stats);
}

/// `Simulation::set_demand_scale` changes the generated vehicle and pedestrian
/// flows while the run goes on (live density control). Timetabled transit is
/// not scaled. The same changes at the same times give the same run.
#[test]
fn demand_scale_changes_flows_while_running() {
    let run = |scale: Option<f64>| {
        let mut city = scenarios::demo_city(Params::default(), 7, 600.0);
        if let Some(s) = scale {
            city.sim.set_demand_scale(s);
        }
        city.sim.run_for(600.0);
        let st = &city.sim.stats;
        (st.spawned, st.ped_spawned, city.sim.state_hash())
    };
    let (base, base_peds, base_hash) = run(None);
    let (zero, zero_peds, _) = run(Some(0.0));
    let (double, _, double_hash) = run(Some(2.0));
    let (one, _, one_hash) = run(Some(1.0));
    assert!(base > 300, "base run spawns vehicles ({base})");
    assert!(zero < 15, "scale 0 leaves only timetabled transit ({zero})");
    assert!(base_peds > 0 && zero_peds == 0, "pedestrians follow the scale ({base_peds}, {zero_peds})");
    let ratio = (double - zero) as f64 / (base - zero) as f64;
    assert!((1.7..2.3).contains(&ratio), "scale 2 doubles the generated flow ({ratio:.2})");
    assert_eq!((one, one_hash), (base, base_hash), "scale 1 is the default");
    assert_ne!(double_hash, base_hash);
    // A change during the run is deterministic and takes effect at once.
    let changed = || {
        let mut city = scenarios::demo_city(Params::default(), 7, 600.0);
        city.sim.run_for(300.0);
        let before = city.sim.stats.spawned;
        city.sim.set_demand_scale(0.0);
        city.sim.run_for(300.0);
        (city.sim.stats.spawned - before, city.sim.state_hash())
    };
    let (after_a, hash_a) = changed();
    let (after_b, hash_b) = changed();
    assert_eq!(hash_a, hash_b, "same changes, same run");
    assert_ne!(hash_a, base_hash);
    assert!(after_a < 10, "scale 0 stops new demand at once ({after_a})");
    assert_eq!(after_a, after_b);
}

/// Time-of-day demand: with the Manhattan profile, the generated flow at
/// 03:00 and at 17:00 follows the profile factors; with a fast clock, one
/// game day of flow matches the profile's daily mean; without a profile the
/// run is the same as before.
#[test]
fn demand_profile_follows_the_clock() {
    use traffic_sim::demand::DemandProfile;
    let p = DemandProfile::manhattan();
    let spawned = |clock: Option<(f64, f64)>, seconds: f64| {
        let mut city = scenarios::demo_city(Params::default(), 11, 1e6);
        if let Some((c, rate)) = clock {
            city.sim.set_demand_profile(Some(DemandProfile::manhattan()));
            city.sim.set_clock(c, rate);
        }
        city.sim.run_for(seconds);
        (city.sim.stats.spawned as f64, city.sim.state_hash())
    };
    let (base, base_hash) = spawned(None, 900.0);
    let (night, _) = spawned(Some((3.0 * 3600.0, 1.0)), 900.0);
    let (evening, _) = spawned(Some((17.0 * 3600.0, 1.0)), 900.0);
    let f_night = (p.factor_at(3.0 * 3600.0) + p.factor_at(3.25 * 3600.0)) / 2.0;
    let f_eve = (p.factor_at(17.0 * 3600.0) + p.factor_at(17.25 * 3600.0)) / 2.0;
    for (got, f, what) in [(night, f_night, "03:00"), (evening, f_eve, "17:00")] {
        let r = got / (base * f);
        assert!((0.85..1.15).contains(&r), "{what}: spawned {got}, expected about {:.0} (ratio {r:.2})", base * f);
    }
    // One game day in 1,440 s (clock 60 x).
    let (day, _) = spawned(Some((0.0, 60.0)), 1440.0);
    let (base_day, _) = spawned(None, 1440.0);
    let r = day / (base_day * p.mean());
    assert!((0.85..1.15).contains(&r), "one fast day: ratio {r:.2}");
    // A constant profile of 1.0 gives the same run as no profile.
    let mut city = scenarios::demo_city(Params::default(), 11, 1e6);
    city.sim.set_demand_profile(Some(DemandProfile { hourly: [1.0; 24] }));
    city.sim.set_clock(8.0 * 3600.0, 1.0);
    city.sim.run_for(900.0);
    assert_eq!(city.sim.state_hash(), base_hash);
    assert_eq!(traffic_sim::demand::clock_text(city.sim.clock()), "08:15");
}

#[test]
fn committed_near_turn_rider_does_not_hold_when_it_cannot_stop() {
    // A rider away from the kerb, committed to a near-side turn, 2 m from
    // the stop line at 3 m/s, with a rider standing beside it at the kerb.
    // It cannot stop comfortably, so it does not hold for the kerb rider
    // (holding would brake far past the comfortable rate).
    use traffic_sim::geom::Vec2;
    use traffic_sim::network::{LinkSpec, NetworkBuilder, Turn};
    let p = Params::default();
    let mut b = NetworkBuilder::new();
    let n0 = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Priority);
    let n1 = b.add_node(Vec2::new(100.0, 0.0), NodeControl::Priority);
    let n2 = b.add_node(Vec2::new(100.0, -100.0), NodeControl::Priority);
    let l0 = b.add_link(LinkSpec::new(n0, n1, vec![LaneSpec::road()]));
    let l1 = b.add_link(LinkSpec::new(n1, n2, vec![LaneSpec::road()]));
    let net = b.build(&p).unwrap();
    let lane = net.links[l0].lanes[0];
    let conn = net.lanes[lane].next[0];
    assert_eq!(net.lanes[conn].turn, Turn::Near);
    let len = net.lanes[lane].length;
    let mut sim = traffic_sim::Simulation::new(net, p, 1);
    let kerb_rider = sim.spawn_vehicle_at(VehicleClass::Bicycle, vec![l0, l1], lane, len - 2.0, 0.0);
    let rider = sim.spawn_vehicle_at(VehicleClass::Bicycle, vec![l0, l1], lane, len - 2.0, 3.0);
    let w = sim.net.lanes[lane].width;
    let kerb = -w / 2.0 + sim.params.cyclist.kerb_margin + sim.vehicles[kerb_rider].driver.width / 2.0;
    sim.vehicles[kerb_rider].lat = kerb;
    sim.vehicles[rider].lat = kerb + 1.2;
    sim.vehicles[rider].plan_next = Some(conn);
    sim.vehicles[rider].committed = Some(conn);
    sim.step();
    let v = &sim.vehicles[rider];
    assert!(v.a >= -v.driver.idm_b - 1e-9, "a {:.2} (comfortable {:.2})", v.a, v.driver.idm_b);
}

/// Every trip of the demonstration city has a route: riders on the arterial
/// keep to the kerb lane and got destinations that need a left turn.
#[test]
fn demo_city_trips_all_have_a_route() {
    let mut city = scenarios::demo_city(Params::default(), 3, 1e6);
    city.sim.run_for(1200.0);
    assert_eq!(city.sim.stats.unroutable, 0);
    assert_safe(&city.sim, "demo city");
}
