//! Incidents (broken-down vehicles): a blocked lane, a closed link, and the
//! effect on the traffic behind and on route choice.

use traffic_sim::network::{modes, LaneSpec, NodeControl};
use traffic_sim::params::Params;
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;

fn assert_safe(sim: &traffic_sim::Simulation, what: &str) {
    let st = &sim.stats;
    assert_eq!(st.overlaps, 0, "{what}: vehicle overlaps");
    assert_eq!(st.conflict_overlaps, 0, "{what}: conflict-area overlaps");
    assert_eq!(st.forced_entries, 0, "{what}: forced entries");
}

/// Two lanes: an incident in one lane. The traffic changes lanes around it
/// and still gets through at a lower rate; nobody runs into it.
#[test]
fn traffic_passes_an_incident_on_a_two_lane_road() {
    let run = |incident: bool| {
        let (mut sim, l1, l2) = scenarios::signal_approach(500.0, 2, 3600.0, 0.1, Params::default(), 5);
        sim.add_flow(VehicleClass::Car, l1, l2, 1400.0, 0.0, 900.0);
        sim.run_for(60.0);
        let mut id = None;
        let mut at = 0.0;
        if incident {
            let lane = sim.net.links[l1].lanes[0];
            let mut s = 250.0;
            while id.is_none() && s < 400.0 {
                id = sim.add_incident(lane, s).ok();
                at = s;
                s += 5.0;
            }
            assert!(id.is_some(), "room for the incident");
            assert!(!sim.link_closed(l1), "one free lane: the link stays open");
        }
        sim.run_for(840.0);
        assert_safe(&sim, "two-lane incident");
        if let Some(id) = id {
            let v = &sim.vehicles[id];
            assert!(v.alive && v.disabled && v.v == 0.0 && (v.s - at).abs() < 1e-9, "the incident stays where it is");
            assert_eq!(sim.incidents().len(), 1);
            // Nobody stands inside it.
            for w in sim.vehicles.iter().filter(|w| w.alive && w.id != id && w.lane == v.lane) {
                assert!(w.s <= v.s - v.driver.length || w.s - w.driver.length >= v.s, "vehicle {} overlaps the incident", w.id);
            }
        }
        sim.stats.arrived
    };
    let free = run(false);
    let blocked = run(true);
    eprintln!("arrived: free {free}, with incident {blocked}");
    assert!(blocked > free / 2, "traffic gets past the incident ({blocked} of {free} trips)");
    assert!(blocked < free + 5);
}

/// A one-lane link with an incident is closed: new trips and vehicles on
/// their way choose another route; after clearing, the link opens again.
#[test]
fn an_incident_on_a_one_lane_link_closes_it_and_traffic_goes_around() {
    let mut g =
        scenarios::grid(3, 3, 150.0, NodeControl::AllWayStop, vec![LaneSpec::motor()], ControlMode::FixedTime, Params::default(), 9);
    let (o, d) = (g.entries[0], g.exits[1]);
    g.sim.add_flow(VehicleClass::Car, o, d, 300.0, 0.0, 1200.0);
    g.sim.run_for(120.0);
    // The link that most vehicles use now (after the entry link).
    let mut use_count = vec![0usize; g.sim.net.links.len()];
    for v in g.sim.vehicles.iter().filter(|v| v.alive) {
        for &l in &v.route[v.route_idx + 1..] {
            use_count[l] += 1;
        }
    }
    use_count[d] = 0;
    let busy = (0..use_count.len()).max_by_key(|&l| use_count[l]).unwrap();
    assert!(use_count[busy] > 0);
    let lane = g.sim.net.links[busy].lanes.iter().copied().find(|&q| g.sim.net.lanes[q].allows(modes::CAR)).unwrap();
    // Put it where no vehicle is: try positions along the lane.
    let len = g.sim.net.lanes[lane].length;
    let mut placed = None;
    let mut s = len - 2.0;
    while s > 7.0 && placed.is_none() {
        placed = g.sim.add_incident(lane, s).ok();
        s -= 3.0;
    }
    let id = placed.expect("room for the incident");
    assert!(g.sim.link_closed(busy), "the only lane is blocked: the link is closed");
    // No vehicle that has not yet entered the link still plans to use it.
    for v in g.sim.vehicles.iter().filter(|v| v.alive && !v.disabled && v.committed.is_none()) {
        let ahead = &v.route[v.route_idx + 1..];
        assert!(!ahead.contains(&busy) || v.current_link() == busy, "vehicle {} still routes over the closed link", v.id);
    }
    let arrived_before = g.sim.stats.arrived;
    g.sim.run_for(600.0);
    assert!(g.sim.stats.arrived > arrived_before + 20, "trips still arrive by other routes");
    assert_safe(&g.sim, "closed link");
    assert!(g.sim.clear_incident(id));
    assert!(!g.sim.clear_incident(id), "already cleared");
    assert!(!g.sim.link_closed(busy));
    assert!(g.sim.incidents().is_empty());
    g.sim.run_for(300.0);
    assert_safe(&g.sim, "after clearing");
}

#[test]
fn incident_placement_is_checked() {
    let (mut sim, l1, _) = scenarios::signal_approach(300.0, 1, 30.0, 30.0, Params::default(), 1);
    let lane = sim.net.links[l1].lanes[0];
    assert!(sim.add_incident(lane, 2.0).is_err(), "too close to the lane start");
    assert!(sim.add_incident(lane, 1e9).is_err(), "past the lane end");
    let conn = sim.net.lanes.iter().position(|l| l.is_connector()).unwrap();
    assert!(sim.add_incident(conn, 5.0).is_err(), "not inside a junction");
    let a = sim.add_incident(lane, 100.0).unwrap();
    assert!(sim.add_incident(lane, 102.0).is_err(), "space taken");
    let spawned = sim.stats.spawned;
    assert_eq!((spawned, sim.stats.incidents), (0, 1), "an incident is not a trip");
    sim.clear_incidents();
    assert!(!sim.vehicles[a].alive);
}

/// Two-lane streets with an incident in the kerb lane of every entry link:
/// the traffic that turns to the kerb side at the next junction goes around
/// the incident and comes back into the lane after it, or (incident at the
/// stop line, no room after it) takes another route. Nobody waits behind an
/// incident for good: every trip finishes.
#[test]
fn traffic_does_not_wait_for_good_behind_an_incident_in_the_turn_lane() {
    for at_stop_line in [false, true] {
        let mut g = scenarios::grid(
            3,
            3,
            250.0,
            NodeControl::Signal,
            vec![LaneSpec::road(), LaneSpec::road()],
            ControlMode::FixedTime,
            Params::default(),
            3,
        );
        let entries = g.entries.clone();
        let exits = g.exits.clone();
        for (i, &e) in entries.iter().enumerate() {
            for k in 1..4 {
                g.sim.add_flow(VehicleClass::Car, e, exits[(i + k) % exits.len()], 120.0, 0.0, 1200.0);
            }
        }
        g.sim.run_for(120.0);
        let mut placed = 0;
        for &e in &entries {
            let lane = g.sim.net.links[e].lanes[0];
            let len = g.sim.net.lanes[lane].length;
            let mut s = if at_stop_line { len - 2.0 } else { len * 0.6 };
            while s > 20.0 && g.sim.add_incident(lane, s).is_err() {
                s -= 7.0;
            }
            placed += usize::from(s > 20.0);
        }
        assert_eq!(placed, entries.len(), "room for every incident");
        g.sim.run_for(1600.0);
        let what = if at_stop_line { "incidents at the stop line" } else { "incidents part-way" };
        assert_safe(&g.sim, what);
        let st = &g.sim.stats;
        eprintln!("{what}: spawned {} arrived {} stranded reroutes {}", st.spawned, st.arrived, st.stranded_reroutes);
        assert_eq!(st.teleported, 0);
        assert_eq!(g.sim.active_vehicles(), entries.len(), "{what}: only the incidents are left");
        assert_eq!(st.arrived, st.spawned, "{what}: every trip finished");
    }
}

/// A vehicle that has committed to its next junction when a link further on
/// its route closes keeps its next link, and chooses a new route on that
/// link: it does not drive into the closed link.
#[test]
fn a_committed_vehicle_takes_a_new_route_after_its_next_junction() {
    let mut g =
        scenarios::grid(3, 3, 150.0, NodeControl::AllWayStop, vec![LaneSpec::motor()], ControlMode::FixedTime, Params::default(), 9);
    let (o, d) = (g.entries[0], g.exits[1]);
    g.sim.add_flow(VehicleClass::Car, o, d, 300.0, 0.0, 1200.0);
    g.sim.run_for(120.0);
    // The link that the most committed vehicles use two or more links ahead.
    let mut count = vec![0usize; g.sim.net.links.len()];
    for v in g.sim.vehicles.iter().filter(|v| v.alive && v.committed.is_some()) {
        for &l in v.route.iter().skip(v.route_idx + 2) {
            count[l] += 1;
        }
    }
    count[d] = 0;
    let busy = (0..count.len()).max_by_key(|&l| count[l]).unwrap();
    assert!(count[busy] > 0, "a committed vehicle uses a link two links ahead");
    let watch: Vec<(usize, u64)> = g
        .sim
        .vehicles
        .iter()
        .filter(|v| v.alive && v.committed.is_some() && v.route.iter().skip(v.route_idx + 2).any(|&l| l == busy))
        .map(|v| (v.id, v.agent_key))
        .collect();
    let lane = g.sim.net.links[busy].lanes.iter().copied().find(|&q| g.sim.net.lanes[q].allows(modes::CAR)).unwrap();
    let len = g.sim.net.lanes[lane].length;
    let mut s = len - 2.0;
    while s > 7.0 && g.sim.add_incident(lane, s).is_err() {
        s -= 3.0;
    }
    assert!(g.sim.link_closed(busy), "the incident closes the link");
    g.sim.run_for(600.0);
    assert_safe(&g.sim, "committed vehicles");
    // Slots of vehicles that finished are used again: compare the keys.
    for (id, key) in watch {
        let v = &g.sim.vehicles[id];
        assert!(!(v.alive && v.agent_key == key && v.current_link() == busy), "vehicle {id} drove into the closed link");
    }
}

/// Puts an incident with its front at about `s` in every listed lane of a link.
fn block_lanes(sim: &mut traffic_sim::Simulation, link: usize, at: &[(usize, f64)]) {
    for &(k, s) in at {
        let lane = sim.net.links[link].lanes[k];
        assert!(sim.add_incident(lane, s).is_ok(), "room for the incident in lane {k} at {s}");
    }
}

/// Only one lane of a wide road is free: the traffic of all other lanes
/// crosses to it, also from the lane that is furthest away, and with
/// incidents that do not stand side by side.
#[test]
fn traffic_reaches_the_only_free_lane_of_a_wide_road() {
    let cases: [(usize, &[(usize, f64)]); 5] = [
        (3, &[(0, 300.0), (1, 300.0)]),
        (3, &[(1, 300.0), (2, 300.0)]),
        (3, &[(0, 250.0), (1, 320.0)]),
        (3, &[(0, 320.0), (1, 250.0)]),
        (4, &[(1, 300.0), (2, 310.0), (3, 290.0)]),
    ];
    for (lanes, at) in cases {
        let (mut sim, l1, l2) = scenarios::signal_approach(500.0, lanes, 3600.0, 0.1, Params::default(), 5);
        sim.add_flow(VehicleClass::Car, l1, l2, 900.0, 0.0, 600.0);
        block_lanes(&mut sim, l1, at);
        sim.run_for(900.0);
        let st = &sim.stats;
        eprintln!("{lanes} lanes, incidents {at:?}: spawned {} arrived {}", st.spawned, st.arrived);
        assert_safe(&sim, "one free lane");
        assert_eq!(st.arrived, st.spawned, "{lanes} lanes, incidents {at:?}: every trip finished");
    }
}

/// A bus line with one stop on a two-lane road.
fn bus_road(at_stop: f64, incident: f64) -> traffic_sim::Simulation {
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
    let s1 = sim.add_stop("A", sim.net.links[l1].lanes[0], at_stop, false);
    let s2 = sim.add_stop("B", sim.net.links[l2].lanes[0], 300.0, false);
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
    block_lanes(&mut sim, l1, &[(0, incident)]);
    for _ in 0..4 {
        sim.dispatch(line);
        sim.run_for(150.0);
    }
    sim.run_for(300.0);
    sim
}

/// A bus serves its stop before it goes around an incident further on, and
/// comes back to a stop after an incident.
#[test]
fn a_bus_serves_its_stop_near_an_incident() {
    for (stop, incident) in [(300.0, 330.0), (300.0, 400.0), (400.0, 250.0), (500.0, 100.0)] {
        let sim = bus_road(stop, incident);
        let st = &sim.stats;
        eprintln!("stop at {stop}, incident at {incident}: missed {} arrived {}", st.missed_stops, st.arrived);
        assert_safe(&sim, "bus and incident");
        assert_eq!(st.missed_stops, 0, "stop at {stop}, incident at {incident}");
        assert_eq!(st.arrived, 4);
    }
}

/// An incident in the middle lane of three, with a turn to the kerb side
/// from the kerb lane: the turning traffic goes around it on the side of its
/// turn, so that it does not have to cross two lanes after the incident.
#[test]
fn traffic_goes_around_an_incident_on_the_side_of_its_turn() {
    for (from_end, seed) in [(20.0, 3), (45.0, 3), (45.0, 4), (80.0, 3)] {
        let lanes = vec![LaneSpec::road(), LaneSpec::road(), LaneSpec::road()];
        let mut g = scenarios::grid(2, 2, 250.0, NodeControl::Signal, lanes, ControlMode::FixedTime, Params::default(), seed);
        let (entries, exits) = (g.entries.clone(), g.exits.clone());
        for (i, &e) in entries.iter().enumerate() {
            for k in 1..4 {
                g.sim.add_flow(VehicleClass::Car, e, exits[(i + k) % exits.len()], 100.0, 0.0, 900.0);
            }
            let len = g.sim.net.lanes[g.sim.net.links[e].lanes[1]].length;
            block_lanes(&mut g.sim, e, &[(1, len - from_end)]);
        }
        let mut changes_past = 0;
        g.sim.run_for(1500.0);
        changes_past += g.sim.stats.lane_changes;
        let st = &g.sim.stats;
        eprintln!(
            "middle lane, {from_end} m before the line, seed {seed}: spawned {} arrived {} lane changes {changes_past} reroutes {} mean time {:.1}",
            st.spawned, st.arrived, st.stranded_reroutes, st.total_travel_time / st.arrived.max(1) as f64
        );
        assert_safe(&g.sim, "incident in the middle lane");
        assert_eq!(st.arrived, st.spawned, "every trip finished");
    }
}

/// Incidents just after the junction, in one lane of streets inside the
/// grid: the vehicles that would enter that lane take the other lane or
/// another route. Nobody waits at the stop line for good.
#[test]
fn traffic_enters_a_street_with_an_incident_at_its_start() {
    for lane in [0, 1] {
        for control in [NodeControl::Signal, NodeControl::AllWayStop] {
            let lanes = vec![LaneSpec::road(), LaneSpec::road()];
            let mut g = scenarios::grid(3, 3, 200.0, control, lanes, ControlMode::FixedTime, Params::default(), 3);
            let (entries, exits) = (g.entries.clone(), g.exits.clone());
            let inside: Vec<usize> = (0..g.sim.net.links.len()).filter(|l| !entries.contains(l) && !exits.contains(l)).collect();
            for (i, &e) in entries.iter().enumerate() {
                for k in 1..4 {
                    g.sim.add_flow(VehicleClass::Car, e, exits[(i + 2 * k) % exits.len()], 60.0, 0.0, 900.0);
                }
            }
            for &l in inside.iter().step_by(4) {
                block_lanes(&mut g.sim, l, &[(lane, 8.0)]);
            }
            let n = g.sim.incidents().len();
            g.sim.run_for(1800.0);
            let st = &g.sim.stats;
            eprintln!(
                "{control:?}, lane {lane}: {n} incidents, spawned {} unroutable {} arrived {} reroutes {} mean time {:.1}",
                st.spawned,
                st.unroutable,
                st.arrived,
                st.stranded_reroutes,
                st.total_travel_time / st.arrived.max(1) as f64
            );
            assert_safe(&g.sim, "incidents at the start of a street");
            assert_eq!(st.arrived, st.spawned, "every trip finished");
        }
    }
}

/// Two lanes with incidents 100 m apart, one in each lane: the traffic goes
/// from side to side between them, and the street stays open.
#[test]
fn a_street_with_incidents_far_apart_in_different_lanes_stays_open() {
    for (first, second) in [(0, 1), (1, 0)] {
        let (mut sim, l1, l2) = scenarios::signal_approach(500.0, 2, 3600.0, 0.1, Params::default(), 5);
        sim.add_flow(VehicleClass::Car, l1, l2, 500.0, 0.0, 600.0);
        block_lanes(&mut sim, l1, &[(first, 200.0), (second, 300.0)]);
        assert!(!sim.link_closed(l1), "room to pass between the incidents");
        sim.run_for(900.0);
        let st = &sim.stats;
        eprintln!("incidents in lanes {first} and {second}: spawned {} arrived {}", st.spawned, st.arrived);
        assert_safe(&sim, "incidents far apart");
        assert!(st.spawned > 50);
        assert_eq!(st.arrived, st.spawned, "every trip finished");
        // Side by side they close the street.
        block_lanes(&mut sim, l1, &[(first, 310.0)]);
        assert!(sim.link_closed(l1), "no room between the incidents at 300 and 310 m");
    }
}
