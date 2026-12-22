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
