//! Large crowds at signals, the start of walks, a crowd that is there at
//! once, and trips with a passenger stop at an address.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{CrossingControl, LaneSpec, LinkSpec, NetworkBuilder, NodeControl};
use traffic_sim::scenarios::{self, Grid};
use traffic_sim::signals::{auto_plan, ControlMode};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{Params, Simulation};

/// Two one-way roads cross at a signal: people walk both ways over the
/// crosswalk that the turning cars cross. Returns it with the two walk ends.
fn crossroads(people: f64, cars: f64, until: f64) -> (Simulation, [usize; 2]) {
    let params = Params::default();
    let mut b = NetworkBuilder::new();
    b.crossing_width = 4.5;
    let far = NodeControl::Uncontrolled;
    let o = b.add_node(Vec2::ZERO, NodeControl::Signal);
    let [s, n, e, w] = [(0.0, -200.0), (0.0, 200.0), (200.0, 0.0), (-200.0, 0.0)].map(|(x, y)| b.add_node(Vec2::new(x, y), far));
    let mut road = |from, to| b.add_link(LinkSpec { sidewalk: 4.0, ..LinkSpec::new(from, to, vec![LaneSpec::motor(); 2]) });
    let (north_in, _, _, east_out) = (road(s, o), road(o, n), road(w, o), road(o, e));
    b.add_crossings(o, CrossingControl::Signal);
    let mut net = b.build(&params).unwrap();
    let c = auto_plan(&mut net, o, ControlMode::FixedTime, &params);
    let ends = [-200.0, 200.0].map(|y| {
        let p = Vec2::new(10.0, y);
        let end = net.walk_nodes.iter().filter(|w| w.edges.len() == 1);
        end.min_by(|a, b| a.pos.distance(p).total_cmp(&b.pos.distance(p))).unwrap().id
    });
    let mut sim = Simulation::new(net, params, 3);
    sim.add_controller(c);
    sim.add_flow(VehicleClass::Car, north_in, east_out, cars, 0.0, until);
    sim.add_ped_flow(ends[0], ends[1], people / 2.0, 0.0, until);
    sim.add_ped_flow(ends[1], ends[0], people / 2.0, 0.0, until);
    (sim, ends)
}

#[test]
fn crowds_in_both_directions_do_not_lock() {
    let (mut sim, _) = crossroads(3000.0, 300.0, 600.0);
    sim.run_for(1500.0);
    let s = &sim.stats;
    assert!(s.ped_spawned > 400, "{} people", s.ped_spawned);
    assert_eq!(sim.active_peds(), 0, "everybody arrived");
    assert_eq!(sim.active_vehicles(), 0, "every car found a gap");
    assert_eq!((s.overlaps, s.ped_conflicts), (0, 0));
}

#[test]
fn no_walk_starts_on_a_crossing() {
    let (mut sim, _) = crossroads(0.0, 0.0, 0.0);
    let ends: Vec<(usize, usize)> =
        sim.net.crossings.iter().map(|x| &sim.net.walk_edges[x.walk_edge]).flat_map(|e| [(e.a, e.b), (e.b, e.a)]).collect();
    assert!(!ends.is_empty());
    for (a, b) in ends {
        let id = sim.spawn_ped(a, b, None).expect("a way over the crossing");
        assert!(sim.net.walk_edges[sim.peds[id].path[0]].crossing.is_none());
    }
    sim.run_for(300.0);
    assert_eq!(sim.active_peds(), 0);
    assert_eq!(sim.stats.ped_conflicts, 0);
}

#[test]
fn a_crowd_that_starts_at_once_is_the_steady_crowd() {
    let (mut steady, _) = crossroads(3000.0, 0.0, 1e6);
    steady.run_for(900.0);
    let (mut quick, _) = crossroads(3000.0, 0.0, 1e6);
    quick.set_walks(false);
    quick.run_for(100.0);
    assert_eq!(quick.active_peds(), 0);
    quick.set_walks(true);
    quick.step();
    let on_crossing = quick.peds.iter().filter(|p| p.alive && quick.net.walk_edges[p.path[p.edge_idx]].crossing.is_some()).count();
    assert_eq!(on_crossing, 0, "nobody is put on a crossing");
    let mean = |sim: &mut Simulation| (0..9).map(|_| (sim.run_for(20.0), sim.active_peds()).1).sum::<usize>() as f64 / 9.0;
    let ratio = mean(&mut quick) / mean(&mut steady);
    assert!((0.8..1.25).contains(&ratio), "ratio {ratio:.2}");
    assert_eq!(quick.stats.ped_conflicts, 0);
}

fn town(seed: u64) -> Grid {
    let lanes = vec![LaneSpec::road(), LaneSpec::road()];
    let mut g = scenarios::grid(3, 3, 200.0, NodeControl::Signal, lanes, ControlMode::FixedTime, Params::default(), seed);
    let (entries, exits) = (g.entries.clone(), g.exits.clone());
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 5) % exits.len()], 80.0, 0.0, 900.0);
    }
    let ends: Vec<usize> = entries.iter().chain(&exits).copied().collect();
    let addresses: Vec<(usize, f64)> = (0..g.sim.net.links.len()).filter(|l| !ends.contains(l)).map(|l| (l, 1.0)).collect();
    g.sim.set_passenger_stops(1.0);
    g.sim.set_addresses(&addresses);
    g
}

#[test]
fn cars_stop_at_an_address_on_their_way() {
    // The micro model, and the fast model.
    for meso in [false, true] {
        let mut g = town(5);
        if meso {
            let far = Vec2::new(1e6, 1e6);
            g.sim.set_meso_view(Some((far, far)), 0.0);
        }
        g.sim.run_for(2400.0);
        let s = &g.sim.stats;
        assert!(s.spawned > 100);
        assert!(s.passenger_stops as f64 > 0.3 * s.spawned as f64, "meso {meso}: {} stops of {} cars", s.passenger_stops, s.spawned);
        assert_eq!(g.sim.active_vehicles(), 0, "meso {meso}: every trip ends");
        assert_eq!(s.overlaps, 0);
    }
}

#[test]
fn stop_lines_keep_clear_of_the_crossings() {
    // At a skewed junction a crossing lies at an angle to the stop line: no
    // car that waits at the line may stand on it.
    let midtown = traffic_sim::manhattan::midtown_scaled(Params::default(), 1, 1.0, 1.0).sim.net;
    let demo = scenarios::demo_city(Params::default(), 1, 1.0).sim.net;
    for (name, net) in [("midtown", midtown), ("demo city", demo)] {
        for cr in &net.crossings {
            let lanes = cr.road_links.iter().filter(|&&l| net.links[l].to == cr.node).flat_map(|&l| &net.links[l].lanes);
            for lane in lanes.map(|&q| &net.lanes[q]) {
                let s = lane.length - lane.stop_back;
                let side = lane.geom.tangent_at(s).perp_left() * (lane.width / 2.0);
                for front in [lane.geom.point_at(s) - side, lane.geom.point_at(s) + side] {
                    let (t, d) = cr.geom.project(front);
                    let clear = t <= 0.0 || t >= cr.length || d.abs() > cr.width / 2.0 + 0.2;
                    assert!(clear, "{name}: the stop line of lane {} is on crossing {}", lane.id, cr.id);
                }
            }
        }
    }
}

#[test]
fn people_wait_beside_the_road_and_not_on_it() {
    let midtown = traffic_sim::manhattan::midtown_scaled(Params::default(), 1, 1.0, 1.0).sim.net;
    let demo = scenarios::demo_city(Params::default(), 1, 1.0).sim.net;
    for (name, net) in [("midtown", midtown), ("demo city", demo)] {
        for cr in &net.crossings {
            for end in [cr.geom.first(), cr.geom.last()] {
                for lane in net.nodes[cr.node].connectors.iter().map(|&c| &net.lanes[c]) {
                    let room = lane.geom.distance_to(end) - lane.width / 2.0;
                    assert!(room > 0.9, "{name}: crossing {} ends {room:.2} m from lane {}", cr.id, lane.id);
                }
            }
        }
    }
}

#[test]
fn nobody_jumps_at_a_street_corner() {
    let mut c = traffic_sim::manhattan::midtown_scaled(Params::default(), 1, 1e6, 1.0);
    let far = Vec2::new(1e6, 1e6);
    c.sim.set_meso_view(Some((far, far)), 0.0);
    // Some people walk in full detail, the others do not.
    c.sim.set_ped_detail(Some((Vec2::new(-300.0, -300.0), Vec2::new(300.0, 300.0))));
    while c.sim.time < 100.0 {
        let before: Vec<_> = c.sim.peds.iter().map(|p| (p.key, p.pos)).collect();
        c.step();
        for p in c.sim.peds.iter().filter(|p| p.alive) {
            let Some((_, was)) = before.get(p.id).filter(|b| b.0 == p.key) else { continue };
            let (step, most) = (p.pos.distance(*was), 1.5 * p.v_pref * c.sim.dt() + 0.05);
            assert!(step < most, "person {} moves {step:.2} m in one step, to {:?} at {}", p.key, p.pos, c.sim.time);
        }
    }
    assert!(c.sim.active_peds() > 5000);
}

#[test]
fn people_who_wait_at_a_red_light_stand_still() {
    let (mut sim, _) = crossroads(3000.0, 0.0, 400.0);
    sim.run_for(150.0);
    let dt = sim.dt();
    let (mut n, mut way, mut turn) = (0, 0.0, 0.0);
    while sim.time < 400.0 {
        let before: Vec<_> = sim.peds.iter().map(|p| (p.key, p.standing, p.pos, p.facing)).collect();
        sim.step();
        for p in sim.peds.iter().filter(|p| p.alive && p.standing) {
            let Some(b) = before.get(p.id).filter(|b| b.0 == p.key && b.1) else { continue };
            n += 1;
            way += p.pos.distance(b.2);
            turn += traffic_sim::geom::signed_angle(Vec2::new(b.3.cos(), b.3.sin()), Vec2::new(p.facing.cos(), p.facing.sin())).abs();
        }
    }
    let seconds = n as f64 * dt;
    assert!(seconds > 1000.0, "{seconds} s of people who wait");
    let (speed, turn) = (way / seconds, turn.to_degrees() / seconds);
    assert!(speed < 0.05, "they move at {speed:.3} m/s");
    assert!(turn < 15.0, "they turn {turn:.1} degrees per second");
}

#[test]
fn drivers_stay_away_from_full_streets() {
    let run = |full: Option<f64>| {
        let (mut sim, _) = crossroads(0.0, 6000.0, 1e6);
        sim.set_full_at(full);
        sim.run_for(600.0);
        let mut most = 0;
        while sim.time < 1200.0 {
            sim.step();
            most = most.max(sim.active_vehicles() + sim.waiting_to_enter());
        }
        (most, sim.stats.arrived)
    };
    let ((free, _), (held, arrived)) = (run(None), run(Some(20.0)));
    assert!(free > 100, "the queue grows without the rule: {free}");
    assert!((12..=28).contains(&held), "{held} vehicles");
    assert!(arrived > 100);
}
