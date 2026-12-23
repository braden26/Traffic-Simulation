//! An ambulance on a call: other drivers let it pass, it is faster than a
//! car on the same trip, and nobody touches it.

use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios::{demo_city_scaled, grid};
use traffic_sim::signals::{Aspect, ControlMode, Controller, GroupDemand};
use traffic_sim::sim::{NewUser, Simulation};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

/// One trip: its time (s), the most drivers aside at one time, and the
/// simulation at its end.
fn trip(start: &Simulation, what: NewUser, link: usize, check: bool) -> (f64, usize, Simulation) {
    let mut sim = start.clone();
    let at = sim.net.lane_pose(sim.net.links[link].lanes[0], 20.0, 0.0).0;
    let id = (0..480)
        .find_map(|_| {
            sim.step();
            sim.place_new(what, at).ok().map(|p| p.0)
        })
        .expect("no room for the vehicle in 120 s");
    let bridge = ViewBridge::new(&sim);
    let (t0, mut aside) = (sim.time, 0);
    while sim.trip(id).is_some() {
        sim.step();
        assert!(sim.time < t0 + 1200.0, "the trip does not end");
        aside = aside.max(sim.moved_aside());
        if check {
            let touch: Vec<_> = find_overlaps(&bridge.frame(&sim)).into_iter().filter(|&(a, b)| a == id || b == id).collect();
            assert!(touch.is_empty(), "t={}: the ambulance {id} touches {touch:?}", sim.time);
        }
    }
    (sim.time - t0, aside, sim)
}

#[test]
fn ambulance_is_faster_than_a_car_and_touches_nobody() {
    let mut city = demo_city_scaled(Params::default(), 1, 1e6, 1.6);
    while city.sim.time < 600.0 {
        city.step();
    }
    let before = (city.sim.stats.overlaps, city.sim.stats.conflict_overlaps, city.sim.stats.ped_conflicts);
    let n = city.entries.len();
    let (mut car, mut ambulance, mut most) = (0.0, 0.0, 0);
    for q in 0..5 {
        let link = city.entries[q * n / 5];
        car += trip(&city.sim, NewUser::Vehicle(VehicleClass::Car), link, false).0;
        let (t, aside, mut sim) = trip(&city.sim, NewUser::Ambulance, link, true);
        ambulance += t;
        most = most.max(aside);
        assert_eq!((sim.stats.overlaps, sim.stats.conflict_overlaps, sim.stats.ped_conflicts), before, "trip {q}");
        // The drivers go back into their lanes after it.
        for _ in 0..240 {
            sim.step();
        }
        assert!(sim.emergency_vehicles().is_empty());
        assert_eq!(sim.moved_aside(), 0, "trip {q}");
        assert_eq!((sim.stats.overlaps, sim.stats.conflict_overlaps), (before.0, before.1), "after trip {q}");
    }
    assert!(most > 0, "nobody moved aside");
    assert!(ambulance < 0.9 * car, "ambulance {ambulance} s, car {car} s");
}

/// The drivers stay aside while the ambulance goes from the centre line into
/// the junction beside them, and look for riders before they go back.
#[test]
fn drivers_go_back_when_there_is_room() {
    let mut city = demo_city_scaled(Params::default(), 2, 1e6, 1.6);
    while city.sim.time < 600.0 {
        city.step();
    }
    let before = city.sim.stats.overlaps;
    for entry in [1, 10] {
        let (_, aside, mut sim) = trip(&city.sim, NewUser::Ambulance, city.entries[entry], true);
        assert!(aside > 0, "entry {entry}: nobody moved aside");
        sim.run_for(60.0);
        assert_eq!(sim.moved_aside(), 0, "entry {entry}");
        assert_eq!(sim.stats.overlaps, before, "entry {entry}");
    }
}

#[test]
fn a_signal_gives_it_a_green_light() {
    let g = grid(1, 1, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 1);
    let plan = &g.sim.signals.controllers[0];
    let groups = g.sim.net.signal_groups.len();
    let step = |c: &mut Controller, d: &[GroupDemand]| {
        let mut aspects = vec![Aspect::Red; groups];
        c.step(0.25, d, &mut aspects);
        aspects
    };
    for phase in 0..plan.phases.len() {
        for &group in plan.phases[phase].groups.iter().filter(|&&x| !g.sim.net.signal_groups[x].connectors.is_empty()) {
            let mut demand = vec![GroupDemand::default(); groups];
            demand[group].emergency = true;
            // From each moment of the cycle: green after the clearance of the
            // people and the vehicles, and it stays green.
            for start in 0..(plan.cycle_time() as usize) {
                let mut c = plan.clone();
                c.advance(start as f64, 0.25);
                let clearance = (0..c.phases.len()).map(|i| c.phase_clearance(i)).fold(0.0, f64::max) + c.yellow + c.all_red;
                let steps = ((5.0 + 2.0 * clearance) / 0.25) as usize + 2;
                (0..steps).for_each(|_| drop(step(&mut c, &demand)));
                for _ in 0..400 {
                    assert_eq!(step(&mut c, &demand)[group], Aspect::Green, "phase {phase}, group {group}, start {start}");
                }
            }
        }
    }
}
