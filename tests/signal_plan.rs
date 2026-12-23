//! The player changes the green times of a signal while traffic moves.

use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios::{self, Grid};
use traffic_sim::signals::{Aspect, ControlMode};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

fn town(mode: ControlMode) -> Grid {
    let mut g = scenarios::grid(1, 1, 200.0, NodeControl::Signal, vec![LaneSpec::road(); 2], mode, Params::default(), 3);
    let (entries, exits) = (g.entries.clone(), g.exits.clone());
    for &e in &entries {
        let dir = g.sim.net.links[e].reference.end_dir();
        let ahead = exits.iter().copied().find(|&x| g.sim.net.links[x].reference.start_dir().dot(dir) > 0.9).unwrap();
        g.sim.add_flow(VehicleClass::Car, e, ahead, 500.0, 0.0, 1e6);
    }
    g
}

#[test]
fn a_changed_green_time_changes_the_signal_and_the_queue() {
    for mode in [ControlMode::FixedTime, ControlMode::Actuated { passage_time: 3.0 }] {
        let mut g = town(mode);
        let node = g.sim.signals.controllers[0].node;
        g.sim.run_for(300.0);
        let built = g.sim.signal_plan(node).unwrap();
        assert!(!built.changed && built.phases.len() == 2);
        let greens = [built.phases[0].least, 70.0];
        g.sim.set_signal_greens(node, &greens).unwrap();
        let plan = g.sim.signal_plan(node).unwrap();
        assert!(plan.changed && !plan.adapts);
        assert_eq!(g.sim.changed_signals(), [node]);
        for (p, want) in plan.phases.iter().zip(greens) {
            assert!((p.green - want).abs() < 1e-9);
        }
        // The vehicles see these times.
        g.sim.run_for(2.0 * plan.cycle);
        let group = |g: &Grid, i: usize| {
            let c = &g.sim.signals.controllers[0].phases[i];
            *c.groups.iter().find(|&&q| !g.sim.net.signal_groups[q].connectors.is_empty()).unwrap()
        };
        let mut on = [0.0; 2];
        let mut queue = [0.0; 2];
        let steps = (10.0 * plan.cycle / 0.25).round();
        for _ in 0..steps as usize {
            g.sim.step();
            let now = g.sim.signal_plan(node).unwrap();
            for i in 0..2 {
                on[i] += (g.sim.signals.aspect(group(&g, i)) == Aspect::Green) as u8 as f64 * 0.025;
                queue[i] += now.phases[i].queue as f64 / steps;
            }
        }
        for i in 0..2 {
            assert!((on[i] - greens[i]).abs() < 1.0, "phase {i}: {:.1} s green, set {:.1}", on[i], greens[i]);
        }
        assert!(queue[0] > 2.0 * queue[1], "queues {queue:?}");
        // As built again.
        g.sim.reset_signal(node).unwrap();
        let back = g.sim.signal_plan(node).unwrap();
        assert!(!back.changed && back.adapts == built.adapts && (back.cycle - built.cycle).abs() < 1e-9);
        assert_eq!(g.sim.stats.overlaps, 0);
    }
}

#[test]
fn bad_green_times_are_refused() {
    let mut g = town(ControlMode::FixedTime);
    let node = g.sim.signals.controllers[0].node;
    let none = (0..g.sim.net.nodes.len()).find(|&n| n != node).unwrap();
    assert!(g.sim.signal_plan(none).is_err());
    assert!(g.sim.set_signal_greens(node, &[30.0]).is_err());
    for bad in [1.0, 500.0, f64::NAN] {
        assert!(g.sim.set_signal_greens(node, &[30.0, bad]).is_err());
    }
    assert!(g.sim.changed_signals().is_empty());
    let at = g.sim.net.nodes[node].pos;
    assert_eq!(g.sim.signal_at(at, 40.0), Some(node));
    assert_eq!(g.sim.signal_at(at + traffic_sim::geom::Vec2::new(100.0, 0.0), 40.0), None);
}
