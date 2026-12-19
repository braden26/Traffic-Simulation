//! Debug helper: bus corridor scenario with stop states.
use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, LinkSpec, NetworkBuilder, NodeControl};
use traffic_sim::transit::{Fare, Line};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

fn main() {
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
    while sim.time < 400.0 {
        if sim.time == 0.0 {
            sim.dispatch(line);
        }
        sim.step();
        if (sim.time * 4.0) as i64 % 20 == 0 {
            for v in sim.vehicles.iter().filter(|v| v.alive && v.transit.is_some()) {
                let t = v.transit.as_ref().unwrap();
                println!(
                    "t={} bus {} lane {} s {:.1} v {:.2} next_stop {} dwell {:?} load {} waiting {:?}",
                    sim.time,
                    v.id,
                    v.lane,
                    v.s,
                    v.v,
                    t.next_stop,
                    t.dwell.as_ref().map(|d| d.phase),
                    t.load,
                    sim.stops.iter().map(|s| s.waiting_for(line)).collect::<Vec<_>>()
                );
            }
        }
    }
}
