//! Debug helper: run the recording grid and print footprint overlaps found by
//! the view crate's independent check.
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::find_overlaps;

fn main() {
    let seconds = 600.0;
    let p = Params::default();
    let mut g =
        scenarios::grid(3, 3, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::Actuated { passage_time: 3.0 }, p, 7);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 5) % exits.len()], 120.0, 0.0, seconds);
        g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 7) % exits.len()], 20.0, 0.0, seconds);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(8) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, seconds);
    }
    let bridge = ViewBridge::new(&g.sim);
    let mut n = 0;
    while g.sim.time < seconds {
        g.sim.step();
        let f = bridge.frame(&g.sim);
        for (a, b) in find_overlaps(&f) {
            n += 1;
            if n <= 40 {
                for id in [a, b] {
                    if id < (1 << 40) {
                        let v = g.sim.vehicles.iter().find(|v| v.alive && v.agent_key == id).unwrap();
                        println!(
                            "  veh {} lane {} s {:.2} len {:.2} tail {:?} lc {:?} lat {:.2} committed {:?}",
                            v.id, v.lane, v.s, v.driver.length, v.tail, v.lc_from, v.lat, v.committed
                        );
                    }
                }
                let fa = f.agents.iter().find(|x| x.id == a).unwrap();
                let fb = f.agents.iter().find(|x| x.id == b).unwrap();
                println!(
                    "t={:.2} {:?} {} ({:.2},{:.2}) lane {:?} s {:?} v {:.2} flags {} | {:?} {} ({:.2},{:.2}) lane {:?} v {:.2} flags {}",
                    g.sim.time,
                    fa.kind,
                    a,
                    fa.x,
                    fa.y,
                    fa.lane,
                    fa.s,
                    fa.speed,
                    fa.flags,
                    fb.kind,
                    b,
                    fb.x,
                    fb.y,
                    fb.lane,
                    fb.speed,
                    fb.flags
                );
            }
        }
    }
    println!("total overlap frames x pairs: {n}");
}
