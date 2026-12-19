use traffic_sim::{params::Params, scenarios, vehicle::VehicleClass};
fn main() {
    let mut p = Params::default();
    p.car.time_gap.sd = 0.0;
    p.car.accel.sd = 0.0;
    p.car.v0_factor.sd = 0.0;
    p.car.length.sd = 0.0;
    let (mut sim, l1, l2) = scenarios::signal_approach(400.0, 1, 40.0, 40.0, p, 1);
    sim.add_flow(VehicleClass::Car, l1, l2, 1500.0, 0.0, 3600.0);
    let lane = sim.net.links[l1].lanes[0];
    let len = sim.net.lanes[lane].length;
    while sim.time < 158.0 {
        sim.step();
    }
    for _ in 0..60 {
        for _ in 0..2 {
            sim.step();
        }
        let mut line = format!("t={:.1} asp={:?} |", sim.time, sim.signals.aspects[0]);
        for (id, pos) in sim.lane_vehicles(lane).iter().take(7) {
            let v = &sim.vehicles[*id];
            line += &format!(" d{:.1} v{:.1} a{:.2} c{}", len - pos, v.v, v.a, v.committed.is_some() as u8);
        }
        println!("{line}");
    }
}
