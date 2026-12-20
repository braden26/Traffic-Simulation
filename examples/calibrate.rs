//! Saturation-flow calibration sweep over T and a (single signalised lane).
use traffic_sim::{params::Params, scenarios, vehicle::VehicleClass};

fn sat(p: Params, seed: u64) -> f64 {
    let (green, red) = (40.0, 40.0);
    let (mut sim, l1, l2) = scenarios::signal_approach(400.0, 1, green, red, p, seed);
    sim.add_flow(VehicleClass::Car, l1, l2, 1500.0, 0.0, 3600.0);
    let conn = sim.net.nodes[sim.net.links[l1].to].connectors[0];
    let mut entries = vec![];
    let mut prev: Vec<usize> = vec![];
    for _ in 0..(1800.0 / 0.25) as usize {
        sim.step();
        let on: Vec<usize> =
            sim.vehicles.iter().filter(|v| v.alive && (v.route_idx == 1 || v.lane == conn)).map(|v| v.agent_key as usize).collect();
        for id in &on {
            if !prev.contains(id) {
                entries.push(sim.time);
            }
        }
        prev = on;
    }
    let cycle = green + red;
    let mut heads = vec![];
    let mut k = 0;
    for w in entries.windows(2) {
        if ((w[0] - red) / cycle).floor() == ((w[1] - red) / cycle).floor() && w[1] - w[0] < 5.0 {
            k += 1;
            if k >= 4 {
                heads.push(w[1] - w[0]);
            }
        } else {
            k = 0;
        }
    }
    3600.0 / (heads.iter().sum::<f64>() / heads.len() as f64)
}

fn main() {
    for &(t, a) in &[(1.0, 1.4), (1.0, 1.5), (1.0, 1.6), (1.1, 1.5)] {
        let mut p = Params::default();
        p.car.time_gap.mean = t;
        p.car.accel.mean = a;
        p.car.accel.min = 1.0;
        p.car.accel.max = 2.0;
        let s: f64 = (1..=6).map(|seed| sat(p.clone(), seed)).sum::<f64>() / 6.0;
        println!("T {t:.1} a {a:.1}: {s:.0} veh/h  (headway {:.2} s)", 3600.0 / s);
    }
}
