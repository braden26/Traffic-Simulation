//! Debug helper: run a test scenario and print vehicles that stop for long.
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{scenarios, Params};

fn main() {
    let which = std::env::args().nth(1).unwrap_or_default();
    let limit: f64 = std::env::args().nth(2).and_then(|x| x.parse().ok()).unwrap_or(120.0);
    let (mut g, t_end) = match which.as_str() {
        "mp" => {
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
            (g, 2700.0)
        }
        "sig" => {
            let mut p = Params::default();
            p.junction.teleport_after = 0.0;
            let mut g = scenarios::grid(
                3,
                3,
                150.0,
                NodeControl::Signal,
                vec![LaneSpec::road()],
                ControlMode::Actuated { passage_time: 3.0 },
                p,
                7,
            );
            let entries = g.entries.clone();
            let exits = g.exits.clone();
            for (i, &e) in entries.iter().enumerate() {
                g.sim.add_flow(VehicleClass::Car, e, exits[(i + 5) % exits.len()], 120.0, 0.0, 1800.0);
                g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 7) % exits.len()], 20.0, 0.0, 1800.0);
            }
            let wn = g.walk_nodes.clone();
            for i in 0..wn.len().min(8) {
                g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, 1800.0);
            }
            (g, 2400.0)
        }
        "awsc" | "unc" => {
            let control = if which == "awsc" { NodeControl::AllWayStop } else { NodeControl::Uncontrolled };
            let mut g = scenarios::grid(2, 2, 120.0, control, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 9);
            let entries = g.entries.clone();
            let exits = g.exits.clone();
            for (i, &e) in entries.iter().enumerate() {
                g.sim.add_flow(VehicleClass::Car, e, exits[(i + 3) % exits.len()], 150.0, 0.0, 1200.0);
            }
            (g, 1800.0)
        }
        _ => {
            let mut p = Params::default();
            p.sim.left_hand_traffic = true;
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
            (g, 2100.0)
        }
    };
    let mut reported = false;
    let trace_ped: Option<usize> = std::env::var("TRACE_PED").ok().and_then(|x| x.parse().ok());
    while g.sim.time < t_end {
        g.sim.step();
        if let Some(pid) = trace_ped {
            let t0: f64 = std::env::var("TRACE_T0").ok().and_then(|x| x.parse().ok()).unwrap_or(0.0);
            let t1: f64 = std::env::var("TRACE_T1").ok().and_then(|x| x.parse().ok()).unwrap_or(1e9);
            if g.sim.time >= t0 && g.sim.time <= t1 && pid < g.sim.peds.len() {
                let p = &g.sim.peds[pid];
                let e = p.path.get(p.edge_idx).copied();
                let ne = p.path.get(p.edge_idx + 1).copied();
                println!("t={:.2} ped {} alive {} pos ({:.2},{:.2}) vel ({:.2},{:.2}) edge {:?} next {:?} (crossing {:?}) state {:?} committed {:?} edge_len {:?} pts {:?}", g.sim.time, pid, p.alive, p.pos.x, p.pos.y, p.vel.x, p.vel.y, e, ne, ne.and_then(|n| g.sim.net.walk_edges[n].crossing), p.state, p.committed, e.map(|e| g.sim.net.walk_edges[e].geom.length()), e.map(|e| g.sim.net.walk_edges[e].geom.points().to_vec()));
            }
        }
        if let (Ok(ids), Ok(t0), Ok(t1)) = (std::env::var("TRACE_VEH"), std::env::var("TRACE_T0"), std::env::var("TRACE_T1")) {
            let (t0, t1): (f64, f64) = (t0.parse().unwrap(), t1.parse().unwrap());
            if g.sim.time >= t0 && g.sim.time <= t1 {
                for id in ids.split(',').map(|x| x.parse::<usize>().unwrap()) {
                    let v = &g.sim.vehicles[id];
                    println!(
                        "t={:.2} veh {} {:?} lane {} s {:.2} v {:.2} a {:.2} plan {:?} committed {:?} T {:.2} s0 {:.1} type {:?}",
                        g.sim.time,
                        id,
                        v.class,
                        v.lane,
                        v.s,
                        v.v,
                        v.a,
                        v.plan_next,
                        v.committed,
                        v.driver.idm_t,
                        v.driver.idm_s0,
                        v.driver.dtype
                    );
                }
            }
        }
        if !reported && g.sim.vehicles.iter().any(|v| v.alive && v.stuck_time > limit) {
            reported = true;
            println!("t={}", g.sim.time);
            for v in g.sim.vehicles.iter().filter(|v| v.alive && v.stuck_time > limit / 2.0) {
                let l = &g.sim.net.lanes[v.lane];
                println!(
                    "veh {} {:?} lane {} conn {} len {:.1} s {:.2} lat {:.2} v {:.2} a {:.2} plan {:?} committed {:?} wait {:.1} stuck {:.1} lc {:?}",
                    v.id, v.class, v.lane, l.is_connector(), l.length, v.s, v.lat, v.v, v.a, v.plan_next, v.committed, v.wait_time, v.stuck_time, v.lc_from
                );
                println!(
                    "    route {:?} idx {} lane next {:?} -> links {:?}",
                    v.route,
                    v.route_idx,
                    l.next,
                    l.next.iter().map(|&c| g.sim.net.lanes[g.sim.net.lanes[c].to_lane.unwrap()].link).collect::<Vec<_>>()
                );
            }
        }
    }
    println!("{:?}", g.sim.stats);
}
