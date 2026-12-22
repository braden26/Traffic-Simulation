//! Checks a live run with demand changes, as a page user makes them:
//! footprint overlaps (`find_overlaps`) every second and the fault counters.
//! Incidents (lane blocks and street closures) are placed after the first
//! level and cleared after the third. The view moves every minute over
//! parts of the network, with the fast model outside it (as on the page
//! when the user pans), so vehicles go into and out of the fast model.
//!
//! cargo run --release -p traffic-live --example live_check -- [scenario 0|1] [seconds per level] [levels...]

use traffic_live::{LiveRun, Scenario};
use traffic_sim::geom::Vec2;
use traffic_sim::sim::NewUser;
use traffic_sim::vehicle::VehicleClass;
use traffic_view_api::find_overlaps;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let sc = Scenario::from_code(args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1))
        .expect("scenario 0 or 1");
    let each: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(300.0);
    let mut levels: Vec<f64> = args.iter().skip(3).filter_map(|s| s.parse().ok()).collect();
    if levels.is_empty() {
        levels = vec![0.4, 1.4, 0.1, 1.0];
    }
    let mut run = LiveRun::new(sc, 2026);
    let (mut lo, mut hi) = (
        Vec2::new(f64::INFINITY, f64::INFINITY),
        Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for l in &run.city.sim.net.lanes {
        for p in l.geom.points() {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
    }
    let at = |fx: f64, fy: f64| Vec2::new(lo.x + fx * (hi.x - lo.x), lo.y + fy * (hi.y - lo.y));
    // Views as fractions of the network bounds: four quarters, a strip,
    // the whole network and a far corner.
    let views = [
        [0.0, 0.0, 0.5, 0.5],
        [0.5, 0.5, 1.0, 1.0],
        [0.3, 0.0, 0.6, 1.0],
        [0.0, 0.0, 1.0, 1.0],
        [0.5, 0.0, 1.0, 0.5],
        [0.0, 0.5, 0.5, 1.0],
        [0.9, 0.9, 1.0, 1.0],
    ];
    let mut minute = 0usize;
    let mut max_fast = 0usize;
    let mut faults = 0usize;
    let (mut tick, mut added, mut refused) = (0u64, 0u32, 0u32);
    for (n, &k) in levels.iter().enumerate() {
        run.city.sim.set_demand_scale(k);
        // Weather changes on the road: rain, then snow, then clear again.
        let w = match n % 4 {
            1 => traffic_sim::params::WeatherParams::rain(),
            2 => traffic_sim::params::WeatherParams::snow(),
            _ => traffic_sim::params::WeatherParams::clear(),
        };
        run.city.sim.set_weather(w).unwrap();
        // Incidents while the run goes on: after the first level, close five
        // streets and block five single lanes (spread over the network);
        // clear them all after the third level.
        if n == 1 {
            let lanes: Vec<_> = (0..run.city.sim.net.lanes.len())
                .filter(|&q| {
                    let l = &run.city.sim.net.lanes[q];
                    l.link.is_some()
                        && l.allows(traffic_sim::network::modes::CAR)
                        && l.length > 40.0
                })
                .collect();
            let mut placed = 0;
            for (j, &q) in lanes
                .iter()
                .step_by((lanes.len() / 10).max(1))
                .take(10)
                .enumerate()
            {
                let len = run.city.sim.net.lanes[q].length;
                let (p, _) = run.city.sim.net.lane_pose(q, len / 2.0, 0.0);
                if run.add_incident_at(p.x, p.y, j % 2 == 0).is_ok() {
                    placed += 1;
                }
            }
            eprintln!(
                "incidents placed: {placed} of 10 tries, {} incident cars",
                run.city.sim.incidents().len()
            );
        }
        if n == 3 {
            run.city.sim.clear_incidents();
        }
        for _ in 0..each as usize {
            if (run.city.sim.time / 60.0) as usize >= minute {
                let f = views[minute % views.len()];
                run.set_view(Some((at(f[0], f[1]), at(f[2], f[3]))), true);
                minute += 1;
            }
            // The player adds road users: every 2 s one, at a random place.
            tick += 1;
            if tick % 2 == 0 {
                let u = |k: u64| traffic_sim::rng::hash_words(&[7, tick, k]);
                let net = &run.city.sim.net;
                let (kind, at) = match tick / 2 % 5 {
                    4 => {
                        let e = &net.walk_edges[(u(1) % net.walk_edges.len() as u64) as usize];
                        let s = e.geom.length() * (u(2) % 1000) as f64 / 1000.0;
                        (NewUser::Person, e.geom.point_at(s))
                    }
                    k => {
                        let c = [
                            VehicleClass::Car,
                            VehicleClass::Truck,
                            VehicleClass::Bicycle,
                            VehicleClass::EScooter,
                        ][k as usize];
                        let l = run.city.sim.put_down_lanes(c);
                        let q = l[(u(1) % l.len() as u64) as usize];
                        let s = net.lanes[q].length * (u(2) % 1000) as f64 / 1000.0;
                        (NewUser::Vehicle(c), net.lane_pose(q, s, 0.0).0)
                    }
                };
                match run.city.sim.place_new(kind, at) {
                    Ok(_) => added += 1,
                    Err(_) => refused += 1,
                }
            }
            run.advance(1.0);
            max_fast = max_fast.max(run.city.sim.meso_vehicles());
            let ov = find_overlaps(&run.frame());
            if !ov.is_empty() && faults < 10 {
                eprintln!("t {:.1}: overlaps {:?}", run.city.sim.time, ov);
                let fr = run.frame();
                for a in fr
                    .agents
                    .iter()
                    .filter(|a| ov.iter().any(|o| o.0 == a.id || o.1 == a.id))
                {
                    eprintln!("   DBG {:?}", a);
                }
            }
            faults += ov.len();
        }
        let s = run.stats();
        eprintln!(
            "scale {k} (weather {:?}): t {:.0} cars {} (fast model {}) peds {} mean car speed {:.1} km/h, stopped {:.0} %, arrived {}",
            run.city.sim.weather().free_speed_factor,
            s.t,
            s.cars,
            s.fast_model_vehicles,
            s.pedestrians,
            s.car_mean_speed * 3.6,
            s.cars_stopped_share * 100.0,
            s.vehicles_arrived
        );
    }
    eprintln!("added by the player: {added}, refused {refused}");
    let st = &run.city.sim.stats;
    eprintln!("footprint overlaps {faults}; up to {max_fast} vehicles in the fast model; {st:?}");
    assert_eq!(faults, 0);
    assert!(max_fast > 0, "the fast model was not used");
    assert_eq!(
        st.spawned,
        st.arrived + run.city.sim.active_vehicles() as u64 + st.teleported,
        "vehicles lost"
    );
    assert_eq!(
        (
            st.overlaps,
            st.conflict_overlaps,
            st.ped_conflicts,
            st.red_runs
        ),
        (0, 0, 0, 0)
    );
}
