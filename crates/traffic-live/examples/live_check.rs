//! Checks a live run with demand changes, as a page user makes them:
//! footprint overlaps (`find_overlaps`) every second and the fault counters.
//! Incidents (lane blocks and street closures) are placed after the first
//! level and cleared after the third.
//!
//! cargo run --release -p traffic-live --example live_check -- [scenario 0|1] [seconds per level] [levels...]

use traffic_live::{LiveRun, Scenario};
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
    let mut faults = 0usize;
    for (n, &k) in levels.iter().enumerate() {
        run.city.sim.set_demand_scale(k);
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
            run.advance(1.0);
            let ov = find_overlaps(&run.frame());
            if !ov.is_empty() && faults < 10 {
                eprintln!("t {:.1}: overlaps {:?}", run.city.sim.time, ov);
            }
            faults += ov.len();
        }
        let s = run.stats();
        eprintln!(
            "scale {k}: t {:.0} cars {} peds {} mean car speed {:.1} km/h, stopped {:.0} %, arrived {}",
            s.t,
            s.cars,
            s.pedestrians,
            s.car_mean_speed * 3.6,
            s.cars_stopped_share * 100.0,
            s.vehicles_arrived
        );
    }
    let st = &run.city.sim.stats;
    eprintln!("footprint overlaps {faults}; {st:?}");
    assert_eq!(faults, 0);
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
