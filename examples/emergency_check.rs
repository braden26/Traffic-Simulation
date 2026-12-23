//! Travel time of an ambulance against a normal car on the same trip.
//!
//! cargo run --release --example emergency_check -- [demo|midtown] [demand_scale] [warm_up_s] [trips] [seed] [meso]

use traffic_sim::geom::Vec2;
use traffic_sim::sim::NewUser;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{manhattan::midtown_scaled, scenarios::demo_city_scaled, Params};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let midtown = args.get(1).is_some_and(|a| a == "midtown");
    let (scale, warm, trips, seed) = (arg(2, 1.0), arg(3, 600.0), arg(4, 8.0) as usize, arg(5, 1.0) as u64);
    let build = if midtown { midtown_scaled } else { demo_city_scaled };
    let mut city = build(Params::default(), seed, 1e6, scale);
    if args.get(6).is_some_and(|a| a == "meso") {
        // As the page: the fast model off the screen (one block on it).
        let view = Some((Vec2::new(200.0, -300.0), Vec2::new(350.0, -200.0)));
        city.sim.set_meso_view(view, 60.0);
        city.sim.set_ped_detail(view);
    }
    while city.sim.time < warm {
        city.step();
    }
    let start = city.sim.stats.clone();
    println!("overlaps {} conflicts {} persons {} before", start.overlaps, start.conflict_overlaps, start.ped_conflicts);
    let links = city.entries.clone();
    let (mut sums, mut n) = ([0.0; 2], 0);
    for q in 0..trips {
        let link = links[q * links.len() / trips];
        let lane = city.sim.net.links[link].lanes[0];
        let at = city.sim.net.lane_pose(lane, 20.0, 0.0).0;
        let mut times = [None; 2];
        for (i, what) in [NewUser::Vehicle(VehicleClass::Car), NewUser::Ambulance].into_iter().enumerate() {
            let mut sim = city.sim.clone();
            let mut placed = None;
            while placed.is_none() && sim.time < warm + 120.0 {
                sim.step();
                placed = sim.place_new(what, at).ok().map(|p| p.0);
            }
            let Some(id) = placed else { continue };
            let t0 = sim.time;
            let dist = sim.trip(id).map_or(0.0, |t| t.remaining);
            let mut aside = 0;
            let mut worst: (f64, _, f64) = (0.0, String::new(), 0.0);
            let limit = t0 + 1500.0;
            while sim.time < limit && sim.trip(id).is_some() {
                sim.step();
                aside = aside.max(sim.moved_aside());
                if let Some(v) = sim.vehicles.iter().find(|v| v.alive && v.agent_key == id) {
                    if v.stuck_time > worst.0 {
                        worst = (
                            v.stuck_time,
                            format!("lane {} s {:.0}/{:.0} lat {:.2}", v.lane, v.s, sim.net.lanes[v.lane].length, v.lat),
                            sim.time - t0,
                        );
                    }
                }
            }
            if sim.time < limit {
                times[i] = Some(sim.time - t0);
            }
            println!(
                "trip {q} {:9} {dist:5.0} m {:>6} s, longest stop {:.0} s ({} at {:.0} s), most aside {aside}, new faults {} {} {}",
                if i == 0 { "car" } else { "ambulance" },
                times[i].map_or("-".into(), |t: f64| format!("{t:.0}")),
                worst.0,
                worst.1,
                worst.2,
                sim.stats.overlaps - start.overlaps,
                sim.stats.conflict_overlaps - start.conflict_overlaps,
                sim.stats.ped_conflicts - start.ped_conflicts,
            );
        }
        if let [Some(a), Some(b)] = times {
            (sums[0], sums[1], n) = (sums[0] + a, sums[1] + b, n + 1);
        }
    }
    println!(
        "{n} pairs: car {:.0} s, ambulance {:.0} s ({:.0} % less)",
        sums[0] / n as f64,
        sums[1] / n as f64,
        100.0 * (1.0 - sums[1] / sums[0])
    );
}
