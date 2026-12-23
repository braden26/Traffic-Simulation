//! Compares the Midtown scenario with measured weekday midday traffic
//! (`data/midtown_targets.json`): vehicles per hour at 44 count places and
//! speeds on the avenues, and prints the density and the speed spread.
//!
//! cargo run --release --example midtown_check -- [demand_scale] [warm_up_s] [seconds] [seed] [passenger_stop_share] [meso]
//! CHARGE=15 sets the congestion charge ($; 9 = as today).
//!
//! With `meso`, all but one block runs in the fast model. The volumes and
//! speeds are then those of that block only; compare the trips.

use std::collections::HashMap;
use traffic_sim::geom::Vec2;
use traffic_sim::manhattan::{midtown_scaled, STREETS};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

const MPH: f64 = 0.44704;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (scale, warm, seconds, seed) = (arg(1, 1.0), arg(2, 1800.0), arg(3, 1800.0), arg(4, 1.0) as u64);
    let mut city = midtown_scaled(Params::default(), seed, warm + seconds, scale);
    if let Some(share) = args.get(5).and_then(|s| s.parse().ok()) {
        city.sim.set_passenger_stops(share);
    }
    if let Some(c) = std::env::var("CHARGE").ok().and_then(|s| s.parse().ok()) {
        city.sim.set_charge_amount(c);
    }
    // As the page: people avoid each other only on the screen (one block).
    city.sim.set_ped_detail(Some((Vec2::new(200.0, -300.0), Vec2::new(350.0, -200.0))));
    if args.get(6).is_some_and(|a| a == "meso") {
        // As the page: the fast model off the screen (one block on it).
        city.sim.set_meso_view(Some((Vec2::new(200.0, -300.0), Vec2::new(350.0, -200.0))), 60.0);
        city.sim.set_ped_detail(Some((Vec2::new(200.0, -300.0), Vec2::new(350.0, -200.0))));
        city.sim.set_walks(false);
    }
    while city.sim.time < warm {
        city.step();
    }
    let n = city.sim.net.links.len();
    let (mut dist, mut time, mut cars_on, mut entered) = (vec![0.0; n], vec![0.0; n], vec![0.0; n], vec![0u32; n]);
    let mut last: HashMap<u64, usize> = HashMap::new();
    let (mut free, mut steps, mut stopped, mut all) = (Vec::new(), 0u64, 0.0, 0.0);
    let mut trip = (0.0, 0.0);
    while city.sim.time < warm + seconds {
        city.step();
        steps += 1;
        for v in city.sim.vehicles.iter().filter(|v| v.alive && v.class != VehicleClass::Bicycle && v.class != VehicleClass::EScooter) {
            if v.class == VehicleClass::Car {
                trip.0 += v.v;
                trip.1 += 1.0;
            }
            let Some(l) = city.sim.net.lanes[v.lane].link else { continue };
            if last.insert(v.agent_key, l) != Some(l) {
                entered[l] += 1;
            }
            cars_on[l] += 1.0;
            if v.class == VehicleClass::Car {
                dist[l] += v.v;
                time[l] += 1.0;
                all += 1.0;
                stopped += (v.v < 0.5) as u8 as f64;
                if steps.is_multiple_of(40) && v.v > 5.0 {
                    free.push(v.v / MPH);
                }
            }
        }
    }
    let net = &city.sim.net;
    let mid = |l: usize| net.links[l].reference.point_at(net.links[l].reference.length() / 2.0);
    let targets: serde_json::Value = serde_json::from_str(include_str!("../data/midtown_targets.json")).unwrap();
    let num = |v: &serde_json::Value| v.as_f64().unwrap();
    let heading = |d: &str| match d {
        "NB" => Vec2::new(0.0, 1.0),
        "SB" => Vec2::new(0.0, -1.0),
        "EB" => Vec2::new(1.0, 0.0),
        _ => Vec2::new(-1.0, 0.0),
    };
    println!("vehicles per hour: model / count");
    let (mut sum_m, mut sum_c) = (HashMap::new(), HashMap::new());
    for c in targets["counts"].as_array().unwrap() {
        let (p, d) = (Vec2::new(num(&c["x"]), num(&c["y"])), c["dir"].as_str().unwrap());
        let near = (0..n).filter(|&l| net.links[l].reference.end_dir().dot(heading(d)) > 0.8).min_by(|&a, &b| {
            let q = |l: usize| {
                let (s, _) = net.links[l].reference.project(p);
                net.links[l].reference.point_at(s).distance(p)
            };
            q(a).total_cmp(&q(b))
        });
        let Some(l) = near else { continue };
        let m = entered[l] as f64 * 3600.0 / seconds;
        let count = num(&c["veh_h"]);
        println!("  {:24} {d} ({:5.0}, {:5.0}) {m:5.0} / {count:5.0}", c["street"].as_str().unwrap(), p.x, p.y);
        let kind = if d == "NB" || d == "SB" { "avenues" } else { "streets" };
        *sum_m.entry(kind).or_insert(0.0) += m;
        *sum_c.entry(kind).or_insert(0.0) += count;
    }
    for k in ["avenues", "streets"] {
        println!("  {k}: model / count = {:.2}", sum_m[k] / sum_c[k]);
    }
    let y_of = |num: f64| STREETS.iter().find(|s| s.0 as f64 == num).unwrap().1;
    let x_of = |a: &str| match a {
        "1st" => 1650.0,
        "2nd" => 1418.0,
        "3rd" => 1201.0,
        "Lexington" => 1049.0,
        "Madison" => 738.0,
        "5th" => 584.0,
        "6th" => 273.0,
        "7th" => -1.0,
        "8th" => -275.0,
        "9th" => -549.0,
        "10th" => -822.0,
        _ => -1094.0,
    };
    println!("avenue speeds (mph): model / E-ZPass");
    let (mut ms, mut cs) = (Vec::new(), Vec::new());
    for s in targets["avenue_speeds"].as_array().unwrap() {
        let (a, b) = (y_of(num(&s["from"])), y_of(num(&s["to"])));
        let (lo, hi) = (a.min(b), a.max(b));
        let d = heading(s["dir"].as_str().unwrap());
        let x = x_of(s["avenue"].as_str().unwrap());
        let (mut dd, mut tt) = (0.0, 0.0);
        for l in 0..n {
            let p = mid(l);
            if p.y > lo && p.y < hi && (p.x - x).abs() < 25.0 && net.links[l].reference.end_dir().dot(d) > 0.9 {
                dd += dist[l];
                tt += time[l];
            }
        }
        let m = dd / f64::max(tt, 1.0) / MPH;
        println!(
            "  {:9} {} {:2}-{:2} {m:5.1} / {:4.1}",
            s["avenue"].as_str().unwrap(),
            s["dir"].as_str().unwrap(),
            s["from"],
            s["to"],
            num(&s["mph"])
        );
        ms.push(m);
        cs.push(num(&s["mph"]));
    }
    let med = |v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        v[v.len() / 2]
    };
    println!("  median: model {:.1} / {:.1}", med(&mut ms), med(&mut cs));
    let mut by_kind = [(0.0, 0.0); 2];
    for l in 0..n {
        let k = (net.links[l].reference.end_dir().x.abs() > 0.7) as usize;
        by_kind[k].0 += dist[l];
        by_kind[k].1 += time[l];
    }
    println!(
        "mean car speed, junctions included: {:.1} mph (taxi trips 5.7 between stops); avenue links {:.1}, street links {:.1} mph",
        trip.0 / trip.1 / MPH,
        by_kind[0].0 / by_kind[0].1 / MPH,
        by_kind[1].0 / by_kind[1].1 / MPH
    );
    let lane_km: f64 =
        net.lanes.iter().filter(|l| l.link.is_some() && l.allows(traffic_sim::network::modes::CAR)).map(|l| l.length).sum::<f64>() / 1000.0;
    let mean = free.iter().sum::<f64>() / free.len() as f64;
    let sd = (free.iter().map(|v| (v - mean).powi(2)).sum::<f64>() / free.len() as f64).sqrt();
    free.sort_by(f64::total_cmp);
    let pc = |q: f64| free[((free.len() - 1) as f64 * q) as usize];
    println!(
        "cars, trucks and buses per lane-km {:.1} ({:.0} on {lane_km:.0} lane-km); mean car speed {:.1} mph; stopped {:.0} %",
        cars_on.iter().sum::<f64>() / steps as f64 / lane_km,
        cars_on.iter().sum::<f64>() / steps as f64,
        dist.iter().sum::<f64>() / time.iter().sum::<f64>() / MPH,
        100.0 * stopped / all
    );
    println!("moving cars (over 11 mph): mean {mean:.1}, sd {sd:.1}, 5/50/95 % {:.1} / {:.1} / {:.1} mph", pc(0.05), pc(0.5), pc(0.95));
    println!("{:?}", city.sim.stats);
}
