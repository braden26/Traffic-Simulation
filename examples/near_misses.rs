//! Near misses by kind and place, and the time that the count costs.
//!
//! cargo run --release --example near_misses -- [demo|midtown] [demand_scale] [warm_up_s] [seconds]

use std::time::Instant;
use traffic_sim::{manhattan::midtown_scaled, scenarios::demo_city_scaled, Params};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let build = if args.get(1).is_some_and(|a| a == "midtown") { midtown_scaled } else { demo_city_scaled };
    let mut city = build(Params::default(), 1, 1e6, arg(2, 1.0));
    while city.sim.time < arg(3, 300.0) {
        city.step();
    }
    let end = city.sim.time + arg(4, 600.0);
    let mut plain = traffic_sim::scenarios::DemoCity {
        sim: city.sim.clone(),
        entries: city.entries.clone(),
        exits: city.exits.clone(),
        walk_nodes: city.walk_nodes.clone(),
        schedule: city.schedule.clone(),
    };
    city.sim.watch_near_misses(true);
    let mut wall = [0.0; 2];
    let mut margins: [Vec<f64>; 3] = Default::default();
    while city.sim.time < end {
        for (c, w) in [&mut city, &mut plain].into_iter().zip(&mut wall) {
            let t = Instant::now();
            c.step();
            *w += t.elapsed().as_secs_f64();
        }
        for m in city.sim.near_misses_now() {
            margins[m.kind as usize].push(m.margin);
        }
    }
    let (n, time) = city.sim.near_miss_counts();
    println!("{time:.0} s: persons {}, crossing {}, rear end {}; {} cells", n[0], n[1], n[2], city.sim.near_miss_cells().len());
    for (k, m) in ["persons", "crossing", "rear end"].iter().zip(&mut margins) {
        m.sort_by(f64::total_cmp);
        if !m.is_empty() {
            println!("{k}: margin min {:.2} s, median {:.2} s", m[0], m[m.len() / 2]);
        }
    }
    let mut cells = city.sim.near_miss_cells();
    cells.sort_by_key(|c| std::cmp::Reverse(c.1.iter().sum::<u32>()));
    for (at, n) in cells.iter().take(8) {
        println!("({:.0}, {:.0}) {n:?}", at[0], at[1]);
    }
    assert_eq!(city.sim.state_hash(), plain.sim.state_hash(), "the count changes nothing");
    println!("cost {:.1} % ({:.2} s against {:.2} s)", 100.0 * (wall[0] / wall[1] - 1.0), wall[0], wall[1]);
}
