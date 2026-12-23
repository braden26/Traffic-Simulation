//! Near misses are found by their time margins, at the right place.

use traffic_sim::scenarios::demo_city_scaled;
use traffic_sim::sim::near_miss::{NearMissKind, CELL, LEAST_SPEED, PET_LIMIT};
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;

#[test]
fn near_misses_agree_with_the_positions_on_the_map() {
    let mut city = demo_city_scaled(Params::default(), 1, 1e6, 1.6);
    let mut plain = demo_city_scaled(Params::default(), 1, 1e6, 1.6);
    let bridge = ViewBridge::new(&city.sim);
    city.sim.watch_near_misses(true);
    let mut seen = [0u32; 3];
    let mut trails: Vec<_> = Vec::new();
    while city.sim.time < 600.0 {
        city.step();
        plain.step();
        let f = bridge.frame(&city.sim);
        trails.push(f.clone());
        if trails.len() > 10 {
            trails.remove(0);
        }
        for m in city.sim.near_misses_now() {
            seen[m.kind as usize] += 1;
            assert!((0.0..PET_LIMIT).contains(&m.margin));
            // Both were near this place in the last two seconds.
            let reach = if m.kind == NearMissKind::RearEnd { 30.0 } else { 12.0 };
            for id in m.who {
                let near = |a: &traffic_view_api::AgentView| (a.x - m.at.x).hypot(a.y - m.at.y) < reach + a.length / 2.0;
                assert!(trails.iter().any(|f| f.agents.iter().any(|a| a.id == id && near(a))), "{m:?}: {id} is not there");
            }
            // One of them moves fast enough.
            let speed = |id: u64| trails.iter().flat_map(|f| &f.agents).filter(|a| a.id == id).map(|a| a.speed).fold(0.0, f64::max);
            assert!(speed(m.who[0]).max(speed(m.who[1])) > LEAST_SPEED - 1.0, "{m:?}");
            let person = m.who.iter().any(|&id| id >= traffic_sim::sim::PED_ID_BASE);
            assert_eq!(person, m.kind == NearMissKind::Person);
        }
    }
    assert!(seen.iter().all(|&n| n > 0), "{seen:?}");
    let (counts, time) = city.sim.near_miss_counts();
    assert_eq!(counts, seen);
    assert!((time - 600.0).abs() < 1e-6);
    let cells = city.sim.near_miss_cells();
    let sum = cells.iter().fold([0; 3], |s, c| [s[0] + c.1[0], s[1] + c.1[1], s[2] + c.1[2]]);
    assert_eq!(sum, seen);
    assert!(cells.iter().all(|c| ((c.0[0] / CELL - 0.5).fract()).abs() < 1e-9));
    // The count changes nothing in the traffic.
    assert_eq!(city.sim.state_hash(), plain.sim.state_hash());
    city.sim.watch_near_misses(false);
    assert!(city.sim.near_miss_cells().is_empty());
}
