//! How still people stand while they wait at a traffic light in Midtown.
//!
//! cargo run --release --example waiting_people -- [demand_scale] [seed]
//!
//! A person stands if they end a window of 4 s within 0.6 m of its start.
//! Prints the way they walk and the angle they turn (as drawn) per second.
use std::collections::HashMap;
use traffic_sim::geom::Vec2;
use traffic_sim::manhattan::midtown_scaled;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::AgentKind;

const WINDOW: usize = 16;

fn main() {
    let arg = |i: usize, d: f64| std::env::args().nth(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let mut c = midtown_scaled(Params::default(), arg(2, 1.0) as u64, 1e6, arg(1, 1.0));
    let (lo, hi) = (Vec2::new(-150.0, -150.0), Vec2::new(150.0, 150.0));
    c.sim.set_meso_view(Some((lo, hi)), 60.0);
    c.sim.set_ped_detail(Some((lo, hi)));
    while c.sim.time < 200.0 {
        c.step();
    }
    let bridge = ViewBridge::new(&c.sim);
    let mut tracks: HashMap<u64, Vec<(f64, f64, f64)>> = HashMap::new();
    let (mut way, mut turn) = (Vec::new(), Vec::new());
    let (mut people, mut frames, mut flips) = (0, 0, 0);
    while c.sim.time < 380.0 {
        c.step();
        let f = bridge.frame(&c.sim);
        frames += 1;
        let mut now = HashMap::new();
        for a in f.agents.iter().filter(|a| a.kind == AgentKind::Pedestrian) {
            if a.x < lo.x || a.x > hi.x || a.y < lo.y || a.y > hi.y {
                continue;
            }
            people += 1;
            let mut t = tracks.remove(&a.id).unwrap_or_default();
            t.push((a.x, a.y, a.heading));
            if t.len() > WINDOW {
                let (p, q) = (t[0], t[WINDOW]);
                if (p.0 - q.0).hypot(p.1 - q.1) < 0.6 {
                    let angle = |a: f64, b: f64| (b - a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
                    let s = WINDOW as f64 * c.sim.dt();
                    way.push(t.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum::<f64>() / s);
                    turn.push(t.windows(2).map(|w| angle(w[0].2, w[1].2).abs()).sum::<f64>().to_degrees() / s);
                    flips += t.windows(2).filter(|w| angle(w[0].2, w[1].2).abs() > 0.5).count();
                }
                t.clear();
            }
            now.insert(a.id, t);
        }
        tracks = now;
    }
    let show = |name: &str, v: &mut Vec<f64>| {
        v.sort_by(f64::total_cmp);
        let at = |q: f64| v[(q * (v.len() - 1) as f64) as usize];
        println!(
            "{name}: mean {:.2}, median {:.2}, 90 % {:.2}, max {:.2}",
            v.iter().sum::<f64>() / v.len() as f64,
            at(0.5),
            at(0.9),
            at(1.0)
        );
    };
    println!("{:.0} people in the area, {} windows of a standing person", people as f64 / frames as f64, way.len());
    show("way (m/s)", &mut way);
    show("turn (degrees/s)", &mut turn);
    println!(
        "turns of more than 30 degrees in one step: {:.2} per person and second",
        flips as f64 / (way.len() as f64 * WINDOW as f64 * c.sim.dt())
    );
}
