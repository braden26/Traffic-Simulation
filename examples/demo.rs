//! Records the demonstration city (`scenarios::demo_city`): signalised
//! arterial with a bus line, residential all-way stops with zebras, a tram
//! street, a subway loop, cars, bicycles, e-scooters and pedestrians.
//!
//! cargo run --release --example demo -- [seconds] [warm_up_s] [frame_interval_s] [demand_scale] > demo.jsonl
//!
//! Open the file in `viewer/index.html`. Statistics and an overlap check
//! (`traffic_view_api::find_overlaps` on every recorded frame) go to stderr.

use std::io::{self, BufWriter};
use traffic_sim::scenarios;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::{find_overlaps, RecordingWriter};

fn main() -> io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (seconds, warm_up, interval, scale) = (arg(1, 300.0), arg(2, 180.0), arg(3, 0.5), arg(4, 1.0));
    let mut city = scenarios::demo_city_scaled(Params::default(), 2026, warm_up + seconds, scale);
    while city.sim.time < warm_up {
        city.step();
    }
    let bridge = ViewBridge::new(&city.sim);
    let every = (interval / city.sim.dt()).round().max(1.0) as u64;
    let mut w = RecordingWriter::new(BufWriter::new(io::stdout().lock()), bridge.network())?;
    let (mut frames, mut faults, mut k) = (0u64, 0u64, 0u64);
    while city.sim.time < warm_up + seconds {
        if k.is_multiple_of(every) {
            let mut f = bridge.frame(&city.sim);
            {
                // Elevation from the snapshot (until view.rs maps AgentSnapshot.z).
                for (av, a) in f.agents.iter_mut().zip(traffic_sim::snapshot::frame_snapshot(&city.sim).agents) {
                    if a.z.is_some() {
                        av.z = a.z;
                    }
                }
            }
            let ov = find_overlaps(&f);
            for &(a, b) in &ov {
                let ag = |id: u64| f.agents.iter().find(|x| x.id == id).unwrap();
                let (p, q) = (ag(a), ag(b));
                eprintln!(
                    "overlap t {:.2}: {} {:?} ({:.1}, {:.1}) h {:.2} v {:.1} | {} {:?} ({:.1}, {:.1}) h {:.2} v {:.1}",
                    city.sim.time, a, p.kind, p.x, p.y, p.heading, p.speed, b, q.kind, q.x, q.y, q.heading, q.speed
                );
            }
            faults += ov.len() as u64;
            w.write_frame(&f)?;
            frames += 1;
        }
        city.step();
        k += 1;
    }
    w.finish()?;
    eprintln!("demand scale {scale}: frames {frames}, footprint overlaps {faults}, vehicles at end {}", city.sim.active_vehicles());
    eprintln!("{:?}", city.sim.stats);
    Ok(())
}
