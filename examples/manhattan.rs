//! Records the Midtown Manhattan scenario (`manhattan::midtown_scaled`).
//!
//! cargo run --release --example manhattan -- [seconds] [warm_up_s] [frame_interval_s] [demand_scale] > midtown.jsonl
//!
//! Statistics, timing and an overlap check (`find_overlaps` on every
//! recorded frame) go to stderr.

use std::io::{self, BufWriter};
use std::time::Instant;
use traffic_sim::manhattan;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::{find_overlaps, RecordingWriter};

fn main() -> io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let arg = |i: usize, d: f64| args.get(i).and_then(|s| s.parse().ok()).unwrap_or(d);
    let (seconds, warm_up, interval, scale) = (arg(1, 240.0), arg(2, 300.0), arg(3, 1.0), arg(4, 1.0));
    let t0 = Instant::now();
    let mut city = manhattan::midtown_scaled(Params::default(), 2026, warm_up + seconds, scale);
    eprintln!(
        "built in {:.2} s: {} nodes, {} links, {} lanes, {} crossings",
        t0.elapsed().as_secs_f64(),
        city.sim.net.nodes.len(),
        city.sim.net.links.len(),
        city.sim.net.lanes.len(),
        city.sim.net.crossings.len()
    );
    let t1 = Instant::now();
    let mut last = 0.0;
    while city.sim.time < warm_up {
        city.step();
        if city.sim.time - last >= 60.0 {
            last = city.sim.time;
            eprintln!(
                "t {:5.0} s  wall {:6.1} s  vehicles {:5}  peds {:5}",
                city.sim.time,
                t1.elapsed().as_secs_f64(),
                city.sim.active_vehicles(),
                city.sim.active_peds()
            );
        }
    }
    let bridge = ViewBridge::new(&city.sim);
    let every = (interval / city.sim.dt()).round().max(1.0) as u64;
    let mut w = RecordingWriter::new(BufWriter::new(io::stdout().lock()), bridge.network())?;
    let (mut frames, mut faults, mut k) = (0u64, 0u64, 0u64);
    let t2 = Instant::now();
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
    eprintln!(
        "demand scale {scale}: frames {frames}, footprint overlaps {faults}, vehicles at end {}, peds {}, record wall {:.1} s",
        city.sim.active_vehicles(),
        city.sim.active_peds(),
        t2.elapsed().as_secs_f64()
    );
    eprintln!("{:?}", city.sim.stats);
    Ok(())
}
