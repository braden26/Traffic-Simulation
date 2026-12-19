//! Runs a 3 x 3 signalised grid (cars, bicycles, pedestrians) and writes a
//! recording for the debug viewer (`viewer/index.html`).
//!
//! cargo run --release --example record -- [seconds] [frame_interval_s] > grid.jsonl
//! (For all modes, see `examples/demo.rs`.)

use std::io::{self, BufWriter};
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::RecordingWriter;

fn main() -> io::Result<()> {
    let args: Vec<String> = std::env::args().collect();
    let seconds: f64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(600.0);
    let interval: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0.5);
    let p = Params::default();
    let mut g =
        scenarios::grid(3, 3, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::Actuated { passage_time: 3.0 }, p, 7);
    let entries = g.entries.clone();
    let exits = g.exits.clone();
    for (i, &e) in entries.iter().enumerate() {
        g.sim.add_flow(VehicleClass::Car, e, exits[(i + 5) % exits.len()], 120.0, 0.0, seconds);
        g.sim.add_flow(VehicleClass::Bicycle, e, exits[(i + 7) % exits.len()], 20.0, 0.0, seconds);
    }
    let wn = g.walk_nodes.clone();
    for i in 0..wn.len().min(8) {
        g.sim.add_ped_flow(wn[i], wn[(i + wn.len() / 2) % wn.len()], 60.0, 0.0, seconds);
    }
    let bridge = ViewBridge::new(&g.sim);
    let every = (interval / g.sim.dt()).round().max(1.0) as u64;
    let out = BufWriter::new(io::stdout().lock());
    let mut w = RecordingWriter::new(out, bridge.network())?;
    let mut k = 0u64;
    while g.sim.time < seconds {
        if k.is_multiple_of(every) {
            w.write_frame(&bridge.frame(&g.sim))?;
        }
        g.sim.step();
        k += 1;
    }
    w.finish()?;
    Ok(())
}
