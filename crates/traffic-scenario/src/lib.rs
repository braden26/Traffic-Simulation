//! # traffic-scenario
//!
//! A JSON file format for traffic scenarios, and a loader that turns a file
//! into a running [`traffic_sim::Simulation`]. The scenario editor
//! (`editor/`) writes these files; the `scenario` command checks and records
//! them; `crates/traffic-wasm` runs them in the browser.
//!
//! ```no_run
//! let text = std::fs::read_to_string("my.scenario.json").unwrap();
//! let scenario = traffic_scenario::parse(&text).unwrap();
//! let mut run = traffic_scenario::load(&scenario, traffic_sim::Params::default()).unwrap();
//! while run.sim.time < run.end_time() {
//!     run.step();
//! }
//! ```

mod crossings;
pub mod format;
mod junctions;
mod live;
mod load;
mod record;

pub use format::{Scenario, FORMAT_NAME, FORMAT_VERSION};
pub use junctions::{
    level_of_service, ApproachReport, JunctionMeter, JunctionReport, Measures, FREE_SPEED,
    QUEUE_SPEED,
};
pub use live::{JunctionTable, Live, LiveStats, JUNCTION_WINDOW, LIVE_DEMAND};
pub use load::{
    check, load, parse, Loaded, Problem, Severity, MAX_COORD, MAX_EXACT_SEED, MAX_FRAMES,
    MAX_RAIL_TURN_DEG, PED_SNAP, TRACK_SPACING,
};
pub use record::{Recorder, RunSummary};
