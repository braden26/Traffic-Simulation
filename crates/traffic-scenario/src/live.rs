//! A live run of a scenario: it has no end, the caller takes a frame when it
//! needs one, and the demand can change while the traffic moves. The editor
//! uses it for **Live** (`crates/traffic-wasm`, `tw_live_*`).

use traffic_sim::vehicle::VehicleClass;
use traffic_sim::view::ViewBridge;
use traffic_sim::Params;
use traffic_view_api::{round_frame, FrameView, NetworkView};

use crate::format::Scenario;
use crate::junctions::{JunctionMeter, JunctionReport};
use crate::load::{load, Loaded, Problem};

/// Flows without an end time send traffic for this long after the warm-up (s).
/// It is the longest duration that the loader takes.
pub const LIVE_DEMAND: f64 = 24.0 * 3600.0;

/// The junction table of a live run covers the last so many seconds, so that
/// it follows a change of the demand.
pub const JUNCTION_WINDOW: f64 = 600.0;

/// Delay and queues at the junctions.
#[derive(Clone, Debug, serde::Serialize)]
pub struct JunctionTable {
    /// Seconds that the measures cover.
    pub time: f64,
    pub junctions: Vec<JunctionReport>,
}

/// State of the traffic now, and totals since the start.
#[derive(Clone, Debug, serde::Serialize)]
pub struct LiveStats {
    /// Simulated time (s).
    pub t: f64,
    pub demand_scale: f64,
    /// Motor vehicles, bicycles and scooters on the streets now.
    pub vehicles: usize,
    pub pedestrians: usize,
    /// Mean speed of the vehicles that are not bicycles, scooters or transit
    /// (m/s), 0 when there are none.
    pub car_mean_speed: f64,
    /// Share of these vehicles that are slower than 1 m/s.
    pub cars_stopped_share: f64,
    pub vehicles_spawned: u64,
    pub vehicles_arrived: u64,
    pub pedestrians_arrived: u64,
    pub boardings: u64,
    /// Mean travel time of the vehicles that arrived (s).
    pub mean_travel_time: f64,
    /// Fault counters (must stay 0).
    pub faults: u64,
}

/// A running scenario without an end.
pub struct Live {
    pub run: Loaded,
    bridge: ViewBridge,
    /// Starts after the warm-up.
    meter: Option<JunctionMeter>,
}

impl Live {
    /// Load the scenario and simulate its warm-up in steps with [`Live::advance`]
    /// (see [`Live::warm_up`]). The recording time of the scenario does not count.
    pub fn new(s: &Scenario, params: Params) -> Result<Self, Vec<Problem>> {
        // Check it as it is: the problems must be the same as in the editor.
        let warnings = load(s, params.clone())?.warnings;
        let mut long = s.clone();
        long.duration = LIVE_DEMAND;
        let mut run = load(&long, params)?;
        run.warnings = warnings;
        let bridge = ViewBridge::new(&run.sim);
        Ok(Live {
            run,
            bridge,
            meter: None,
        })
    }

    /// Time to simulate before the first frame is of interest (s).
    pub fn warm_up(&self) -> f64 {
        self.run.warm_up
    }

    pub fn network(&self) -> &NetworkView {
        self.bridge.network()
    }

    /// Factor on every vehicle and pedestrian flow (1 = as in the scenario).
    /// Returns false (and changes nothing) for a bad value.
    pub fn set_demand(&mut self, scale: f64) -> bool {
        let ok = scale.is_finite() && (0.0..=10.0).contains(&scale);
        if ok {
            self.run.sim.set_demand_scale(scale);
        }
        ok
    }

    /// Simulate `seconds` more (whole steps). Returns the simulated time.
    pub fn advance(&mut self, seconds: f64) -> f64 {
        let until = self.run.sim.time + seconds.max(0.0);
        while self.run.sim.time < until - 1e-9 {
            if self.meter.is_none() && self.run.sim.time >= self.run.warm_up - 1e-9 {
                self.meter = Some(JunctionMeter::new(
                    &self.run.sim,
                    &self.run.links,
                    Some(JUNCTION_WINDOW),
                ));
            }
            self.run.step();
            if let Some(m) = &mut self.meter {
                m.step(&self.run.sim);
            }
        }
        self.run.sim.time
    }

    /// The traffic now, rounded as in recordings.
    pub fn frame(&self) -> FrameView {
        let mut f = self.bridge.frame(&self.run.sim);
        round_frame(&mut f);
        f
    }

    /// Delay and queues at each junction in the last [`JUNCTION_WINDOW`].
    pub fn junctions(&self) -> JunctionTable {
        let m = self.meter.as_ref();
        JunctionTable {
            time: m.map_or(0.0, |m| m.time_measured()),
            junctions: m.map(|m| m.report(&self.run.sim)).unwrap_or_default(),
        }
    }

    pub fn stats(&self) -> LiveStats {
        let sim = &self.run.sim;
        let (mut n, mut sum, mut stopped) = (0usize, 0.0, 0usize);
        for v in sim.vehicles.iter().filter(|v| v.alive) {
            if matches!(v.class, VehicleClass::Car | VehicleClass::Truck) {
                n += 1;
                sum += v.v;
                stopped += (v.v < 1.0) as usize;
            }
        }
        let per = |x: f64, n: f64| if n > 0.0 { x / n } else { 0.0 };
        let st = &sim.stats;
        LiveStats {
            t: sim.time,
            demand_scale: sim.demand_scale(),
            vehicles: sim.active_vehicles(),
            pedestrians: sim.active_peds(),
            car_mean_speed: per(sum, n as f64),
            cars_stopped_share: per(stopped as f64, n as f64),
            vehicles_spawned: st.spawned,
            vehicles_arrived: st.arrived,
            pedestrians_arrived: st.ped_arrived,
            boardings: st.boardings,
            mean_travel_time: per(st.total_travel_time, st.arrived as f64),
            faults: st.overlaps + st.conflict_overlaps + st.ped_conflicts,
        }
    }
}
