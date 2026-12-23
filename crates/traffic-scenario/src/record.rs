//! Run a loaded scenario and write a viewer recording (JSON Lines,
//! `traffic-view-api` schema), in steps, so that a caller (the command line,
//! a browser worker) can report progress.

use std::io::{self, Write};

use traffic_sim::view::ViewBridge;
use traffic_view_api::{find_overlaps, RecordingWriter};

use crate::junctions::{JunctionMeter, JunctionReport};
use crate::load::Loaded;

/// Totals after a run.
#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct RunSummary {
    /// Simulated time at the end (s).
    pub time: f64,
    pub frames: u64,
    /// Footprint overlaps found in recorded frames (`find_overlaps`); should be 0.
    pub overlap_faults: u64,
    pub vehicles_spawned: u64,
    pub vehicles_arrived: u64,
    pub vehicles_active: usize,
    /// Mean travel time of arrived vehicles (s).
    pub mean_travel_time: f64,
    pub pedestrians_spawned: u64,
    pub pedestrians_arrived: u64,
    pub pedestrians_active: usize,
    pub boardings: u64,
    pub unroutable: u64,
    pub teleported: u64,
    /// Steps x conflict areas with two vehicles inside at once (should be 0).
    pub conflict_overlaps: u64,
    /// Steps x crossing conflict areas with a vehicle and a pedestrian inside at once (should be 0).
    pub ped_conflicts: u64,
    /// Delay and queues at each junction in the recording time.
    pub junctions: Vec<JunctionReport>,
}

/// Steps a [`Loaded`] scenario through warm-up and recording.
pub struct Recorder<W: Write> {
    pub run: Loaded,
    bridge: Option<ViewBridge>,
    writer: Option<RecordingWriter<W>>,
    out: Option<W>,
    every: u64,
    k: u64,
    frames: u64,
    faults: u64,
    meter: Option<JunctionMeter>,
}

impl<W: Write> Recorder<W> {
    pub fn new(run: Loaded, out: W) -> Self {
        let every = (run.frame_interval / run.sim.dt()).round().max(1.0) as u64;
        Recorder {
            run,
            bridge: None,
            writer: None,
            out: Some(out),
            every,
            k: 0,
            frames: 0,
            faults: 0,
            meter: None,
        }
    }

    /// True when the run has reached its end time.
    pub fn done(&self) -> bool {
        self.run.sim.time >= self.run.end_time() - 1e-9
    }

    /// Simulate up to `seconds` more (stops at the end time). Returns the
    /// simulated time.
    pub fn advance(&mut self, seconds: f64) -> io::Result<f64> {
        let until = (self.run.sim.time + seconds).min(self.run.end_time());
        while self.run.sim.time < until - 1e-9 {
            if self.run.sim.time >= self.run.warm_up - 1e-9 {
                if self.writer.is_none() {
                    let bridge = ViewBridge::new(&self.run.sim);
                    let out = self.out.take().expect("output taken once");
                    self.writer = Some(RecordingWriter::new(out, bridge.network())?);
                    self.bridge = Some(bridge);
                    let run = &self.run;
                    self.meter = Some(JunctionMeter::new(&run.sim, &run.links, None));
                }
                if self.k.is_multiple_of(self.every) {
                    let f = self.bridge.as_ref().unwrap().frame(&self.run.sim);
                    self.faults += find_overlaps(&f).len() as u64;
                    self.writer.as_mut().unwrap().write_frame(&f)?;
                    self.frames += 1;
                }
                self.k += 1;
            }
            self.run.step();
            if let Some(m) = &mut self.meter {
                m.step(&self.run.sim);
            }
        }
        Ok(self.run.sim.time)
    }

    /// Write the last frame and return the output and the totals.
    pub fn finish(mut self) -> io::Result<(W, RunSummary)> {
        if self.writer.is_none() {
            // Zero-length recording window: still write the network and one frame.
            let bridge = ViewBridge::new(&self.run.sim);
            self.writer = Some(RecordingWriter::new(
                self.out.take().unwrap(),
                bridge.network(),
            )?);
            self.bridge = Some(bridge);
        }
        let f = self.bridge.as_ref().unwrap().frame(&self.run.sim);
        self.faults += find_overlaps(&f).len() as u64;
        let mut w = self.writer.take().unwrap();
        w.write_frame(&f)?;
        self.frames += 1;
        let out = w.finish()?;
        let st = &self.run.sim.stats;
        let summary = RunSummary {
            time: self.run.sim.time,
            frames: self.frames,
            overlap_faults: self.faults,
            vehicles_spawned: st.spawned,
            vehicles_arrived: st.arrived,
            vehicles_active: self.run.sim.active_vehicles(),
            mean_travel_time: if st.arrived > 0 {
                st.total_travel_time / st.arrived as f64
            } else {
                0.0
            },
            pedestrians_spawned: st.ped_spawned,
            pedestrians_arrived: st.ped_arrived,
            pedestrians_active: self.run.sim.active_peds(),
            boardings: st.boardings,
            unroutable: st.unroutable,
            teleported: st.teleported,
            conflict_overlaps: st.conflict_overlaps,
            ped_conflicts: st.ped_conflicts,
            junctions: self
                .meter
                .map(|m| m.report(&self.run.sim))
                .unwrap_or_default(),
        };
        Ok((out, summary))
    }
}
