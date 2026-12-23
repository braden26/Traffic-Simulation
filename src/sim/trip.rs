//! Trip of one road user, for a follow camera: where it goes, the path that
//! is left, and how its trip goes so far.
use super::{Simulation, PED_ID_BASE};
use crate::geom::Vec2;
use crate::pedestrian::PedState;
use crate::vehicle::{Vehicle, VehicleClass};
use serde::Serialize;

/// See `Simulation::trip`.
#[derive(Clone, Debug, Serialize)]
pub struct TripInfo {
    /// "car", "ambulance", "truck", "bus", "tram", "bicycle", "e_scooter", "pedestrian".
    pub kind: &'static str,
    /// Bus or tram line name.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub line: Option<String>,
    /// Passengers on board (bus, tram).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub load: Option<u32>,
    /// Speed now and the desired speed on the current lane (m/s).
    pub speed: f64,
    pub desired_speed: f64,
    /// Time since the trip started (s).
    pub trip_time: f64,
    /// Time waited (s): at the junction now (vehicle) or at the kerb now
    /// (pedestrian).
    pub waiting: f64,
    /// Length of the path that is left (m), and the path from the road
    /// user to its destination (plan points, m). A vehicle's path follows
    /// the middle lane of each street to come.
    pub remaining: f64,
    pub path: Vec<[f64; 2]>,
    /// Running in the fast (meso) model now.
    pub fast_model: bool,
    /// What it does now, in a few words.
    pub doing: &'static str,
}

fn kind(c: VehicleClass) -> &'static str {
    match c {
        VehicleClass::Car => "car",
        VehicleClass::Truck => "truck",
        VehicleClass::Bus => "bus",
        VehicleClass::Tram => "tram",
        VehicleClass::Bicycle => "bicycle",
        VehicleClass::EScooter => "e_scooter",
    }
}

impl Simulation {
    /// Trip of the road user with snapshot id `id` (see `pick_up`), or None
    /// if it is not on the road now (arrived, picked up, or a train).
    pub fn trip(&self, id: u64) -> Option<TripInfo> {
        if id >= PED_ID_BASE {
            let key = id - PED_ID_BASE;
            let p = self.peds.iter().find(|p| p.alive && p.key == key)?;
            let mut pts = vec![p.pos];
            for k in p.edge_idx..p.path.len() {
                let e = &self.net.walk_edges[p.path[k]];
                let g = e.geom.points();
                if p.path_from[k] == e.a {
                    pts.extend_from_slice(&g[1..]);
                } else {
                    pts.extend(g.iter().rev().skip(1));
                }
            }
            let (waiting, doing) = match p.state {
                PedState::Waiting { since, .. } => (self.time - since, "waits to cross"),
                PedState::Crossing { .. } => (0.0, "crosses the street"),
                PedState::Walking => (0.0, if p.dest_stop.is_some() { "walks to a stop" } else { "walks" }),
            };
            return Some(TripInfo {
                kind: "pedestrian",
                line: None,
                load: None,
                speed: p.vel.length(),
                desired_speed: p.v_pref,
                trip_time: self.time - p.depart_time,
                waiting,
                remaining: path_length(&pts),
                path: pts.iter().map(|q| [q.x, q.y]).collect(),
                fast_model: false,
                doing,
            });
        }
        if let Some(v) = self.vehicles.iter().find(|v| v.alive && v.agent_key == id) {
            let lane = &self.net.lanes[v.lane];
            let mut pts: Vec<Vec2> = vec![self.net.lane_pose(v.lane, v.s, 0.0).0];
            let g = lane.geom.points();
            // The rest of the current lane: its points past s.
            let mut along = 0.0;
            for w in g.windows(2) {
                along += w[0].distance(w[1]);
                if along > v.s {
                    pts.push(w[1]);
                }
            }
            // On a link lane and on a connector alike, the streets to come
            // start at route index + 1 (the index moves on at a link entry).
            self.street_points(v, v.route_idx + 1, &mut pts);
            let doing = if v.disabled {
                "broken down"
            } else if v.delivering() {
                "delivers (double-parked)"
            } else if v.transit.as_ref().is_some_and(|t| t.dwell.is_some()) {
                "at a stop"
            } else if v.v < 0.5 && v.wait_time > 0.0 {
                "waits at the junction"
            } else if v.v < 0.5 {
                "stands in a queue"
            } else if lane.is_connector() {
                "crosses the junction"
            } else {
                "drives"
            };
            return Some(self.vehicle_trip(v, pts, false, doing, self.net.lanes[v.lane].speed_limit));
        }
        for (link, ml) in self.meso.links.iter().enumerate() {
            if let Some(m) = ml.queue.iter().find(|m| m.veh.agent_key == id) {
                let lane = self.net.links[link].lanes[self.net.links[link].lanes.len() / 2];
                let frac = ((self.time - m.entered) / (m.ready - m.entered).max(1e-9)).clamp(0.0, 1.0);
                let l = &self.net.lanes[lane];
                let mut pts = vec![l.geom.point_at(frac * l.length), l.geom.last()];
                self.street_points(&m.veh, m.veh.route_idx + 1, &mut pts);
                let doing = if self.time < m.ready { "drives (fast model)" } else { "queues (fast model)" };
                return Some(self.vehicle_trip(&m.veh, pts, true, doing, self.net.links[link].speed_limit));
            }
        }
        None
    }

    /// Append the middle lane of each street of the route from index `from`.
    fn street_points(&self, v: &Vehicle, from: usize, pts: &mut Vec<Vec2>) {
        for &link in v.route.iter().skip(from) {
            let lanes = &self.net.links[link].lanes;
            pts.extend_from_slice(self.net.lanes[lanes[lanes.len() / 2]].geom.points());
        }
    }

    fn vehicle_trip(&self, v: &Vehicle, pts: Vec<Vec2>, fast_model: bool, doing: &'static str, limit: f64) -> TripInfo {
        let t = v.transit.as_ref();
        TripInfo {
            kind: if v.emergency { "ambulance" } else { kind(v.class) },
            line: t.map(|t| self.lines[t.line].name.clone()),
            load: t.map(|t| t.load),
            speed: v.v,
            desired_speed: v.driver.desired_speed(limit),
            trip_time: self.time - v.depart_time,
            waiting: v.wait_time,
            remaining: path_length(&pts),
            path: pts.iter().map(|q| [(q.x * 10.0).round() / 10.0, (q.y * 10.0).round() / 10.0]).collect(),
            fast_model,
            doing,
        }
    }
}

fn path_length(pts: &[Vec2]) -> f64 {
    pts.windows(2).map(|w| w[0].distance(w[1])).sum()
}
