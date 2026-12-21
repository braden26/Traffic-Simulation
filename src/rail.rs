//! Segregated rail (metro, light rail on own right-of-way): block signalling,
//! not car-following (baseline Section 7.3, pass 2 Section 5).
//!
//! A line is a closed loop of track (outbound + return), so a train that
//! reaches the end of the outbound track continues on the return track after
//! the terminus dwell. Each train has a movement authority:
//! * fixed block: up to the start of the first block ahead that another train
//!   occupies;
//! * moving block (CBTC): up to the rear of the train ahead minus a safety
//!   distance.
//!
//! Speed supervision follows a braking curve that includes the reaction time:
//! v_allow solves v t_r + v^2 / (2 b) = d (pass 2 Section 5: separation =
//! v t_reaction + v^2 / (2 b_service) + safety distance). Station stops use
//! the curve without reaction time (precise stopping).

use crate::car_following::ballistic;
use crate::params::Params;
use crate::rng::{stream, SplitMix64};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum Signalling {
    FixedBlock { block_length: f64 },
    MovingBlock,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Station {
    pub name: String,
    /// Stop position of the train front along the loop (m).
    pub pos: f64,
    pub waiting: u32,
    /// Passenger arrivals per second.
    pub arrival_rate: f64,
    /// Share of the load that alights here.
    pub alight_share: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RailLine {
    pub name: String,
    /// Loop length (outbound + return) (m).
    pub length: f64,
    pub signalling: Signalling,
    pub speed_limit: f64,
    pub stations: Vec<Station>,
    /// World polyline of the loop for drawing (optional).
    pub shape: Vec<crate::geom::Vec2>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum TrainState {
    Running,
    Dwelling { station: usize, remaining: f64 },
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Train {
    pub id: usize,
    pub line: usize,
    /// Front position along the loop (m), in [0, length).
    pub pos: f64,
    pub v: f64,
    pub a: f64,
    pub length: f64,
    pub capacity: u32,
    pub load: u32,
    /// Door streams over the whole train (doors x streams per door).
    pub door_streams: u32,
    pub state: TrainState,
    pub next_station: usize,
    /// Count of authority clamps (should stay 0).
    pub clamps: u64,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct RailSystem {
    pub lines: Vec<RailLine>,
    pub trains: Vec<Train>,
    /// Track elevation (m) at each point of a line's `shape`, by line
    /// (empty: not given; drawn as a subway). See `set_line_elevation`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub elevations: Vec<Vec<f64>>,
}

/// Speed from which a vehicle can stop within `d` with deceleration `b`
/// after reaction time `t_r`: solves v t_r + v^2 / (2 b) = d.
pub fn braking_curve_speed(d: f64, b: f64, t_r: f64) -> f64 {
    if d <= 0.0 {
        return 0.0;
    }
    -b * t_r + (b * b * t_r * t_r + 2.0 * b * d).sqrt()
}

impl RailSystem {
    pub fn add_line(&mut self, mut line: RailLine) -> usize {
        line.stations.sort_by(|a, b| a.pos.partial_cmp(&b.pos).unwrap());
        self.lines.push(line);
        self.lines.len() - 1
    }

    /// Track elevation (m) at each point of the `shape` of `line`: below 0
    /// in a tunnel, above 0 on a viaduct. Train dynamics do not use it yet
    /// (rail grades are small, doc 09 Section 4.1); drawing and level
    /// checks do.
    pub fn set_line_elevation(&mut self, line: usize, z: Vec<f64>) -> Result<(), String> {
        let n = self.lines.get(line).ok_or_else(|| format!("no rail line {line}"))?.shape.len();
        if z.len() != n || z.iter().any(|v| !v.is_finite()) {
            return Err(format!("rail line {line}: {} elevations for {n} shape points (all finite)", z.len()));
        }
        if self.elevations.len() <= line {
            self.elevations.resize(line + 1, Vec::new());
        }
        self.elevations[line] = z;
        Ok(())
    }

    /// Track elevation of `line` at arc length `s` along its drawn shape
    /// (None if the line has no elevation).
    pub fn line_z_at(&self, line: usize, s: f64) -> Option<f64> {
        let z = self.elevations.get(line).filter(|z| !z.is_empty())?;
        let pts = &self.lines[line].shape;
        let mut acc = 0.0;
        for i in 1..pts.len() {
            let d = pts[i].distance(pts[i - 1]);
            if s <= acc + d && d > 0.0 {
                let t = ((s - acc) / d).clamp(0.0, 1.0);
                return Some(z[i - 1] + (z[i] - z[i - 1]) * t);
            }
            acc += d;
        }
        z.last().copied()
    }

    pub fn add_train(&mut self, line: usize, pos: f64, length: f64, capacity: u32, door_streams: u32) -> usize {
        let l = &self.lines[line];
        let pos = pos.rem_euclid(l.length);
        // Next station ahead of the front.
        let next_station = l.stations.iter().position(|s| s.pos > pos + 0.5).unwrap_or(0);
        let id = self.trains.len();
        self.trains.push(Train {
            id,
            line,
            pos,
            v: 0.0,
            a: 0.0,
            length,
            capacity,
            load: 0,
            door_streams,
            state: TrainState::Running,
            next_station,
            clamps: 0,
        });
        id
    }

    /// Forward distance from a to b along the loop.
    fn ahead(len: f64, a: f64, b: f64) -> f64 {
        (b - a).rem_euclid(len)
    }

    /// Distance from the front of train `i` to the end of its movement authority.
    pub fn authority(&self, i: usize, p: &Params) -> f64 {
        let t = &self.trains[i];
        let line = &self.lines[t.line];
        let len = line.length;
        // Nearest train ahead (by rear position).
        let mut best = f64::INFINITY;
        let mut leader_rear = None;
        for (j, o) in self.trains.iter().enumerate() {
            if j == i || o.line != t.line {
                continue;
            }
            let rear = (o.pos - o.length).rem_euclid(len);
            let d = Self::ahead(len, t.pos, rear);
            if d < best {
                best = d;
                leader_rear = Some(rear);
            }
        }
        let Some(rear) = leader_rear else { return f64::INFINITY };
        match line.signalling {
            Signalling::MovingBlock => best - p.rail.moving_block_margin,
            Signalling::FixedBlock { block_length } => {
                // The block that contains the leader's rear may not be entered.
                let blk_start = (rear / block_length).floor() * block_length;
                let d = Self::ahead(len, t.pos, blk_start);
                // If my front is already in that block (should not happen), stop now.
                if d > best {
                    0.0
                } else {
                    d - 1.0
                }
            }
        }
    }

    pub fn step(&mut self, dt: f64, _time: f64, p: &Params, seed: u64) {
        let rp = &p.rail;
        // Passenger arrivals.
        let tick = (_time / dt).round() as u64;
        for (li, line) in self.lines.iter_mut().enumerate() {
            for (si, st) in line.stations.iter_mut().enumerate() {
                if st.arrival_rate > 0.0 {
                    let mut rng = SplitMix64::keyed(&[seed, stream::TRANSIT, 9_000_000 + li as u64, si as u64, tick]);
                    st.waiting += rng.poisson(st.arrival_rate * dt);
                }
            }
        }
        // Authorities from the state at the start of the step.
        let auth: Vec<f64> = (0..self.trains.len()).map(|i| self.authority(i, p)).collect();
        for i in 0..self.trains.len() {
            let line_idx = self.trains[i].line;
            let len = self.lines[line_idx].length;
            let vmax = self.lines[line_idx].speed_limit;
            let t = &mut self.trains[i];
            match t.state {
                TrainState::Dwelling { station, remaining } => {
                    let r = remaining - dt;
                    if r <= 0.0 {
                        t.state = TrainState::Running;
                        let ns = self.lines[line_idx].stations.len();
                        t.next_station = (station + 1) % ns.max(1);
                    } else {
                        t.state = TrainState::Dwelling { station, remaining: r };
                    }
                    t.v = 0.0;
                    t.a = 0.0;
                    continue;
                }
                TrainState::Running => {}
            }
            let stations = &self.lines[line_idx].stations;
            let d_station = if stations.is_empty() {
                f64::INFINITY
            } else {
                let d = Self::ahead(len, t.pos, stations[t.next_station].pos);
                // A one-station loop: after the dwell the next station is the
                // same one, a full loop ahead (not 0, which would hold the
                // train there for ever).
                if stations.len() == 1 && d < 1e-6 {
                    len
                } else {
                    d
                }
            };
            let d_auth = auth[i].max(0.0);
            let v_auth = braking_curve_speed(d_auth, rp.service_brake, rp.reaction_time);
            let v_st = braking_curve_speed(d_station, rp.service_brake, 0.0);
            let v_target = v_auth.min(v_st).min(vmax);
            let emergency = 1.5 * rp.service_brake;
            let a = ((v_target - t.v) / dt).clamp(-emergency, rp.accel);
            let st = ballistic(t.v, a, dt);
            let mut ds = st.ds;
            let limit = d_auth.min(d_station);
            if ds > limit {
                ds = limit.max(0.0);
                t.v = 0.0;
                if d_auth < d_station {
                    t.clamps += 1;
                }
            } else {
                t.v = st.v;
            }
            t.a = a;
            t.pos = (t.pos + ds).rem_euclid(len);
            // Station arrival.
            let d_after = d_station - ds;
            if d_after < 0.5 && t.v < 0.1 && !stations.is_empty() {
                let si = t.next_station;
                let line = &mut self.lines[line_idx];
                let stn = &mut line.stations[si];
                let alight = ((t.load as f64) * stn.alight_share).round() as u32;
                t.load -= alight.min(t.load);
                let board = stn.waiting.min(t.capacity - t.load);
                stn.waiting -= board;
                t.load += board;
                let streams = t.door_streams.max(1) as f64;
                let dwell = rp.door_open_close + (alight + board) as f64 / streams * rp.door_flow;
                t.state = TrainState::Dwelling { station: si, remaining: dwell };
                t.v = 0.0;
            }
        }
    }

    /// Theoretical minimum headway (s) at cruise speed v for this line's
    /// signalling, plus dwell and operating margin (TCQSM structure,
    /// pass 2 Section 5).
    pub fn min_headway(&self, line: usize, train_length: f64, v: f64, dwell: f64, p: &Params) -> f64 {
        let rp = &p.rail;
        let sep = match self.lines[line].signalling {
            Signalling::MovingBlock => v * rp.reaction_time + v * v / (2.0 * rp.service_brake) + rp.moving_block_margin + train_length,
            Signalling::FixedBlock { block_length } => {
                v * rp.reaction_time + v * v / (2.0 * rp.service_brake) + block_length + train_length
            }
        };
        sep / v.max(0.1) + dwell + rp.operating_margin
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn line(sig: Signalling) -> RailLine {
        let stations = (0..6)
            .map(|k| Station { name: format!("S{k}"), pos: k as f64 * 2000.0 + 500.0, waiting: 0, arrival_rate: 0.05, alight_share: 0.2 })
            .collect();
        RailLine { name: "M1".into(), length: 12_000.0, signalling: sig, speed_limit: 80.0 / 3.6, stations, shape: vec![] }
    }

    #[test]
    fn braking_curve_inverse() {
        let v = braking_curve_speed(200.0, 1.1, 3.5);
        assert!((v * 3.5 + v * v / 2.2 - 200.0).abs() < 1e-9);
        assert_eq!(braking_curve_speed(-1.0, 1.1, 3.5), 0.0);
    }

    fn run(sig: Signalling) -> RailSystem {
        let p = Params::default();
        let mut rs = RailSystem::default();
        let l = rs.add_line(line(sig));
        for k in 0..8 {
            rs.add_train(l, k as f64 * 1500.0, 120.0, 900, 24);
        }
        let dt = 0.25;
        let mut t = 0.0;
        for _ in 0..(3600.0 / dt) as usize {
            rs.step(dt, t, &p, 1);
            t += dt;
            // Check separation.
            for i in 0..rs.trains.len() {
                for j in 0..rs.trains.len() {
                    if i == j {
                        continue;
                    }
                    let a = &rs.trains[i];
                    let b = &rs.trains[j];
                    let gap = RailSystem::ahead(12_000.0, a.pos, (b.pos - b.length).rem_euclid(12_000.0));
                    // gap from my front to the rear of b, if b is the one just ahead
                    let d_front = RailSystem::ahead(12_000.0, a.pos, b.pos);
                    if d_front < 6000.0 {
                        assert!(gap < 12_000.0 - 1.0 && d_front > b.length - 1e-6, "trains overlap");
                    }
                }
            }
        }
        rs
    }

    #[test]
    fn moving_block_keeps_margin_and_trains_move() {
        let rs = run(Signalling::MovingBlock);
        for t in &rs.trains {
            assert_eq!(t.clamps, 0);
        }
        // Everyone moved and carried passengers.
        assert!(rs.trains.iter().all(|t| t.load > 0 || matches!(t.state, TrainState::Dwelling { .. })));
    }

    #[test]
    fn fixed_block_one_train_per_block() {
        let p = Params::default();
        let mut rs = RailSystem::default();
        let l = rs.add_line(line(Signalling::FixedBlock { block_length: 400.0 }));
        for k in 0..8 {
            rs.add_train(l, k as f64 * 1500.0, 120.0, 900, 24);
        }
        let mut t = 0.0;
        for _ in 0..14_400 {
            rs.step(0.25, t, &p, 3);
            t += 0.25;
            // No block may contain parts of two trains.
            let mut owner = vec![usize::MAX; 30];
            for tr in &rs.trains {
                let rear = (tr.pos - tr.length).rem_euclid(12_000.0);
                let b0 = (rear / 400.0).floor() as usize;
                let b1 = (tr.pos / 400.0).floor() as usize;
                let mut b = b0;
                loop {
                    assert!(owner[b] == usize::MAX || owner[b] == tr.id, "block {b} shared at t={t}");
                    owner[b] = tr.id;
                    if b == b1 {
                        break;
                    }
                    b = (b + 1) % 30;
                }
            }
        }
    }

    #[test]
    fn headway_formula_order_of_magnitude() {
        let p = Params::default();
        let mut rs = RailSystem::default();
        let l = rs.add_line(line(Signalling::MovingBlock));
        // 45 km/h through the critical station, 30 s dwell, 120 m train.
        let h = rs.min_headway(l, 120.0, 45.0 / 3.6, 30.0, &p);
        // Expected: (43.75 + 71.0 + 50 + 120) / 12.5 = 22.8 s + 30 + 20 = 72.8 s.
        assert!((h - 72.8).abs() < 0.2, "{h}");
    }

    #[test]
    fn one_station_loop_keeps_running() {
        let p = Params::default();
        let mut rs = RailSystem::default();
        let mut one = line(Signalling::MovingBlock);
        one.stations.truncate(1);
        let l = rs.add_line(one);
        rs.add_train(l, 0.0, 120.0, 900, 24);
        let mut dwells = 0;
        let mut was_dwelling = false;
        let mut t = 0.0;
        for _ in 0..(3600.0 / 0.25) as usize {
            rs.step(0.25, t, &p, 1);
            t += 0.25;
            let d = matches!(rs.trains[0].state, TrainState::Dwelling { .. });
            if d && !was_dwelling {
                dwells += 1;
            }
            was_dwelling = d;
        }
        // 12 km loop at up to 80 km/h: several laps in one hour, one dwell each.
        assert!(dwells >= 4, "only {dwells} dwells");
    }
}
