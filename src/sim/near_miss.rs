//! Near misses: places where road users come close to a crash, for a heat map.
//! The limits are those of traffic conflict studies (docs/research/15):
//!
//! - post-encroachment time (PET): one road user leaves the area where two
//!   paths cross, and the other comes into it less than 1.5 s later;
//! - time to collision (TTC) on a lane: less than 1.5 s to the one ahead at
//!   the speeds of now.
//!
//! Slow encounters do not count. The model drives without crashes, so the
//! counts show where conflicts are frequent, not how many crashes occur. Only
//! the full model is watched. Nothing here changes the traffic.

use super::{Occ, Simulation};
use crate::geom::Vec2;
use crate::network::{ConflictKind, PathRef};
use std::collections::{BTreeMap, HashMap, HashSet};

/// Limits (s) of PET and TTC.
pub const PET_LIMIT: f64 = 1.5;
pub const TTC_LIMIT: f64 = 1.5;
/// Least speed (m/s) of the vehicle: 16 km/h.
pub const LEAST_SPEED: f64 = 16.0 / 3.6;
/// Size (m) of a cell of the map.
pub const CELL: f64 = 4.0;

/// Kinds of near misses.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
#[serde(rename_all = "snake_case")]
pub enum NearMissKind {
    /// A vehicle and a person on foot.
    Person,
    /// Two vehicles or riders whose paths cross.
    Crossing,
    /// One behind the other.
    RearEnd,
}

#[derive(Clone, Copy, Debug)]
pub struct NearMiss {
    pub time: f64,
    pub at: Vec2,
    pub kind: NearMissKind,
    /// PET or TTC (s).
    pub margin: f64,
    /// Agent keys: the first one (or the one ahead) and the second.
    pub who: [u64; 2],
}

/// An area where path `.0` crosses path `.1`, and a user of path `.0`.
type Area = (u32, u32);
const CROSSING_BIT: u32 = 1 << 31;

fn code(p: PathRef) -> u32 {
    match p {
        PathRef::Lane(l) => l as u32,
        PathRef::Crossing(x) => x as u32 | CROSSING_BIT,
    }
}

#[derive(Clone, Debug, Default)]
pub(crate) struct NearMissWatch {
    /// Who was in which area in the last step.
    inside: HashSet<(Area, u64)>,
    /// Who left an area last: key, time (s), speed (m/s).
    left: HashMap<Area, (u64, f64, f64)>,
    /// Pairs on a lane that are too close now.
    close: HashSet<(u64, u64)>,
    cells: BTreeMap<(i32, i32), [u32; 3]>,
    total: [u32; 3],
    since: f64,
    last: Vec<NearMiss>,
}

/// A cell of the map: middle (m) and counts (person, crossing, rear end).
pub type NearMissCell = ([f64; 2], [u32; 3]);

impl Simulation {
    /// Start (from zero) or stop the count of near misses.
    pub fn watch_near_misses(&mut self, on: bool) {
        self.near_misses = on.then(|| Box::new(NearMissWatch { since: self.time, ..Default::default() }));
    }

    /// Counts per kind (person, crossing, rear end) and the time (s) of the
    /// count.
    pub fn near_miss_counts(&self) -> ([u32; 3], f64) {
        self.near_misses.as_ref().map_or(([0; 3], 0.0), |w| (w.total, self.time - w.since))
    }

    /// The cells with near misses.
    pub fn near_miss_cells(&self) -> Vec<NearMissCell> {
        let mid = |k: i32| (k as f64 + 0.5) * CELL;
        self.near_misses.iter().flat_map(|w| &w.cells).map(|(&(i, j), &n)| ([mid(i), mid(j)], n)).collect()
    }

    /// The near misses of the last step.
    pub fn near_misses_now(&self) -> &[NearMiss] {
        self.near_misses.as_ref().map_or(&[], |w| &w.last)
    }

    /// Runs on the occupancy at the end of a step.
    pub(super) fn find_near_misses(&mut self) {
        let Some(mut w) = self.near_misses.take() else { return };
        w.last.clear();
        self.crossing_misses(&mut w);
        self.rear_end_misses(&mut w);
        for m in &w.last {
            let cell = ((m.at.x / CELL).floor() as i32, (m.at.y / CELL).floor() as i32);
            w.cells.entry(cell).or_default()[m.kind as usize] += 1;
            w.total[m.kind as usize] += 1;
        }
        self.near_misses = Some(w);
    }

    fn crossing_misses(&self, w: &mut NearMissWatch) {
        let (now, dt) = (self.time, self.params.sim.dt);
        // (area, key, front into it at, speed, place), and who is past it.
        let mut inside: Vec<(Area, u64, f64, f64, Vec2)> = Vec::new();
        let mut past: HashMap<(Area, u64), (f64, f64)> = HashMap::new();
        for (l, list) in self.occ.iter().enumerate() {
            if list.is_empty() || self.net.lanes[l].conflicts.is_empty() {
                continue;
            }
            let lane = &self.net.lanes[l];
            for k in lane.conflicts.iter().filter(|k| k.kind == ConflictKind::Cross) {
                let area = (l as u32, code(k.other));
                for o in list.iter().filter(|o| !o.diverge && o.pos > k.my_begin) {
                    let (key, v) = (self.vehicles[o.veh].agent_key, o.v.max(0.1));
                    if o.pos - o.len >= k.my_end {
                        past.insert((area, key), (now - ((o.pos - o.len - k.my_end) / v).min(dt), o.v));
                    } else {
                        let mid = lane.geom.point_at((k.my_begin + k.my_end) / 2.0);
                        inside.push((area, key, now - ((o.pos - k.my_begin) / v).min(dt), o.v, mid));
                    }
                }
            }
        }
        for (x, list) in self.crossing_occ.iter().enumerate() {
            let cr = &self.net.crossings[x];
            for p in list.iter().filter(|p| p.on) {
                for k in &cr.conflicts {
                    if p.s + p.radius > k.my_begin && p.s - p.radius < k.my_end {
                        let key = super::PED_ID_BASE + self.peds[p.ped].key;
                        inside.push(((code(PathRef::Crossing(x)), code(k.other)), key, now, p.speed, cr.geom.point_at(p.s)));
                    }
                }
            }
        }
        // Leave first: the other one can come in the same step.
        let here: HashSet<(Area, u64)> = inside.iter().map(|q| (q.0, q.1)).collect();
        for q in w.inside.iter().filter(|q| !here.contains(q)) {
            let (t, v) = past.get(q).copied().unwrap_or_else(|| {
                let v = self.vehicles.iter().find(|v| v.alive && v.agent_key == q.1).map_or(0.0, |v| v.v);
                (now - dt / 2.0, v)
            });
            // (Two can leave in one step: the later one counts.)
            let e = w.left.entry(q.0).or_insert((q.1, t, v));
            if (t, q.1) > (e.1, e.0) {
                *e = (q.1, t, v);
            }
        }
        for (area, key, t, v, at) in inside {
            if w.inside.contains(&(area, key)) {
                continue;
            }
            let Some(&(first, gone, v_first)) = w.left.get(&(area.1, area.0)) else { continue };
            let pet = t - gone;
            let (a, b) = (area.0 & CROSSING_BIT != 0, area.1 & CROSSING_BIT != 0);
            // The speed of the vehicle; of two, that of the second.
            let speed = if a { v_first } else { v };
            if first == key || !(-dt..PET_LIMIT).contains(&pet) || speed < LEAST_SPEED {
                continue;
            }
            let kind = if a || b { NearMissKind::Person } else { NearMissKind::Crossing };
            // (Someone can cross the paths of several lanes of one crossing.)
            if !w.last.iter().any(|m| m.who == [first, key]) {
                w.last.push(NearMiss { time: now, at, kind, margin: pet.max(0.0), who: [first, key] });
            }
        }
        w.inside = here;
        if self.tick.is_multiple_of(256) {
            w.left.retain(|_, q| now - q.1 < PET_LIMIT + dt);
        }
    }

    fn rear_end_misses(&self, w: &mut NearMissWatch) {
        let mut close = HashSet::new();
        for (l, list) in self.occ.iter().enumerate() {
            for f in list.iter().filter(|o| o.main && o.v >= LEAST_SPEED) {
                let me = &self.vehicles[f.veh];
                let ahead = |o: &&Occ| {
                    o.veh != f.veh
                        && !o.diverge
                        && o.pos > f.pos
                        && o.pos - o.len > f.pos
                        && (o.lat - f.lat).abs() < (o.width + me.driver.width) / 2.0
                };
                let next = list.iter().filter(ahead).min_by(|a, b| (a.pos - a.len).total_cmp(&(b.pos - b.len)));
                let Some(o) = next else { continue };
                let gap = o.pos - o.len - f.pos;
                if gap >= TTC_LIMIT * (f.v - o.v) {
                    continue;
                }
                let who = [self.vehicles[o.veh].agent_key, me.agent_key];
                close.insert((who[0], who[1]));
                if !w.close.contains(&(who[0], who[1])) {
                    let at = self.net.lane_pose(l, f.pos, f.lat).0;
                    w.last.push(NearMiss { time: self.time, at, kind: NearMissKind::RearEnd, margin: gap / (f.v - o.v), who });
                }
            }
        }
        w.close = close;
    }
}
