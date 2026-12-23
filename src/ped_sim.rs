//! Pedestrian movement and crossing permission, and signal detection.

use crate::car_following::time_to_cover;
use crate::geom::Vec2;
use crate::junction::ped_window;
use crate::network::{is_long, CrossingControl, CrossingId, PathRef, WalkNodeId};
use crate::pedestrian::{ttc_force, weidmann_factor, Ped, PedState};
use crate::rng::{keyed_u01, stream, SplitMix64};
use crate::routing::walk_path;
use crate::signals::{Aspect, ControlMode, GroupDemand};
use crate::sim::{PedOcc, Simulation};
use crate::vehicle::{DwellPhase, VehicleClass, VehicleId};

/// One class for each strip of a crossing (`Conflict::my_part`).
const STRIP_CLASSES: [VehicleClass; 2] = [VehicleClass::Truck, VehicleClass::Car];

/// After this time (s) without progress the push of the others gets weaker,
/// down to this share [D].
pub(crate) const SQUEEZE_AFTER: f64 = 2.0;
const SQUEEZE_LEAST: f64 = 0.1;
/// Speed of one who squeezes through, as a share of the free speed [D].
pub(crate) const SQUEEZE_SPEED: f64 = 0.4;
/// Time after which an unused crossing commit expires (s). [D]
const COMMIT_EXPIRY: f64 = 4.0;

/// Mean wait (s) at a crossing, for the number of people in `fill_walks` [D].
const FILL_WAIT: f64 = 20.0;
/// Radius (m) for the local density.
pub(crate) const CLOSE: f64 = 1.5;
/// People walk towards a point this far (m) ahead on their path.
pub(crate) const PED_LOOK: f64 = 1.5;
/// People step this far (m) onto a crossing in the step that leaves the kerb.
const KERB_STEP: f64 = 0.4;

/// Walk edge of a pedestrian, whether they walk it forward, the metres walked
/// on it, and the metres to the left of its middle (as the edge runs).
pub(crate) type PedFrame = (usize, bool, f64, f64);

/// A crowd that waits for a crossing reaches at most this far (m) back [D].
const QUEUE_REACH: f64 = 10.0;
/// Who joins it stops this far (m) behind the person in front, and goes on
/// when there is more room than the second value [D].
const QUEUE_GAP: f64 = 0.15;
const QUEUE_MOVE: f64 = 0.5;
/// Fastest side step (m/s) of a standing person whom somebody touches [D].
const STEP_ASIDE: f64 = 0.4;
/// Least part of the walking direction that points along the walkway [D].
const LEAST_AHEAD: f64 = 0.3;
/// People turn at most this fast (rad/s) when they walk, and when they stand.
const TURN_WALKING: f64 = 5.0;
const TURN_STANDING: f64 = 1.5;
/// Slower than this (m/s) somebody does not turn to where they move.
pub(crate) const TURN_SPEED: f64 = 0.3;

/// A pedestrian in the grid.
#[derive(Clone, Copy)]
struct Near {
    id: usize,
    pos: Vec2,
    vel: Vec2,
    radius: f64,
    standing: bool,
}

/// Pedestrians sorted by square cells, for the search of neighbours. The
/// cells of a column (same x) follow each other, so the 3 x 3 cells around a
/// point are 3 runs of `list`.
struct PedGrid {
    cell: f64,
    x0: f64,
    y0: f64,
    nx: usize,
    ny: usize,
    /// First entry in `list` of each cell, and the end of the last.
    start: Vec<u32>,
    list: Vec<Near>,
}

impl PedGrid {
    /// Most cells of a grid; a larger area gets larger cells.
    const MAX_CELLS: f64 = 2e6;

    /// The pedestrians with these ids.
    fn new(peds: &[Ped], ids: &[usize], cell: f64) -> Self {
        let live = || ids.iter().map(|&i| &peds[i]);
        let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for p in live() {
            lo = Vec2::new(lo.x.min(p.pos.x), lo.y.min(p.pos.y));
            hi = Vec2::new(hi.x.max(p.pos.x), hi.y.max(p.pos.y));
        }
        if lo.x > hi.x {
            (lo, hi) = (Vec2::ZERO, Vec2::ZERO);
        }
        let cells = ((hi.x - lo.x) / cell + 2.0) * ((hi.y - lo.y) / cell + 2.0);
        let cell = cell * (cells / Self::MAX_CELLS).sqrt().max(1.0);
        let (x0, y0) = ((lo.x / cell).floor(), (lo.y / cell).floor());
        let nx = ((hi.x / cell).floor() - x0) as usize + 1;
        let ny = ((hi.y / cell).floor() - y0) as usize + 1;
        let mut g = PedGrid { cell, x0, y0, nx, ny, start: vec![0; nx * ny + 1], list: Vec::new() };
        let at: Vec<usize> = live().map(|p| g.column(p.pos) as usize * ny + g.row(p.pos) as usize).collect();
        for &c in &at {
            g.start[c + 1] += 1;
        }
        for c in 0..nx * ny {
            g.start[c + 1] += g.start[c];
        }
        let mut next = g.start.clone();
        g.list = vec![Near { id: 0, pos: Vec2::ZERO, vel: Vec2::ZERO, radius: 0.0, standing: false }; at.len()];
        for (p, &c) in live().zip(&at) {
            g.list[next[c] as usize] = Near { id: p.id, pos: p.pos, vel: p.vel, radius: p.radius, standing: p.standing };
            next[c] += 1;
        }
        g
    }

    fn column(&self, p: Vec2) -> i64 {
        ((p.x / self.cell).floor() - self.x0) as i64
    }

    fn row(&self, p: Vec2) -> i64 {
        ((p.y / self.cell).floor() - self.y0) as i64
    }

    /// The pedestrians in the 3 x 3 cells around `p` (a point in the grid).
    fn around(&self, p: Vec2) -> impl Iterator<Item = &Near> {
        let (c, r) = (self.column(p), self.row(p));
        let (from, to) = ((r - 1).max(0) as usize, (r + 1).min(self.ny as i64 - 1) as usize);
        ((c - 1).max(0) as usize..=(c + 1).min(self.nx as i64 - 1) as usize).flat_map(move |x| {
            let (a, b) = (self.start[x * self.ny + from], self.start[x * self.ny + to + 1]);
            &self.list[a as usize..b as usize]
        })
    }
}

impl Simulation {
    /// Poisson pedestrian flow (persons/h) between two walk nodes.
    pub fn add_ped_flow(&mut self, from: WalkNodeId, to: WalkNodeId, per_hour: f64, start: f64, end: f64) {
        self.ped_flows.push((from, to, per_hour / 3600.0, start, end));
    }

    /// Spawn one pedestrian now. Returns its id, or None if no path exists.
    pub fn spawn_ped(&mut self, from: WalkNodeId, to: WalkNodeId, dest_stop: Option<usize>) -> Option<usize> {
        let mut path = self.walk_paths.entry((from, to)).or_insert_with(|| walk_path(&self.net, from, to)).clone()?;
        let mut from = from;
        // Nobody starts on a crossing (without a look at its signal and at
        // the traffic): they come to it over the shortest sidewalk piece.
        if self.net.walk_edges[*path.first()?].crossing.is_some() {
            let len = |e: usize| self.net.walk_edges[e].geom.length();
            let sidewalk = |&e: &usize| self.net.walk_edges[e].crossing.is_none();
            let e = self.net.walk_nodes[from].edges.iter().copied().filter(sidewalk).min_by(|&a, &b| len(a).total_cmp(&len(b)))?;
            from = self.net.walk_edges[e].other(from);
            path.insert(0, e);
        }
        let key = self.stats.ped_spawned;
        let mut rng = SplitMix64::keyed(&[self.seed, stream::PED_PARAMS, key]);
        let pp = &self.params.pedestrian;
        let v_pref = pp.speed.sample(&mut rng);
        let mut path_from = Vec::with_capacity(path.len());
        let mut cur = from;
        for &e in &path {
            path_from.push(cur);
            cur = self.net.walk_edges[e].other(cur);
        }
        // Small lateral spread on the first edge.
        let e0 = &self.net.walk_edges[path[0]];
        let lat = (rng.unit() - 0.5) * (e0.width - 2.0 * pp.radius).max(0.0) * 0.8;
        let start = self.net.walk_nodes[from].pos;
        let dir = (self.net.walk_nodes[e0.other(from)].pos - start).normalized();
        let pos = start + dir.perp_left() * lat;
        // The lowest free id.
        let from_id = self.free_ped_from.min(self.peds.len());
        let id = self.peds[from_id..].iter().position(|p| !p.alive).map_or(self.peds.len(), |q| from_id + q);
        self.free_ped_from = id + 1;
        let ped = Ped {
            id,
            key,
            alive: true,
            pos,
            vel: dir * v_pref * 0.5,
            radius: pp.radius,
            v_pref,
            path,
            path_from,
            edge_idx: 0,
            state: PedState::Walking,
            committed: None,
            commit_time: 0.0,
            dest: to,
            depart_time: self.time,
            violator: false,
            dest_stop,
            held: false,
            slow_time: 0.0,
            standing: false,
            facing: dir.angle(),
        };
        if id == self.peds.len() {
            self.peds.push(ped);
        } else {
            self.peds[id] = ped;
        }
        self.stats.ped_spawned += 1;
        Some(id)
    }

    /// Switch the pedestrian flows off (nobody new comes), or on. Switched on
    /// again, each flow has at once the people who would be on their way in
    /// steady state (`fill_walks`). Use it to warm up the traffic of a town
    /// with a large crowd in a short time.
    pub fn set_walks(&mut self, on: bool) {
        if on && !self.walks_on {
            self.fill_walks();
        }
        self.walks_on = on;
    }

    /// Put people of all pedestrian flows of now on their way, each at a random
    /// place of the walk: as many as the flow brings in the time of a walk.
    fn fill_walks(&mut self) {
        let factor = self.demand_factor();
        for i in 0..self.ped_flows.len() {
            let (a, b, rate, start, end) = self.ped_flows[i];
            if self.time < start || self.time >= end {
                continue;
            }
            let Some(path) = walk_path(&self.net, a, b) else { continue };
            let length: f64 = path.iter().map(|&e| self.net.walk_edges[e].geom.length()).sum();
            let crossings = path.iter().filter(|&&e| self.net.walk_edges[e].crossing.is_some()).count() as f64;
            let time = length / self.params.pedestrian.speed.mean + FILL_WAIT * crossings;
            let mut rng = SplitMix64::keyed(&[self.seed, stream::DEMAND, 2_000_000 + i as u64, self.tick]);
            for _ in 0..rng.poisson(rate * factor * time) {
                let at = rng.unit() * length;
                if let Some(id) = self.spawn_ped(a, b, None) {
                    self.advance_ped(id, at);
                }
            }
        }
    }

    /// Move a new pedestrian `at` metres on along its path. Not onto a
    /// crossing: from there it goes to the end of the sidewalk before it.
    fn advance_ped(&mut self, id: usize, mut at: f64) {
        let p = &self.peds[id];
        let mut place = (0, 0.0);
        for (q, &e) in p.path.iter().enumerate() {
            let edge = &self.net.walk_edges[e];
            let len = edge.geom.length();
            if edge.crossing.is_none() {
                place = (q, at.min((len - 2.0).max(0.0)));
            }
            if at <= len {
                break;
            }
            at -= len;
        }
        let edge = &self.net.walk_edges[p.path[place.0]];
        let forward = p.path_from[place.0] == edge.a;
        let s = if forward { place.1 } else { edge.geom.length() - place.1 };
        let t = edge.geom.tangent_at(s) * if forward { 1.0 } else { -1.0 };
        let half = (edge.width / 2.0 - p.radius).max(0.0);
        let u = keyed_u01(self.seed, stream::PED_SIDE, p.key, 0);
        let side = if self.net.left_hand_traffic { 1.0 } else { -1.0 };
        let pos = edge.geom.point_at(s) + t.perp_left() * (side * half * (0.1 + 0.8 * u));
        let p = &mut self.peds[id];
        p.edge_idx = place.0;
        p.pos = pos;
        p.vel = t * p.v_pref;
    }

    /// Walking direction and progress of a pedestrian on its current edge.
    pub(crate) fn ped_edge_frame(&self, p: &Ped) -> PedFrame {
        let e = p.path[p.edge_idx];
        let edge = &self.net.walk_edges[e];
        let forward = p.path_from[p.edge_idx] == edge.a;
        let (s, lat) = edge.geom.project(p.pos);
        let len = edge.geom.length();
        let s_dir = if forward { s } else { len - s };
        (e, forward, s_dir, lat)
    }

    /// Progress (m) of pedestrian `p`, who is on the edge before crossing
    /// edge `ne` (walked forward if `fwd`), towards the crossing in the
    /// walking direction: negative before the kerb line. It is the larger of
    /// the distance left on the current edge and the position along the
    /// crossing axis, so a pedestrian who stands beside the end of a short
    /// corner edge (out to the side of the corridor, towards the carriageway)
    /// is not taken to be further back than they are.
    fn kerb_progress(&self, p: &Ped, s_dir: f64, ne: &crate::network::WalkEdge, fwd: bool) -> f64 {
        let len_here = self.net.walk_edges[p.path[p.edge_idx]].geom.length();
        let remaining = (len_here - s_dir).max(0.0);
        let (start, t) = if fwd { (ne.geom.first(), ne.geom.start_dir()) } else { (ne.geom.last(), -ne.geom.end_dir()) };
        (-remaining).max((p.pos - start).dot(t))
    }

    /// Elevation (m) of pedestrian `pid`: that of its walk edge beside it
    /// (0 if not alive).
    pub fn ped_z(&self, pid: usize) -> f64 {
        let p = &self.peds[pid];
        if !p.alive || p.path.is_empty() {
            return 0.0;
        }
        let edge = &self.net.walk_edges[p.path[p.edge_idx.min(p.path.len() - 1)]];
        if edge.z.is_empty() {
            return 0.0;
        }
        edge.z_at(edge.geom.project(p.pos).0)
    }

    pub(crate) fn build_crossing_occ(&mut self) {
        for c in &mut self.crossing_occ {
            c.clear();
        }
        for (&pid, &(e, forward, s_dir, _)) in self.ped_ids.iter().zip(&self.ped_frames) {
            let p = &self.peds[pid];
            if !p.alive {
                continue;
            }
            let edge = &self.net.walk_edges[e];
            let speed = p.vel.length().max(0.1);
            if let Some(x) = edge.crossing {
                let len = edge.geom.length();
                let s = if forward { s_dir } else { len - s_dir };
                self.crossing_occ[x].push(PedOcc {
                    ped: p.id,
                    s,
                    dir: if forward { 1.0 } else { -1.0 },
                    // Somebody who a vehicle stops between two lanes does not
                    // go on until it has gone (drivers must not plan with it).
                    speed: if p.held { 0.0 } else { speed.max(p.v_pref * 0.8) },
                    radius: p.radius,
                    on: true,
                    committed: true,
                    waiting: false,
                });
                continue;
            }
            // Next edge is a crossing: waiting or committed at the kerb.
            if p.edge_idx + 1 < p.path.len() {
                let ne = &self.net.walk_edges[p.path[p.edge_idx + 1]];
                if let Some(x) = ne.crossing {
                    let len_here = edge.geom.length();
                    let remaining = len_here - s_dir;
                    let near = remaining < 3.0 || remaining / p.v_pref.max(0.3) < 2.0;
                    if !near && p.committed.is_none() {
                        continue;
                    }
                    let fwd = p.path_from[p.edge_idx + 1] == ne.a;
                    let len = ne.geom.length();
                    // Not yet on the crossing (s is at most at the first lane
                    // strip: see the kerb stop in `update_peds`).
                    let s_dir_c = self.kerb_progress(p, s_dir, ne, fwd);
                    let s = if fwd { s_dir_c } else { len - s_dir_c };
                    self.crossing_occ[x].push(PedOcc {
                        ped: p.id,
                        s,
                        dir: if fwd { 1.0 } else { -1.0 },
                        speed: p.v_pref,
                        radius: p.radius,
                        on: false,
                        committed: p.committed == Some(x),
                        waiting: p.committed != Some(x),
                    });
                }
            }
        }
    }

    /// Can pedestrian `pid` step onto crossing `x` now?
    fn ped_may_commit(&self, pid: usize, s_dir: f64, x: CrossingId, wait: f64) -> (bool, bool) {
        if self.siren_at_crossing(x) {
            return (false, false);
        }
        let p = &self.peds[pid];
        let cr = &self.net.crossings[x];
        let pp = &self.params.pedestrian;
        let h = self.params.junction.conflict_headway;
        let ne = &self.net.walk_edges[p.path[p.edge_idx + 1]];
        let fwd = p.path_from[p.edge_idx + 1] == ne.a;
        // From where I stand (at the kerb line or, beside the end of a short
        // corner edge, nearer the first lane strip).
        let s_me = self.kerb_progress(p, s_dir, ne, fwd).max(0.0);
        let me = PedOcc {
            ped: pid,
            s: if fwd { s_me } else { cr.length - s_me },
            dir: if fwd { 1.0 } else { -1.0 },
            speed: p.v_pref,
            radius: p.radius,
            on: false,
            committed: true,
            waiting: false,
        };
        // Signal.
        let mut gap_rule = cr.control == CrossingControl::Uncontrolled;
        let mut violation = false;
        if let Some(g) = cr.signal_group {
            match self.signals.aspect(g) {
                Aspect::Green => {}
                Aspect::Amber => return (false, false),
                Aspect::Red | Aspect::RedAmber => {
                    if !self.ped_red_violator(pid, wait) {
                        return (false, false);
                    }
                    gap_rule = true;
                    violation = true;
                }
            }
        }
        // Critical headway (HCM, pass 7 Section 2.1): t_c = L / S_p + t_s with
        // the pedestrian's own speed; a group needs t_c + 2 (N_p - 1), where
        // N_p = max(N_c / (W_c / 8 ft), 1) rows. N_c = pedestrians waiting at
        // this kerb in my direction (me included).
        let n_c = 1 + self.crossing_occ[x].iter().filter(|o| o.ped != pid && o.waiting && o.dir == me.dir).count();
        let rows = (n_c as f64 / (cr.width / pp.group_row_width).max(1e-6)).max(1.0);
        let t_c = cr.length / p.v_pref + pp.crossing_start_time + pp.group_row_time * (rows - 1.0);
        for k in &cr.conflicts {
            let PathRef::Lane(c) = k.other else { continue };
            for u in self.users_of_connector(c) {
                let w = &self.vehicles[u];
                let (b, e) = k.my_part(w.class);
                let Some(mine) = ped_window(&me, b, e, cr.length) else { continue };
                let Some(win) = self.vehicle_window(u, c, k.other_begin, k.other_end, true) else { continue };
                let committed = w.committed == Some(c) || self.dist_to_connector(u, c).is_some_and(|d| d <= 0.0);
                if committed {
                    // Stands before the crossing: it waits for people on it.
                    let d = self.dist_to_connector(u, c).unwrap_or(0.0) + k.other_begin;
                    if !gap_rule && w.v < 0.1 && d > 0.3 {
                        continue;
                    }
                    // One that turns and can still stop gives way.
                    if !gap_rule && d > w.v * w.v / (2.0 * 3.0) + 0.5 * w.v + 0.5 && self.yields_at(c, x) {
                        continue;
                    }
                    if win.overlaps(&mine, h) {
                        return (false, false);
                    }
                    continue;
                }
                if gap_rule {
                    // A stopped vehicle that has not committed is yielding (or
                    // waiting itself): it cannot reach the crossing first,
                    // because it may only commit when my window is clear.
                    // At a red light nobody steps out before a vehicle that
                    // has a green light and only waits for a moment (a chain
                    // of people would hold it for its whole green).
                    let has_green = violation && self.net.lanes[c].signal_group.is_some_and(|g| !self.signals.aspect(g).is_red());
                    if w.v < 0.5 && !has_green {
                        continue;
                    }
                    if win.t_in < t_c {
                        return (false, false);
                    }
                } else {
                    // Priority crossing: avoid vehicles that cannot stop.
                    let d = self.dist_to_connector(u, c).unwrap_or(0.0) + k.other_begin;
                    // Stopping distance at 3 m/s2 plus 0.5 s reaction; a stopped
                    // vehicle can always stay stopped.
                    let can_stop = w.v < 0.5 || d > w.v * w.v / (2.0 * 3.0) + 0.5 * w.v;
                    if !can_stop && win.overlaps(&mine, h) {
                        return (false, false);
                    }
                }
            }
        }
        (true, violation)
    }

    /// Do vehicles on connector `c` give way to people on crossing `x`?
    fn yields_at(&self, c: usize, x: CrossingId) -> bool {
        self.net.crossings[x].control == CrossingControl::Signal
            && self.net.lanes[c].conflicts.iter().any(|k| k.i_yield && k.other == PathRef::Crossing(x))
    }

    /// Is a vehicle on the lane strip of conflict `k` now, or will one that
    /// can no longer stop reach it before pedestrian `p` has crossed it?
    /// Only vehicles as long as those of `class`, with their own strip
    /// (`Conflict::my_part`). `len`: length of the crossing, `s_dir`: the
    /// place of `p` on it in the walking direction.
    fn strip_busy(&self, p: &Ped, k: &crate::network::Conflict, class: VehicleClass, len: f64, forward: bool, s_dir: f64) -> bool {
        let PathRef::Lane(c) = k.other else { return false };
        let (b, e) = k.my_part(class);
        let ze = if forward { e } else { len - b };
        let same = |u: VehicleId| is_long(self.vehicles[u].class) == is_long(class);
        // Time for me to clear the strip if I go on now.
        let t_clear = (ze - (s_dir - p.radius)) / p.v_pref.max(0.5);
        let h = self.params.junction.conflict_headway;
        self.occ[c].iter().any(|o| !o.diverge && o.pos > k.other_begin && o.pos - o.len < k.other_end && same(o.veh))
            || self.users_of_connector(c).into_iter().filter(|&u| same(u)).any(|u| {
                let w = &self.vehicles[u];
                let to_line = self.dist_to_connector(u, c);
                let committed = w.committed == Some(c) || to_line.is_some_and(|d| d <= 0.0);
                // A vehicle that can still stop before the strip yields: it
                // stops for a pedestrian on its zone. Only a vehicle that
                // cannot stop holds me (else the two can wait for each other).
                let d = to_line.unwrap_or(0.0) + k.other_begin;
                // (Close before the strip only one that stands: a car that
                // starts from its line is on the strip in the next step.)
                let can_stop = if d > 1.0 { w.v < 0.5 } else { w.v < 0.1 && d > 0.0 } || d > w.v * w.v / (2.0 * 3.0) + 0.5 * w.v + 0.5;
                committed
                    && !can_stop
                    && self.vehicle_window(u, c, k.other_begin, k.other_end, true).is_some_and(|win| win.t_in < t_clear + h)
            })
    }

    /// Do people at `pos` see and avoid each other? Outside the detail area
    /// they only walk along their path, stop at the kerbs and cross as
    /// usual (`set_ped_detail`). With a `margin` (m): or are they near it.
    pub(crate) fn ped_in_detail(&self, pos: Vec2, margin: f64) -> bool {
        let inside = |v: f64, lo: f64, hi: f64| v >= lo - margin && v <= hi + margin;
        self.ped_detail.is_none_or(|(lo, hi)| inside(pos.x, lo.x, hi.x) && inside(pos.y, lo.y, hi.y))
    }

    /// Only people inside the rectangle `area` (corners `lo`, `hi`) avoid each
    /// other; None (the default): all people. For a large crowd of which a
    /// part is on screen: this is about half of the time of a step.
    pub fn set_ped_detail(&mut self, area: Option<(Vec2, Vec2)>) {
        self.ped_detail = area;
    }

    /// The area of `set_ped_detail`.
    pub fn ped_detail(&self) -> Option<(Vec2, Vec2)> {
        self.ped_detail
    }

    /// Red-light crossing decision (pass 4 Section 3): early impatience in the
    /// first 10 s, then a hazard rate after 20 s of waiting.
    fn ped_red_violator(&self, pid: usize, wait: f64) -> bool {
        let p = &self.peds[pid];
        if p.violator {
            return true;
        }
        let pp = &self.params.pedestrian;
        let u_early = keyed_u01(self.seed, stream::PED_VIOLATION, p.key, 0);
        if wait < 10.0 && u_early < pp.red_violation_early {
            // Tolerance spread over the first 10 s.
            return wait >= 10.0 * u_early / pp.red_violation_early;
        }
        if wait > 20.0 {
            let u = keyed_u01(self.seed, stream::PED_VIOLATION, p.key, self.tick);
            return u < pp.red_violation_late_rate * self.params.sim.dt;
        }
        false
    }

    /// Somebody on their way to a crossing that they may not use yet: the
    /// metres to it (from `left`, those to the end of their edge), and the
    /// direction (rad) across it.
    fn way_to_kerb(&self, p: &Ped, left: f64) -> Option<(f64, f64)> {
        if p.committed.is_some() {
            return None;
        }
        let mut dist = left;
        for k in p.edge_idx + 1..p.path.len() {
            if dist > QUEUE_REACH {
                return None;
            }
            let e = &self.net.walk_edges[p.path[k]];
            if e.crossing.is_some() {
                let across = (e.geom.last() - e.geom.first()).angle();
                return Some((dist, if p.path_from[k] == e.a { across } else { across + std::f64::consts::PI }));
            }
            dist += e.geom.length();
        }
        None
    }

    pub(crate) fn update_peds(&mut self, dt: f64) {
        let pp = self.params.pedestrian.clone();
        let n = self.peds.len();
        if n == 0 {
            return;
        }
        let ids = std::mem::take(&mut self.ped_ids);
        let mut frames = std::mem::take(&mut self.ped_frames);
        // Crossing permissions (sequential, deterministic).
        for (i, &pid) in ids.iter().enumerate() {
            // A commit expires if the pedestrian has not stepped onto the
            // crossing in time (blocked at the kerb, e.g. by people waiting in
            // front): it decides again, so vehicles do not wait for ever.
            if self.peds[pid].committed.is_some() && self.time - self.peds[pid].commit_time > COMMIT_EXPIRY {
                self.peds[pid].committed = None;
            }
            let p = &self.peds[pid];
            if p.committed.is_some() || p.edge_idx + 1 >= p.path.len() {
                continue;
            }
            let (e, _, s_dir, _) = frames[i];
            let len = self.net.walk_edges[e].geom.length();
            let ne = p.path[p.edge_idx + 1];
            let Some(x) = self.net.walk_edges[ne].crossing else { continue };
            let remaining = len - s_dir;
            if remaining > 1.5 {
                continue;
            }
            let since = match p.state {
                PedState::Waiting { since, .. } => since,
                _ => {
                    let t = self.time;
                    self.peds[pid].state = PedState::Waiting { crossing: x, since: t };
                    t
                }
            };
            let wait = self.time - since;
            let (ok, violation) = self.ped_may_commit(pid, s_dir, x, wait);
            if ok {
                if violation && !self.peds[pid].violator {
                    self.stats.ped_red_violations += 1;
                    self.peds[pid].violator = true;
                }
                self.peds[pid].committed = Some(x);
                self.peds[pid].commit_time = self.time;
                self.peds[pid].state = PedState::Walking;
                // Make the commit visible to the people who decide after
                // this one (nobody has moved since `crossing_occ` was built).
                if let Some(o) = self.crossing_occ[x].iter_mut().find(|o| o.ped == pid && !o.on) {
                    o.committed = true;
                    o.waiting = false;
                }
            }
        }
        // Those who see and avoid each other.
        let seen: Vec<usize> = ids.iter().copied().filter(|&i| self.ped_in_detail(self.peds[i].pos, pp.neighbour_radius)).collect();
        // Elevation of each of them (on more than one level, people on
        // different levels do not interact).
        let mut ped_z = Vec::new();
        if self.net.has_levels {
            ped_z = vec![0.0; n];
            seen.iter().for_each(|&i| ped_z[i] = self.ped_z(i));
        }
        // Forces.
        let near = PedGrid::new(&self.peds, &seen, pp.neighbour_radius.max(1.0));
        let reach2 = pp.neighbour_radius * pp.neighbour_radius;
        let crowd_factor = |others: usize| weidmann_factor((others as f64 + 1.0) / (std::f64::consts::PI * CLOSE * CLOSE), &pp);
        let free = crowd_factor(0);
        let mut acc = vec![Vec2::ZERO; ids.len()];
        let mut hold: Vec<Option<f64>> = vec![None; ids.len()];
        // Those who stand: their side step (m) in this step, and where they look.
        let mut stand: Vec<Option<(Vec2, Option<f64>)>> = vec![None; ids.len()];
        for (i, &pid) in ids.iter().enumerate() {
            let p = &self.peds[pid];
            let (e, forward, s_dir, _) = frames[i];
            let edge = &self.net.walk_edges[e];
            let len = edge.geom.length();
            // Target point: lookahead along the path; stop at the kerb if the
            // next edge is an uncommitted crossing.
            let at_kerb_stop =
                p.edge_idx + 1 < p.path.len() && self.net.walk_edges[p.path[p.edge_idx + 1]].crossing.is_some() && p.committed.is_none();
            // People walk on the side of the walkway where they would drive,
            // each at a distance of their own from its middle: so the two
            // directions pass each other, also where a crowd waits at a kerb
            // [D] (with all on the middle line, crowds in both directions
            // held each other for ever from about 1,500 people/h).
            let own_side = |we: &crate::network::WalkEdge, s_geom: f64, fwd: bool| {
                let half = (we.width / 2.0 - p.radius).max(0.0);
                let u = keyed_u01(self.seed, stream::PED_SIDE, p.key, 0);
                let side = if fwd == self.net.left_hand_traffic { 1.0 } else { -1.0 };
                we.geom.point_at(s_geom) + we.geom.tangent_at(s_geom).perp_left() * (side * half * (0.1 + 0.8 * u))
            };
            let target_at = |look: f64| {
                if s_dir + look <= len || at_kerb_stop || p.edge_idx + 1 >= p.path.len() {
                    let s_t = (s_dir + look).min(len);
                    let s_geom = if forward { s_t } else { len - s_t };
                    own_side(edge, s_geom, forward)
                } else {
                    let ne = &self.net.walk_edges[p.path[p.edge_idx + 1]];
                    let nfwd = p.path_from[p.edge_idx + 1] == ne.a;
                    let s_t = (s_dir + look - len).min(ne.geom.length());
                    own_side(ne, if nfwd { s_t } else { ne.geom.length() - s_t }, nfwd)
                }
            };
            // On the inside of a bend the way on their side is short: a target
            // that is not ahead yet held people there for ever.
            let mut look = PED_LOOK;
            let mut target = target_at(look);
            while target.distance(p.pos) < 0.5 * PED_LOOK && look < 3.0 * PED_LOOK {
                look += 0.5;
                target = target_at(look);
            }
            let mut dir = (target - p.pos).normalized();
            // Up to its end they stay on this edge: a next edge to the side
            // must not hold them at the side of this one.
            if s_dir < len - 0.3 {
                let s_geom = if forward { s_dir } else { len - s_dir };
                let t = edge.geom.tangent_at(s_geom) * if forward { 1.0 } else { -1.0 };
                let along = dir.dot(t);
                if along < LEAST_AHEAD {
                    dir = (dir + t * (LEAST_AHEAD - along)).normalized();
                }
            }
            // Local density in a 1.5 m radius.
            let mut count = 0usize;
            let mut force = Vec2::ZERO;
            // On the way to a red light people do not push past those who
            // stand there: the room (m) behind the next one. And the way out
            // of the bodies that touch somebody who stands.
            let kerb = self.way_to_kerb(p, len - s_dir);
            let joins = kerb.is_some() && edge.crossing.is_none();
            let (mut room, mut aside) = (f64::INFINITY, Vec2::ZERO);
            let around = self.ped_in_detail(p.pos, 0.0).then(|| near.around(p.pos)).into_iter().flatten();
            for q in around {
                let x = p.pos - q.pos;
                let d2 = x.length_sq();
                // Too far, or not close and not coming closer: no effect.
                if d2 >= reach2 || (d2 >= CLOSE * CLOSE && x.dot(p.vel - q.vel) >= 0.0) {
                    continue;
                }
                let j = q.id;
                if j == pid || !ped_z.is_empty() && (ped_z[j] - ped_z[pid]).abs() >= crate::network::LEVEL_SEPARATION {
                    continue;
                }
                if d2 < CLOSE * CLOSE {
                    count += 1;
                }
                let touch = p.radius + q.radius;
                if d2 < touch * touch && d2 > 1e-18 {
                    aside = aside + x * (0.5 * (touch / d2.sqrt() - 1.0));
                }
                if joins && q.standing {
                    let (ahead, side) = (-x.dot(dir), x.cross(dir).abs());
                    if ahead > 0.0 && side < 0.8 * touch {
                        room = room.min(ahead - (touch * touch - side * side).sqrt());
                        continue;
                    }
                }
                if d2 < 1e-18 {
                    // Same point: push the two apart in opposite
                    // directions (by id), so they can separate.
                    let sgn = if pid < j { 1.0 } else { -1.0 };
                    force = force + Vec2::new(sgn * 50.0 * (p.radius + q.radius), 0.0);
                } else {
                    force = force + ttc_force(p.pos, p.vel, p.radius, q.pos, q.vel, q.radius, &pp);
                }
            }
            let fl = force.length();
            if fl > pp.max_accel {
                force = force * (pp.max_accel / fl);
            }
            // Somebody who gets no further in a crowd turns sideways and
            // squeezes through (else two crowds hold each other for ever).
            let squeeze = ((p.slow_time - SQUEEZE_AFTER) / SQUEEZE_AFTER).clamp(0.0, 1.0);
            force = force * (1.0 - squeeze * (1.0 - SQUEEZE_LEAST));
            let factor = if count == 0 { free } else { crowd_factor(count) };
            let v_des_mag = p.v_pref * factor.max(SQUEEZE_SPEED * squeeze);
            let mut speed = v_des_mag;
            if joins {
                speed = speed.min((room - 0.5 * QUEUE_GAP).max(0.0) / pp.relaxation_time);
            }
            if at_kerb_stop {
                let remaining = (len - s_dir - 0.3).max(0.0);
                speed = speed.min(remaining / pp.relaxation_time.max(0.1));
                if remaining < 0.05 {
                    dir = Vec2::ZERO;
                }
            }
            // Safety net on a crossing: do not step into a lane strip that a
            // vehicle body occupies now, or that a committed vehicle that can
            // no longer stop will reach first (it may have slowed after my
            // commit). Wait at the strip edge until it is clear.
            if let Some(x) = edge.crossing {
                for k in &self.net.crossings[x].conflicts {
                    for class in STRIP_CLASSES {
                        let (b, e) = k.my_part(class);
                        let zb = if forward { b } else { len - e };
                        let front = s_dir + p.radius;
                        if front > zb + 0.05 || zb - front > 1.5 {
                            continue; // inside already (keep clearing) or not near yet
                        }
                        if self.strip_busy(p, k, class, len, forward, s_dir) {
                            let st = zb - p.radius - 0.05;
                            hold[i] = Some(hold[i].map_or(st, |h: f64| h.min(st)));
                        }
                    }
                }
                if let Some(st) = hold[i] {
                    let remaining = (st - s_dir).max(0.0);
                    speed = speed.min(remaining / pp.relaxation_time.max(0.1));
                    if remaining < 0.05 {
                        dir = Vec2::ZERO;
                    }
                }
            }
            let more = |from: f64, to: f64| if p.standing { to } else { from };
            let at_line = at_kerb_stop && len - s_dir < more(0.45, 0.8);
            let at_strip = hold[i].is_some_and(|st| st - s_dir < more(0.05, 0.2));
            if at_line || at_strip || joins && room < more(QUEUE_GAP, QUEUE_MOVE) {
                let most = STEP_ASIDE * dt;
                let by = aside.length();
                stand[i] = Some((if by > most { aside * (most / by) } else { aside }, kerb.map(|k| k.1)));
                continue;
            }
            let goal = (dir * speed - p.vel) * (1.0 / pp.relaxation_time);
            acc[i] = goal + force;
        }
        // Integrate and constrain to the corridor.
        for (i, &pid) in ids.iter().enumerate() {
            let (e, forward, s_dir_old, _) = frames[i];
            let p = &mut self.peds[pid];
            p.vel = match stand[i] {
                Some((aside, _)) => aside * (1.0 / dt),
                None => p.vel + acc[i] * dt,
            };
            p.standing = stand[i].is_some();
            let vmax = 1.5 * p.v_pref;
            let sp = p.vel.length();
            if sp > vmax {
                p.vel = p.vel * (vmax / sp);
            }
            let start = p.pos;
            p.pos = p.pos + p.vel * dt;
            let edge = &self.net.walk_edges[e];
            // Keep the body within the walkway: at most `half` from the nearest
            // point of the edge (a strip along the edge, a disc beyond its
            // ends, so a pedestrian beside an end is not pulled back along it).
            let mut at = edge.geom.project(p.pos);
            let half = (edge.width / 2.0 - p.radius).max(0.0);
            let q = edge.geom.point_at(at.0);
            let off = p.pos - q;
            let dist = off.length();
            if dist > half && dist > 1e-9 {
                let nrm = off * (1.0 / dist);
                p.pos = q + nrm * half;
                // Remove the outward velocity component.
                let vn = p.vel.dot(nrm);
                if vn > 0.0 {
                    p.vel = p.vel - nrm * vn;
                }
                at = edge.geom.project(p.pos);
            }
            // Hard stop at the kerb before an uncommitted crossing: crowd
            // forces must not push a waiting pedestrian onto the carriageway.
            if p.committed.is_none() && p.edge_idx + 1 < p.path.len() && self.net.walk_edges[p.path[p.edge_idx + 1]].crossing.is_some() {
                let len = edge.geom.length();
                let (s_now, lat_now) = at;
                let s_dir_now = if forward { s_now } else { len - s_now };
                let st = len - 0.25;
                if s_dir_now > st {
                    let s_geom = if forward { st } else { len - st };
                    let t = edge.geom.tangent_at(s_geom);
                    p.pos = edge.geom.point_at(s_geom) + t.perp_left() * lat_now.clamp(-half, half);
                    let vt = p.vel.dot(t);
                    if vt * (if forward { 1.0 } else { -1.0 }) > 0.0 {
                        p.vel = p.vel - t * vt;
                    }
                    at = edge.geom.project(p.pos);
                }
            }
            // Over a lane strip of a crossing: crowd forces must not push the
            // pedestrian back onto it (drivers take it as clear; two
            // crossings can meet at a corner, and one waits there for the
            // next at the end of the first).
            if let Some(x) = edge.crossing {
                let len = edge.geom.length();
                let (s_now, lat_now) = at;
                let s_dir_now = if forward { s_now } else { len - s_now };
                let clear = self.net.crossings[x]
                    .conflicts
                    .iter()
                    .filter(|k| matches!(k.other, PathRef::Lane(_)))
                    .map(|k| (if forward { k.my_end } else { len - k.my_begin } + p.radius).min(len - 0.25))
                    .filter(|&clear| s_dir_old > clear - 1e-6)
                    .fold(f64::NEG_INFINITY, f64::max);
                if s_dir_now < clear {
                    let s_geom = if forward { clear } else { len - clear };
                    let t = edge.geom.tangent_at(s_geom);
                    p.pos = edge.geom.point_at(s_geom) + t.perp_left() * lat_now.clamp(-half, half);
                    let vt = p.vel.dot(t);
                    if vt * (if forward { 1.0 } else { -1.0 }) < 0.0 {
                        p.vel = p.vel - t * vt;
                    }
                    at = edge.geom.project(p.pos);
                }
            }
            // Before a crossing (waiting or committed), the body must stay off
            // the first lane strip: beside the end of a short corner edge the
            // corridor can reach out over the carriageway.
            if p.edge_idx + 1 < p.path.len() {
                let ne = &self.net.walk_edges[p.path[p.edge_idx + 1]];
                if let Some(x) = ne.crossing {
                    let fwd = p.path_from[p.edge_idx + 1] == ne.a;
                    let strip = self.first_strips[x][!fwd as usize];
                    let (start, t) = if fwd { (ne.geom.first(), ne.geom.start_dir()) } else { (ne.geom.last(), -ne.geom.end_dir()) };
                    // Only beside the crossing start: further back on a
                    // slanted sidewalk the offset along `t` is not a step
                    // onto the carriageway (it pushed people sideways).
                    let beside = (p.pos - start).dot(t.perp_left()).abs() <= ne.width / 2.0 + p.radius
                        && p.pos.distance(start) <= strip + ne.width + edge.width;
                    if strip.is_finite() && beside {
                        let excess = (p.pos - start).dot(t) - (strip - p.radius - 0.05).max(0.0);
                        if excess > 0.0 {
                            p.pos = p.pos - t * excess;
                            let vt = p.vel.dot(t);
                            if vt > 0.0 {
                                p.vel = p.vel - t * vt;
                            }
                            at = edge.geom.project(p.pos);
                        }
                    }
                }
            }
            // Off a crossing, these rules make nobody faster than a person
            // walks: who comes around a corner can be outside the corridor of
            // the next edge, or past its stop line, and walks there.
            let way = p.pos - start;
            if edge.crossing.is_none() && way.length() > vmax * dt + 1e-9 {
                p.pos = start + way * (vmax * dt / way.length());
                at = edge.geom.project(p.pos);
            }
            p.held = hold[i].is_some();
            let waits = p.held || p.standing || matches!(p.state, PedState::Waiting { .. });
            let s_new = at.0;
            let progress = if forward { s_new - s_dir_old } else { edge.geom.length() - s_new - s_dir_old };
            p.slow_time = if waits {
                0.0
            } else if progress > 0.2 * p.v_pref * dt {
                (p.slow_time - dt).max(0.0)
            } else {
                (p.slow_time + dt).min(2.0 * SQUEEZE_AFTER)
            };
            // Hard stop at a held strip edge.
            if let Some(st) = hold[i] {
                let (s_now, lat_now) = at;
                let s_dir_now = if forward { s_now } else { edge.geom.length() - s_now };
                if s_dir_now > st {
                    let s_geom = if forward { st } else { edge.geom.length() - st };
                    let t = edge.geom.tangent_at(s_geom);
                    p.pos = edge.geom.point_at(s_geom) + t.perp_left() * lat_now;
                    let vt = p.vel.dot(t);
                    if vt * (if forward { 1.0 } else { -1.0 }) > 0.0 {
                        p.vel = p.vel - t * vt;
                    }
                    at = edge.geom.project(p.pos);
                }
            }
            match stand[i] {
                // (Not all look exactly across the street.)
                Some((_, across)) => {
                    let own = keyed_u01(self.seed, stream::PED_SIDE, p.key, 1) - 0.5;
                    p.turn_to(across.unwrap_or(p.facing) + if across.is_some() { own } else { 0.0 }, TURN_STANDING * dt);
                }
                None if p.vel.length() > TURN_SPEED => p.turn_to(p.vel.angle(), TURN_WALKING * dt),
                None => {}
            }
            frames[i].2 = if forward { at.0 } else { edge.geom.length() - at.0 };
        }
        // Edge transitions and arrivals.
        for (i, &pid) in ids.iter().enumerate() {
            let mut frame = frames[i];
            loop {
                let p = &self.peds[pid];
                let (e, fwd, s_dir, _) = frame;
                let we = &self.net.walk_edges[e];
                let len = we.geom.length();
                // End reached: by arc length, or by distance to the end node
                // (on short corner edges the projection can stay at the start
                // while crowd forces hold the pedestrian beside the end).
                let end_pos = self.net.walk_nodes[if fwd { we.b } else { we.a }].pos;
                if s_dir < len - 0.3 && p.pos.distance(end_pos) > (we.width / 2.0).max(0.6) {
                    break;
                }
                if p.edge_idx + 1 >= p.path.len() {
                    // Arrived. (A pedestrian bound for a transit stop joins it
                    // through the stop's own passenger demand.)
                    self.peds[pid].alive = false;
                    self.free_ped_from = self.free_ped_from.min(pid);
                    self.stats.ped_arrived += 1;
                    break;
                }
                let ne = p.path[p.edge_idx + 1];
                if let Some(x) = self.net.walk_edges[ne].crossing {
                    if p.committed != Some(x) {
                        break; // wait at the kerb
                    }
                }
                // A lane strip that begins at the kerb line leaves no place to
                // stand on the crossing before it: stay at the kerb until the
                // strip is clear.
                let nwe = &self.net.walk_edges[ne];
                if let Some(x) = nwe.crossing {
                    let nfwd = p.path_from[p.edge_idx + 1] == nwe.a;
                    let nlen = nwe.geom.length();
                    let busy = self.net.crossings[x].conflicts.iter().any(|k| {
                        STRIP_CLASSES.iter().any(|&class| {
                            let (b, e) = k.my_part(class);
                            let zb = if nfwd { b } else { nlen - e };
                            zb < p.radius + KERB_STEP && self.strip_busy(p, k, class, nlen, nfwd, 0.0)
                        })
                    });
                    if busy {
                        break;
                    }
                }
                let leaving_crossing = self.net.walk_edges[e].crossing.is_some();
                let p = &mut self.peds[pid];
                p.edge_idx += 1;
                if leaving_crossing {
                    p.violator = false;
                }
                if self.net.walk_edges[ne].crossing.is_some() {
                    p.state = PedState::Crossing { crossing: self.net.walk_edges[ne].crossing.unwrap() };
                    p.committed = None;
                } else {
                    p.state = PedState::Walking;
                }
                frame = self.ped_edge_frame(&self.peds[pid]);
            }
            frames[i] = frame;
        }
        (self.ped_ids, self.ped_frames) = (ids, frames);
    }

    /// Signal detection for all groups, then advance the controllers.
    pub(crate) fn update_signals(&mut self, dt: f64) {
        let ng = self.net.signal_groups.len();
        self.signals.sync_groups(&self.net);
        let mut d = vec![GroupDemand::default(); ng];
        // (A signal with fixed times does not look at the traffic.)
        let adapts = self.signals.controllers.iter().filter(|c| !matches!(c.mode, ControlMode::FixedTime));
        let mut asks = vec![false; ng];
        adapts.flat_map(|c| &c.phases).flat_map(|p| &p.groups).for_each(|&g| asks[g] = true);
        for g in (0..ng).filter(|&g| asks[g]) {
            let def = &self.net.signal_groups[g];
            for &c in &def.connectors {
                let from = self.net.lanes[c].from_lane.unwrap();
                let to = self.net.lanes[c].to_lane.unwrap();
                let flen = self.net.lanes[from].length;
                let mut q_in = 0.0;
                for o in &self.occ[from] {
                    if !o.main || self.vehicles[o.veh].plan_next != Some(c) {
                        continue;
                    }
                    let dist = flen - o.pos;
                    let w = &self.vehicles[o.veh];
                    if dist < 150.0 {
                        d[g].vehicles += 1;
                        q_in += 1.0;
                    }
                    if dist < 40.0 {
                        d[g].in_passage_zone = true;
                    }
                    if let Some(t) = &w.transit {
                        // Arrival estimate from the current speed with the
                        // driver's acceleration up to the desired speed, so a
                        // bus or tram that waits in the queue also asks.
                        // A bus that dwells at a near-side stop asks only
                        // when its doors close (it leaves soon after).
                        let v_des = w.driver.desired_speed(self.net.lanes[from].speed_limit);
                        // A bus with its next stop still ahead on this
                        // lane stops there first: it asks after the stop.
                        let stop_ahead = self.lines[t.line].stops.get(t.next_stop).is_some_and(|&st| {
                            let st = &self.stops[st];
                            st.lane == from && st.pos > o.pos - 2.5
                        });
                        let dwell_left = match &t.dwell {
                            None if stop_ahead => None,
                            None => Some(0.0),
                            Some(dw) => match dw.phase {
                                DwellPhase::Opening | DwellPhase::Exchange => None,
                                DwellPhase::Closing => Some((self.params.transit.door_open_close / 2.0 - dw.timer).max(0.0)),
                                // Out of a bay only once there is a gap.
                                DwellPhase::Leaving => self.bay_exit_safe(o.veh).then_some(0.0),
                            },
                        };
                        let eta = dwell_left.map(|wait| wait + time_to_cover(dist, w.v, w.driver.idm_a, v_des));
                        if self.lines[t.line].signal_priority && eta.is_some_and(|e| e < 20.0) {
                            d[g].transit = true;
                        }
                    }
                }
                let q_out = self.occ[to].iter().filter(|o| o.main && o.pos < 150.0).count() as f64;
                d[g].pressure += q_in - q_out;
            }
            // Meso vehicles due at the link end for a movement of the group.
            let mut seen: Vec<(usize, usize)> = Vec::new();
            for &c in &def.connectors {
                let cl = &self.net.lanes[c];
                let (Some(a), Some(b)) = (self.net.lanes[cl.from_lane.unwrap()].link, self.net.lanes[cl.to_lane.unwrap()].link) else {
                    continue;
                };
                if seen.contains(&(a, b)) {
                    continue;
                }
                seen.push((a, b));
                for (soon, passage) in self.meso_due(a, b, cl.modes) {
                    if soon {
                        d[g].vehicles += 1;
                        d[g].pressure += 1.0;
                    }
                    if passage {
                        d[g].in_passage_zone = true;
                    }
                }
            }
            for &x in &def.crossings {
                d[g].peds += self.crossing_occ[x].iter().filter(|p| p.waiting).count() as u32;
            }
            d[g].pressure += 0.5 * d[g].peds as f64;
        }
        self.siren_demand(&mut d);
        self.signals.step(dt, &d);
    }
}
