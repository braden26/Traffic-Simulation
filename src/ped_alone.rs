//! People far from the next corner of a straight sidewalk. Most of a large
//! crowd is there. Nothing of a crossing concerns them, and where nobody sees
//! them (`set_ped_detail`) they do not avoid each other: one short step in
//! place of all the rules of `ped_sim`, with the same result.

use crate::geom::Vec2;
use crate::network::{Network, PathRef, WalkNodeId};
use crate::ped_sim::{CLOSE, PED_LOOK, SQUEEZE_AFTER, SQUEEZE_SPEED, TURN_SPEED};
use crate::pedestrian::{weidmann_factor, Ped, PedState};
use crate::rng::{keyed_u01, stream};
use crate::sim::Simulation;

/// A straight sidewalk between two walk nodes.
#[derive(Clone, Copy, Debug)]
pub(crate) struct WalkLine {
    a: WalkNodeId,
    from: Vec2,
    dir: Vec2,
    length: f64,
    width: f64,
}

/// Place of somebody on a [`WalkLine`].
struct Place {
    forward: bool,
    /// Metres walked on it.
    done: f64,
    /// Metres to the left of its middle (in the direction of the line).
    lat: f64,
}

/// Points this near (m) to the line between its ends make no bend.
const STRAIGHT: f64 = 0.01;

/// The lines by walk edge: None for a crossing, and for one with bends.
pub(crate) fn walk_lines(net: &Network) -> Vec<Option<WalkLine>> {
    let line = |e: &crate::network::WalkEdge| {
        let (from, to) = (e.geom.first(), e.geom.last());
        let dir = (to - from).normalized();
        let straight =
            e.geom.points().iter().all(|&p| dir.cross(p - from).abs() < STRAIGHT) && to.distance(from) > e.geom.length() - STRAIGHT;
        (e.crossing.is_none() && straight).then(|| WalkLine { a: e.a, from, dir, length: e.geom.length(), width: e.width })
    };
    net.walk_edges.iter().map(line).collect()
}

/// Per crossing: metres to the first strip of a lane, from each of its ends.
pub(crate) fn first_strips(net: &Network) -> Vec<[f64; 2]> {
    let strips = |c: &crate::network::Crossing| {
        let lanes = c.conflicts.iter().filter(|k| matches!(k.other, PathRef::Lane(_)));
        lanes.fold([f64::INFINITY; 2], |[a, b], k| [a.min(k.my_begin), b.min(c.length - k.my_end)])
    };
    net.crossings.iter().map(strips).collect()
}

impl WalkLine {
    /// Where `p` is on it, when the next corner is still far.
    fn place(&self, p: &Ped) -> Option<Place> {
        let x = p.pos - self.from;
        let (s, lat) = (x.dot(self.dir), self.dir.cross(x));
        let forward = p.path_from[p.edge_idx] == self.a;
        let done = if forward { s } else { self.length - s };
        // (Drivers look at people less than 3 m or 2 s from the kerb.)
        let far = self.length - done > 1.0 + (2.0 * p.v_pref).max(3.0);
        (far && done > 0.5 && p.committed.is_none()).then_some(Place { forward, done, lat })
    }
}

impl Simulation {
    /// Move the people whom nobody sees and who are far from the next corner
    /// by one step. `ped_ids` and `ped_frames` get the others, for the rest of
    /// this step.
    pub(crate) fn walk_alone(&mut self, dt: f64) {
        let mut others = std::mem::take(&mut self.ped_ids);
        others.clear();
        let pp = &self.params.pedestrian;
        let free = weidmann_factor(1.0 / (std::f64::consts::PI * CLOSE * CLOSE), pp);
        let (tau, seed, left_hand) = (pp.relaxation_time, self.seed, self.net.left_hand_traffic);
        let all_seen = self.ped_detail.is_none();
        for id in 0..self.peds.len() {
            let p = &self.peds[id];
            if !p.alive {
                continue;
            }
            if all_seen {
                others.push(id);
                continue;
            }
            // (Those near the detail area are seen from there.)
            let alone = p.state == PedState::Walking && !p.held && !self.ped_in_detail(p.pos, pp.neighbour_radius);
            let line = self.walk_lines[p.path[p.edge_idx]].filter(|_| alone);
            let Some((l, at)) = line.and_then(|l| Some((l, l.place(p)?))) else {
                others.push(id);
                continue;
            };
            let p = &mut self.peds[id];
            let half = (l.width / 2.0 - p.radius).max(0.0);
            let side = if at.forward == left_hand { 1.0 } else { -1.0 };
            let lat = side * half * (0.1 + 0.8 * keyed_u01(seed, stream::PED_SIDE, p.key, 0));
            let (along, left) = (l.dir * if at.forward { 1.0 } else { -1.0 }, l.dir.perp_left());
            let squeeze = ((p.slow_time - SQUEEZE_AFTER) / SQUEEZE_AFTER).clamp(0.0, 1.0);
            let speed = p.v_pref * free.max(SQUEEZE_SPEED * squeeze);
            let dir = (along * PED_LOOK + left * (lat - at.lat)).normalized();
            p.vel = p.vel + (dir * speed - p.vel) * (dt / tau);
            let (v, most) = (p.vel.length(), 1.5 * p.v_pref);
            if v > most {
                p.vel = p.vel * (most / v);
            }
            let start = p.pos;
            p.pos = p.pos + p.vel * dt;
            // The body stays on the sidewalk (or walks there from a corner).
            let now = left.dot(p.pos - l.from);
            if now.abs() > half {
                p.pos = p.pos - left * (now - now.clamp(-half, half));
                let step = p.pos - start;
                if step.length() > most * dt + 1e-9 {
                    p.pos = start + step * (most * dt / step.length());
                }
                let out = left * now.signum();
                p.vel = p.vel - out * p.vel.dot(out).max(0.0);
            }
            p.standing = false;
            if p.vel.length() > TURN_SPEED {
                p.facing = p.vel.angle();
            }
            let way = along.dot(p.pos - l.from) + if at.forward { 0.0 } else { l.length } - at.done;
            p.slow_time = if way > 0.2 * p.v_pref * dt { (p.slow_time - dt).max(0.0) } else { (p.slow_time + dt).min(2.0 * SQUEEZE_AFTER) };
        }
        let mut frames = std::mem::take(&mut self.ped_frames);
        frames.clear();
        frames.extend(others.iter().map(|&i| self.ped_edge_frame(&self.peds[i])));
        (self.ped_ids, self.ped_frames) = (others, frames);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::network::{LaneSpec, NodeControl};
    use crate::params::Params;
    use crate::scenarios::grid;
    use crate::signals::ControlMode;

    /// Somebody with nobody near walks in the same way, seen or not.
    #[test]
    fn the_short_step_gives_the_same_walk() {
        let g = grid(2, 1, 150.0, NodeControl::Signal, vec![LaneSpec::road()], ControlMode::FixedTime, Params::default(), 1);
        let mut seen = g.sim;
        let nodes = seen.net.walk_nodes.len();
        let mut short = 0;
        for k in 0..12 {
            seen.peds.clear();
            seen.free_ped_from = 0;
            let (from, to) = (k * 5 % nodes, (k * 11 + 7) % nodes);
            if seen.spawn_ped(from, to, None).is_none() {
                continue;
            }
            let mut alone = seen.clone();
            alone.set_ped_detail(Some((Vec2::new(1e9, 1e9), Vec2::new(1e9, 1e9))));
            for _ in 0..1200 {
                seen.step();
                alone.step();
                short += (alone.peds[0].alive && alone.ped_ids.is_empty()) as usize;
                let (a, b) = (&seen.peds[0], &alone.peds[0]);
                assert_eq!((a.alive, a.edge_idx, a.committed), (b.alive, b.edge_idx, b.committed), "walk {k}, t {}", seen.time);
                assert!(
                    a.pos.distance(b.pos) < 1e-6 && (a.vel - b.vel).length() < 1e-6,
                    "walk {k}, t {}: {:?} {:?}",
                    seen.time,
                    a.pos,
                    b.pos
                );
                assert!((a.slow_time - b.slow_time).abs() < 1e-9);
            }
        }
        assert!(short > 1000, "{short} short steps");
    }
}
