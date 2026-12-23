//! Swept paths of long trucks and buses at junctions (see
//! `network::Lane::swept`). On a tight turn the middle of a long body cuts
//! the inside of the curve, into the opposite lane or over a stop line,
//! further than the conflict areas (lane widths) reach. Rules:
//!
//! - a heavy vehicle commits to a connector only when no road user is in, or
//!   committed to, a swept zone of it at a time that overlaps its own;
//! - a road user commits to a connector only when no committed heavy vehicle
//!   sweeps its path at an overlapping time;
//! - a road user that comes to a stop line inside a swept zone waits before
//!   the zone while a committed heavy vehicle has not passed (as a driver
//!   stops short to let a turning truck through), and heavy and other road
//!   users on connectors stop before a swept zone that is in use (the same
//!   safety net as for conflict areas).
use super::Simulation;
use crate::geom::Vec2;
use crate::junction::Window;
use crate::network::{boxes_overlap, LaneId, PathRef, SweptZone};
use crate::snapshot::vehicle_pose;
use crate::vehicle::VehicleId;

/// Time (s) that a heavy vehicle stands in a junction before a swept zone
/// that is in use before its driver looks if there is room to go past.
const SQUEEZE_WAIT: f64 = 5.0;

impl Simulation {
    /// Heavy users of connector `c` that are on it or committed to it and
    /// whose body has not yet passed the zone end `end`, other than `id`.
    fn heavy_sweepers(&self, c: LaneId, end: f64, id: VehicleId) -> impl Iterator<Item = VehicleId> + '_ {
        self.users_of_connector(c).into_iter().filter(move |&u| {
            let w = &self.vehicles[u];
            u != id
                && w.driver.heavy
                && (w.committed == Some(c) || self.dist_to_connector(u, c).is_some_and(|d| d <= 0.0))
                && self.dist_to_connector(u, c).is_some_and(|d| d + end + w.driver.length > 0.0)
        })
    }

    /// Road lane `lane` ends at the junction of connector `c`.
    fn lane_enters(&self, lane: LaneId, c: LaneId) -> bool {
        let l = &self.net.lanes[lane];
        l.link.is_some_and(|k| Some(self.net.links[k].to) == self.net.lanes[c].node)
    }

    /// Commit check for vehicle `id` on connector `c` (see module notes).
    pub(crate) fn swept_clear(&self, id: VehicleId, c: LaneId) -> bool {
        let h = self.params.junction.conflict_headway;
        // Committed heavy vehicles that sweep my path.
        for &(hc, i) in &self.net.lanes[c].swept_by {
            let z = &self.net.lanes[hc].swept[i];
            let Some(mine) = self.vehicle_window(id, c, z.other_begin, z.other_end, true) else { continue };
            for u in self.heavy_sweepers(hc, z.my_end, id) {
                if self.vehicle_window(u, hc, z.my_begin, z.my_end, false).is_some_and(|w| w.overlaps(&mine, h)) {
                    return false;
                }
            }
        }
        if !self.vehicles[id].driver.heavy {
            return true;
        }
        // My own swept zones.
        for z in &self.net.lanes[c].swept {
            let Some(mine) = self.vehicle_window(id, c, z.my_begin, z.my_end, true) else { continue };
            if !self.swept_zone_free(id, z, &mine, h) {
                return false;
            }
        }
        true
    }

    /// No road user other than `id` is in the other path's part of zone `z`
    /// at a time that overlaps `mine`.
    fn swept_zone_free(&self, id: VehicleId, z: &SweptZone, mine: &Window, h: f64) -> bool {
        let o = z.other;
        if self.path_occupied(PathRef::Lane(o), z.other_begin, z.other_end, id) {
            return false;
        }
        if self.net.lanes[o].is_connector() {
            // Committed users of the other connector.
            return !self.users_of_connector(o).into_iter().any(|u| {
                u != id
                    && self.vehicles[u].committed == Some(o)
                    && self.vehicle_window(u, o, z.other_begin, z.other_end, true).is_some_and(|w| w.overlaps(mine, h))
            });
        }
        // A road lane: a vehicle behind the zone that cannot stop before it
        // with its comfortable deceleration and arrives before I leave.
        !self.occ[o].iter().any(|q| {
            if q.veh == id || !q.main || q.pos > z.other_begin {
                return false;
            }
            let v = &self.vehicles[q.veh];
            let d = z.other_begin - q.pos;
            let cannot_stop = q.v * q.v > 2.0 * v.driver.idm_b * d.max(0.01);
            cannot_stop && d / q.v.max(0.1) < mine.t_out + h
        })
    }

    /// Vehicle `id` and heavy vehicle `u` have both committed, each to a
    /// path that sweeps the lane of the other: the one that is past its stop
    /// line goes first, or the lower id. (If both waited before the zone of
    /// the other, they would stand there for ever.)
    fn goes_before(&self, id: VehicleId, u: VehicleId) -> bool {
        let (v, w) = (&self.vehicles[id], &self.vehicles[u]);
        let to_line = self.net.lanes[w.lane].length - self.net.lanes[w.lane].stop_back - w.s;
        if w.committed != w.plan_next || to_line <= 0.0 {
            return false;
        }
        // It stands behind another vehicle, which can be waiting for me.
        if w.v < 0.1 && self.occ[w.lane].iter().any(|o| o.main && o.veh != u && o.pos > w.s) {
            return true;
        }
        let Some(c) = v.committed.filter(|_| v.driver.heavy) else { return false };
        id < u && self.net.lanes[c].swept.iter().any(|z| z.other == w.lane)
    }

    /// The body of vehicle `id`, which stands on connector `lane`, can pass
    /// swept zone `z` without a touch of the road users that stand in it.
    /// (The zone is that of the longest body and of whole lane widths.)
    fn squeezes_past(&self, id: VehicleId, lane: LaneId, z: &SweptZone) -> bool {
        const CLEAR: f64 = 0.3;
        const STEP: f64 = 0.5;
        let v = &self.vehicles[id];
        if v.lane != lane || v.stuck_time < SQUEEZE_WAIT {
            return false;
        }
        let l = &self.net.lanes[lane];
        let Some(to) = l.to_lane else { return false };
        // Point of my path, `x` metres from the start of this connector.
        let at = |x: f64| {
            if x > l.length {
                return self.net.lane_pose(to, (x - l.length).min(self.net.lanes[to].length), 0.0).0;
            }
            let (mut q, mut x) = (lane, x);
            for t in v.tail.iter().flatten() {
                if x >= 0.0 {
                    break;
                }
                x += self.net.lanes[*t].length;
                q = *t;
            }
            self.net.lane_pose(q, x.max(0.0), 0.0).0
        };
        let bodies: Vec<_> = self.occ[z.other]
            .iter()
            .filter(|o| o.veh != id && o.pos > z.other_begin && o.pos - o.len < z.other_end)
            .map(|o| (o.v, vehicle_pose(self, &self.vehicles[o.veh]), &self.vehicles[o.veh].driver))
            .collect();
        if bodies.iter().any(|b| b.0 > 0.1) {
            return false;
        }
        let end = z.my_end + v.driver.length;
        let steps = ((end - v.s) / STEP).ceil().max(0.0) as usize;
        (0..=steps).all(|k| {
            let x = v.s + k as f64 * STEP;
            let (front, rear) = (at(x), at(x - v.driver.length));
            let (mid, axis) = ((front + rear) * 0.5, (front - rear).normalized());
            bodies.iter().all(|&(_, (p, h), d)| {
                !boxes_overlap(mid, axis, v.driver.length, v.driver.width + 2.0 * CLEAR, p, Vec2::new(h.cos(), h.sin()), d.length, d.width)
            })
        })
    }

    /// The front of vehicle `id` at `pos` of road lane `lane` is past the
    /// start of a swept zone that a committed heavy vehicle has not passed:
    /// it is too late to change into that lane.
    pub(crate) fn swept_at(&self, id: VehicleId, lane: LaneId, pos: f64) -> bool {
        pos > self.swept_from(id, lane)
    }

    /// Start of the first swept zone over the end of road lane `lane` that a
    /// committed heavy vehicle (not `id`) has not passed (infinite: none).
    pub(crate) fn swept_from(&self, id: VehicleId, lane: LaneId) -> f64 {
        let zones = self.net.lanes[lane].swept_by.iter().filter(|&&(hc, _)| self.lane_enters(lane, hc));
        zones
            .map(|&(hc, i)| (hc, &self.net.lanes[hc].swept[i]))
            .filter(|(hc, z)| self.heavy_sweepers(*hc, z.my_end, id).next().is_some())
            .fold(f64::INFINITY, |s, (_, z)| s.min(z.other_begin))
    }

    /// Stop point (distance from the start of lane `lane`) for vehicle `id`
    /// with front at `pos` (None: not on this lane yet) because of a swept
    /// zone over or on `lane` that is in use; None if it may go on.
    pub(crate) fn swept_stop(&self, id: VehicleId, lane: LaneId, pos: Option<f64>) -> Option<f64> {
        let l = &self.net.lanes[lane];
        let mut stop: Option<f64> = None;
        let mut add = |s: f64| stop = Some(stop.map_or(s, |t: f64| t.min(s)));
        for &(hc, i) in &l.swept_by {
            let z = &self.net.lanes[hc].swept[i];
            if pos.is_some_and(|p| p > z.other_begin) {
                continue;
            }
            if l.is_connector() {
                // Safety net: a heavy body in the zone now.
                let busy = self.occ[hc].iter().any(|q| {
                    q.veh != id && !q.diverge && self.vehicles[q.veh].driver.heavy && q.pos > z.my_begin && q.pos - q.len < z.my_end
                });
                if busy {
                    add(z.other_begin);
                }
            } else if self.lane_enters(lane, hc) && self.heavy_sweepers(hc, z.my_end, id).any(|u| !self.goes_before(id, u)) {
                // A lane into the junction (a zone over its end). Over the
                // start of a lane out of it, the road users come from
                // connectors, whose own swept zones apply.
                add(z.other_begin);
            }
        }
        if l.is_connector() && self.vehicles[id].driver.heavy {
            for z in &l.swept {
                if pos.is_some_and(|p| p > z.my_begin) || z.my_begin < 0.0 {
                    continue;
                }
                if self.path_occupied(PathRef::Lane(z.other), z.other_begin, z.other_end, id) && !self.squeezes_past(id, lane, z) {
                    add(z.my_begin);
                }
            }
        }
        stop
    }
}
