//! Junction permission ("commit") logic.
//!
//! Every vehicle must commit to a connector before it enters it. Until then
//! it has a virtual stopped leader at the stop line (pass 4 Section 1). A
//! commit needs, in order:
//!
//! 1. signal: green, or yellow with the driver's go decision, or turn on red
//!    where the region allows it (pass 5 Section 3.1);
//! 2. stop sign: the vehicle has stopped at the line; all-way stop: first come,
//!    first served among conflicting movements;
//! 3. "do not block the box": space on the exit lane (baseline 4.1);
//! 4. conflict areas: no overlap with the time windows of committed road users
//!    on any conflicting path, and, where this movement yields, an accepted
//!    gap to approaching priority users (HCM critical headway t_c);
//! 5. follow-up headway t_f after the previous vehicle of a yielding movement.
//!
//! The longest-waiting vehicle at a node gets a deadlock token after
//! `deadlock_wait` s: it ignores stopped priority foes (baseline 4.1, pass 5
//! Section 3.3, "oldest wait goes first").

use crate::car_following::time_to_cover;
use crate::lane_sim::QUEUE_SPEED;
use crate::network::{modes, Conflict, ConflictKind, CrossingControl, LaneId, NodeControl, PathRef, Sign, Turn};
use crate::rng::{keyed_u01, stream};
use crate::signals::Aspect;
use crate::sim::{Occ, Simulation};
use crate::vehicle::{VehicleClass, VehicleId};

/// A turning car that waits for people on the crosswalk of its exit road
/// stops this far (m) before it [D].
const WAIT_BEFORE_CROSSING: f64 = 1.0;
/// Slower than this (m/s) a car in the junction after its green has waited.
const SLOW_IN_JUNCTION: f64 = 3.0;
/// Least way (m) into the junction for that: with less it waits at the line.
const LEAST_ADVANCE: f64 = 2.0;

/// Distance (m) up to which a stopped priority vehicle before a merge
/// counts as queued for the shared lane.
const QUEUED_FOE_RANGE: f64 = 15.0;

/// Request distance floor (m) of a movement that gives way.
const YIELD_REQUEST_FLOOR: f64 = 3.0;

/// Distance (m) to its connector of a vehicle that stands at the lane end.
const AT_LINE: f64 = 1e-6;

/// Time window during which a road user occupies a conflict area (s from now).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Window {
    pub t_in: f64,
    pub t_out: f64,
}

impl Window {
    pub(crate) fn overlaps(&self, o: &Window, h: f64) -> bool {
        self.t_in < o.t_out + h && o.t_in < self.t_out + h
    }
}

/// Wait at the line (s) after which the first vehicle of a permissive turn
/// may still go on amber (a "sneaker", HCM).
const SNEAKER_WAIT: f64 = 5.0;

/// Distance (m) to the junction from which a standing vehicle waits for it
/// (more where the stop line is further back).
const WAIT_RANGE: f64 = 8.0;

/// Waiting time (s) at a signal after which a driver gets the last free
/// place in the lane after the junction: about two cycles [D].
const STARVED_WAIT: f64 = 180.0;

/// Wait at the line (s) after which a vehicle that yields at a merge gets
/// the next turn from the priority stream (zipper courtesy).
const MERGE_COURTESY_WAIT: f64 = 12.0;

/// A rider within this lateral distance (m) of its kerb position may turn to
/// the near side without waiting for the kerb side to clear [D].
const NEAR_TURN_KERB_TOLERANCE: f64 = 0.3;

impl Simulation {
    /// Distance from the vehicle front to the start of connector `c`
    /// (0 if the vehicle is already on it), or None if not approaching it.
    pub(crate) fn dist_to_connector(&self, id: VehicleId, c: LaneId) -> Option<f64> {
        let v = &self.vehicles[id];
        if v.lane == c {
            return Some(-v.s);
        }
        // Body still over `c`: the front has moved on, the tail has not.
        // (Same walk as the occupancy index: stop once the rear is on a lane.)
        let mut front = v.s;
        let mut rear = v.s - v.driver.length;
        for t in v.tail.iter().flatten() {
            if rear >= 0.0 {
                break;
            }
            let tl = self.net.lanes[*t].length;
            front += tl;
            rear += tl;
            if *t == c {
                return Some(-front);
            }
        }
        // Lane-change shadow in the lane being left.
        if v.lc_from == Some(c) {
            return Some(-self.net.map_pos(v.lane, v.s, c));
        }
        let from = self.net.lanes[c].from_lane?;
        if v.lane == from && v.plan_next == Some(c) {
            // More than 0 also with the front exactly at the lane end (a car
            // put down there): 0 or less means on the connector, and nobody
            // would ever go past a car that is taken to be on it and waits.
            return Some((self.net.lanes[from].length - v.s).max(AT_LINE));
        }
        None
    }

    /// Occupancy window of vehicle `id` for the zone [b, e] on connector `c`.
    /// `fast` = optimistic (earliest arrival) estimate.
    pub(crate) fn vehicle_window(&self, id: VehicleId, c: LaneId, b: f64, e: f64, fast: bool) -> Option<Window> {
        let v = &self.vehicles[id];
        let d0 = self.dist_to_connector(id, c)?;
        let d_in = d0 + b;
        let d_out = d0 + e + v.driver.length;
        if d_out <= 0.0 {
            return None; // already past the zone
        }
        let vmax = v.driver.desired_speed(self.net.lanes[c].limit_for(v.class)).max(v.v);
        let a = v.driver.idm_a;
        let t_in = if d_in <= 0.0 { 0.0 } else { time_to_cover(d_in, v.v, if fast { a } else { 0.5 * a }, vmax) };
        // The exit time is always the slow estimate (conservative).
        let t_out = time_to_cover(d_out, v.v, 0.5 * a, vmax).max(t_in);
        Some(Window { t_in, t_out })
    }

    /// Vehicles relevant to a connector path: on it (not yet past the zone end)
    /// or approaching it on its from-lane with it as their plan.
    pub(crate) fn users_of_connector(&self, c: LaneId) -> Vec<VehicleId> {
        // Every body on `c` (main entries, tails and lane-change shadows).
        let mut out: Vec<VehicleId> = Vec::new();
        for o in &self.occ[c] {
            if !o.diverge && !out.contains(&o.veh) {
                out.push(o.veh);
            }
        }
        if let Some(from) = self.net.lanes[c].from_lane {
            // Front to back. Vehicles queued behind a stopped, uncommitted
            // vehicle cannot arrive before it moves: leave them out (their free
            // arrival estimate would be false and could block foes for ever).
            let jp = &self.params.junction;
            for o in &self.occ[from] {
                if !o.main {
                    continue;
                }
                let w = &self.vehicles[o.veh];
                if w.plan_next == Some(c) {
                    out.push(o.veh);
                }
                // (Micro-vehicles too: the vehicles behind a stopped bicycle
                // are its users only once it moves; their own commit check
                // still protects any that pass it.)
                if w.committed.is_none() && w.v < jp.stop_speed.max(1.0) {
                    break;
                }
            }
        }
        out
    }

    pub(crate) fn junction_permissions(&mut self, dt: f64) {
        let jp = self.params.junction.clone();
        // Waiting times and deadlock tokens.
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive {
                continue;
            }
            let near_line = match v.plan_next {
                Some(c) if self.net.lanes[c].is_connector() && v.committed.is_none() => {
                    let l = &self.net.lanes[v.lane];
                    l.length - v.s < WAIT_RANGE.max(l.stop_back + 2.0)
                }
                _ => false,
            };
            let stopped = v.v < jp.stop_speed;
            let v = &mut self.vehicles[id];
            if near_line && stopped {
                v.wait_time += dt;
            } else if !near_line {
                v.wait_time = 0.0;
            }
        }
        let mut best: Vec<Option<(f64, VehicleId)>> = vec![None; self.net.nodes.len()];
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive || v.wait_time < jp.deadlock_wait {
                continue;
            }
            let Some(c) = v.plan_next else { continue };
            let Some(node) = self.net.lanes[c].node else { continue };
            // At a signal only a vehicle with a green aspect can hold the token
            // (e.g. two opposing permissive turns that each yield to the other).
            if let Some(g) = self.net.lanes[c].signal_group {
                if self.signals.aspect(g) != Aspect::Green {
                    continue;
                }
            }
            // A vehicle that cannot go, or that is behind another one, cannot
            // use the token (it would hold it while the vehicles that could
            // move wait for it).
            if best[node].is_none_or(|(w, _)| v.wait_time > w) && !self.behind_uncommitted(id) && !self.cannot_go(id, c) {
                best[node] = Some((v.wait_time, id));
            }
        }
        self.token = best.iter().map(|b| b.map(|(_, id)| id)).collect();

        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive {
                continue;
            }
            let v = &self.vehicles[id];
            let lane = &self.net.lanes[v.lane];
            if lane.is_connector() {
                continue;
            }
            let Some(c) = v.plan_next else { continue };
            if !self.net.lanes[c].is_connector() {
                continue;
            }
            let d = lane.length - v.s;
            // Stop line set back for swept paths (`Lane::stop_back`).
            let stop_back = lane.stop_back;
            // Stop-sign bookkeeping.
            if !v.stopped_at_line && d < 3.0 + stop_back && v.v < self.stop_line_speed(id, c) {
                let t = self.time;
                let vm = &mut self.vehicles[id];
                vm.stopped_at_line = true;
                vm.stop_time = t;
            }
            let v = &self.vehicles[id];
            // A bicycle or e-scooter still part-way into its new lane (its
            // sideways move held up by traffic alongside) finishes the change
            // before the junction: its body straddles two lanes, and the
            // connector belongs to only one of them.
            if v.class.is_micro() && v.lc_from.is_some() {
                let need = if d > 0.05 { v.v * v.v / (2.0 * d) } else { f64::INFINITY };
                if !(v.v > 0.5 && need > v.driver.max_decel) {
                    if v.committed.is_some() && d > 0.0 {
                        self.vehicles[id].committed = None;
                        self.release_reservation(id);
                    }
                    continue;
                }
            }
            // A bus or a tram before its stop on this link, or a truck before
            // its delivery, stops first: a commit now would hold it in its
            // lane (it could pass a stop in the next lane) and would block
            // the others for the whole stop.
            if d > 0.0 && self.stops_before_line(id) {
                if v.committed.is_some() {
                    self.vehicles[id].committed = None;
                    self.release_reservation(id);
                }
                continue;
            }
            let mut request = self.request_distance(id);
            // A movement that gives way decides at the line (gap acceptance):
            // a slow vehicle further back in the queue does not commit, or its
            // long window and exit reservation would hold up the priority
            // stream (a roundabout ring then locks up).
            if self.net.lanes[c].gap.is_some() {
                let jp = &self.params.junction;
                request = YIELD_REQUEST_FLOOR.max(v.v * jp.request_time + v.v * v.v / (2.0 * v.driver.idm_b));
            }
            // Only the front vehicle of a queue decides: a vehicle behind an
            // uncommitted leader cannot enter first, and a commit with a free
            // arrival estimate would block foes with a false window.
            if self.behind_uncommitted(id) {
                if v.committed.is_some() && d > 0.0 {
                    self.vehicles[id].committed = None;
                    self.release_reservation(id);
                }
                continue;
            }
            if v.class.is_micro() && d > 0.0 && self.micro_must_let_pass(id, c) {
                let need = v.v * v.v / (2.0 * d.max(0.05));
                if !(v.v > 0.5 && need > v.driver.max_decel) {
                    if v.committed.is_some() {
                        self.vehicles[id].committed = None;
                        self.release_reservation(id);
                    }
                    continue;
                }
            }
            if v.class.is_micro() && d > 0.0 && self.near_turn_must_wait(id, c) {
                // One that has committed and can no longer stop comfortably
                // goes on.
                let can_stop = if v.committed == Some(c) {
                    d > 0.5 && v.v * v.v / (2.0 * (d - 0.5)) <= v.driver.idm_b
                } else {
                    v.v <= 0.5 || v.v * v.v / (2.0 * d.max(0.05)) <= v.driver.max_decel
                };
                if can_stop {
                    if v.committed.is_some() {
                        self.vehicles[id].committed = None;
                        self.release_reservation(id);
                    }
                    continue;
                }
            }
            if v.committed == Some(c) {
                // Re-check the signal for committed vehicles that have not entered.
                if !self.signal_still_ok(id, c, d) {
                    self.vehicles[id].committed = None;
                    self.release_reservation(id);
                }
                continue;
            }
            if v.committed.is_some() {
                // Plan changed after a commit (should not happen): release.
                self.vehicles[id].committed = None;
                self.release_reservation(id);
            }
            if d - stop_back > request {
                continue;
            }
            let ok = self.may_commit(id, c, d);
            if ok {
                self.vehicles[id].committed = Some(c);
                self.reserve_exit(id, c);
                let node = self.net.lanes[c].node.unwrap();
                if self.token[node] == Some(id) {
                    self.stats.deadlock_tokens += 1;
                }
            } else {
                // A vehicle that cannot physically stop before the line goes
                // anyway (the occupancy check in the connector still protects).
                let v = &self.vehicles[id];
                let need = if d > 0.05 { v.v * v.v / (2.0 * d) } else { f64::INFINITY };
                if v.v > 0.5 && need > v.driver.max_decel {
                    if self.net.lanes[c].signal_group.is_some_and(|g| self.signals.aspect(g).is_red()) {
                        self.stats.red_runs += 1;
                    }
                    self.vehicles[id].committed = Some(c);
                    self.reserve_exit(id, c);
                }
            }
        }
    }

    /// Vehicle `id` is behind one in its lane that has not committed.
    fn behind_uncommitted(&self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        self.occ[v.lane].iter().any(|o| {
            o.main
                && o.veh != id
                && o.pos > v.s
                && self.vehicles[o.veh].committed.is_none()
                && self.lat_overlap(v, v.lat, o)
                && !(o.pos - o.len < v.s && self.beside_not_ahead(v, v.lat, o))
        })
    }

    /// The vehicle is at a transit stop or a delivery, or has one ahead on its
    /// link.
    fn stops_before_line(&self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        let link = self.net.lanes[v.lane].link;
        v.transit.as_ref().is_some_and(|t| t.dwell.is_some())
            || self.next_stop_on_link(id).is_some_and(|st| v.s <= st.pos + 0.5)
            || v.delivery.as_ref().is_some_and(|d| d.until.is_some() || (Some(d.link) == link && v.s < d.s))
    }

    /// Room on the exit lane of connector `c` for vehicle `id` (do not block
    /// the box): the exit lane must have room for me after all vehicles
    /// already on it or committed to it (jam storage), and a slow vehicle at
    /// its start must leave room behind it. A moving vehicle on the exit lane
    /// that holds a commit for its own next connector has space reserved
    /// beyond it and is leaving: it does not count. (Counting it made short
    /// links, such as roundabout segments, take far fewer vehicles than they
    /// carry in motion.) Returns the free length, or None without room.
    pub(crate) fn exit_room(&self, id: VehicleId, c: LaneId) -> Option<f64> {
        let jp = &self.params.junction;
        let v = &self.vehicles[id];
        let exit = self.net.lanes[c].to_lane.unwrap();
        let need = v.driver.length + v.driver.idm_s0;
        let exit_len = self.net.lanes[exit].length;
        let used: f64 = self.occ[exit]
            .iter()
            .filter(|o| o.main)
            .filter(|o| {
                let w = &self.vehicles[o.veh];
                let Some(wc) = w.committed.filter(|_| w.v > jp.stop_speed.max(1.0)) else { return true };
                // At a signal a commit is taken back when the aspect changes
                // and the vehicle can still stop: it leaves for certain only
                // once it can no longer stop before its line. (Counting it
                // as gone earlier filled short blocks between two signals,
                // and the vehicles behind it blocked the box.)
                if self.net.lanes[wc].signal_group.is_some() {
                    let d = exit_len - o.pos;
                    return d > w.v * w.v / (2.0 * w.driver.idm_b);
                }
                false
            })
            .map(|o| o.len + self.vehicles[o.veh].driver.idm_s0)
            .sum();
        // Reservations of vehicles that are still moving count the same way:
        // they flow through, but not on a lane that ends at a signal, where
        // they can have to stop (the last of them would then stand in the
        // junction). Slow or stopped holders keep their full space.
        let flows = self.net.lanes[exit].next.iter().all(|&n| self.net.lanes[n].signal_group.is_none());
        let reserved: f64 = self.reserved_by[exit]
            .iter()
            .map(|&u| &self.vehicles[u])
            .filter(|w| w.id != id && (!flows || w.v < jp.stop_speed.max(1.0)))
            .filter_map(|w| w.reservation.map(|r| r.1))
            .sum();
        // Vehicles in the meso model on the exit link use room too.
        let meso = self.net.lanes[exit].link.map_or(0.0, |l| self.meso_used_per_lane(l));
        let free = exit_len - used - reserved - meso;
        if free < need {
            return None;
        }
        if let Some(last) = self.occ[exit].iter().min_by(|a, b| (a.pos - a.len).partial_cmp(&(b.pos - b.len)).unwrap()) {
            let rear = last.pos - last.len;
            if last.v < 2.0 && rear - self.reserved[exit] < need {
                return None;
            }
        }
        Some(free)
    }

    /// The last free place in lane `n` is for a driver at the junction before
    /// it that several green lights did not let in (see `STARVED_WAIT`):
    /// vehicle `id` does not take it with a lane change.
    pub(crate) fn place_is_kept(&self, id: VehicleId, n: LaneId) -> bool {
        let need = |v: &crate::vehicle::Vehicle| v.driver.length + v.driver.idm_s0;
        self.net.lanes[n].prev.iter().any(|&c| {
            let conn = &self.net.lanes[c];
            if conn.signal_group.is_none() {
                return false;
            }
            let Some(from) = conn.from_lane else { return false };
            let Some(first) = self.occ[from].iter().find(|o| o.main) else { return false };
            let w = &self.vehicles[first.veh];
            w.id != id
                && w.plan_next == Some(c)
                && w.committed.is_none()
                && w.v < 0.5
                && w.wait_time > STARVED_WAIT
                && self.exit_room(w.id, c).is_none_or(|free| free < need(w) + need(&self.vehicles[id]))
        })
    }

    /// Vehicle `id` cannot enter connector `c` now, whatever the vehicles that
    /// wait at the other lines do: there is no room after it, or someone is in
    /// the area that a truck or a bus sweeps there, or a rider has to let the
    /// one beside it go first.
    pub(crate) fn cannot_go(&self, id: VehicleId, c: LaneId) -> bool {
        let v = &self.vehicles[id];
        self.exit_room(id, c).is_none()
            || (v.driver.heavy && !self.swept_clear(id, c))
            || (v.class.is_micro() && (self.micro_must_let_pass(id, c) || self.near_turn_must_wait(id, c)))
    }

    /// Two riders side by side in one lane whose paths through the junction
    /// cross (the outer one turns towards the kerb, or the inner one turns
    /// across): the one that turns across the other's path waits at the line
    /// until the other has gone. When both cross, the lower id goes first.
    fn micro_must_let_pass(&self, id: VehicleId, c: LaneId) -> bool {
        let v = &self.vehicles[id];
        let mine = self.net.lanes[c].turn;
        let crosses = |turn: Turn, my_lat: f64, other_lat: f64| match turn {
            Turn::Near => other_lat < my_lat,
            Turn::Far | Turn::UTurn => other_lat > my_lat,
            Turn::Straight => false,
        };
        self.occ[v.lane].iter().any(|o| {
            if !o.main || !o.micro || o.veh == id {
                return false;
            }
            // Alongside: the bodies overlap lengthwise (with a small margin).
            if !(o.pos > v.s - v.driver.length - 0.5 && o.pos - o.len < v.s + 0.5) {
                return false;
            }
            let w = &self.vehicles[o.veh];
            let Some(wc) = w.plan_next else { return false };
            if wc == c || !self.net.lanes[wc].is_connector() {
                return false;
            }
            let theirs = self.net.lanes[wc].turn;
            let i_cross = theirs != mine && crosses(mine, v.lat, o.lat);
            let they_cross = theirs != mine && crosses(theirs, o.lat, v.lat);
            i_cross && (!they_cross || o.veh < id)
        })
    }

    /// A rider who turns to the near side from a place away from the kerb
    /// (after a late lane change) waits at the stop line while someone beside
    /// it on the kerb side could ride on: turning now would cut across them.
    /// It must not commit: the vehicles and persons that wait for a committed
    /// rider can be the ones that the other rider waits for. Someone who stands
    /// there and has to let this one pass (`micro_must_let_pass`) does not
    /// count.
    fn near_turn_must_wait(&self, id: VehicleId, c: LaneId) -> bool {
        let v = &self.vehicles[id];
        if self.net.lanes[c].turn != Turn::Near {
            return false;
        }
        let kerb = self.kerb_lat(v.lane, v.driver.width);
        let lets_me_pass = |o: &Occ| {
            let w = &self.vehicles[o.veh];
            let standing = o.main && o.micro && o.v < 0.5 && w.lane == v.lane && w.committed.is_none();
            standing && w.plan_next.is_some_and(|wc| self.micro_must_let_pass(o.veh, wc))
        };
        (v.lat - kerb).abs() > NEAR_TURN_KERB_TOLERANCE && !self.lat_free_but(id, kerb, lets_me_pass)
    }

    /// Speed at which a vehicle counts as having "stopped" at its stop line:
    /// the stop speed, or (at a stop sign with no conflicting road user in
    /// sight) the driver's rolling speed (research pass 11).
    fn stop_line_speed(&self, id: VehicleId, c: LaneId) -> f64 {
        let jp = &self.params.junction;
        let conn = &self.net.lanes[c];
        let node = conn.node.unwrap();
        if conn.sign != Sign::Stop || self.net.nodes[node].control == NodeControl::AllWayStop {
            return jp.stop_speed;
        }
        let ss = &jp.stop_sign;
        let key = self.vehicles[id].agent_key;
        let u = keyed_u01(self.seed, stream::STOP_SIGN, key, 0);
        if u < ss.full_stop_share {
            return jp.stop_speed;
        }
        let w = keyed_u01(self.seed, stream::STOP_SIGN, key, 1);
        let roll = if u < ss.full_stop_share + ss.roll_share { ss.roll_speed } else { ss.fast_speed };
        // Conflict in sight: any other road user on or approaching a
        // conflicting path, or a pedestrian on a crossing here.
        for k in &conn.conflicts {
            let busy = match k.other {
                PathRef::Lane(o) => self.users_of_connector(o).iter().any(|&u| u != id),
                PathRef::Crossing(x) => self.crossing_occ[x].iter().any(|p| p.on || p.committed),
            };
            if busy {
                return jp.stop_speed;
            }
        }
        roll.min + w * (roll.max - roll.min)
    }

    /// Signal re-check for a committed vehicle that has not yet entered.
    fn signal_still_ok(&mut self, id: VehicleId, c: LaneId, d: f64) -> bool {
        let Some(g) = self.net.lanes[c].signal_group else { return true };
        let v = &self.vehicles[id];
        if v.emergency {
            return true;
        }
        let comfortable_stop = d > 0.0 && v.v * v.v / (2.0 * d) <= v.driver.idm_b;
        match self.signals.aspect(g) {
            Aspect::Green => true,
            Aspect::Amber => self.yellow_go(id, d),
            Aspect::Red | Aspect::RedAmber => {
                if self.turn_on_red_allowed(c) {
                    // Turn on red requires a stop first: drop the commit if the
                    // vehicle has not stopped and can still stop comfortably.
                    v.stopped_at_line || !comfortable_stop
                } else {
                    !comfortable_stop
                }
            }
        }
    }

    /// Yellow decision (pass 4 Section 1): stop if the distance to the line is
    /// more than d_stop = v t + v^2 / (2 b_stop). The decision is kept.
    fn yellow_go(&mut self, id: VehicleId, d: f64) -> bool {
        if let Some(go) = self.vehicles[id].amber_go {
            return go;
        }
        let v = &self.vehicles[id];
        let t = self.params.signal.reaction_time;
        let d_stop = v.v * t + v.v * v.v / (2.0 * v.driver.yellow_decel);
        let go = d <= d_stop && v.v > 1.0;
        self.vehicles[id].amber_go = Some(go);
        go
    }

    fn turn_on_red_allowed(&self, c: LaneId) -> bool {
        self.params.signal.turn_on_red && self.net.lanes[c].turn == Turn::Near
    }

    /// Full permission test for vehicle `id` to enter connector `c`, `d` m ahead.
    pub(crate) fn may_commit(&mut self, id: VehicleId, c: LaneId, d: f64) -> bool {
        if self.vehicles[id].emergency {
            return self.siren_may_commit(id, c);
        }
        if self.waits_for_siren(id, c) {
            return false;
        }
        let jp = self.params.junction.clone();
        let conn = self.net.lanes[c].clone();
        let node = conn.node.unwrap();
        let control = self.net.nodes[node].control;
        let mut yield_all = false; // turn on red: yield to everyone

        // 1. Signal.
        if let Some(g) = conn.signal_group {
            match self.signals.aspect(g) {
                // A new green: the next amber needs a new stop-or-go decision.
                Aspect::Green => self.vehicles[id].amber_go = None,
                Aspect::Amber => {
                    // Sneaker: the first vehicle of a permissive turn that
                    // has waited at the line through the green for a gap in
                    // the opposing stream goes at the end of the green (the
                    // conflict checks below still apply: it goes after the
                    // last opposing vehicles that could not stop).
                    let v = &self.vehicles[id];
                    let sneaker = d < 2.0
                        && v.v < 0.5
                        && v.wait_time > SNEAKER_WAIT
                        && conn.conflicts.iter().any(|k| k.i_yield && matches!(k.other, PathRef::Lane(_)));
                    if sneaker {
                        // Keep the decision (signal_still_ok re-checks it).
                        self.vehicles[id].amber_go = Some(true);
                    } else if !self.yellow_go(id, d) {
                        return false;
                    }
                }
                Aspect::Red | Aspect::RedAmber => {
                    if !self.turn_on_red_allowed(c) || !self.vehicles[id].stopped_at_line {
                        return false;
                    }
                    yield_all = true;
                }
            }
        } else {
            self.vehicles[id].amber_go = None;
        }

        // 2. Stop sign.
        let v = &self.vehicles[id];
        if conn.sign == Sign::Stop && !v.stopped_at_line {
            return false;
        }
        if control == NodeControl::AllWayStop {
            let my_t = v.stop_time;
            for &other in &self.net.nodes[node].connectors {
                if other == c || !self.conflicts_with(c, other) {
                    continue;
                }
                for u in self.users_of_connector(other) {
                    let w = &self.vehicles[u];
                    if w.committed.is_none()
                        && w.lane != other
                        && self.dist_to_connector(u, other).is_some_and(|d| d > 0.0)
                        && w.stopped_at_line
                        && (w.stop_time < my_t || (w.stop_time == my_t && u < id))
                        // One that cannot go now does not hold up the others.
                        && !self.cannot_go(u, other)
                    {
                        return false;
                    }
                }
            }
        }

        // 3. Do not block the box (see `exit_room`).
        let Some(free) = self.exit_room(id, c) else { return false };
        // Swept paths of long trucks and buses (see `sim::swept`).
        if !self.swept_clear(id, c) {
            return false;
        }
        let need_space = v.driver.length + v.driver.idm_s0;

        // 5. Follow-up headway for yielding movements. t_f is the headway
        // between successive entries at the line (HCM), so the test is on my
        // own entry time (now + time to the line), not on the commit time.
        let yields_vehicles = conn.gap.is_some() || yield_all;
        let gap = conn.gap.unwrap_or(jp.minor_near_turn);
        let t_line = time_to_cover(d.max(0.0), v.v, v.driver.idm_a, v.driver.desired_speed(conn.limit_for(v.class)).max(v.v));
        if yields_vehicles && self.time + t_line - self.conn_last_entry[c] < gap.t_f * v.driver.tc_factor {
            return false;
        }

        // 4. Conflicts.
        let h = jp.conflict_headway;
        let has_token = self.token[node] == Some(id);
        let slow_queue = control == NodeControl::Priority && v.v < QUEUE_SPEED;
        let mut t_c = gap.t_c * v.driver.tc_factor;
        if v.driver.heavy {
            t_c += if conn.major_lanes >= 2 { jp.heavy_tc_add_multi_lane } else { jp.heavy_tc_add_one_lane };
        }
        for k in &conn.conflicts {
            let Some(mine) = self.vehicle_window(id, c, k.my_begin, k.my_end, true) else { continue };
            match k.other {
                PathRef::Lane(o) => {
                    let other_group = self.net.lanes[o].signal_group;
                    for u in self.users_of_connector(o) {
                        if u == id {
                            continue;
                        }
                        let w = &self.vehicles[u];
                        // A priority foe queued for the lane we both merge into
                        // waits for space there: I must not take that space
                        // (this is what keeps a roundabout from locking up
                        // with entering vehicles).
                        if k.kind == ConflictKind::Merge
                            && k.i_yield
                            && !has_token
                            && w.committed.is_none()
                            && w.v < jp.stop_speed.max(1.0)
                            && free < need_space + w.driver.length + w.driver.idm_s0
                            && !other_group.is_some_and(|g| self.signals.aspect(g).is_red())
                            && self.dist_to_connector(u, o).is_some_and(|d| d > 0.0 && d < QUEUED_FOE_RANGE)
                        {
                            return false;
                        }
                        // A foe that several green lights did not let into the
                        // lane we both merge into, because it was full each
                        // time (the queue of the main road, which fills it
                        // again at its own green): the last free place in
                        // it is for the foe, also when its light is red now.
                        if k.kind == ConflictKind::Merge
                            && control == NodeControl::Signal
                            && w.committed.is_none()
                            && w.v < 0.5
                            && w.wait_time > STARVED_WAIT.max(v.wait_time)
                            && free < need_space + w.driver.length + w.driver.idm_s0
                            && self.dist_to_connector(u, o).is_some_and(|d| d > 0.0 && d < 3.0 + self.net.lanes[w.lane].stop_back)
                        {
                            return false;
                        }
                        // Merge courtesy (zipper) at a signal: a yielding foe
                        // that has waited at its line for long goes next.
                        // Without it a steady stream (cars that turn into a
                        // one-lane street) starves the riders that merge
                        // beside them. (Not on a roundabout: a circulating
                        // vehicle that stops for an entrant blocks the ring.)
                        // At a stop or yield sign only from a slow queue, and
                        // only for a foe that has nobody else to wait for.
                        if k.kind == ConflictKind::Merge
                            && (control == NodeControl::Signal || (slow_queue && self.only_merges(o)))
                            && !k.i_yield
                            && w.committed.is_none()
                            && w.v < 0.5
                            && w.wait_time > MERGE_COURTESY_WAIT
                            && !other_group.is_some_and(|g| self.signals.aspect(g) != Aspect::Green)
                            && self.dist_to_connector(u, o).is_some_and(|d| d > 0.0 && d < 3.0 + self.net.lanes[w.lane].stop_back)
                            && self.exit_room(u, o).is_some()
                        {
                            return false;
                        }
                        // One that waited in the junction for people until the
                        // end of its green leaves first.
                        if other_group.is_some_and(|g| self.signals.aspect(g).is_red())
                            && w.v < SLOW_IN_JUNCTION
                            && w.lane == o
                            && self.vehicle_window(u, o, k.other_begin, k.other_end, true).is_some()
                        {
                            return false;
                        }
                        let Some(win) = self.vehicle_window(u, o, k.other_begin, k.other_end, true) else { continue };
                        let committed = w.committed == Some(o) || self.dist_to_connector(u, o).is_some_and(|d| d <= 0.0);
                        if committed {
                            if k.kind == ConflictKind::Merge {
                                // Merge: both paths continue into one lane, so the
                                // test is the order at the merge point, not
                                // disjoint windows: follow a foe that arrives
                                // first (h behind it), or, where I yield, leave
                                // a later foe at least my critical headway.
                                let after_foe = mine.t_in >= win.t_in + h;
                                let lag = if k.i_yield { t_line + t_c } else { mine.t_in + h };
                                if !(after_foe || win.t_in >= lag) {
                                    return false;
                                }
                            } else if win.overlaps(&mine, h) {
                                return false;
                            }
                            continue;
                        }
                        // Uncommitted foe: only matters if I yield to it.
                        if !(k.i_yield || yield_all) {
                            continue;
                        }
                        // All-way stop: the order is first-stopped first-served
                        // (checked above); an uncommitted foe must stop and wait.
                        if control == NodeControl::AllWayStop {
                            continue;
                        }
                        if win.t_in > jp.foe_horizon {
                            continue;
                        }
                        // A foe facing red will not come.
                        if let Some(g) = other_group {
                            if self.signals.aspect(g).is_red() {
                                continue;
                            }
                        }
                        // A foe that must stop at its own stop sign is not a priority stream.
                        if self.net.lanes[o].sign == Sign::Stop && !w.stopped_at_line && !yield_all {
                            continue;
                        }
                        // The token holder (longest wait at the node) goes
                        // ahead of an uncommitted foe that is stopped or can
                        // still stop at a comfortable rate; otherwise a
                        // steady priority stream (cars that turn into the
                        // same one-lane street) would starve it for ever.
                        // Merge courtesy, my side: after a long wait a
                        // stopped, uncommitted priority foe lets me go next.
                        if k.kind == ConflictKind::Merge
                            && (control == NodeControl::Signal || (control == NodeControl::Priority && self.only_merges(c)))
                            && w.v < 0.5
                            && self.vehicles[id].wait_time > MERGE_COURTESY_WAIT
                        {
                            continue;
                        }
                        if has_token
                            && (w.v < 0.5 || self.dist_to_connector(u, o).is_some_and(|d| d > 1.0 + w.v * w.v / (2.0 * w.driver.idm_b)))
                        {
                            continue;
                        }
                        let need = if k.kind == ConflictKind::Merge {
                            // Merge: the foe follows me into the shared lane; the
                            // lag at my line must be my critical headway.
                            t_line + t_c
                        } else if yield_all || conn.gap.is_some() {
                            (mine.t_out + h).max(t_line + t_c)
                        } else {
                            mine.t_out + h
                        };
                        if win.t_in < need {
                            return false;
                        }
                    }
                }
                PathRef::Crossing(x) => {
                    if !self.crossing_clear_for_vehicle(id, x, k, &mine, k.i_yield) && !self.can_wait_at_crossing(id, c, k) {
                        return false;
                    }
                }
            }
        }
        true
    }

    /// The drivers on connector `c` give way only to those that go into the
    /// same lane (a near-side turn, a ramp), and cross no other path.
    fn only_merges(&self, c: LaneId) -> bool {
        self.net.lanes[c].conflicts.iter().all(|k| !k.i_yield || k.kind == ConflictKind::Merge || matches!(k.other, PathRef::Crossing(_)))
    }

    pub(crate) fn conflicts_with(&self, a: LaneId, b: LaneId) -> bool {
        self.net.lanes[a].conflicts.iter().any(|k| k.other == PathRef::Lane(b))
    }

    /// A driver who turns may go up to the crosswalk of the exit road and wait
    /// there for a gap between the people: the car is clear of them, no other
    /// car waits there, and it is in nobody's way.
    fn can_wait_at_crossing(&self, id: VehicleId, c: LaneId, k: &Conflict) -> bool {
        let v = &self.vehicles[id];
        let conn = &self.net.lanes[c];
        let front = k.my_begin - WAIT_BEFORE_CROSSING;
        if v.class != VehicleClass::Car || !k.i_yield || conn.signal_group.is_none() || conn.turn == Turn::Straight || front < LEAST_ADVANCE
        {
            return false;
        }
        if self.occ[c].iter().any(|o| o.veh != id && !o.diverge) {
            return false;
        }
        conn.conflicts.iter().all(|q| {
            let PathRef::Lane(o) = q.other else { return true };
            let l = &self.net.lanes[o];
            q.my_begin > front
                || l.signal_group.is_some_and(|g| self.signals.aspect(g).is_red())
                || (l.modes & modes::MOTOR == 0 && self.users_of_connector(o).is_empty())
        })
    }

    /// Vehicle `id` on its way through connector `c`, with the crosswalk of
    /// conflict `k` still `dist` metres ahead: must it wait for people there?
    pub(crate) fn waits_for_people(&self, id: VehicleId, k: &Conflict, dist: f64) -> bool {
        let PathRef::Crossing(x) = k.other else { return false };
        let v = &self.vehicles[id];
        if !k.i_yield || v.emergency || self.net.crossings[x].control != CrossingControl::Signal || dist <= 0.0 {
            return false;
        }
        // Too late to stop.
        if v.v * v.v / (2.0 * dist) > v.driver.idm_b {
            return false;
        }
        let vmax = v.driver.desired_speed(self.net.lanes[v.lane].limit_for(v.class)).max(v.v);
        let time = |d: f64| time_to_cover(d, v.v, v.driver.idm_a, vmax);
        let mine = Window { t_in: time(dist), t_out: time(dist + k.my_end - k.my_begin + v.driver.length) };
        !self.crossing_clear_for_vehicle(id, x, k, &mine, true)
    }

    /// Vehicle permission with respect to pedestrians on one crossing.
    pub(crate) fn crossing_clear_for_vehicle(&self, id: VehicleId, x: usize, k: &Conflict, mine: &Window, veh_yields: bool) -> bool {
        let (b, e) = k.crossing_part(self.vehicles[id].class);
        let h = self.params.junction.conflict_headway;
        let cr = &self.net.crossings[x];
        let walk_green = cr.signal_group.is_some_and(|g| self.signals.aspect(g) == Aspect::Green);
        for po in &self.crossing_occ[x] {
            if po.on || po.committed {
                if let Some(w) = ped_window(po, b, e, cr.length) {
                    if w.overlaps(mine, h) {
                        return false;
                    }
                }
                continue;
            }
            // Courtesy stops happen at unmarked crossings too.
            if !po.waiting || (!veh_yields && cr.control != CrossingControl::Uncontrolled) {
                continue;
            }
            // A waiting pedestrian whose path crosses my zone.
            let yields = match cr.control {
                CrossingControl::Signal => walk_green,
                CrossingControl::Zebra | CrossingControl::Uncontrolled => {
                    let v = &self.vehicles[id];
                    let prob = driver_yield_probability(&self.params.pedestrian, cr.control, cr.design, v.v);
                    // One draw per (driver, pedestrian) encounter.
                    keyed_u01(self.seed, stream::PED_YIELD, v.agent_key, self.peds[po.ped].key) < prob
                }
            };
            if yields {
                return false;
            }
        }
        true
    }
}

/// Probability that a driver at speed `v` (m/s) yields to a waiting pedestrian
/// at an unsignalised crossing (pass 7 Section 2.2):
/// logit = logit(base at ref speed) + design terms + coef * (v - v_ref).
/// The base is the zebra value (legal priority, stripes) or the courtesy value.
pub fn driver_yield_probability(
    pp: &crate::params::PedestrianParams,
    control: CrossingControl,
    design: crate::network::CrossingDesign,
    v: f64,
) -> f64 {
    let base = match control {
        CrossingControl::Zebra => pp.driver_yield_at_ref,
        _ => pp.courtesy_yield_at_ref,
    }
    .clamp(1e-6, 1.0 - 1e-6);
    let mut logit = (base / (1.0 - base)).ln() + pp.driver_yield_speed_coef * (v - pp.driver_yield_ref_speed);
    if design.raised {
        logit += pp.yield_raised_logit;
    }
    if design.narrowed {
        logit += pp.yield_narrowed_logit;
    }
    1.0 / (1.0 + (-logit).exp())
}

/// Occupancy window of a pedestrian for the zone [b, e] (a->b frame) of a crossing.
pub(crate) fn ped_window(po: &crate::sim::PedOcc, b: f64, e: f64, len: f64) -> Option<Window> {
    // Progress along the walking direction.
    let (s, zb, ze) = if po.dir > 0.0 { (po.s, b, e) } else { (len - po.s, len - e, len - b) };
    // Speed 0: held between two lanes, stays there for now.
    let v = if po.speed > 0.0 { po.speed.max(0.5) } else { 0.01 };
    if s - po.radius >= ze {
        return None; // past the zone
    }
    let t_in = ((zb - (s + po.radius)) / v).max(0.0);
    let t_out = (ze - (s - po.radius)) / v;
    Some(Window { t_in, t_out: t_out.max(t_in) })
}
