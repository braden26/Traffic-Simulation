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
use crate::network::{ConflictKind, CrossingControl, LaneId, NodeControl, PathRef, Sign, Turn};
use crate::rng::{keyed_u01, stream};
use crate::signals::Aspect;
use crate::sim::{Occ, Simulation};
use crate::vehicle::VehicleId;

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
        let vmax = v.driver.desired_speed(self.net.lanes[c].speed_limit).max(v.v);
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
                Some(c) if self.net.lanes[c].is_connector() && v.committed.is_none() => self.net.lanes[v.lane].length - v.s < 8.0,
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
            // A vehicle that cannot go cannot use the token (it would hold
            // it while the vehicles that could move wait for it).
            if best[node].is_none_or(|(w, _)| v.wait_time > w) && !self.cannot_go(id, c) {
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
            let behind_uncommitted = self.occ[v.lane].iter().any(|o| {
                o.main
                    && o.veh != id
                    && o.pos > v.s
                    && self.vehicles[o.veh].committed.is_none()
                    && self.lat_overlap(v, v.lat, o)
                    && !(o.pos - o.len < v.s && self.beside_not_ahead(v, v.lat, o))
            });
            if behind_uncommitted {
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
        // they flow through. Slow or stopped holders keep their full space.
        let reserved_slow: f64 = self.reserved_by[exit]
            .iter()
            .map(|&u| &self.vehicles[u])
            .filter(|w| w.id != id && w.v < jp.stop_speed.max(1.0))
            .filter_map(|w| w.reservation.map(|r| r.1))
            .sum();
        // Vehicles in the meso model on the exit link use room too.
        let meso = self.net.lanes[exit].link.map_or(0.0, |l| self.meso_used_per_lane(l));
        let free = exit_len - used - reserved_slow - meso;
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
    fn may_commit(&mut self, id: VehicleId, c: LaneId, d: f64) -> bool {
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
        let t_line = time_to_cover(d.max(0.0), v.v, v.driver.idm_a, v.driver.desired_speed(conn.speed_limit).max(v.v));
        if yields_vehicles && self.time + t_line - self.conn_last_entry[c] < gap.t_f * v.driver.tc_factor {
            return false;
        }

        // 4. Conflicts.
        let h = jp.conflict_headway;
        let has_token = self.token[node] == Some(id);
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
                        if k.kind == ConflictKind::Merge
                            && control == NodeControl::Signal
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
                            && control == NodeControl::Signal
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
                    if !self.crossing_clear_for_vehicle(id, x, k.other_begin, k.other_end, &mine, k.i_yield) {
                        return false;
                    }
                }
            }
        }
        true
    }

    fn conflicts_with(&self, a: LaneId, b: LaneId) -> bool {
        self.net.lanes[a].conflicts.iter().any(|k| k.other == PathRef::Lane(b))
    }

    /// Vehicle permission with respect to pedestrians on one crossing.
    fn crossing_clear_for_vehicle(&self, id: VehicleId, x: usize, b: f64, e: f64, mine: &Window, veh_yields: bool) -> bool {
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

impl Simulation {
    /// TEMP diagnostics.
    pub fn why_waits(&self, id: VehicleId) -> String {
        let v = &self.vehicles[id];
        let mut s = String::new();
        let c = if self.net.lanes[v.lane].is_connector() {
            v.lane
        } else if let Some(c) = v.plan_next {
            c
        } else {
            return "no plan".into();
        };
        let conn = &self.net.lanes[c];
        if let Some(g) = conn.signal_group {
            s += &format!("{:?} ", self.signals.aspect(g));
        }
        if self.exit_room(id, c).is_none() {
            let e = conn.to_lane.unwrap();
            s += &format!(
                "NOROOM(exit {e} len {:.0} reserved {:.1} by {:?} occ {:?}) ",
                self.net.lanes[e].length,
                self.reserved[e],
                self.reserved_by[e],
                self.occ[e].iter().map(|o| (o.veh, (o.pos * 10.0).round() / 10.0, (o.v * 10.0).round() / 10.0)).collect::<Vec<_>>()
            );
        }
        if !self.swept_clear(id, c) {
            s += "SWEPT ";
        }
        for k in &conn.conflicts {
            let Some(mine) = self.vehicle_window(id, c, k.my_begin, k.my_end, true) else { continue };
            match k.other {
                PathRef::Lane(o) => {
                    for u in self.users_of_connector(o) {
                        if u != id {
                            let w = &self.vehicles[u];
                            let com = w.committed == Some(o) || self.dist_to_connector(u, o).is_some_and(|d| d <= 0.0);
                            if let Some(win) = self.vehicle_window(u, o, k.other_begin, k.other_end, true) {
                                if com && win.overlaps(&mine, 1.0) || k.i_yield && !com {
                                    s += &format!(
                                        "[{:?} veh{u} com{com} v{:.1} d{:.1} on{} {:?} t{:.1}] ",
                                        w.class,
                                        w.v,
                                        self.dist_to_connector(u, o).unwrap_or(99.0),
                                        w.lane == o,
                                        k.kind,
                                        win.t_in
                                    );
                                }
                            }
                        }
                    }
                }
                PathRef::Crossing(x) => {
                    let l = self.net.crossings[x].length;
                    let (mut on, mut com, mut wait, mut slow) = (0, 0, 0, 0);
                    for p in &self.crossing_occ[x] {
                        if p.on || p.committed {
                            if ped_window(p, k.other_begin, k.other_end, l).is_some_and(|w| w.overlaps(&mine, 1.0)) {
                                if p.on {
                                    on += 1;
                                    if self.peds[p.ped].slow_time > 1.0 {
                                        slow += 1;
                                    }
                                } else {
                                    com += 1
                                }
                            }
                        } else if p.waiting {
                            wait += 1;
                        }
                    }
                    if on + com + wait > 0 {
                        s += &format!(
                            "(x{x} on{on} slow{slow} com{com} wait{wait} g{:?}) ",
                            self.net.crossings[x].signal_group.map(|g| self.signals.aspect(g))
                        );
                    }
                }
            }
        }
        s
    }
}
