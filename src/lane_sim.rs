//! Lane changes (MOBIL and mandatory changes) and lateral motion inside a
//! lane (micro-vehicles keep to the kerb and pass slower riders).

use crate::car_following::{acc as acc_model, iidm_free};
use crate::lane_change::{mobil_incentive, mobil_safe, MobilDecision, MobilInput, MobilRule};
use crate::network::{LaneId, Turn};
use crate::sim::{Occ, Simulation, EITHER_SIDE, NO_WAY};
use crate::vehicle::{DriverType, Vehicle, VehicleId};

/// Closing speed (m/s) of the new follower above which a lane changer also
/// needs a lag gap that lets the follower stop behind it [D].
const LAG_CLOSING_SPEED: f64 = 0.5;

/// Cycle-only lane: micro-vehicles and nothing else.
fn cycle_only(m: crate::network::ModeMask) -> bool {
    m & crate::network::modes::MICRO != 0 && m & !crate::network::modes::MICRO == 0
}

/// Seconds a stalled micro-vehicle keeps trying to finish a lane change.
const MICRO_LC_GIVE_UP: f64 = 8.0;

/// Distance (m) before the stop line from which a rider that turns keeps to
/// the side of the lane it turns to (kerb side or far side).
const TURN_POSITION_ZONE: f64 = 30.0;

/// Smallest gap (m) between two vehicles that change into the same lane in
/// one step, plus `CLAIM_TIME_GAP` (s) times the speed of the one behind.
const CLAIM_MIN_GAP: f64 = 2.0;
const CLAIM_TIME_GAP: f64 = 1.0;

/// A follower slower than this (m/s) and closer than this (m) to a vehicle
/// that changes in ahead of it is in a queue: it has let that vehicle in.
pub(crate) const QUEUE_SPEED: f64 = 3.0;
const QUEUE_GAP: f64 = 10.0;

impl Simulation {
    // ------------------------------------------------------------------
    // Lane changes (MOBIL + mandatory changes)
    // ------------------------------------------------------------------

    /// Nearest follower in `lane` behind position `pos` that overlaps laterally with
    /// a vehicle of the given width at `lat`.
    fn follower_in(&self, lane: LaneId, pos: f64, me: &Vehicle, lat: f64) -> Option<Occ> {
        self.occ[lane].iter().find(|o| o.veh != me.id && o.pos <= pos && self.lat_overlap(me, lat, o)).copied()
    }

    /// Nearest follower that will be behind position `pos` of `lane`: in the
    /// lane itself, or upstream on a connector into it, or on the connector's
    /// from-lane with that connector as its plan. Returns the occupancy entry
    /// with `pos` given in `lane`'s coordinates (negative upstream).
    fn follower_with_upstream(&self, lane: LaneId, pos: f64, me: &Vehicle, lat: f64) -> Option<Occ> {
        if let Some(o) = self.follower_in(lane, pos, me, lat) {
            return Some(o);
        }
        let mut best: Option<Occ> = None;
        let consider = |o: &Occ, offset: f64, best: &mut Option<Occ>| {
            let e = Occ { pos: o.pos - offset, ..*o };
            if best.is_none_or(|b| e.pos > b.pos) {
                *best = Some(e);
            }
        };
        for &c in &self.net.lanes[lane].prev {
            let cl = self.net.lanes[c].length;
            if let Some(o) = self.occ[c].iter().find(|o| o.main && o.veh != me.id && self.lat_overlap(me, lat, o)) {
                consider(o, cl, &mut best);
                continue;
            }
            if !self.net.lanes[c].is_connector() {
                continue;
            }
            let Some(from) = self.net.lanes[c].from_lane else { continue };
            let fl = self.net.lanes[from].length;
            if let Some(o) = self.occ[from]
                .iter()
                .find(|o| o.main && o.veh != me.id && self.vehicles[o.veh].plan_next == Some(c) && self.lat_overlap(me, lat, o))
            {
                consider(o, cl + fl, &mut best);
            }
        }
        best
    }

    /// Returns the changes made: vehicle, old lane, new lane.
    pub(crate) fn lane_changes(&mut self) -> Vec<(VehicleId, LaneId, LaneId)> {
        let mp = self.params.mobil.clone();
        let mut changes: Vec<(VehicleId, LaneId, f64)> = Vec::new();
        // Claimed intervals in target lanes this step: (lane, rear, front, speed).
        let mut claims: Vec<(LaneId, f64, f64, f64)> = Vec::new();
        let mut courtesy = Vec::new();
        for id in 0..self.vehicles.len() {
            let v = &self.vehicles[id];
            if !v.alive || v.disabled || v.delivering() || !v.class.can_change_lane() || v.lc_from.is_some() || v.aside.is_some() {
                continue;
            }
            if v.transit.as_ref().is_some_and(|t| t.dwell.is_some()) {
                continue;
            }
            let l = &self.net.lanes[v.lane];
            if l.is_connector() || v.rear() < 0.0 || self.time - v.last_lc_time < mp.cooldown {
                continue;
            }
            let remaining = l.length - v.s;
            // With a place in the junction (on a short block a driver has it
            // from the start): only a change for the route that ends before
            // the line. `change_lane` asks for a place from the new lane.
            let committed = v.committed.is_some();
            if committed && remaining < v.v * v.driver.lc_duration + l.stop_back + 1.0 {
                continue;
            }
            let detour = self.detour(id);
            let (cur_cost, cur_dir) = detour.as_ref().map_or_else(|| self.lane_cost(id, v.lane), |d| (d[0].1, EITHER_SIDE));
            // Distance to the point where a driver must have left `lane`.
            let room = |lane: LaneId| {
                let after = if detour.is_some() || v.transit.is_some() || v.delivery.is_some() {
                    0.0
                } else {
                    v.lane_plan.run_after(v.route_idx, self.net.lanes[lane].index)
                };
                remaining + after
            };
            // A change that must come soon: others make room for it.
            let urgent = cur_cost > 0 && room(v.lane) < mp.mandatory_horizon * cur_cost as f64;
            let a_self = self.accel[id];
            let old_follower = self.follower_in(v.lane, v.s, v, v.lat);
            let mut best: Option<(f64, LaneId)> = None;
            for (nb, side) in [(l.inner, 1.0), (l.outer, -1.0)] {
                let Some(n) = nb else { continue };
                let nl = &self.net.lanes[n];
                if !nl.allows(v.class.mask()) {
                    continue;
                }
                let n_cost = match &detour {
                    Some(d) => d.iter().find(|c| c.0 == n).map_or(NO_WAY, |c| c.1),
                    None => self.lane_cost(id, n).0,
                };
                let mandatory = cur_cost > 0 && n_cost < cur_cost && (cur_dir == EITHER_SIDE || side as i32 == cur_dir);
                if n_cost > cur_cost && room(n) < mp.mandatory_horizon * (n_cost as f64 + 1.0) {
                    continue;
                }
                // A transit vehicle does not leave the lane of its next stop.
                if n_cost > cur_cost && v.transit.is_some() {
                    continue;
                }
                if !mandatory && (committed || remaining < 20.0) {
                    continue;
                }
                let pos_n = self.net.map_pos(v.lane, v.s, n);
                // A turn bay that starts further on.
                if pos_n - v.driver.length < nl.opens {
                    continue;
                }
                let lat_n = if v.class.is_micro() { self.kerb_lat(n, v.driver.width) } else { 0.0 };
                // Body must fit: no lateral+longitudinal overlap in the target lane.
                let blocked = self.occ[n].iter().any(|o| {
                    o.veh != id && o.pos > pos_n - v.driver.length - 0.5 && o.pos - o.len < pos_n + 0.5 && self.lat_overlap(v, lat_n, o)
                });
                // Two changes into the same lane in one step do not see each
                // other in the occupancy: the one behind must be able to
                // follow the one ahead (a time gap of 1 s, and braking at
                // b_safe for the speed difference).
                let claim_clash = |&(cl, r, f, vc): &(LaneId, f64, f64, f64)| -> bool {
                    if cl != n {
                        return false;
                    }
                    let (rear, front) = (pos_n - v.driver.length, pos_n);
                    let need = |vf: f64, vl: f64| CLAIM_MIN_GAP + vf * CLAIM_TIME_GAP + (vf - vl).max(0.0).powi(2) / (2.0 * mp.b_safe);
                    if f <= rear {
                        rear - f < need(vc, v.v)
                    } else if r >= front {
                        r - front < need(v.v, vc)
                    } else {
                        true
                    }
                };
                if !v.class.is_micro() && self.place_is_kept(id, n) {
                    continue;
                }
                if blocked || claims.iter().any(claim_clash) || self.swept_at(id, n, pos_n) {
                    if mandatory && urgent {
                        courtesy.push((n, id));
                    }
                    continue;
                }
                let (a_new, _) = self.path_accel(id, n, pos_n, lat_n);
                let nf = self.follower_with_upstream(n, pos_n, v, lat_n);
                // Lag gap: besides the MOBIL braking test (whose ACC blend
                // trusts that the changer will not brake), a new follower
                // that closes in must be able to stop behind the changer:
                // standstill gap plus the speed difference at b_safe.
                if let Some(o) = nf.filter(|o| o.v > v.v + LAG_CLOSING_SPEED) {
                    let f = &self.vehicles[o.veh];
                    let gap = pos_n - v.driver.length - o.pos;
                    let need = f.driver.idm_s0 + (o.v - v.v).powi(2) / (2.0 * mp.b_safe);
                    if gap < need {
                        if mandatory && urgent {
                            courtesy.push((n, id));
                        }
                        continue;
                    }
                }
                let (a_nf, a_nf_new) = match nf {
                    Some(o) => {
                        let f = &self.vehicles[o.veh];
                        let p = f.driver.idm();
                        let v0 = f.driver.desired_speed(nl.speed_limit);
                        let gap = pos_n - v.driver.length - o.pos;
                        // After the change I lead it with my new acceleration.
                        let an = acc_model(&p, f.v, v0, gap, v.v, a_new);
                        (self.accel[o.veh], an.min(self.accel[o.veh]))
                    }
                    None => (0.0, 0.0),
                };
                let (a_of, a_of_new) = match old_follower {
                    Some(o) => {
                        let f = &self.vehicles[o.veh];
                        let p = f.driver.idm();
                        let v0 = f.driver.desired_speed(l.speed_limit);
                        // Without me, the old follower follows my leader (if any).
                        let lead = self.occ[v.lane].iter().rev().find(|x| x.veh != id && x.pos > v.s && self.lat_overlap(f, o.lat, x));
                        let an = match lead {
                            Some(x) => acc_model(&p, f.v, v0, x.pos - x.len - o.pos, x.v, x.a),
                            None => iidm_free(&p, f.v, v0),
                        };
                        (self.accel[o.veh], an)
                    }
                    None => (0.0, 0.0),
                };
                let input = MobilInput {
                    a_self,
                    a_self_new: a_new,
                    a_old_follower: a_of,
                    a_old_follower_new: a_of_new,
                    a_new_follower: a_nf,
                    a_new_follower_new: a_nf_new,
                };
                // Route bias [D]: a lane that needs more changes later is less attractive.
                let mut bias = 0.0;
                if n_cost > cur_cost {
                    bias -= 0.5 * (n_cost - cur_cost) as f64;
                }
                // A rider who leaves a cycle lane for the traffic lane.
                let leaves_cycle_lane = v.class.is_micro() && cycle_only(l.modes) && !cycle_only(nl.modes);
                if v.class.is_micro() {
                    let cb = self.params.cyclist.cycle_lane_bias;
                    bias += cb * (cycle_only(nl.modes) as i32 - cycle_only(l.modes) as i32) as f64;
                }
                let rule = match (mp.keep_side_law, side < 0.0) {
                    (false, _) => MobilRule::Symmetric,
                    (true, true) => MobilRule::ToKerb { a_bias: mp.a_bias },
                    (true, false) => MobilRule::ToCentre { a_bias: mp.a_bias },
                };
                let mut b_safe = if v.driver.dtype == DriverType::Aggressive { mp.b_safe_aggressive } else { mp.b_safe };
                // It swings out only where a motor vehicle behind need
                // hardly brake (review R2).
                if leaves_cycle_lane && nf.is_some_and(|o| !o.micro) {
                    b_safe = b_safe.min(self.params.cyclist.cycle_lane_exit_b_safe);
                }
                let dec = MobilDecision {
                    politeness: v.driver.politeness,
                    b_safe: b_safe * self.params.weather.decel_factor,
                    a_thr: mp.a_thr,
                    bias,
                    rule,
                };
                if !mobil_safe(&input, &dec) {
                    if mandatory && urgent {
                        courtesy.push((n, id));
                    }
                    continue;
                }
                let score = if mandatory {
                    // Urgency grows near the lane end.
                    100.0 + 1000.0 / remaining.max(1.0)
                } else {
                    mobil_incentive(&input, &dec)
                };
                if score > 0.0 && best.is_none_or(|(s, _)| score > s) {
                    best = Some((score, n));
                }
            }
            if let Some((_, n)) = best {
                let pos_n = self.net.map_pos(v.lane, v.s, n);
                claims.push((n, pos_n - v.driver.length, pos_n, v.v));
                changes.push((id, n, pos_n));
            }
        }
        for (_, id) in std::mem::take(&mut self.courtesy) {
            self.vehicles[id].merge_to = None;
        }
        courtesy.sort_unstable();
        for &(n, id) in &courtesy {
            self.vehicles[id].merge_to = Some(n);
        }
        self.courtesy = courtesy;
        let mut made = Vec::new();
        for (id, n, pos_n) in changes {
            let old = self.vehicles[id].lane;
            if self.change_lane(id, n, pos_n) {
                made.push((id, old, n));
            }
        }
        made
    }

    /// Start the change of vehicle `id` to lane `n`, front at `pos_n` there.
    /// A vehicle that has a place in the junction needs one from the new lane
    /// too: without it, it stays (false).
    fn change_lane(&mut self, id: VehicleId, n: LaneId, pos_n: f64) -> bool {
        let old = self.vehicles[id].lane;
        let side = if self.net.lanes[old].inner == Some(n) { 1.0 } else { -1.0 };
        let spacing = self.net.lane_spacing(old, n);
        let plan = self.next_on_route(id, n, self.vehicles[id].route_idx);
        let v = &mut self.vehicles[id];
        let before = (v.s, v.plan_next, v.committed, v.amber_go);
        v.lane = n;
        v.s = pos_n;
        v.plan_next = plan;
        if let Some(c) = v.committed.take() {
            self.release_reservation(id);
            let d = self.net.lanes[n].length - pos_n;
            match plan.filter(|&p| self.may_commit(id, p, d)) {
                Some(p) => {
                    self.vehicles[id].committed = Some(p);
                    self.reserve_exit(id, p);
                }
                None => {
                    let v = &mut self.vehicles[id];
                    v.lane = old;
                    (v.s, v.plan_next, v.committed, v.amber_go) = before;
                    self.reserve_exit(id, c);
                    return false;
                }
            }
        }
        let time = self.time;
        let v = &mut self.vehicles[id];
        v.lc_from = Some(old);
        v.lc_side = side;
        v.lc_aborted = false;
        v.lat -= side * spacing;
        v.last_lc_time = time;
        v.tail = [None, None];
        let (v, rear) = (&self.vehicles[id], pos_n - self.vehicles[id].driver.length);
        if let Some(f) = self.follower_in(n, rear, v, v.lat).filter(|f| f.v < QUEUE_SPEED && rear - f.pos < QUEUE_GAP) {
            self.vehicles[f.veh].let_in = Some(n);
            self.vehicles[id].let_in = Some(n);
        }
        self.stats.lane_changes += 1;
        true
    }

    // ------------------------------------------------------------------
    // Lateral motion
    // ------------------------------------------------------------------

    pub(crate) fn lateral_update(&mut self, dt: f64) {
        let mut aborts = Vec::new();
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive {
                continue;
            }
            if self.vehicles[id].emergency {
                self.siren_lateral(id, dt);
                continue;
            }
            let v = &self.vehicles[id];
            let lane = v.lane;
            let micro = v.class.is_micro();
            let target = if micro { self.micro_lat_target(id) } else { v.aside.map_or(0.0, |a| a.lat) };
            let rate = if let Some(from) = v.lc_from {
                self.net.lane_spacing(from, lane) / v.driver.lc_duration.max(0.5)
            } else if micro {
                self.params.cyclist.lateral_speed
            } else {
                1.0
            };
            // A rider whose sideways move has been held up while it waits
            // (two riders that swap lanes side by side block each other) gives
            // up the change: its body never left the old lane.
            if micro && v.lc_from.is_some() && !v.lc_aborted && target == v.lat && v.v < 0.5 && v.stuck_time > MICRO_LC_GIVE_UP {
                aborts.push(id);
                continue;
            }
            let dl = target - v.lat;
            let step = rate * dt;
            let new_lat = if dl.abs() <= step { target } else { v.lat + step * dl.signum() };
            // Micro-vehicles never move sideways into another road user.
            // Nor does a driver who makes room for an emergency vehicle, or who
            // goes back after that (also when its trip has ended).
            let makes_room = !micro && new_lat != v.lat && (!self.sirens.is_empty() || v.lat.abs() > 0.1);
            if (micro || makes_room) && v.lc_from.is_none() && !self.lat_free(id, new_lat) {
                continue;
            }
            // A lane change ends only when the body is inside the new lane: a
            // micro-vehicle that halts its sideways move (someone alongside)
            // keeps its shadow in the old lane until it is clear of it.
            let half = self.net.lanes[lane].width / 2.0;
            let v = &mut self.vehicles[id];
            v.lat = new_lat;
            let inside = !micro || v.lat.abs() + v.driver.width / 2.0 <= half + 0.05;
            if v.lc_from.is_some() && (v.lat - target).abs() < 0.05 && inside {
                v.lc_from = None;
                v.lc_aborted = false;
            }
        }
        for id in aborts {
            self.abort_lane_change(id);
        }
    }

    /// Return a vehicle that is part-way through a lane change to its old
    /// lane. The body still overlaps both lanes, so the return is itself a
    /// lane change (shadow in the lane given up) that ends when the body is
    /// back inside the old lane.
    fn abort_lane_change(&mut self, id: VehicleId) {
        let v = &self.vehicles[id];
        let Some(from) = v.lc_from else { return };
        let lane = v.lane;
        let side = v.lc_side;
        let s_from = self.net.map_pos(lane, v.s, from);
        let lat = v.lat + v.lc_side * self.net.lane_spacing(from, lane);
        if v.committed.is_some() {
            self.vehicles[id].committed = None;
            self.release_reservation(id);
        }
        let v = &mut self.vehicles[id];
        v.lane = from;
        v.s = s_from;
        v.lat = lat;
        v.lc_from = Some(lane);
        v.lc_side = -side;
        v.lc_aborted = true;
        v.last_lc_time = self.time;
        let k = v.route_idx;
        let pn = self.next_on_route(id, from, k);
        self.vehicles[id].plan_next = pn;
    }

    /// In-lane lateral target of a bicycle or e-scooter: keep to the kerb,
    /// move out to pass a slower rider when the lane is wide enough.
    pub(crate) fn micro_lat_target(&self, id: VehicleId) -> f64 {
        let v = &self.vehicles[id];
        let l = &self.net.lanes[v.lane];
        // On a connector, the kerb position of the narrower of the connector
        // and the lane it leads to (a cycle lane after a wide traffic lane).
        let kerb = match l.to_lane {
            Some(t) if l.is_connector() && self.net.lanes[t].width < l.width => self.kerb_lat(t, v.driver.width),
            _ => self.kerb_lat(v.lane, v.driver.width),
        };
        // Before a near-side turn (towards the kerb) a rider keeps to the
        // kerb: a rider that turns from a passing position would cut across
        // someone who rides on at the kerb.
        let near_turn_ahead =
            !l.is_connector() && l.length - v.s < TURN_POSITION_ZONE && v.plan_next.is_some_and(|c| self.net.lanes[c].turn == Turn::Near);
        if v.lc_from.is_some() || l.is_connector() || near_turn_ahead {
            // No passing inside junctions, during a lane change or before a
            // near-side turn: go to the kerb position when that does not cut
            // into someone alongside.
            return if self.lat_free(id, kerb) { kerb } else { v.lat };
        }
        let max_lat = l.width / 2.0 - v.driver.width / 2.0 - 0.1;
        // Before a far-side turn a rider moves out to the far side of the
        // lane (as a cyclist does before a left turn in right-hand traffic):
        // nobody passes it on the side it turns to.
        let far_turn_ahead = l.length - v.s < TURN_POSITION_ZONE && v.plan_next.is_some_and(|c| self.net.lanes[c].turn == Turn::Far);
        if far_turn_ahead && max_lat > kerb {
            return if self.lat_free(id, max_lat) { max_lat } else { v.lat };
        }
        let (a_kerb, _) = self.path_accel(id, v.lane, v.s, kerb);
        let mut best = (a_kerb + 0.15, kerb); // small preference for the kerb position
                                              // Candidate: pass the nearest slower leader.
        let leader = self.occ[v.lane].iter().rev().find(|o| o.veh != id && o.pos > v.s && self.lat_overlap(v, kerb, o));
        let mut cands = vec![v.lat];
        if let Some(o) = leader {
            let pass = o.lat + (o.width + v.driver.width) / 2.0 + self.params.cyclist.bike_bike_clearance + 0.05;
            if pass <= max_lat {
                cands.push(pass);
            }
        }
        for c in cands {
            // Never a position outside the lane (beyond the kerb position or
            // past the far edge), even where the rider is now.
            if (c - kerb).abs() < 1e-6 || c > max_lat + 1e-9 || c < kerb - 1e-9 {
                continue;
            }
            if !self.lat_free(id, c) {
                continue;
            }
            let (a, _) = self.path_accel(id, v.lane, v.s, c);
            if a > best.0 + 0.2 {
                best = (a, c);
            }
        }
        // Moving back to the kerb must not cut into someone alongside.
        if (best.1 - kerb).abs() < 1e-6 && !self.lat_free(id, kerb) {
            return v.lat;
        }
        best.1
    }

    /// True if no road user overlaps the swept area when moving to `lat`.
    pub(crate) fn lat_free(&self, id: VehicleId, lat: f64) -> bool {
        self.lat_free_but(id, lat, |_| false)
    }

    /// The same without the road users that `skip` names.
    pub(crate) fn lat_free_but(&self, id: VehicleId, lat: f64, skip: impl Fn(&Occ) -> bool) -> bool {
        let v = &self.vehicles[id];
        let lo = v.lat.min(lat);
        let hi = v.lat.max(lat);
        // The body is on the current lane and may extend back over tail lanes.
        // Entries: (lane, my front position on it, offset that turns a lateral
        // position on that lane into my frame).
        let mut lanes = vec![(v.lane, v.s, 0.0)];
        let mut offset = 0.0;
        for t in v.tail.iter().flatten() {
            if v.s - v.driver.length + offset >= 0.0 {
                break;
            }
            offset += self.net.lanes[*t].length;
            lanes.push((*t, v.s + offset, 0.0));
        }
        // During a lane change the body still overlaps the old lane: road
        // users there are beside me too.
        if let Some(from) = v.lc_from {
            let shift = -v.lc_side * self.net.lane_spacing(from, v.lane);
            lanes.push((from, self.net.map_pos(v.lane, v.s, from), shift));
        }
        for (lane, front, shift) in lanes {
            let blocked = self.occ[lane].iter().any(|o| {
                // Window: alongside, or close enough ahead or behind that a
                // sideways move into the path leaves no room to brake (the
                // rider behind, or the road user behind me, at a comfortable
                // deceleration).
                let ahead = 1.0 + v.v * 0.5 + (v.v - o.v).max(0.0).powi(2) / (2.0 * 2.0);
                // A stopped road user behind keeps only a small margin: it
                // follows me already, and the bodies do not touch.
                let behind = if o.v < 0.5 && v.v < 0.5 { 0.3 } else { 1.0 + o.v * 0.5 + (o.v - v.v).max(0.0).powi(2) / (2.0 * 2.0) };
                if o.veh == id || !(o.pos > front - v.driver.length - behind && o.pos - o.len < front + ahead) {
                    return false;
                }
                let o_lat = o.lat + shift;
                let half = (o.width + v.driver.width) / 2.0 + 0.2;
                let touches = o_lat + half > lo && o_lat - half < hi;
                // Moving straight away from someone is always allowed.
                let away = (lat - o_lat).abs() > (v.lat - o_lat).abs() && (lat - o_lat).signum() == (v.lat - o_lat).signum();
                // Someone already in line with me (I follow it, or it follows
                // me) does not block a sideways move: the gap between us is
                // kept by car following, not by the lateral position.
                let in_line =
                    (o_lat - v.lat).abs() < (o.width + v.driver.width) / 2.0 && !(o.pos > front - v.driver.length && o.pos - o.len < front);
                touches && !away && !in_line && !skip(o)
            });
            if blocked {
                return false;
            }
        }
        // Bodies on a sibling connector that leaves the same lane: in the
        // shared start zone they are still beside me (a car that turns the
        // other way across my path).
        let l = &self.net.lanes[v.lane];
        for &(other, _) in &l.diverge {
            for o in self.occ[other].iter().filter(|o| o.main && o.veh != id) {
                let (p, _) = self.net.lane_pose(other, o.pos, o.lat);
                let (s_o, left) = l.geom.project(p);
                let lat_o = -self.net.kerb_sign() * left;
                if !(s_o > v.s - v.driver.length - 1.0 && s_o - o.len < v.s + 1.0) {
                    continue;
                }
                let half = (o.width + v.driver.width) / 2.0 + 0.2;
                let touches = lat_o + half > lo && lat_o - half < hi;
                let away = (lat - lat_o).abs() > (v.lat - lat_o).abs() && (lat - lat_o).signum() == (v.lat - lat_o).signum();
                if touches && !away {
                    return false;
                }
            }
        }
        true
    }
}
