//! Pick-up tool: the player lifts a road user out of the traffic and puts it
//! down somewhere else (a sandbox tool for the game). A held road user is
//! out of the simulation: nothing sees it, and its trip clock runs on. Put
//! down on a street (vehicles) or a sidewalk (pedestrians), it chooses a new
//! route from there to its own destination and goes on from rest.
//!
//! The same rules place a new road user (`place_new`): it goes to one of the
//! destinations of the demand. `check_put_down` and `check_new` tell where a
//! road user would stand, or why not, and change nothing (for a mark at the
//! pointer).
//!
//! Agent ids are the snapshot ids (`AgentSnapshot.id`): a vehicle's agent
//! key, or `PED_ID_BASE` + a pedestrian's key.
use super::{stream, Simulation};
use crate::geom::Vec2;
use crate::network::{LaneId, LinkId, WalkEdgeId, WalkNodeId, LEVEL_SEPARATION};
use crate::pedestrian::{Ped, PedState};
use crate::rng::{hash_words, SplitMix64};
use crate::routing::{route, walk_path};
use crate::vehicle::{Driver, Vehicle, VehicleClass};
use serde::Serialize;

/// Snapshot ids of pedestrians start here.
pub const PED_ID_BASE: u64 = 1 << 40;
/// A vehicle is put on a lane within this distance (m) of the lane edge.
const DROP_LANE_REACH: f64 = 4.0;
/// A pedestrian is put on a sidewalk within this distance (m) of its edge.
const DROP_WALK_REACH: f64 = 12.0;
/// Least way left to the destination after a put-down (m).
const MIN_TRIP_LEFT: f64 = 8.0;
/// Random destinations tried for a new road user, before all of them in turn.
const NEW_DEST_TRIES: u64 = 4;

// Reasons for a refusal.
const NO_ROOM: &str = "no room there";
const TO_DEST: &str = "that is where it was going: put it further back";
const NO_ROUTE: &str = "from there it cannot reach its destination";
const PED_TO_DEST: &str = "that is where they were going: put them further away";
const PED_NO_ROUTE: &str = "from there the person cannot reach their destination";

/// Level index of an elevation (0 at grade, 1 one deck up).
fn level_of(z: f64) -> f64 {
    (z / LEVEL_SEPARATION).round()
}

/// Sort key of a lane or walk edge for a put-down (the least wins).
///
/// At a tap: the distance outside it, then the top level (drawn over the
/// others where roads cross), then the offset from its centre line. Back to
/// the old place (`old`: this is the old street or edge; only the old level
/// comes here): the old one before the others, after the distance.
fn place_key(out: f64, z: f64, lat: f64, old: Option<bool>) -> [f64; 3] {
    match old {
        None => [out, -level_of(z), lat.abs()],
        Some(same) => [out, if same { 0.0 } else { 1.0 }, lat.abs()],
    }
}

/// The order in which to try destinations: a few at random (one per flow, so
/// a busy destination comes more often), then every one. (From an exit street
/// only one can be reached.)
fn dest_order(mut dests: Vec<usize>, key: &[u64; 3]) -> Vec<usize> {
    let n = dests.len() as u64;
    let mut order: Vec<usize> =
        (0..NEW_DEST_TRIES.min(n)).map(|k| dests[(hash_words(&[key[0], key[1], key[2], k]) % n) as usize]).collect();
    dests.sort_unstable();
    dests.dedup();
    order.extend(dests);
    order
}

/// What a held road user is.
#[derive(Clone, Debug)]
pub enum HeldBody {
    Vehicle(Box<Vehicle>),
    Pedestrian(Box<Ped>),
}

/// A road user in the player's hand.
#[derive(Clone, Debug)]
pub struct Held {
    /// Snapshot id.
    pub id: u64,
    /// Where it was picked up.
    pub from: Vec2,
    pub body: HeldBody,
}

/// Where a road user stands after a put-down: middle, heading (radians from
/// +x) and size (m).
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct PutSpot {
    pub x: f64,
    pub y: f64,
    pub heading: f64,
    pub length: f64,
    pub width: f64,
}

/// A road user that the player can add.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NewUser {
    /// Car, truck, bicycle or e-scooter.
    Vehicle(VehicleClass),
    /// An ambulance on a call (see `sim::emergency`).
    Ambulance,
    Person,
}

/// A checked place for a vehicle.
struct VehiclePlan {
    lane: LaneId,
    s: f64,
    route: Vec<LinkId>,
    spot: PutSpot,
}

/// A checked place for a pedestrian.
struct PedPlan {
    pos: Vec2,
    path: Vec<WalkEdgeId>,
    path_from: Vec<WalkNodeId>,
    spot: PutSpot,
}

impl Simulation {
    /// Lift road user `id` (snapshot id) out of the traffic. Buses, trams,
    /// trains and broken-down cars cannot be lifted.
    pub fn pick_up(&mut self, id: u64) -> Result<(), String> {
        if self.held.iter().any(|h| h.id == id) {
            return Err("it is already in the hand".into());
        }
        if id >= PED_ID_BASE {
            let key = id - PED_ID_BASE;
            let Some(pid) = self.peds.iter().position(|p| p.alive && p.key == key) else {
                return Err("no such person".into());
            };
            let ped = self.peds[pid].clone();
            self.peds[pid].alive = false;
            self.free_ped_from = self.free_ped_from.min(pid);
            self.held.push(Held { id, from: ped.pos, body: HeldBody::Pedestrian(Box::new(ped)) });
            return Ok(());
        }
        let Some(vid) = self.vehicles.iter().position(|v| v.alive && v.agent_key == id) else {
            return Err("no such road user (it may be in the fast model off screen)".into());
        };
        let v = &self.vehicles[vid];
        if v.transit.is_some() {
            return Err("buses and trams keep to their timetable: they cannot be picked up".into());
        }
        if v.disabled {
            return Err("a broken-down car stays where it is: use Clear".into());
        }
        let (from, _) = self.net.lane_pose(v.lane, v.s - v.driver.length / 2.0, v.lat);
        self.release_reservation(vid);
        let veh = self.vehicles[vid].clone();
        self.vehicles[vid].alive = false;
        self.free_ids.push(vid);
        self.rebuild_occupancy();
        self.held.push(Held { id, from, body: HeldBody::Vehicle(Box::new(veh)) });
        Ok(())
    }

    /// Road users in the hand.
    pub fn held(&self) -> &[Held] {
        &self.held
    }

    /// Put held road user `id` down with its middle near `at`: a vehicle on
    /// the nearest lane that it may use (within 4 m), a pedestrian on the
    /// nearest sidewalk (within 12 m). It needs free room there and a route
    /// on to its destination; otherwise it stays in the hand.
    pub fn put_down(&mut self, id: u64, at: Vec2) -> Result<PutSpot, String> {
        self.put_down_at(id, at, false)
    }

    /// `back`: put back where it was picked up. It may then be near its
    /// destination (a put-down there is refused, because it would arrive
    /// and go from the map at once).
    fn put_down_at(&mut self, id: u64, at: Vec2, back: bool) -> Result<PutSpot, String> {
        let k = self.held.iter().position(|h| h.id == id).ok_or("that road user is not in the hand")?;
        let spot = match self.held[k].body.clone() {
            HeldBody::Vehicle(v) => {
                let plan = self.plan_vehicle(&v, at, back)?;
                self.commit_vehicle(*v, plan)?
            }
            HeldBody::Pedestrian(p) => {
                let plan = self.plan_ped(&p, at, back)?;
                self.commit_ped(*p, plan)
            }
        };
        self.held.remove(k);
        Ok(spot)
    }

    /// Where held road user `id` goes: the end of its last street, or the
    /// place on the sidewalk.
    pub fn held_destination(&self, id: u64) -> Result<Vec2, String> {
        let h = self.held.iter().find(|h| h.id == id).ok_or("that road user is not in the hand")?;
        Ok(match &h.body {
            HeldBody::Vehicle(v) => {
                let lanes = &self.net.links[*v.route.last().unwrap()].lanes;
                self.net.lanes[lanes[lanes.len() / 2]].geom.last()
            }
            HeldBody::Pedestrian(p) => self.net.walk_nodes[p.dest].pos,
        })
    }

    /// Send held road user `id` to another destination: a vehicle to the end
    /// of the street near `at`, a pedestrian to the nearer end of the
    /// sidewalk there. It must be able to get there from the place where it
    /// was picked up (it can always go back). Returns the destination.
    pub fn set_destination(&mut self, id: u64, at: Vec2) -> Result<Vec2, String> {
        let k = self.held.iter().position(|h| h.id == id).ok_or("that road user is not in the hand")?;
        let mut body = self.held[k].body.clone();
        match &mut body {
            HeldBody::Vehicle(v) => {
                let m = v.class.mask();
                let near = self.net.lanes.iter().filter(|l| l.link.is_some() && l.allows(m)).filter_map(|l| {
                    let (s, lat) = l.geom.project(at);
                    let out = (l.geom.point_at(s).distance(at) - l.width / 2.0).max(0.0);
                    (out <= DROP_LANE_REACH).then(|| (place_key(out, l.z_at(s), lat, None), l.link.unwrap()))
                });
                let best = near.min_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
                let (_, dest) = best.ok_or("tap a street that it can use")?;
                let here = v.route[v.route_idx];
                let key = hash_words(&[v.agent_key, self.tick, 0xDE57]);
                if here != dest && route(&self.net, &self.travel_times, &self.params.routing, m, here, dest, self.seed, key).is_none() {
                    return Err("it cannot get there".into());
                }
                v.route.truncate(v.route_idx + 1);
                if here != dest {
                    v.route.push(dest);
                }
            }
            HeldBody::Pedestrian(p) => {
                let near = self.net.walk_edges.iter().filter(|e| e.crossing.is_none()).filter_map(|e| {
                    let (s, lat) = e.geom.project(at);
                    let out = (e.geom.point_at(s).distance(at) - e.width / 2.0).max(0.0);
                    let end = if s < e.geom.length() / 2.0 { e.a } else { e.b };
                    (out <= DROP_WALK_REACH).then(|| (place_key(out, e.z_at(s), lat, None), end))
                });
                let best = near.min_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
                let (_, dest) = best.ok_or("tap a sidewalk")?;
                let e = &self.net.walk_edges[p.path[p.edge_idx]];
                if ![e.a, e.b].iter().any(|&n| n == dest || walk_path(&self.net, n, dest).is_some()) {
                    return Err("they cannot get there".into());
                }
                p.dest = dest;
                p.dest_stop = None;
            }
        }
        self.held[k].body = body;
        self.held_destination(id)
    }

    /// Where held road user `id` would stand after `put_down(id, at)`, or
    /// why it cannot go there. Changes nothing.
    pub fn check_put_down(&self, id: u64, at: Vec2) -> Result<PutSpot, String> {
        let h = self.held.iter().find(|h| h.id == id).ok_or("that road user is not in the hand")?;
        match &h.body {
            HeldBody::Vehicle(v) => self.plan_vehicle(v, at, false).map(|p| p.spot),
            HeldBody::Pedestrian(p) => self.plan_ped(p, at, false).map(|p| p.spot),
        }
    }

    /// Where `place_new(what, at)` would put a new road user, or why it
    /// cannot go there. Changes nothing.
    pub fn check_new(&self, what: NewUser, at: Vec2) -> Result<PutSpot, String> {
        match what {
            NewUser::Vehicle(c) => self.plan_new_vehicle(c, false, at).map(|(_, p)| p.spot),
            NewUser::Ambulance => self.plan_new_vehicle(VehicleClass::Car, true, at).map(|(_, p)| p.spot),
            NewUser::Person => self.plan_new_ped(at).map(|(_, p)| p.spot),
        }
    }

    /// Add a new road user with its middle near `at` (the rules of
    /// `put_down`). It starts from rest and goes to a destination of the
    /// demand that it can reach from there. Returns its snapshot id.
    pub fn place_new(&mut self, what: NewUser, at: Vec2) -> Result<(u64, PutSpot), String> {
        match what {
            NewUser::Vehicle(_) | NewUser::Ambulance => {
                let (class, on_call) = if let NewUser::Vehicle(c) = what { (c, false) } else { (VehicleClass::Car, true) };
                let (v, plan) = self.plan_new_vehicle(class, on_call, at)?;

                let id = v.agent_key;
                let spot = self.commit_vehicle(v, plan)?;
                self.next_key += 1;
                self.stats.spawned += 1;
                Ok((id, spot))
            }
            NewUser::Person => {
                let (p, plan) = self.plan_new_ped(at)?;
                let id = PED_ID_BASE + p.key;
                let spot = self.commit_ped(p, plan);
                self.stats.ped_spawned += 1;
                Ok((id, spot))
            }
        }
    }

    /// Lanes on which a vehicle of `class` can be put down.
    pub fn put_down_lanes(&self, class: VehicleClass) -> Vec<LaneId> {
        let m = class.mask();
        (0..self.net.lanes.len())
            .filter(|&i| self.net.lanes[i].link.is_some() && self.net.lanes[i].allows(m) && self.net.lanes[i].is_full())
            .collect()
    }

    fn plan_new_vehicle(&self, class: VehicleClass, on_call: bool, at: Vec2) -> Result<(Vehicle, VehiclePlan), String> {
        if matches!(class, VehicleClass::Bus | VehicleClass::Tram) {
            return Err("buses and trams come from the timetable only".into());
        }
        // The key (and so the driver) that the vehicle gets when it is placed.
        let key = self.next_key;
        let driver = Driver::sample(class, &self.params, &mut SplitMix64::keyed(&[self.seed, stream::SPAWN_PARAMS, key]));
        let mut dests: Vec<LinkId> = self.flows.iter().filter(|f| f.class == class).map(|f| f.dest).collect();
        if dests.is_empty() {
            dests = self.flows.iter().map(|f| f.dest).collect();
        }
        if dests.is_empty() {
            dests = (0..self.net.links.len()).collect();
        }
        let mut v = Vehicle::at_rest(class, driver, key, self.time);
        if on_call {
            Simulation::into_ambulance(&mut v);
        }
        let mut last = Err("there is no destination".into());
        for d in dest_order(dests, &[self.seed, key, 0xADD0]) {
            v.set_route(vec![d]);
            last = self.plan_vehicle(&v, at, false);
            match &last {
                Ok(_) => break,
                Err(e) if e != TO_DEST && e != NO_ROUTE => break,
                Err(_) => {}
            }
        }
        last.map(|p| (v, p)).map_err(|e| if e == TO_DEST || e == NO_ROUTE { "from there it has no way out".into() } else { e })
    }

    fn plan_new_ped(&self, at: Vec2) -> Result<(Ped, PedPlan), String> {
        let key = self.stats.ped_spawned;
        let pp = &self.params.pedestrian;
        let v_pref = pp.speed.sample(&mut SplitMix64::keyed(&[self.seed, stream::PED_PARAMS, key]));
        let mut dests: Vec<WalkNodeId> = self.ped_flows.iter().map(|f| f.1).collect();
        if dests.is_empty() {
            dests = (0..self.net.walk_nodes.len()).collect();
        }
        if dests.is_empty() {
            return Err("there are no sidewalks".into());
        }
        let mut p = Ped {
            id: 0,
            key,
            alive: true,
            pos: at,
            vel: Vec2::new(0.0, 0.0),
            radius: pp.radius,
            v_pref,
            path: Vec::new(),
            path_from: Vec::new(),
            edge_idx: 0,
            state: PedState::Walking,
            committed: None,
            commit_time: 0.0,
            dest: 0,
            depart_time: self.time,
            violator: false,
            dest_stop: None,
            held: false,
            slow_time: 0.0,
            standing: false,
            facing: 0.0,
        };
        let mut last = Err("there is no destination".into());
        for d in dest_order(dests, &[self.seed, key, 0xADD1]) {
            p.dest = d;
            last = self.plan_ped(&p, at, false);
            match &last {
                Ok(_) => break,
                Err(e) if e != PED_TO_DEST && e != PED_NO_ROUTE => break,
                Err(_) => {}
            }
        }
        last.map(|q| (p, q))
            .map_err(|e| if e == PED_TO_DEST || e == PED_NO_ROUTE { "from there a person has no way out".into() } else { e })
    }

    /// Put held road user `id` back where it was picked up (or as near as
    /// there is room, on the same level; a vehicle lifted from a street goes
    /// back on that street only). Refused when there is no room now: try
    /// again later.
    pub fn put_back(&mut self, id: u64) -> Result<PutSpot, String> {
        let h = self.held.iter().find(|h| h.id == id).ok_or("that road user is not in the hand")?;
        // Try the place itself, then places along the old street (a
        // vehicle), then places around it.
        let mut places = vec![h.from];
        if let HeldBody::Vehicle(v) = &h.body {
            let mid = v.s - v.driver.length / 2.0;
            let l = &self.net.lanes[v.lane];
            for d in [-3.0, 3.0, -6.0, 6.0, -10.0, 10.0, -15.0, 15.0, -20.0, 20.0, -30.0, 30.0] {
                if l.link.is_some() && mid + d > 0.0 && mid + d < l.length {
                    places.push(l.geom.point_at(mid + d));
                }
            }
        }
        for r in [6.0, 12.0, 20.0, 30.0] {
            for k in 0..8 {
                let a = k as f64 * std::f64::consts::FRAC_PI_4;
                places.push(h.from + Vec2::new(a.cos(), a.sin()) * r);
            }
        }
        // The reason to give is the one for the place itself.
        let mut first = None;
        for at in places {
            match self.put_down_at(id, at, true) {
                Ok(spot) => return Ok(spot),
                Err(e) => first = first.or(Some(e)),
            }
        }
        Err(first.unwrap_or_default())
    }

    /// The lane, position and route of `v` put down at `at`.
    fn plan_vehicle(&self, v: &Vehicle, at: Vec2, back: bool) -> Result<VehiclePlan, String> {
        let m = v.class.mask();
        // Nearest link lane for this class: (sort key, lane, s of the body
        // middle); see `place_key`.
        let was = back.then(|| (level_of(self.net.lanes[v.lane].z_at(v.s)), v.route[v.route_idx]));
        let on_street = self.net.lanes[v.lane].link.is_some();
        let mut best: Option<([f64; 3], LaneId, f64)> = None;
        for (i, l) in self.net.lanes.iter().enumerate() {
            if l.link.is_none() || !l.allows(m) || !l.is_full() {
                continue;
            }
            let (s, lat) = l.geom.project(at);
            // The true distance to the closest point (the lateral offset
            // alone misses a tap beyond a segment end).
            let out = (l.geom.point_at(s).distance(at) - l.width / 2.0).max(0.0);
            if s <= 0.0 || s >= l.length || out > DROP_LANE_REACH {
                continue;
            }
            if was.is_some_and(|(level, _)| level_of(l.z_at(s)) != level) {
                continue; // never back onto the bridge above
            }
            if back && on_street && l.link != was.map(|(_, link)| link) {
                continue; // nor onto the oncoming side or a crossing street
            }
            let key = place_key(out, l.z_at(s), lat, was.map(|(_, link)| l.link == Some(link)));
            if best.is_none_or(|b| key < b.0) {
                best = Some((key, i, s));
            }
        }
        let Some((_, lane, mid)) = best else {
            return Err(if v.class.is_micro() { "put it on a street or a cycle lane" } else { "put it on a street" }.into());
        };
        let len = self.net.lanes[lane].length;
        let body = v.driver.length;
        if len < body + 1.0 {
            return Err("the street is too short there".into());
        }
        // (Not in the way of a long truck that turns past the stop line.)
        let end = len.min(self.swept_from(usize::MAX, lane)).max(body + 0.5);
        let s = (mid + body / 2.0).clamp(body + 0.5, end);
        if self.place_gap(v, lane, s, 0.0).is_none() {
            return Err(NO_ROOM.into());
        }
        let link = self.net.lanes[lane].link.unwrap();
        let dest = *v.route.last().unwrap();
        // At the end of the destination street it would arrive (and go
        // from the map) on the next step.
        if !back && link == dest && len - s < MIN_TRIP_LEFT {
            return Err(TO_DEST.into());
        }
        let new_route = if link == dest {
            vec![link]
        } else {
            let key = hash_words(&[v.agent_key, self.tick, 0x9D0F]);
            route(&self.net, &self.travel_times, &self.params.routing, m, link, dest, self.seed, key).ok_or(NO_ROUTE)?
        };
        let lat = if v.class.is_micro() { self.kerb_lat(lane, v.driver.width) } else { 0.0 };
        let (front, _) = self.net.lane_pose(lane, s, lat);
        let (rear, _) = self.net.lane_pose(lane, s - body, lat);
        let c = (front + rear) * 0.5;
        let spot = PutSpot { x: c.x, y: c.y, heading: (front - rear).angle(), length: body, width: v.driver.width };
        Ok(VehiclePlan { lane, s, route: new_route, spot })
    }

    fn commit_vehicle(&mut self, mut v: Vehicle, plan: VehiclePlan) -> Result<PutSpot, String> {
        let VehiclePlan { lane, s, route, spot } = plan;
        // The street goes back to the full model if it was in the fast one
        // (its vehicles then stand on the lanes: look for room again).
        let link = route[0];
        if self.meso.links[link].on {
            let mut on: Vec<bool> = self.meso.links.iter().map(|x| x.on).collect();
            on[link] = false;
            self.set_meso_links(&on);
            if self.place_gap(&v, lane, s, 0.0).is_none() {
                return Err(NO_ROOM.into());
            }
        }
        v.set_route(route);
        // A truck lifted from its delivery (or before it) gives it up: it
        // would stand where it is put down, or plan a stop off its new route.
        v.delivery = None;
        v.enter_link_time = self.time;
        self.any_emergency |= v.emergency;
        self.meso_place(v, lane, s, 0.0);
        Ok(spot)
    }

    /// The place and path of `p` put down at `at`.
    fn plan_ped(&self, p: &Ped, at: Vec2, back: bool) -> Result<PedPlan, String> {
        // Nearest sidewalk edge (not a crossing): (sort key, edge, s,
        // offset); see `place_key` (at corners several edges contain the
        // point).
        let was = back.then(|| {
            let e = p.path[p.edge_idx];
            let edge = &self.net.walk_edges[e];
            (level_of(edge.z_at(edge.geom.project(p.pos).0)), e)
        });
        let mut best: Option<([f64; 3], usize, f64, f64)> = None;
        for (i, e) in self.net.walk_edges.iter().enumerate() {
            if e.crossing.is_some() {
                continue;
            }
            let (s, lat) = e.geom.project(at);
            // The true distance to the closest point: `lat` is the offset
            // from the segment's line, which is small for a tap far beyond
            // the end of the edge along its line (the person then appeared
            // up to 2 km away, review of Braden's report).
            let out = (e.geom.point_at(s).distance(at) - e.width / 2.0).max(0.0);
            if out > DROP_WALK_REACH {
                continue;
            }
            if was.is_some_and(|(level, _)| level_of(e.z_at(s)) != level) {
                continue;
            }
            let key = place_key(out, e.z_at(s), lat, was.map(|(_, edge)| i == edge));
            if best.is_none_or(|b| key < b.0) {
                best = Some((key, i, s, lat));
            }
        }
        let Some((_, e, s, lat)) = best else { return Err("put people on a sidewalk".into()) };
        let edge = &self.net.walk_edges[e];
        // Walk on to whichever end gives the shorter way to the destination.
        let mut way: Option<(f64, WalkNodeId, Vec<usize>)> = None;
        for (end, along) in [(edge.b, edge.geom.length() - s), (edge.a, s)] {
            let rest = if end == p.dest { Some(Vec::new()) } else { walk_path(&self.net, end, p.dest) };
            let Some(rest) = rest else { continue };
            let d = along + rest.iter().map(|&q| self.net.walk_edges[q].geom.length()).sum::<f64>();
            if way.as_ref().is_none_or(|w| d < w.0) {
                way = Some((d, end, rest));
            }
        }
        let Some((left, end, rest)) = way else { return Err(PED_NO_ROUTE.into()) };
        // So near the destination the person would arrive (and go from the
        // map) on the next step.
        if !back && left < MIN_TRIP_LEFT {
            return Err(PED_TO_DEST.into());
        }
        let edge = &self.net.walk_edges[e];
        let start = edge.other(end);
        let mut path = vec![e];
        path.extend(rest);
        let mut path_from = Vec::with_capacity(path.len());
        let mut cur = start;
        for &q in &path {
            path_from.push(cur);
            cur = self.net.walk_edges[q].other(cur);
        }
        let half = (edge.width / 2.0 - p.radius).max(0.0);
        let pos = edge.geom.point_at(s) + edge.geom.tangent_at(s).perp_left() * lat.clamp(-half, half);
        // Room: no other person within a body width.
        if self.peds.iter().any(|q| q.alive && q.pos.distance(pos) < q.radius + p.radius + 0.1) {
            return Err(NO_ROOM.into());
        }
        let ahead = edge.geom.tangent_at(s) * if end == edge.b { 1.0 } else { -1.0 };
        let spot = PutSpot { x: pos.x, y: pos.y, heading: ahead.angle(), length: 2.0 * p.radius, width: 2.0 * p.radius };
        Ok(PedPlan { pos, path, path_from, spot })
    }

    fn commit_ped(&mut self, mut p: Ped, plan: PedPlan) -> PutSpot {
        let PedPlan { pos, path, path_from, spot } = plan;
        p.alive = true;
        p.pos = pos;
        p.vel = Vec2::new(0.0, 0.0);
        p.path = path;
        p.path_from = path_from;
        p.edge_idx = 0;
        p.state = PedState::Walking;
        p.committed = None;
        p.violator = false;
        let id = self.peds.iter().position(|q| !q.alive).unwrap_or(self.peds.len());
        p.id = id;
        if id == self.peds.len() {
            self.peds.push(p);
        } else {
            self.peds[id] = p;
        }
        spot
    }
}
