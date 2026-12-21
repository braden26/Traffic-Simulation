//! Pick-up tool: the player lifts a road user out of the traffic and puts it
//! down somewhere else (a sandbox tool for the game). A held road user is
//! out of the simulation: nothing sees it, and its trip clock runs on. Put
//! down on a street (vehicles) or a sidewalk (pedestrians), it chooses a new
//! route from there to its own destination and goes on from rest.
//!
//! Agent ids are the snapshot ids (`AgentSnapshot.id`): a vehicle's agent
//! key, or `PED_ID_BASE` + a pedestrian's key.
use super::Simulation;
use crate::geom::Vec2;
use crate::network::{LaneId, WalkNodeId, LEVEL_SEPARATION};
use crate::pedestrian::{Ped, PedState};
use crate::routing::{route, walk_path};
use crate::vehicle::Vehicle;

/// Snapshot ids of pedestrians start here.
pub const PED_ID_BASE: u64 = 1 << 40;
/// A vehicle is put on a lane within this distance (m) of the lane edge.
const DROP_LANE_REACH: f64 = 4.0;
/// A pedestrian is put on a sidewalk within this distance (m) of its edge.
const DROP_WALK_REACH: f64 = 12.0;
/// Least way left to the destination after a put-down (m).
const MIN_TRIP_LEFT: f64 = 8.0;

/// Level index of an elevation (0 at grade, 1 one deck up).
fn level_of(z: f64) -> f64 {
    (z / LEVEL_SEPARATION).round()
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
    pub fn put_down(&mut self, id: u64, at: Vec2) -> Result<(), String> {
        self.put_down_at(id, at, false)
    }

    /// `back`: put back where it was picked up. It may then be near its
    /// destination (a put-down there is refused, because it would arrive
    /// and go from the map at once).
    fn put_down_at(&mut self, id: u64, at: Vec2, back: bool) -> Result<(), String> {
        let k = self.held.iter().position(|h| h.id == id).ok_or("that road user is not in the hand")?;
        match self.held[k].body.clone() {
            HeldBody::Vehicle(v) => self.put_down_vehicle(*v, at, back)?,
            HeldBody::Pedestrian(p) => self.put_down_ped(*p, at, back)?,
        }
        self.held.remove(k);
        Ok(())
    }

    /// Put held road user `id` back where it was picked up (or as near as
    /// there is room).
    pub fn put_back(&mut self, id: u64) -> Result<(), String> {
        let from = self.held.iter().find(|h| h.id == id).ok_or("that road user is not in the hand")?.from;
        let mut last = String::new();
        // Try the place itself, then places around it.
        for r in [0.0, 6.0, 12.0, 20.0, 30.0] {
            for k in 0..if r == 0.0 { 1 } else { 8 } {
                let a = k as f64 * std::f64::consts::FRAC_PI_4;
                match self.put_down_at(id, from + Vec2::new(a.cos(), a.sin()) * r, true) {
                    Ok(()) => return Ok(()),
                    Err(e) => last = e,
                }
            }
        }
        Err(last)
    }

    fn put_down_vehicle(&mut self, mut v: Vehicle, at: Vec2, back: bool) -> Result<(), String> {
        let m = v.class.mask();
        // Nearest link lane for this class: (distance outside the lane,
        // minus the level, |offset|, lane, s of the body middle). Where
        // roads cross at different levels, the top one (drawn over the
        // others) wins.
        let mut best: Option<(f64, f64, f64, LaneId, f64)> = None;
        for (i, l) in self.net.lanes.iter().enumerate() {
            if l.link.is_none() || !l.allows(m) {
                continue;
            }
            let (s, lat) = l.geom.project(at);
            // The true distance to the closest point (the lateral offset
            // alone misses a tap beyond a segment end).
            let out = (l.geom.point_at(s).distance(at) - l.width / 2.0).max(0.0);
            if s <= 0.0 || s >= l.length || out > DROP_LANE_REACH {
                continue;
            }
            let level = -level_of(l.z_at(s));
            if best.is_none_or(|b| (out, level, lat.abs()) < (b.0, b.1, b.2)) {
                best = Some((out, level, lat.abs(), i, s));
            }
        }
        let Some((_, _, _, lane, mid)) = best else {
            return Err(if v.class.is_micro() { "put it on a street or a cycle lane" } else { "put it on a street" }.into());
        };
        let link = self.net.lanes[lane].link.unwrap();
        let dest = *v.route.last().unwrap();
        let new_route = if link == dest {
            vec![link]
        } else {
            let key = crate::rng::hash_words(&[v.agent_key, self.tick, 0x9D0F]);
            route(&self.net, &self.travel_times, &self.params.routing, m, link, dest, self.seed, key)
                .ok_or("from there it cannot reach its destination")?
        };
        // The street goes back to the full model if it was in the fast one.
        if self.meso.links[link].on {
            let mut on: Vec<bool> = self.meso.links.iter().map(|x| x.on).collect();
            on[link] = false;
            self.set_meso_links(&on);
        }
        let len = self.net.lanes[lane].length;
        let s = (mid + v.driver.length / 2.0).clamp(v.driver.length + 0.5, len.max(v.driver.length + 0.5));
        // At the end of the destination street it would arrive (and go
        // from the map) on the next step.
        if !back && link == dest && len - s < MIN_TRIP_LEFT {
            return Err("that is where it was going: put it further back".into());
        }
        v.route = new_route;
        v.route_idx = 0;
        // A truck lifted from its delivery (or before it) gives it up: it
        // would stand where it is put down, or plan a stop off its new route.
        v.delivery = None;
        v.enter_link_time = self.time;
        if self.place_gap(&v, lane, s, 0.0).is_none() {
            return Err("no room there".into());
        }
        self.meso_place(v, lane, s, 0.0);
        Ok(())
    }

    fn put_down_ped(&mut self, mut p: Ped, at: Vec2, back: bool) -> Result<(), String> {
        // Nearest sidewalk edge (not a crossing): least distance outside
        // the edge, then the top level, then the least offset from the
        // centre line (at corners several edges contain the point).
        let mut best: Option<(f64, f64, f64, usize, f64, f64)> = None;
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
            let level = -level_of(e.z_at(s));
            if best.is_none_or(|b| (out, level, lat.abs()) < (b.0, b.1, b.2)) {
                best = Some((out, level, lat.abs(), i, s, lat));
            }
        }
        let Some((_, _, _, e, s, lat)) = best else { return Err("put people on a sidewalk".into()) };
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
        let Some((left, end, rest)) = way else { return Err("from there the person cannot reach their destination".into()) };
        // So near the destination the person would arrive (and go from the
        // map) on the next step.
        if !back && left < MIN_TRIP_LEFT {
            return Err("that is where they were going: put them further away".into());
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
            return Err("no room there".into());
        }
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
        Ok(())
    }
}
