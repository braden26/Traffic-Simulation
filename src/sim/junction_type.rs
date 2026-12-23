//! The player changes how a junction is controlled while traffic moves: stop
//! signs for everyone (all-way stop) or traffic lights. The lanes stay as they
//! are. A roundabout needs other roads: the city is built again with it (see
//! `scenarios::demo_city_with`).

use super::Simulation;
use crate::geom::Vec2;
use crate::network::{ConflictKind, CrossingControl, CrossingId, NodeControl, NodeId, PathRef};
use crate::signals::{auto_plan, ControlMode, Controller};

/// Roads faster than this (m/s) get no stop signs or lights [D]: 70 km/h.
const FASTEST: f64 = 70.0 / 3.6;

/// A changed junction, as built.
#[derive(Clone, Debug)]
pub(crate) struct BuiltJunction {
    node: NodeId,
    control: NodeControl,
    crossings: Vec<(CrossingId, CrossingControl)>,
    /// Its traffic lights, while it has none, and since when (s).
    lights: Option<(Controller, f64)>,
}

impl Simulation {
    /// The player can change the control of `node`: it has lights or stop
    /// signs, or streets cross there; it is no part of a roundabout, and no
    /// road is a freeway.
    pub fn can_change_junction(&self, node: NodeId) -> bool {
        let Some(n) = self.net.nodes.get(node) else { return false };
        let link_in = |c: usize| self.net.lanes[c].from_lane.and_then(|l| self.net.lanes[l].link);
        let crosses = |c: usize| {
            self.net.lanes[c].conflicts.iter().any(|k| match k.other {
                PathRef::Lane(o) => k.kind == ConflictKind::Cross && link_in(o) != link_in(c),
                PathRef::Crossing(_) => false,
            })
        };
        n.control != NodeControl::Roundabout
            && n.in_links.iter().chain(&n.out_links).all(|&l| self.net.links[l].speed_limit <= FASTEST)
            && (matches!(n.control, NodeControl::Signal | NodeControl::AllWayStop) || n.connectors.iter().any(|&c| crosses(c)))
    }

    /// The junction nearest to a point that can change, within `reach` m.
    pub fn junction_at(&self, p: Vec2, reach: f64) -> Option<NodeId> {
        let d = |n: &NodeId| self.net.nodes[*n].pos.distance(p);
        (0..self.net.nodes.len()).filter(|n| d(n) <= reach && self.can_change_junction(*n)).min_by(|a, b| d(a).total_cmp(&d(b)))
    }

    /// Give `node` stop signs for everyone (`NodeControl::AllWayStop`),
    /// traffic lights (`NodeControl::Signal`), or its control as built.
    pub fn set_junction_control(&mut self, node: NodeId, control: NodeControl) -> Result<(), String> {
        if !self.can_change_junction(node) {
            return Err("this junction cannot change".into());
        }
        let now = self.net.nodes[node].control;
        if now == control {
            return Ok(());
        }
        let built = self.built_junctions.iter().position(|b| b.node == node);
        let as_built = built.map_or(now, |i| self.built_junctions[i].control);
        if !matches!(control, NodeControl::AllWayStop | NodeControl::Signal) && control != as_built {
            return Err("a junction can get stop signs or traffic lights".into());
        }
        let i = built.unwrap_or_else(|| {
            let crossings = self.net.nodes[node].crossings.iter().map(|&x| (x, self.net.crossings[x].control)).collect();
            self.built_junctions.push(BuiltJunction { node, control: now, crossings, lights: None });
            self.built_junctions.len() - 1
        });
        if self.controller_of(node).is_ok() {
            self.reset_signal(node)?;
            let k = self.controller_of(node)?;
            self.built_junctions[i].lights = Some((self.signals.controllers.remove(k), self.time));
        }
        let crossings: Vec<_> = self.built_junctions[i]
            .crossings
            .iter()
            .map(|&(x, c)| {
                let new = match (control, c) {
                    (NodeControl::Signal, _) => CrossingControl::Signal,
                    (_, CrossingControl::Signal) => CrossingControl::Zebra,
                    _ => c,
                };
                (x, new)
            })
            .collect();
        for (x, c) in crossings {
            self.net.crossings[x].control = c;
        }
        self.net.set_node_control(node, control, &self.params);
        if control == NodeControl::Signal {
            let lights = match self.built_junctions[i].lights.take() {
                Some((mut c, since)) => {
                    self.net.join_signal_groups(node);
                    // A fixed-time signal comes back in its green wave.
                    if matches!(c.mode, ControlMode::FixedTime) {
                        c.advance(self.time - since, self.params.sim.dt);
                    }
                    c
                }
                None => auto_plan(&mut self.net, node, ControlMode::Actuated { passage_time: 3.0 }, &self.params),
            };
            self.add_controller(lights);
        }
        for v in self.vehicles.iter_mut().filter(|v| v.alive && v.committed.is_none()) {
            if self.net.lanes[v.lane].link.is_some_and(|l| self.net.links[l].to == node) {
                v.stopped_at_line = false;
                v.amber_go = None;
            }
        }
        if control == as_built && self.built_junctions[i].lights.is_none() {
            self.built_junctions.remove(i);
        }
        Ok(())
    }

    /// Give `node` its control as built.
    pub fn reset_junction(&mut self, node: NodeId) -> Result<(), String> {
        match self.built_junctions.iter().find(|b| b.node == node).map(|b| b.control) {
            Some(control) => self.set_junction_control(node, control),
            None => Ok(()),
        }
    }

    /// Junctions that the player changed.
    pub fn changed_junctions(&self) -> Vec<NodeId> {
        self.built_junctions.iter().filter(|b| self.net.nodes[b.node].control != b.control).map(|b| b.node).collect()
    }
}
