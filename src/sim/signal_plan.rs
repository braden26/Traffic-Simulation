//! Signal green times: the player changes the green time of each phase of a
//! junction while traffic moves. The signal then runs as a fixed-time signal
//! with these times until they are put back. Yellow, all-red and the
//! clearance time of the pedestrians do not change (they are for safety). A
//! change of the cycle length takes the signal out of its green wave.
use super::Simulation;
use crate::network::{LinkId, NodeId};
use crate::signals::{ControlMode, Stage};
use serde::Serialize;

/// Longest green time (s) that the player can set.
pub const MAX_GREEN: f64 = 90.0;
/// Shortest green time (s) in addition to the pedestrian clearance: MUTCD
/// 4I.06, at least 4 s of WALK where 7 s is not possible.
pub const MIN_WALK: f64 = 4.0;
/// Vehicles slower than this (m/s) stand in the queue.
const QUEUE_SPEED: f64 = 1.4;

/// One phase of a signal, for the player.
#[derive(Clone, Debug, Serialize)]
pub struct PhasePlan {
    /// Green time of the vehicles (s), with the pedestrian clearance. For a
    /// signal that adapts to the traffic: its longest green time.
    pub green: f64,
    /// Limits for `green`.
    pub least: f64,
    pub most: f64,
    /// The streets that have green in it.
    pub links: Vec<LinkId>,
    /// Vehicles that stand on these streets now.
    pub queue: usize,
    /// The phase has green now.
    pub on: bool,
}

#[derive(Clone, Debug, Serialize)]
pub struct SignalPlan {
    pub node: NodeId,
    pub phases: Vec<PhasePlan>,
    /// Cycle length (s) with these green times.
    pub cycle: f64,
    /// The signal adapts its green times to the traffic.
    pub adapts: bool,
    /// The player changed it.
    pub changed: bool,
}

/// Green times and mode of a signal as built: (controller, greens, mode).
pub(crate) type BuiltSignal = (usize, Vec<f64>, ControlMode);

impl Simulation {
    fn controller_of(&self, node: NodeId) -> Result<usize, String> {
        self.signals.controllers.iter().position(|c| c.node == node).ok_or_else(|| "no signal here".into())
    }

    /// The green times of the signal at `node`, and the queues.
    pub fn signal_plan(&self, node: NodeId) -> Result<SignalPlan, String> {
        let c = &self.signals.controllers[self.controller_of(node)?];
        let adapts = !matches!(c.mode, ControlMode::FixedTime);
        let mut phases = Vec::new();
        for (i, p) in c.phases.iter().enumerate() {
            let mut links: Vec<LinkId> = p
                .groups
                .iter()
                .flat_map(|&g| &self.net.signal_groups[g].connectors)
                .filter_map(|&q| self.net.lanes[self.net.lanes[q].from_lane?].link)
                .collect();
            links.sort_unstable();
            links.dedup();
            let clear = c.phase_clearance(i);
            phases.push(PhasePlan {
                green: if adapts { p.max_green } else { p.green } + clear,
                least: clear + MIN_WALK,
                most: MAX_GREEN.max(clear + MIN_WALK),
                queue: links.iter().map(|&l| self.standing_on(l)).sum(),
                links,
                on: c.current == i && matches!(c.stage, Stage::Green | Stage::PedClear),
            });
        }
        let cycle = phases.iter().map(|p| p.green + c.yellow + c.all_red.max(c.red_amber)).sum();
        Ok(SignalPlan {
            node,
            phases,
            cycle,
            adapts,
            changed: self.built_signals.iter().any(|b| self.signals.controllers[b.0].node == node),
        })
    }

    /// Vehicles that stand on `link` now, in both models.
    fn standing_on(&self, link: LinkId) -> usize {
        let micro =
            self.net.links[link].lanes.iter().flat_map(|&q| &self.occ[q]).filter(|o| o.main && !o.micro && o.v < QUEUE_SPEED).count();
        micro + self.meso_link_vehicles(link).iter().filter(|v| !v.1.is_micro() && v.3 < QUEUE_SPEED).count()
    }

    /// Set the vehicle green time (s, with the pedestrian clearance) of each
    /// phase of the signal at `node`. It runs with fixed times from now on.
    pub fn set_signal_greens(&mut self, node: NodeId, greens: &[f64]) -> Result<(), String> {
        let k = self.controller_of(node)?;
        let plan = self.signal_plan(node)?;
        if greens.len() != plan.phases.len() {
            return Err(format!("this signal has {} phases", plan.phases.len()));
        }
        for (g, p) in greens.iter().zip(&plan.phases) {
            if !(p.least - 1e-6..=p.most + 1e-6).contains(g) {
                return Err(format!("a green time of {g:.0} s is outside {:.0}-{:.0} s", p.least, p.most));
            }
        }
        let c = &mut self.signals.controllers[k];
        if !self.built_signals.iter().any(|b| b.0 == k) {
            self.built_signals.push((k, c.phases.iter().map(|p| p.green).collect(), c.mode));
        }
        let clear: Vec<f64> = (0..c.phases.len()).map(|i| c.phase_clearance(i)).collect();
        for ((p, g), clear) in c.phases.iter_mut().zip(greens).zip(clear) {
            p.green = g - clear;
        }
        c.mode = ControlMode::FixedTime;
        Ok(())
    }

    /// Put back the green times as built.
    pub fn reset_signal(&mut self, node: NodeId) -> Result<(), String> {
        let k = self.controller_of(node)?;
        if let Some(i) = self.built_signals.iter().position(|b| b.0 == k) {
            let (_, greens, mode) = self.built_signals.remove(i);
            let c = &mut self.signals.controllers[k];
            for (p, g) in c.phases.iter_mut().zip(greens) {
                p.green = g;
            }
            c.mode = mode;
        }
        Ok(())
    }

    /// Junctions whose signal the player changed.
    pub fn changed_signals(&self) -> Vec<NodeId> {
        self.built_signals.iter().map(|b| self.signals.controllers[b.0].node).collect()
    }

    /// The signal nearest to a point, within `reach` metres of its centre.
    pub fn signal_at(&self, p: crate::geom::Vec2, reach: f64) -> Option<NodeId> {
        let d = |n: NodeId| self.net.nodes[n].pos.distance(p);
        self.signals.controllers.iter().map(|c| c.node).filter(|&n| d(n) <= reach).min_by(|&a, &b| d(a).total_cmp(&d(b)))
    }
}
