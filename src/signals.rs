//! Traffic signal control: fixed-time, actuated, and max-pressure.
//!
//! See baseline Section 4.3 and pass 4 Section 1. A controller runs one node.
//! Each phase is a set of signal groups that are green together. Phase change
//! sequence for groups that end:
//!
//! 1. pedestrian clearance (flashing don't walk) while vehicles stay green,
//! 2. vehicle yellow (ITE kinematic formula),
//! 3. all-red,
//! 4. next phase green.
//!
//! Groups that are green in both phases stay green.

use crate::network::{GroupId, Network, NodeId};
use crate::params::Params;
use serde::{Deserialize, Serialize};

/// Aspect of a signal group. For pedestrian groups: Green = WALK,
/// Amber = flashing DON'T WALK, Red = DON'T WALK.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Aspect {
    Red,
    /// Red + amber before green (Europe). Drivers treat it as red.
    RedAmber,
    Amber,
    Green,
}

impl Aspect {
    /// True for aspects that forbid entering (red and red + amber).
    pub fn is_red(self) -> bool {
        matches!(self, Aspect::Red | Aspect::RedAmber)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Phase {
    pub groups: Vec<GroupId>,
    /// Green duration for fixed-time control (s).
    pub green: f64,
    pub min_green: f64,
    pub max_green: f64,
}

/// Least green (s) before an emergency vehicle ends a phase [D].
const PREEMPT_MIN_GREEN: f64 = 5.0;

#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub enum ControlMode {
    FixedTime,
    /// Gap-out / max-out actuated control.
    Actuated {
        passage_time: f64,
    },
    /// Max-pressure (Varaiya 2013), evaluated every `decision_interval` after min green.
    MaxPressure {
        decision_interval: f64,
        threshold: f64,
    },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Stage {
    Green,
    PedClear,
    Yellow,
    AllRed,
}

/// Measured demand for one signal group, filled by the simulation each step.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize)]
pub struct GroupDemand {
    /// Vehicles waiting or approaching for this group.
    pub vehicles: u32,
    /// A vehicle is inside the passage (extension) zone.
    pub in_passage_zone: bool,
    /// Pedestrians waiting for this group.
    pub peds: u32,
    /// Max-pressure value: upstream queue minus downstream queue.
    pub pressure: f64,
    /// A transit vehicle with signal priority approaches.
    pub transit: bool,
    /// An emergency vehicle comes, and the signals give way to it.
    #[serde(default)]
    pub emergency: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Controller {
    pub node: NodeId,
    pub phases: Vec<Phase>,
    pub mode: ControlMode,
    pub yellow: f64,
    pub all_red: f64,
    /// Red + amber time shown to starting vehicle groups at the end of all-red (s).
    pub red_amber: f64,
    /// Pedestrian clearance time per group (0 for vehicle groups).
    pub ped_clearance: Vec<(GroupId, f64)>,
    /// Maximum green extension for transit priority (s).
    pub tsp_extension: f64,
    // State.
    pub current: usize,
    pub next: usize,
    pub stage: Stage,
    pub stage_time: f64,
    pub green_time: f64,
    pub since_detection: f64,
    pub since_decision: f64,
}

impl Controller {
    fn is_ped_group(&self, g: GroupId) -> bool {
        self.ped_clearance.iter().any(|&(x, _)| x == g)
    }
    fn ped_clear_of(&self, g: GroupId) -> f64 {
        self.ped_clearance.iter().find(|&&(x, _)| x == g).map_or(0.0, |&(_, t)| t)
    }
    /// Groups of the current phase that are not in the next phase.
    fn ending_groups(&self) -> Vec<GroupId> {
        let nxt = &self.phases[self.next].groups;
        self.phases[self.current].groups.iter().copied().filter(|g| !nxt.contains(g)).collect()
    }
    fn ped_clear_time(&self) -> f64 {
        self.ending_groups().iter().map(|&g| self.ped_clear_of(g)).fold(0.0, f64::max)
    }

    /// Pedestrian clearance (s) at the end of phase `i` in the fixed-time
    /// cycle. The vehicles of the phase stay green in it.
    pub fn phase_clearance(&self, i: usize) -> f64 {
        let next = &self.phases[(i + 1) % self.phases.len()].groups;
        self.phases[i].groups.iter().filter(|g| !next.contains(g)).map(|&g| self.ped_clear_of(g)).fold(0.0, f64::max)
    }

    pub fn cycle_time(&self) -> f64 {
        // Fixed-time cycle: green + transitions of each phase (approximate:
        // uses the clearance of ending pedestrian groups for each step).
        let mut t = 0.0;
        for i in 0..self.phases.len() {
            t += self.phases[i].green + self.phase_clearance(i) + self.yellow + self.all_red.max(self.red_amber);
        }
        t
    }

    fn has_demand(&self, phase: usize, d: &[GroupDemand]) -> bool {
        self.phases[phase].groups.iter().any(|&g| d[g].vehicles > 0 || d[g].peds > 0 || d[g].transit)
    }

    fn pressure(&self, phase: usize, d: &[GroupDemand]) -> f64 {
        self.phases[phase].groups.iter().map(|&g| d[g].pressure + if d[g].transit { 20.0 } else { 0.0 }).sum()
    }

    /// Decide whether the green stage ends now and which phase follows.
    fn decide_end(&mut self, d: &[GroupDemand], dt: f64) -> Option<usize> {
        let n = self.phases.len();
        // Preemption: hold or call the phase of an emergency vehicle.
        let siren = |p: &usize| self.phases[*p].groups.iter().any(|&g| d[g].emergency);
        if siren(&self.current) {
            return None;
        }
        if let Some(p) = (1..n).map(|k| (self.current + k) % n).find(siren) {
            return (self.green_time >= PREEMPT_MIN_GREEN.min(self.phases[self.current].min_green)).then_some(p);
        }
        let ph = &self.phases[self.current];
        match self.mode {
            ControlMode::FixedTime => {
                if self.green_time >= ph.green - 1e-9 {
                    Some((self.current + 1) % n)
                } else {
                    None
                }
            }
            ControlMode::Actuated { passage_time } => {
                let transit_here = ph.groups.iter().any(|&g| d[g].transit);
                if ph.groups.iter().any(|&g| d[g].in_passage_zone) {
                    self.since_detection = 0.0;
                } else {
                    self.since_detection += dt;
                }
                if self.green_time < ph.min_green {
                    return None;
                }
                let max_g = if transit_here { ph.max_green + self.tsp_extension } else { ph.max_green };
                let gap_out = self.since_detection >= passage_time && !transit_here;
                let max_out = self.green_time >= max_g;
                if !(gap_out || max_out) {
                    return None;
                }
                // Next phase in sequence that has demand.
                (1..n).map(|k| (self.current + k) % n).find(|&p| self.has_demand(p, d))
            }
            ControlMode::MaxPressure { decision_interval, threshold } => {
                self.since_decision += dt;
                if self.green_time < ph.min_green {
                    return None;
                }
                let max_out = self.green_time >= ph.max_green;
                if self.since_decision < decision_interval && !max_out {
                    return None;
                }
                self.since_decision = 0.0;
                let cur = self.pressure(self.current, d);
                let mut best: Option<(usize, f64)> = None;
                for k in 1..n {
                    let p = (self.current + k) % n;
                    if !self.has_demand(p, d) {
                        continue;
                    }
                    let pr = self.pressure(p, d);
                    if best.is_none_or(|(_, b)| pr > b) {
                        best = Some((p, pr));
                    }
                }
                match best {
                    Some((p, pr)) if max_out || pr > cur + threshold => Some(p),
                    _ => None,
                }
            }
        }
    }

    /// Advance the controller and write aspects for its groups.
    pub fn step(&mut self, dt: f64, d: &[GroupDemand], aspects: &mut [Aspect]) {
        self.stage_time += dt;
        if self.stage == Stage::Green {
            self.green_time += dt;
        }
        loop {
            match self.stage {
                Stage::Green => {
                    if let Some(nxt) = self.decide_end(d, dt) {
                        self.next = nxt;
                        self.stage_time = 0.0;
                        self.stage = if self.ped_clear_time() > 0.0 { Stage::PedClear } else { Stage::Yellow };
                        continue;
                    }
                }
                Stage::PedClear => {
                    if self.stage_time >= self.ped_clear_time() - 1e-9 {
                        self.stage_time -= self.ped_clear_time();
                        self.stage = Stage::Yellow;
                        continue;
                    }
                }
                Stage::Yellow => {
                    if self.stage_time >= self.yellow - 1e-9 {
                        self.stage_time -= self.yellow;
                        self.stage = Stage::AllRed;
                        continue;
                    }
                }
                Stage::AllRed => {
                    let dur = self.all_red.max(self.red_amber);
                    if self.stage_time >= dur - 1e-9 {
                        self.stage_time -= dur;
                        self.current = self.next;
                        self.stage = Stage::Green;
                        self.green_time = self.stage_time;
                        self.since_detection = 0.0;
                        self.since_decision = 0.0;
                        continue;
                    }
                }
            }
            break;
        }
        self.write_aspects(aspects);
    }

    pub fn write_aspects(&self, aspects: &mut [Aspect]) {
        for p in &self.phases {
            for &g in &p.groups {
                aspects[g] = Aspect::Red;
            }
        }
        let cur = &self.phases[self.current].groups;
        let nxt = &self.phases[self.next].groups;
        // A group is ending when it is not in the next phase (only outside green).
        let ending = |g: &GroupId| self.stage != Stage::Green && !nxt.contains(g);
        for &g in cur {
            let ped = self.is_ped_group(g);
            aspects[g] = if !ending(&g) {
                Aspect::Green
            } else {
                match (self.stage, ped) {
                    (Stage::Green, _) => Aspect::Green,
                    (Stage::PedClear, true) => Aspect::Amber,
                    (Stage::PedClear, false) => Aspect::Green,
                    (Stage::Yellow, false) => Aspect::Amber,
                    (Stage::Yellow, true) | (Stage::AllRed, _) => Aspect::Red,
                }
            };
        }
        // Red-amber (regions that show it): at the end of the all-red, the
        // vehicle groups that start with the next phase show red and amber
        // for `red_amber` seconds.
        if self.stage == Stage::AllRed && self.red_amber > 0.0 {
            let dur = self.all_red.max(self.red_amber);
            if self.stage_time >= dur - self.red_amber - 1e-9 {
                for &g in nxt {
                    if !cur.contains(&g) && !self.is_ped_group(g) {
                        aspects[g] = Aspect::RedAmber;
                    }
                }
            }
        }
    }

    /// Run the controller for `seconds` with no detected demand and without
    /// touching the simulation's aspects. Use it before `add_controller` to
    /// give a fixed-time plan an offset (signal coordination, green waves).
    pub fn advance(&mut self, seconds: f64, dt: f64) {
        let n = self
            .phases
            .iter()
            .flat_map(|p| p.groups.iter().copied())
            .chain(self.ped_clearance.iter().map(|x| x.0))
            .max()
            .map_or(0, |g| g + 1);
        let demand = vec![GroupDemand::default(); n];
        let mut aspects = vec![Aspect::Red; n];
        for _ in 0..(seconds / dt).round() as u64 {
            self.step(dt, &demand, &mut aspects);
        }
    }

    /// Time (s) from now until `phase` next starts its green, with no
    /// detected demand (exact for fixed-time control, to one step `dt`).
    pub fn time_to_phase_start(&self, phase: usize, dt: f64) -> f64 {
        assert!(phase < self.phases.len(), "no such phase");
        let mut c = self.clone();
        let mut t = 0.0;
        loop {
            let was_green = c.current == phase && c.stage == Stage::Green;
            c.advance(dt, dt);
            t += dt;
            if !was_green && c.current == phase && c.stage == Stage::Green {
                return t - c.green_time;
            }
            assert!(t < 3600.0, "phase {phase} never starts");
        }
    }

    /// Time (s) until the current phase can end at the earliest. Used by
    /// drivers for nothing yet; exposed for the UI.
    pub fn time_in_green(&self) -> f64 {
        self.green_time
    }
}

/// ITE yellow change interval: Y = t + V / (2a + 2Gg) (pass 4 Section 1).
pub fn ite_yellow(speed: f64, grade: f64, p: &Params) -> f64 {
    let s = &p.signal;
    s.reaction_time + speed / (2.0 * s.ite_decel + 2.0 * grade * 9.81)
}

/// ITE red clearance: R = (W + L) / V (pass 4 Section 1), at least 0.5 s
/// and at most 6 s (MUTCD 4D.26 upper limit; a wide junction needs more than
/// the usual 1-2 s).
pub fn ite_all_red(speed: f64, width: f64) -> f64 {
    ((width + 6.1) / speed.max(1.0)).clamp(0.5, 6.0)
}

/// Webster optimum cycle C0 = (1.5 L + 5) / (1 - Y) (baseline Section 4.3).
/// `lost_time` = total lost time per cycle L (s); `flow_ratios` = critical
/// flow ratio y of each phase. Returns (cycle, green per phase). Returns
/// None if Y >= 0.95 (oversaturated).
pub fn webster(lost_time: f64, flow_ratios: &[f64]) -> Option<(f64, Vec<f64>)> {
    let y: f64 = flow_ratios.iter().sum();
    if y >= 0.95 || flow_ratios.is_empty() {
        return None;
    }
    let c = ((1.5 * lost_time + 5.0) / (1.0 - y)).clamp(30.0, 180.0);
    let effective = c - lost_time;
    let greens = flow_ratios.iter().map(|&r| if y > 0.0 { effective * r / y } else { effective / flow_ratios.len() as f64 }).collect();
    Some((c, greens))
}

/// All signal controllers and the current aspect of every group.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Signals {
    pub controllers: Vec<Controller>,
    pub aspects: Vec<Aspect>,
    /// Time (s) since the start of the green, by group (0 if not green).
    green_for: Vec<f64>,
}

impl Signals {
    pub fn new(net: &Network) -> Self {
        Self { controllers: Vec::new(), aspects: vec![Aspect::Red; net.signal_groups.len()], green_for: vec![0.0; net.signal_groups.len()] }
    }

    pub fn aspect(&self, g: GroupId) -> Aspect {
        self.aspects.get(g).copied().unwrap_or(Aspect::Red)
    }

    pub fn step(&mut self, dt: f64, demand: &[GroupDemand]) {
        for c in &mut self.controllers {
            c.step(dt, demand, &mut self.aspects);
        }
        for (t, a) in self.green_for.iter_mut().zip(&self.aspects) {
            *t = if *a == Aspect::Green { *t + dt } else { 0.0 };
        }
    }

    /// Time (s) since the start of the green of group `g` (0 if not green).
    pub fn green_for(&self, g: GroupId) -> f64 {
        self.green_for.get(g).copied().unwrap_or(0.0)
    }

    /// Ensure the aspect table covers all groups of the network.
    pub fn sync_groups(&mut self, net: &Network) {
        self.aspects.resize(net.signal_groups.len(), Aspect::Red);
        self.green_for.resize(net.signal_groups.len(), 0.0);
    }
}

/// Build a standard two-axis plan for a signalised node: one vehicle group
/// per approach, one pedestrian group per crossing. Phase A serves the
/// approaches parallel to the first approach and the crossings parallel to
/// them; phase B serves the rest. Far turns are permissive (they yield to
/// opposing traffic through the conflict rules).
pub fn auto_plan(net: &mut Network, node: NodeId, mode: ControlMode, p: &Params) -> Controller {
    let in_links = net.nodes[node].in_links.clone();
    assert!(!in_links.is_empty(), "signal node without approaches");
    let dir_of = |net: &Network, l: usize| net.links[l].reference.end_dir();
    let axis_dir = dir_of(net, in_links[0]);
    let mut groups_a = Vec::new();
    let mut groups_b = Vec::new();
    let mut max_speed: f64 = 5.0;
    let mut max_width: f64 = 0.0;
    for &l in &in_links {
        let conns: Vec<usize> =
            net.nodes[node].connectors.iter().copied().filter(|&c| net.lanes[net.lanes[c].from_lane.unwrap()].link == Some(l)).collect();
        if conns.is_empty() {
            continue;
        }
        max_speed = max_speed.max(net.links[l].speed_limit);
        let g = net.add_signal_group(node, conns, vec![]);
        if dir_of(net, l).dot(axis_dir).abs() > 0.7 {
            groups_a.push(g);
        } else {
            groups_b.push(g);
        }
    }
    let mut ped = Vec::new();
    for x in net.nodes[node].crossings.clone() {
        if net.crossings[x].control != crate::network::CrossingControl::Signal {
            continue;
        }
        max_width = max_width.max(net.crossings[x].length);
        // A crossing spans a road; it is parallel to traffic on the other axis.
        let road = net.crossings[x].road_links[0];
        // Direction of the road at this node (the link may enter or leave it).
        let rl = &net.links[road];
        let road_dir = if rl.to == node { rl.reference.end_dir() } else { rl.reference.start_dir() };
        let g = net.add_signal_group(node, vec![], vec![x]);
        ped.push((g, net.crossings[x].length / p.signal.ped_clearance_speed));
        if road_dir.dot(axis_dir).abs() > 0.7 {
            groups_b.push(g);
        } else {
            groups_a.push(g);
        }
    }
    let ped_min = |groups: &Vec<GroupId>| {
        let has_ped = groups.iter().any(|g| ped.iter().any(|&(x, _)| x == *g));
        if has_ped {
            p.signal.min_walk
        } else {
            5.0
        }
    };
    let mut phases = vec![Phase { min_green: ped_min(&groups_a), groups: groups_a, green: 30.0, max_green: 50.0 }];
    if !groups_b.is_empty() {
        phases.push(Phase { min_green: ped_min(&groups_b), groups: groups_b, green: 30.0, max_green: 50.0 });
    }
    let yellow = ite_yellow(max_speed, 0.0, p);
    let all_red = ite_all_red(max_speed, (2.0 * net.nodes[node].radius).max(max_width));
    let mut c = Controller {
        node,
        phases,
        mode,
        yellow,
        all_red,
        red_amber: p.signal.red_amber,
        ped_clearance: ped,
        tsp_extension: 10.0,
        current: 0,
        next: 0,
        stage: Stage::Green,
        stage_time: 0.0,
        green_time: 0.0,
        since_detection: 0.0,
        since_decision: 0.0,
    };
    c.next = if c.phases.len() > 1 { 1 } else { 0 };
    c
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ctl(mode: ControlMode) -> Controller {
        Controller {
            node: 0,
            phases: vec![
                Phase { groups: vec![0, 2], green: 20.0, min_green: 5.0, max_green: 40.0 },
                Phase { groups: vec![1], green: 10.0, min_green: 5.0, max_green: 40.0 },
            ],
            mode,
            yellow: 3.0,
            all_red: 1.0,
            red_amber: 0.0,
            ped_clearance: vec![(2, 8.0)],
            tsp_extension: 10.0,
            current: 0,
            next: 1,
            stage: Stage::Green,
            stage_time: 0.0,
            green_time: 0.0,
            since_detection: 0.0,
            since_decision: 0.0,
        }
    }

    #[test]
    fn fixed_time_sequence_and_cycle() {
        let mut c = ctl(ControlMode::FixedTime);
        let mut asp = vec![Aspect::Red; 3];
        let d = vec![GroupDemand::default(); 3];
        let dt = 0.25;
        let mut log = Vec::new();
        let mut t = 0.0;
        while t < 2.0 * c.cycle_time() {
            c.step(dt, &d, &mut asp);
            t += dt;
            log.push((t, asp.clone()));
        }
        // Cycle: 20 + 8 (ped clear) + 3 + 1 + 10 + 0 + 3 + 1 = 46 s.
        assert!((c.cycle_time() - 46.0).abs() < 1e-9);
        // Never green on both conflicting groups 0 and 1.
        for (_, a) in &log {
            assert!(!(a[0] != Aspect::Red && a[1] != Aspect::Red), "{a:?}");
        }
        // At t = 22 s: ped clearance (group 2 flashing) while group 0 green.
        let at = |tt: f64| &log.iter().find(|(t, _)| (*t - tt).abs() < 1e-9).unwrap().1;
        assert_eq!(at(22.0)[2], Aspect::Amber);
        assert_eq!(at(22.0)[0], Aspect::Green);
        assert_eq!(at(29.0)[0], Aspect::Amber);
        assert_eq!(at(29.0)[2], Aspect::Red);
        assert_eq!(at(31.5)[0], Aspect::Red);
        assert_eq!(at(31.5)[1], Aspect::Red);
        assert_eq!(at(33.0)[1], Aspect::Green);
    }

    #[test]
    fn actuated_gaps_out_and_skips_empty_phase() {
        let mut c = ctl(ControlMode::Actuated { passage_time: 3.0 });
        let mut asp = vec![Aspect::Red; 3];
        let mut d = vec![GroupDemand::default(); 3];
        // No demand anywhere: rests in green.
        for _ in 0..200 {
            c.step(0.25, &d, &mut asp);
        }
        assert_eq!(c.stage, Stage::Green);
        assert_eq!(c.current, 0);
        // Demand on phase 1: phase 0 gaps out (no detection) and changes.
        d[1].vehicles = 3;
        for _ in 0..4 {
            c.step(0.25, &d, &mut asp);
        }
        assert_ne!(c.stage, Stage::Green);
    }

    #[test]
    fn max_pressure_switches_to_higher_pressure() {
        let mut c = ctl(ControlMode::MaxPressure { decision_interval: 5.0, threshold: 1.0 });
        let mut asp = vec![Aspect::Red; 3];
        let mut d = vec![GroupDemand::default(); 3];
        d[0].vehicles = 1;
        d[0].pressure = 1.0;
        d[1].vehicles = 10;
        d[1].pressure = 10.0;
        for _ in 0..40 {
            c.step(0.25, &d, &mut asp);
        }
        assert_eq!(c.next, 1);
        assert_ne!(c.stage, Stage::Green);
    }

    #[test]
    fn webster_example() {
        // L = 10 s, y = 0.3 + 0.2: C0 = (15 + 5) / 0.5 = 40 s.
        let (c, g) = webster(10.0, &[0.3, 0.2]).unwrap();
        assert!((c - 40.0).abs() < 1e-9);
        assert!((g[0] - 18.0).abs() < 1e-9 && (g[1] - 12.0).abs() < 1e-9);
        assert!(webster(10.0, &[0.5, 0.5]).is_none());
    }

    #[test]
    fn ite_yellow_values() {
        let p = Params::default();
        // 50 km/h: 1 + 13.89 / 6.1 = 3.28 s (typical 3.2 s for 25-35 mph).
        let y = ite_yellow(50.0 / 3.6, 0.0, &p);
        assert!((y - 3.277).abs() < 0.01, "{y}");
    }
}
