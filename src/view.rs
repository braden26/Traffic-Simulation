//! Bridge from the simulation to `traffic-view-api`, the renderer-neutral
//! view data that the debug viewer (`viewer/`) and a game engine read.
//!
//! Read only: nothing here changes the simulation. It maps the types in
//! [`crate::snapshot`] to the view types, so `snapshot` stays the single
//! place that reads simulation internals.

use crate::network::{modes, CrossingControl as CoreCrossing};
use crate::signals::Aspect;
use crate::sim::Simulation;
use crate::snapshot::{self, AgentKind as CoreKind};
use traffic_view_api as v;

/// Id ranges, so that lanes, crossings, walkways and rail lines of the core
/// (each numbered from 0) get distinct [`v::LaneView`] ids.
pub const CROSSING_ID_BASE: u32 = 1_000_000;
pub const WALKWAY_ID_BASE: u32 = 2_000_000;
pub const RAIL_ID_BASE: u32 = 3_000_000;

fn lane_kind(m: u8) -> v::LaneKind {
    if m == modes::TRAM {
        v::LaneKind::Tram
    } else if m & modes::MOTOR == 0 && m & modes::MICRO != 0 {
        v::LaneKind::Bike
    } else if m & modes::MOTOR == modes::BUS {
        v::LaneKind::Bus
    } else {
        v::LaneKind::Road
    }
}

fn signal_target(m: u8) -> v::SignalTarget {
    match lane_kind(m) {
        v::LaneKind::Tram => v::SignalTarget::Tram,
        v::LaneKind::Bike => v::SignalTarget::Bike,
        _ => v::SignalTarget::Vehicle,
    }
}

fn vehicle_state(a: Aspect) -> v::SignalState {
    match a {
        Aspect::Red => v::SignalState::Red,
        Aspect::RedAmber => v::SignalState::RedAmber,
        Aspect::Amber => v::SignalState::Amber,
        Aspect::Green => v::SignalState::Green,
    }
}

/// Pedestrian aspect shown for a crossing whose signal group has aspect `a`.
fn ped_state(a: Aspect) -> v::SignalState {
    match a {
        Aspect::Green => v::SignalState::Walk,
        Aspect::Amber => v::SignalState::Flashing,
        Aspect::Red | Aspect::RedAmber => v::SignalState::DontWalk,
    }
}

/// Builds view data from a simulation. Signal ids are assigned once, in
/// [`ViewBridge::new`], so keep one bridge per simulation.
pub struct ViewBridge {
    network: v::NetworkView,
    /// For each `network.signals[i]`: (signal group, is pedestrian head).
    signal_groups: Vec<(usize, bool)>,
}

impl ViewBridge {
    pub fn new(sim: &Simulation) -> Self {
        let ns = snapshot::network_snapshot(sim);
        let mut net = v::NetworkView {
            left_hand_traffic: ns.left_hand_traffic,
            ..Default::default()
        };
        for l in &ns.lanes {
            net.lanes.push(v::LaneView {
                id: l.id as u32,
                kind: lane_kind(l.modes),
                width: l.width,
                points: l.points.clone(),
                crossing: None,
                connector: l.connector,
                speed_limit: Some(l.speed_limit),
            });
        }
        let mut signal_groups = Vec::new();
        for c in &ns.crossings {
            net.lanes.push(v::LaneView {
                id: CROSSING_ID_BASE + c.id as u32,
                kind: v::LaneKind::Crosswalk,
                width: c.width,
                points: c.points.clone(),
                crossing: Some(match c.control {
                    CoreCrossing::Zebra => v::CrossingControl::Zebra,
                    CoreCrossing::Signal => v::CrossingControl::Signalised,
                    CoreCrossing::Uncontrolled => v::CrossingControl::Uncontrolled,
                }),
                connector: false,
                speed_limit: None,
            });
            // One pedestrian head at each end of a signalised crossing.
            if let (Some(g), Some(first), Some(last)) = (c.signal_group, c.points.first(), c.points.last()) {
                let h = (last[1] - first[1]).atan2(last[0] - first[0]);
                for (p, heading) in [(*first, h), (*last, h + std::f64::consts::PI)] {
                    net.signals.push(v::SignalView {
                        id: net.signals.len() as u32,
                        position: p,
                        heading,
                        controls: v::SignalTarget::Pedestrian,
                    });
                    signal_groups.push((g, true));
                }
            }
        }
        for w in &ns.walkways {
            net.lanes.push(v::LaneView {
                id: WALKWAY_ID_BASE + w.id as u32,
                kind: v::LaneKind::Sidewalk,
                width: w.width,
                points: w.points.clone(),
                crossing: None,
                connector: false,
                speed_limit: None,
            });
        }
        for (i, r) in ns.rail_lines.iter().enumerate() {
            if r.len() >= 2 {
                net.lanes.push(v::LaneView {
                    id: RAIL_ID_BASE + i as u32,
                    kind: v::LaneKind::Rail,
                    width: 3.0,
                    points: r.clone(),
                    crossing: None,
                    connector: false,
                    speed_limit: None,
                });
            }
        }
        for h in &ns.signal_heads {
            let m = h.controls.first().map(|&c| ns.lanes[c].modes).unwrap_or(modes::MOTOR);
            net.signals.push(v::SignalView {
                id: net.signals.len() as u32,
                position: h.pos,
                heading: h.heading,
                controls: signal_target(m),
            });
            signal_groups.push((h.group, false));
        }
        for s in &ns.stops {
            let kind = if ns.lanes[s.lane].modes == modes::TRAM { v::StopKind::Tram } else { v::StopKind::Bus };
            net.stops.push(v::StopView {
                id: s.id as u32,
                kind,
                position: s.pos,
                name: Some(s.name.clone()),
            });
        }
        for (i, c) in ns.conflicts.iter().enumerate() {
            net.conflicts.push(v::ConflictView { id: i as u32, position: c.pos });
        }
        Self { network: net, signal_groups }
    }

    pub fn network(&self) -> &v::NetworkView {
        &self.network
    }

    /// Fill `out` with the current state of `sim`.
    pub fn fill_frame(&self, sim: &Simulation, out: &mut v::FrameView) {
        let fs = snapshot::frame_snapshot(sim);
        out.t = fs.time;
        out.agents.clear();
        out.agents.extend(fs.agents.iter().map(|a| {
            let lane = a.lane.map(|l| l as u32);
            v::AgentView {
                id: a.id,
                kind: match a.kind {
                    CoreKind::Car => v::AgentKind::Car,
                    CoreKind::Truck => v::AgentKind::Truck,
                    CoreKind::Bus => v::AgentKind::Bus,
                    CoreKind::Tram => v::AgentKind::Tram,
                    CoreKind::Bicycle => v::AgentKind::Bike,
                    CoreKind::EScooter => v::AgentKind::EScooter,
                    CoreKind::Pedestrian => v::AgentKind::Pedestrian,
                    CoreKind::Train => v::AgentKind::Train,
                },
                x: a.x,
                y: a.y,
                heading: a.heading,
                length: a.length,
                width: a.width,
                speed: a.speed,
                // Snapshot flag bits are the same as `traffic_view_api::flags`.
                flags: a.flags,
                lane,
                s: lane.map(|_| a.s),
                offset: lane.map(|_| a.lateral),
                load: a.load,
                capacity: a.capacity,
                accel: Some(a.accel),
            }
        }));
        out.signals.clear();
        for (i, &(g, ped)) in self.signal_groups.iter().enumerate() {
            if let Some(&a) = fs.signals.get(g) {
                out.signals.push(v::SignalStateView {
                    id: i as u32,
                    state: if ped { ped_state(a) } else { vehicle_state(a) },
                });
            }
        }
    }

    pub fn frame(&self, sim: &Simulation) -> v::FrameView {
        let mut f = v::FrameView::default();
        self.fill_frame(sim, &mut f);
        f
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::snapshot;

    #[test]
    fn flag_bits_match_view_api() {
        assert_eq!(snapshot::FLAG_BRAKING, v::flags::BRAKING);
        assert_eq!(snapshot::FLAG_WAITING, v::flags::WAITING);
        assert_eq!(snapshot::FLAG_LANE_CHANGE, v::flags::LANE_CHANGE);
        assert_eq!(snapshot::FLAG_DOORS_OPEN, v::flags::DOORS_OPEN);
        assert_eq!(snapshot::FLAG_IN_JUNCTION, v::flags::IN_JUNCTION);
        assert_eq!(snapshot::FLAG_UNDERGROUND, v::flags::UNDERGROUND);
        assert_eq!(snapshot::FLAG_DWELLING, v::flags::DWELLING);
    }
}
