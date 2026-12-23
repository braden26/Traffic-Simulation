//! Lane-level road network, junction connectors, conflict areas, and the
//! pedestrian walk graph.
//!
//! Structure (baseline Section 4.1):
//! * A **link** is a directed road section between two nodes. It has parallel
//!   lanes. Lane index 0 is the kerb-side lane.
//! * A **connector** is a lane inside a junction from one link lane to another.
//!   Vehicles are always on a lane: a link lane or a connector.
//! * **Conflict areas** are precomputed where connectors (or pedestrian
//!   crossings) cross or merge. Each side of a conflict knows whether it must
//!   yield.
//! * The **walk graph** has sidewalk edges and crossing edges.
//!
//! Traffic side: lateral offsets use a "kerb side" sign so that left-hand
//! traffic is a mirror of right-hand traffic.

use crate::geom::{bezier_connector, intersect, signed_angle, Polyline, Vec2};
use crate::params::{GapPair, Params};
use crate::scenery::Scenery;
use crate::vehicle::VehicleClass;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};

pub type NodeId = usize;
pub type LinkId = usize;
pub type LaneId = usize;
pub type CrossingId = usize;
pub type WalkNodeId = usize;
pub type WalkEdgeId = usize;
pub type GroupId = usize;

/// Bit mask of vehicle classes allowed on a lane.
pub type ModeMask = u8;

pub mod modes {
    use super::ModeMask;
    pub const CAR: ModeMask = 1;
    pub const TRUCK: ModeMask = 2;
    pub const BUS: ModeMask = 4;
    pub const TRAM: ModeMask = 8;
    pub const BICYCLE: ModeMask = 16;
    pub const ESCOOTER: ModeMask = 32;
    pub const MOTOR: ModeMask = CAR | TRUCK | BUS;
    pub const MICRO: ModeMask = BICYCLE | ESCOOTER;
    pub const ALL: ModeMask = MOTOR | MICRO | TRAM;
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum NodeControl {
    /// Major/minor priority. Links with a higher `priority` value have
    /// priority. Minor approaches have a yield or stop sign (link `sign`).
    Priority,
    /// Traffic signals. Permissive movements yield by movement rank.
    Signal,
    /// All-way stop: first come, first served.
    AllWayStop,
    /// No signs: priority to the vehicle from the kerb side
    /// ("right before left" in right-hand traffic).
    Uncontrolled,
    /// Roundabout node: circulating links (higher priority) have priority;
    /// entries yield with roundabout gaps.
    Roundabout,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Sign {
    None,
    Yield,
    Stop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Turn {
    Straight,
    /// Turn towards the kerb side (right turn in right-hand traffic).
    Near,
    /// Turn across opposing traffic (left turn in right-hand traffic).
    Far,
    UTurn,
}

impl Turn {
    fn rank(self) -> u8 {
        match self {
            Turn::Straight => 0,
            Turn::Near => 1,
            Turn::Far => 2,
            Turn::UTurn => 3,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CrossingControl {
    /// Marked, unsignalised crossing: drivers must yield (compliance is
    /// modelled by the driver yield probability).
    Zebra,
    /// Signalised crossing. The group is set by the signal plan.
    Signal,
    /// Unmarked: pedestrians yield to vehicles (gap acceptance); some drivers
    /// stop out of courtesy (pass 7 Section 2.2).
    Uncontrolled,
}

/// Design features of a crossing that change driver yielding (pass 7
/// Section 2.2: design matters more than region). Edit after `build`.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct CrossingDesign {
    /// Raised crossing (ramp / speed table).
    pub raised: bool,
    /// Carriageway visually narrowed at the crossing.
    pub narrowed: bool,
}

/// What a link is built on. `Tunnel` changes driving (a longer time gap,
/// research pass 10 Section 2.3); `Bridge` is for drawing and checks.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Structure {
    #[default]
    AtGrade,
    /// Bridge or viaduct deck.
    Bridge,
    Tunnel,
}

/// Vertical distance (m) from which two paths are on different levels and
/// do not interact (the same value as `traffic_view_api::LEVEL_SEPARATION`).
pub const LEVEL_SEPARATION: f64 = 2.5;

/// Search window (m of arc length) for the projection of shape points and
/// lane points onto a link's reference line (see `Polyline::project_near`).
const KNOT_WINDOW: f64 = 30.0;

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LaneSpec {
    pub width: f64,
    pub modes: ModeMask,
    pub speed_limit: f64,
    /// Length (m) of a turn bay: a lane that is open only for this distance
    /// before the junction and has parked vehicles before that. No lane
    /// leads into it from the junction before; drivers change into it to
    /// turn. Without a turn from it, it is a parking lane. 0: a full lane.
    pub bay: f64,
}

impl LaneSpec {
    /// General traffic lane, cars and bicycles mixed, 50 km/h, 3.25 m.
    pub fn road() -> Self {
        Self { width: 3.25, modes: modes::MOTOR | modes::MICRO, speed_limit: 50.0 / 3.6, bay: 0.0 }
    }
    /// Motor traffic only.
    pub fn motor() -> Self {
        Self { width: 3.25, modes: modes::MOTOR, speed_limit: 50.0 / 3.6, bay: 0.0 }
    }
    /// Dedicated cycle lane (bicycles and e-scooters).
    pub fn bike() -> Self {
        Self { width: 1.8, modes: modes::MICRO, speed_limit: 30.0 / 3.6, bay: 0.0 }
    }
    /// Bus lane (buses, bicycles and e-scooters).
    pub fn bus() -> Self {
        Self { width: 3.25, modes: modes::BUS | modes::MICRO, speed_limit: 50.0 / 3.6, bay: 0.0 }
    }
    /// Segregated tram track.
    pub fn tram() -> Self {
        Self { width: 3.0, modes: modes::TRAM, speed_limit: 50.0 / 3.6, bay: 0.0 }
    }
    /// Shared lane with embedded tram track.
    pub fn road_tram() -> Self {
        Self { width: 3.5, modes: modes::MOTOR | modes::TRAM, speed_limit: 50.0 / 3.6, bay: 0.0 }
    }
    /// Parked vehicles along the kerb: nobody drives here. The vehicles are
    /// only drawn (`view`); they do not come or go.
    pub fn parking() -> Self {
        Self { width: 2.4, modes: 0, speed_limit: 50.0 / 3.6, bay: 0.0 }
    }
    pub fn with_speed(mut self, v: f64) -> Self {
        self.speed_limit = v;
        self
    }
    pub fn with_width(mut self, w: f64) -> Self {
        self.width = w;
        self
    }
    /// A turn bay of `length` metres before the junction (see `bay`).
    pub fn with_bay(mut self, length: f64) -> Self {
        self.bay = length;
        self
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct LinkSpec {
    pub from: NodeId,
    pub to: NodeId,
    /// Lanes from kerb (index 0) to centre.
    pub lanes: Vec<LaneSpec>,
    /// Intermediate shape points (not including node positions).
    pub shape: Vec<Vec2>,
    /// Priority level at the downstream node (higher wins).
    pub priority: i32,
    /// Sign at the downstream end if this is a minor approach.
    pub sign: Sign,
    /// Sidewalk width on the kerb side (0 = none).
    pub sidewalk: f64,
    /// Elevation (m) of the road surface at each `shape` point. Empty: the
    /// surface goes linearly between the elevations of the two nodes. Inside
    /// a junction area (the node radius) the surface is level at the node
    /// elevation, so a value at a shape point there has no effect. If one
    /// direction of a two-way road has no values, it takes those of the
    /// other direction.
    pub z: Vec<f64>,
    pub structure: Structure,
}

impl LinkSpec {
    pub fn new(from: NodeId, to: NodeId, lanes: Vec<LaneSpec>) -> Self {
        Self {
            from,
            to,
            lanes,
            shape: Vec::new(),
            priority: 0,
            sign: Sign::Yield,
            sidewalk: 0.0,
            z: Vec::new(),
            structure: Structure::AtGrade,
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Node {
    pub id: NodeId,
    pub pos: Vec2,
    pub control: NodeControl,
    pub in_links: Vec<LinkId>,
    pub out_links: Vec<LinkId>,
    pub connectors: Vec<LaneId>,
    pub crossings: Vec<CrossingId>,
    /// Distance from the node centre to the stop lines (m). 0 at boundary nodes.
    pub radius: f64,
    /// True if the node is a network boundary (vehicles enter or leave here).
    pub boundary: bool,
    /// Elevation (m). The junction area is level at this height.
    #[serde(default)]
    pub z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Link {
    pub id: LinkId,
    pub from: NodeId,
    pub to: NodeId,
    /// Reference line (road centre for two-way roads), node to node.
    pub reference: Polyline,
    pub lanes: Vec<LaneId>,
    pub priority: i32,
    pub sign: Sign,
    pub reverse: Option<LinkId>,
    /// Length of the kerb lane (m).
    pub length: f64,
    pub speed_limit: f64,
    pub sidewalk: f64,
    /// Walk edge along this link's kerb side, if any.
    pub sidewalk_edge: Option<WalkEdgeId>,
    /// Elevation profile of the road surface: (arc length along `reference`,
    /// elevation) knots, ascending. Empty: level at 0.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub z: Vec<(f64, f64)>,
    #[serde(default)]
    pub structure: Structure,
}

impl Link {
    /// Elevation at arc length `s` along the reference line.
    pub fn z_at(&self, s: f64) -> f64 {
        knot_value(&self.z, s)
    }
}

/// Linear interpolation in ascending (s, value) knots, clamped at the ends;
/// 0 without knots.
fn knot_value(k: &[(f64, f64)], s: f64) -> f64 {
    match k {
        [] => 0.0,
        [(_, z)] => *z,
        _ => {
            let i = k.partition_point(|&(ks, _)| ks <= s);
            if i == 0 {
                return k[0].1;
            }
            if i == k.len() {
                return k[k.len() - 1].1;
            }
            let ((s0, z0), (s1, z1)) = (k[i - 1], k[i]);
            if s1 - s0 > 1e-9 {
                z0 + (z1 - z0) * (s - s0) / (s1 - s0)
            } else {
                z1
            }
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LaneKind {
    Road,
    Connector,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum PathRef {
    Lane(LaneId),
    Crossing(CrossingId),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ConflictKind {
    Cross,
    Merge,
}

/// One conflict area seen from one path.
#[derive(Clone, Copy, Debug, Serialize, Deserialize)]
pub struct Conflict {
    pub other: PathRef,
    /// Zone on my path (arc length, m).
    pub my_begin: f64,
    pub my_end: f64,
    /// Zone on the other path.
    pub other_begin: f64,
    pub other_end: f64,
    /// True if I must yield to users of the other path.
    pub i_yield: bool,
    pub kind: ConflictKind,
    /// Lane and crossing: the part of the crossing that the body of a car
    /// comes over. The zone itself also covers long trucks and buses.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub car_zone: Option<(f64, f64)>,
}

impl Conflict {
    /// The zone on the crossing for a vehicle of `class`, seen from the lane.
    pub fn crossing_part(&self, class: VehicleClass) -> (f64, f64) {
        self.car_zone.filter(|_| !is_long(class)).unwrap_or((self.other_begin, self.other_end))
    }
    /// The same, seen from the crossing.
    pub fn my_part(&self, class: VehicleClass) -> (f64, f64) {
        self.car_zone.filter(|_| !is_long(class)).unwrap_or((self.my_begin, self.my_end))
    }
}

/// Half the width (m) of a person who walks on the edge of a crossing.
const PERSON_ROOM: f64 = 0.3;

/// Vehicles whose long body swings out in a turn.
pub(crate) fn is_long(class: VehicleClass) -> bool {
    matches!(class, VehicleClass::Truck | VehicleClass::Bus | VehicleClass::Tram)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Lane {
    pub id: LaneId,
    pub kind: LaneKind,
    pub link: Option<LinkId>,
    /// Index inside the link (0 = kerb). 0 for connectors.
    pub index: usize,
    /// Junction of a connector.
    pub node: Option<NodeId>,
    pub geom: Polyline,
    pub length: f64,
    pub width: f64,
    pub modes: ModeMask,
    pub speed_limit: f64,
    pub next: Vec<LaneId>,
    pub prev: Vec<LaneId>,
    /// Neighbour lane towards the road centre.
    pub inner: Option<LaneId>,
    /// Neighbour lane towards the kerb.
    pub outer: Option<LaneId>,
    // Connector data.
    pub from_lane: Option<LaneId>,
    pub to_lane: Option<LaneId>,
    pub turn: Turn,
    pub signal_group: Option<GroupId>,
    pub sign: Sign,
    pub conflicts: Vec<Conflict>,
    /// Critical and follow-up headway if this movement yields to vehicles.
    pub gap: Option<GapPair>,
    /// Number of lanes per direction on the conflicting major road (for the
    /// HCM heavy-vehicle adjustment).
    pub major_lanes: usize,
    /// Connectors with the same from-lane (diverge): (other connector, length
    /// of the shared start zone on this connector, m). Inside that zone the two
    /// paths are still side by side within one lane width.
    pub diverge: Vec<(LaneId, f64)>,
    /// Elevation (m) at each point of `geom`. Empty: level at 0.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub z: Vec<f64>,
    /// Connector: zones where the swept body of a long truck or bus on it
    /// (the design vehicle, see `Design`) reaches over the path of another
    /// lane at the junction, beyond what the conflict areas (lane widths)
    /// cover: on a tight turn the middle of a long body cuts the inside of
    /// the curve, into the opposite lane or over a stop line. Heavy vehicles
    /// only; see `Simulation::swept_*`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub swept: Vec<SweptZone>,
    /// Swept zones of other connectors over this lane: (connector, index in
    /// its `swept`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub swept_by: Vec<(LaneId, usize)>,
    /// Road lane into a junction: distance (m) of the stop line before the
    /// lane end. Vehicles that wait for the junction wait there, clear of
    /// the swept paths of long trucks and buses that turn across the lane
    /// end (a stop bar set back for turning trucks). At most
    /// `MAX_STOP_BACK`; 0 for most lanes.
    #[serde(default)]
    pub stop_back: f64,
    /// Position (m) from which vehicles can use the lane: the start of a turn
    /// bay (see `LaneSpec::bay`), or the lane length for a parking lane. 0
    /// for a full lane.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub opens: f64,
    /// Turn in a junction: speed limit (m/s) of trucks, buses and trams.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub long_limit: Option<f64>,
}

fn is_zero(x: &f64) -> bool {
    *x == 0.0
}

/// A turn bay starts at least this far (m) into its road.
const MIN_BAY_START: f64 = 8.0;

/// Largest set-back (m) of a stop line for swept paths (see `Lane::stop_back`).
pub const MAX_STOP_BACK: f64 = 8.0;

/// A zone where a heavy vehicle on a connector and a road user on another
/// lane may touch (see `Lane::swept`). Positions as in `Conflict`: a body
/// with front `pos` and length `len` is in the zone [b, e] if `pos > b` and
/// `pos - len < e`.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SweptZone {
    pub other: LaneId,
    pub my_begin: f64,
    pub my_end: f64,
    pub other_begin: f64,
    pub other_end: f64,
}

impl Lane {
    pub fn is_connector(&self) -> bool {
        self.kind == LaneKind::Connector
    }
    /// The lane is open along its whole length (not a turn bay or a parking
    /// lane).
    pub fn is_full(&self) -> bool {
        self.opens == 0.0
    }
    /// Speed limit (m/s) for a vehicle of `class`: long ones turn slower.
    pub fn limit_for(&self, class: VehicleClass) -> f64 {
        self.long_limit.filter(|_| is_long(class)).map_or(self.speed_limit, |l| l.min(self.speed_limit))
    }
    pub fn allows(&self, m: ModeMask) -> bool {
        self.modes & m != 0
    }
    /// Elevation (m) at arc length `s`.
    pub fn z_at(&self, s: f64) -> f64 {
        self.geom.profile_at(&self.z, s)
    }
    /// Grade (rise over run) at arc length `s`, positive uphill in the
    /// driving direction. `s` is measured in plan; on a 6 % grade the true
    /// length is 0.18 % longer, which the model ignores.
    pub fn grade_at(&self, s: f64) -> f64 {
        self.geom.profile_slope_at(&self.z, s)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Crossing {
    pub id: CrossingId,
    pub node: NodeId,
    pub geom: Polyline,
    pub length: f64,
    pub width: f64,
    pub control: CrossingControl,
    pub design: CrossingDesign,
    pub signal_group: Option<GroupId>,
    pub walk_edge: WalkEdgeId,
    pub conflicts: Vec<Conflict>,
    /// Link whose carriageway this crossing spans (either direction).
    pub road_links: Vec<LinkId>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WalkNode {
    pub id: WalkNodeId,
    pub pos: Vec2,
    pub edges: Vec<WalkEdgeId>,
    /// Elevation (m).
    #[serde(default)]
    pub z: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct WalkEdge {
    pub id: WalkEdgeId,
    pub a: WalkNodeId,
    pub b: WalkNodeId,
    /// Geometry from a to b.
    pub geom: Polyline,
    pub width: f64,
    pub crossing: Option<CrossingId>,
    /// Elevation (m) at each point of `geom`. Empty: level at 0.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub z: Vec<f64>,
}

impl WalkEdge {
    /// Elevation (m) at arc length `s` from node `a`.
    pub fn z_at(&self, s: f64) -> f64 {
        self.geom.profile_at(&self.z, s)
    }
    pub fn other(&self, n: WalkNodeId) -> WalkNodeId {
        if n == self.a {
            self.b
        } else {
            self.a
        }
    }
}

/// Signal group: a set of connectors and crossings that always show the same aspect.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct SignalGroupDef {
    pub id: GroupId,
    pub node: NodeId,
    pub connectors: Vec<LaneId>,
    pub crossings: Vec<CrossingId>,
}

#[derive(Clone, Debug, Default)]
pub struct NetworkBuilder {
    nodes: Vec<(Vec2, NodeControl)>,
    node_z: Vec<(NodeId, f64)>,
    walk_node_z: Vec<(WalkNodeId, f64)>,
    links: Vec<LinkSpec>,
    crossing_requests: Vec<(NodeId, CrossingControl)>,
    manual_connections: Vec<(LinkId, usize, LinkId, usize)>,
    banned_turns: HashMap<(LinkId, LinkId), ModeMask>,
    far_turn_lanes: HashSet<LinkId>,
    walk_nodes: Vec<Vec2>,
    walk_edges: Vec<(WalkNodeId, WalkNodeId, f64)>,
    end_offsets: Vec<(LinkId, f64, f64)>,
    pub crossing_width: f64,
}

#[derive(Debug)]
pub struct BuildError(pub String);

impl std::fmt::Display for BuildError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "network build error: {}", self.0)
    }
}
impl std::error::Error for BuildError {}

impl NetworkBuilder {
    pub fn new() -> Self {
        Self { crossing_width: 3.0, ..Default::default() }
    }

    pub fn add_node(&mut self, pos: Vec2, control: NodeControl) -> NodeId {
        self.nodes.push((pos, control));
        self.nodes.len() - 1
    }

    /// Elevation (m) of a node (default 0). Roads that cross in plan
    /// without a shared node must be at least `LEVEL_SEPARATION` apart in
    /// elevation there (see `Network::plan_crossings`).
    pub fn set_node_z(&mut self, node: NodeId, z: f64) {
        self.node_z.retain(|e| e.0 != node);
        self.node_z.push((node, z));
    }

    /// Elevation (m) of a user walk node (default 0).
    pub fn set_walk_node_z(&mut self, node: WalkNodeId, z: f64) {
        self.walk_node_z.retain(|e| e.0 != node);
        self.walk_node_z.push((node, z));
    }

    pub fn add_link(&mut self, spec: LinkSpec) -> LinkId {
        self.links.push(spec);
        self.links.len() - 1
    }

    /// Two-way road: returns (a->b, b->a). Both directions get the same lanes.
    pub fn add_road(&mut self, a: NodeId, b: NodeId, lanes: Vec<LaneSpec>, priority: i32, sidewalk: f64) -> (LinkId, LinkId) {
        let mut f = LinkSpec::new(a, b, lanes.clone());
        f.priority = priority;
        f.sidewalk = sidewalk;
        let mut r = LinkSpec::new(b, a, lanes);
        r.priority = priority;
        r.sidewalk = sidewalk;
        (self.add_link(f), self.add_link(r))
    }

    pub fn link_spec_mut(&mut self, l: LinkId) -> &mut LinkSpec {
        &mut self.links[l]
    }

    /// Create a pedestrian crossing across every road at this node.
    pub fn add_crossings(&mut self, node: NodeId, control: CrossingControl) {
        self.crossing_requests.push((node, control));
    }

    /// Manual lane connection. If a node has any manual connection, automatic
    /// connections are not generated for that node.
    pub fn connect(&mut self, in_link: LinkId, in_lane: usize, out_link: LinkId, out_lane: usize) {
        self.manual_connections.push((in_link, in_lane, out_link, out_lane));
    }

    /// A sign "no turn" for motor vehicles from `in_link` into `out_link`
    /// (bicycles and trams may). No effect at a node with manual connections.
    pub fn ban_turn(&mut self, in_link: LinkId, out_link: LinkId) {
        self.ban_turn_for(in_link, out_link, modes::MOTOR);
    }

    /// The same for the vehicle categories in `mask` (`modes::MOTOR`,
    /// `modes::MICRO`, `modes::TRAM`).
    pub fn ban_turn_for(&mut self, in_link: LinkId, out_link: LinkId, mask: ModeMask) {
        *self.banned_turns.entry((in_link, out_link)).or_insert(0) |= mask;
    }

    /// The innermost motor lane of `in_link` is a turn lane at its end:
    /// motor vehicles only make the far-side turn from it (a left turn where
    /// traffic keeps right). No effect at a node with manual connections.
    pub fn far_turn_lane(&mut self, in_link: LinkId) {
        self.far_turn_lanes.insert(in_link);
    }

    pub fn node_pos(&self, node: NodeId) -> Vec2 {
        self.nodes[node].0
    }

    /// Lateral offset (m, positive to the left of the driving direction) of
    /// a link's reference line at its start node and at its end node. Use it
    /// where lanes of joining links must line up side by side, for example a
    /// two-lane road that becomes the two median-side lanes of a three-lane
    /// road (a lane added on the kerb side), or a ramp lane beside them.
    pub fn set_end_offsets(&mut self, link: LinkId, at_start: f64, at_end: f64) {
        self.end_offsets.retain(|e| e.0 != link);
        self.end_offsets.push((link, at_start, at_end));
    }

    pub fn add_walk_node(&mut self, pos: Vec2) -> WalkNodeId {
        self.walk_nodes.push(pos);
        self.walk_nodes.len() - 1
    }

    pub fn add_walk_edge(&mut self, a: WalkNodeId, b: WalkNodeId, width: f64) {
        self.walk_edges.push((a, b, width));
    }

    pub fn build(self, params: &Params) -> Result<Network, BuildError> {
        Network::build(self, params)
    }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Network {
    pub nodes: Vec<Node>,
    pub links: Vec<Link>,
    pub lanes: Vec<Lane>,
    pub crossings: Vec<Crossing>,
    pub walk_nodes: Vec<WalkNode>,
    pub walk_edges: Vec<WalkEdge>,
    pub signal_groups: Vec<SignalGroupDef>,
    pub left_hand_traffic: bool,
    /// True if any elevation is not 0 (roads or walkways on more than one
    /// level, or on a grade). False: the simulation skips all level and
    /// grade work.
    #[serde(default)]
    pub has_levels: bool,
    /// Ground and buildings, for viewers only. The simulation does not read
    /// it.
    #[serde(default, skip_serializing_if = "Scenery::is_empty")]
    pub scenery: Scenery,
}

/// Two links whose centre lines cross in plan away from any shared node,
/// closer in elevation than `LEVEL_SEPARATION` (see `Network::plan_crossings`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlanCrossing {
    pub a: LinkId,
    pub b: LinkId,
    pub pos: Vec2,
    /// Elevation of `a` minus elevation of `b` at the crossing (m).
    pub dz: f64,
}

/// Largest move (m) of a sidewalk corner for the swept body of a design vehicle.
const MAX_SWEPT_CORNER_PUSH: f64 = 1.0;

/// Shortest straight distance (m) between the two lane ends that a connector joins.
const MIN_CONNECTOR_CHORD: f64 = 0.5;

/// Overlap (m) of two lane bodies that still counts as side by side (the
/// tolerance of the safety check).
const OVERLAP_TOLERANCE: f64 = 0.05;

/// Extra separation (m) before two diverging paths count as apart.
const DIVERGE_SWING_MARGIN: f64 = 1.0;

/// Extra set-back of a road end that meets another road at an acute angle.
const ACUTE_END_MARGIN: f64 = 0.5;

/// Set-back from the node centre of a road end of half width `h_self` so
/// that it keeps clear of a road end of half width `h_other`, the two end
/// directions having cosine `cos`. 0 for a right or obtuse angle (the node
/// radius is enough there) and for nearly parallel ends.
pub fn acute_end_setback(cos: f64, h_self: f64, h_other: f64) -> f64 {
    let cos = cos.clamp(-1.0, 1.0);
    let sin = (1.0 - cos * cos).sqrt();
    if cos <= 0.0 || sin < 10f64.to_radians().sin() {
        return 0.0;
    }
    h_other / sin + h_self * cos / sin + ACUTE_END_MARGIN
}

/// `acute_end_setback` for the two roads of a plain joint (a node with only
/// two road ends): there nearly parallel ends are a road that folds back on
/// itself, not two roads side by side, so the set-back grows without limit
/// as the fold closes (infinite for a full fold: the build then fails as
/// "too short").
fn fold_back_setback(cos: f64, h_self: f64, h_other: f64) -> f64 {
    let cos = cos.clamp(-1.0, 1.0);
    let sin = (1.0 - cos * cos).sqrt();
    if cos <= 0.0 {
        return 0.0;
    }
    if sin < 1e-9 {
        return f64::INFINITY;
    }
    h_other / sin + h_self * cos / sin + ACUTE_END_MARGIN
}

/// Design vehicle for swept-path clearance (the longest truck or bus), with
/// its body poses along every connector that it may use, computed once per
/// network build (the corner and crossing checks query them many times).
struct Design {
    len: f64,
    width: f64,
    /// Per lane: body poses (centre, unit axis) at the sample positions of
    /// `swept_poses`; empty for lanes that the design vehicle does not use.
    poses: Vec<Vec<(Vec2, Vec2)>>,
}

impl Design {
    fn new(net: &Network, params: &Params) -> Design {
        let (tp, bp) = (&params.truck, &params.bus);
        let (len, width) = if tp.length.max >= bp.length.max { (tp.length.max, tp.width) } else { (bp.length.max, bp.width) };
        Design::with_body(net, modes::TRUCK | modes::BUS, len, width)
    }

    fn with_body(net: &Network, m: ModeMask, len: f64, width: f64) -> Design {
        let poses = net
            .lanes
            .iter()
            .map(|l| {
                if len > 0.0 && l.is_connector() && l.allows(m) {
                    let lane = |q: Option<LaneId>| q.map(|q| &net.lanes[q].geom);
                    swept_poses(&l.geom, lane(l.from_lane), lane(l.to_lane), len)
                } else {
                    Vec::new()
                }
            })
            .collect();
        Design { len, width, poses }
    }

    /// Position of the front on lane `lane` (length `total`) where a front
    /// corner first comes over the strip of `width` along `line`.
    fn first_contact(&self, lane: LaneId, total: f64, line: &Polyline, width: f64) -> Option<f64> {
        let poses = &self.poses[lane];
        let step = (total + self.len) / (poses.len().max(2) - 1) as f64;
        let on = |p: Vec2| {
            let (t, d) = line.project(p);
            t > 0.0 && t < line.length() && d.abs() < width / 2.0 + PERSON_ROOM
        };
        let k = poses.iter().position(|&(mid, axis)| {
            let (front, side) = (mid + axis * (self.len / 2.0), axis.perp_left() * (self.width / 2.0));
            on(front + side) || on(front - side)
        })?;
        // (The place before it.)
        Some(((k as f64 - 1.0) * step).max(0.0)).filter(|&s| s < total)
    }

    /// Position of the rear (front minus the body length) on lane `lane`
    /// (length `total`) where the last part of the body leaves the strip of
    /// `width` along `line`.
    fn last_contact(&self, lane: LaneId, total: f64, line: &Polyline, width: f64) -> Option<f64> {
        let poses = &self.poses[lane];
        let step = (total + self.len) / (poses.len().max(2) - 1) as f64;
        let k = poses.iter().rposition(|&(mid, axis)| {
            let side = axis.perp_left() * (self.width / 2.0);
            [-0.5, -0.25, 0.0, 0.25, 0.5].iter().any(|&part| {
                let p = mid + axis * (self.len * part);
                [p + side, p - side].iter().any(|&q| {
                    let (t, d) = line.project(q);
                    t > 0.0 && t < line.length() && d.abs() < width / 2.0 + PERSON_ROOM
                })
            })
        })?;
        // (The place after it.)
        Some((k as f64 + 1.0) * step - self.len).filter(|&s| s < total)
    }

    /// Smallest distance from `p` to the swept body on lane `lane` (see
    /// `swept_poses`). Negative if `p` is inside the body at some point.
    fn swept_distance(&self, lane: LaneId, p: Vec2) -> f64 {
        self.poses[lane].iter().map(|&(mid, axis)| pose_distance(mid, axis, self.len, self.width, p)).fold(f64::INFINITY, f64::min)
    }
}

/// Body poses (centre, unit axis) of a vehicle of length `len` that drives
/// along `path`, front every 0.5 m or less from the start of the path to a
/// length past its end. The body lies along the chord from the path point a
/// length behind the front to the front (as drawn, see
/// snapshot::vehicle_pose). Before and after the path the ends of the body
/// are on the lanes `before` and `after` (straight on past the far end of a
/// short one). Not on the line through the last two points of the path: it
/// is several degrees off the end of a curve, 1 m at the end of a long body.
fn swept_poses(path: &Polyline, before: Option<&Polyline>, after: Option<&Polyline>, len: f64) -> Vec<(Vec2, Vec2)> {
    let total = path.length();
    let steps = ((total + len) / 0.5).ceil().max(1.0) as usize;
    let (before, after) = (before.unwrap_or(path), after.unwrap_or(path));
    let at = |s: f64| -> Vec2 {
        if s < 0.0 {
            let t = before.length() + s;
            before.point_at(t.max(0.0)) + before.start_dir() * t.min(0.0)
        } else if s > total {
            let (t, l) = (s - total, after.length());
            after.point_at(t.min(l)) + after.end_dir() * (t - l).max(0.0)
        } else {
            path.point_at(s)
        }
    };
    (0..=steps)
        .map(|k| {
            let s = (total + len) * k as f64 / steps as f64;
            let (front, rear) = (at(s), at(s - len));
            ((front + rear) * 0.5, (front - rear).normalized())
        })
        .collect()
}

/// True if two boxes (centre, unit axis, length, width) overlap (separating
/// axis test; touching edges do not count).
#[allow(clippy::too_many_arguments)]
pub(crate) fn boxes_overlap(m1: Vec2, a1: Vec2, l1: f64, w1: f64, m2: Vec2, a2: Vec2, l2: f64, w2: f64) -> bool {
    let d = m2 - m1;
    for axis in [a1, a1.perp_left(), a2, a2.perp_left()] {
        let r1 = (l1 / 2.0) * a1.dot(axis).abs() + (w1 / 2.0) * a1.perp_left().dot(axis).abs();
        let r2 = (l2 / 2.0) * a2.dot(axis).abs() + (w2 / 2.0) * a2.perp_left().dot(axis).abs();
        if d.dot(axis).abs() >= r1 + r2 {
            return false;
        }
    }
    true
}

/// Distance from `p` to a body of length `len` and width `width` with centre
/// `mid` and unit axis `axis`. Negative if `p` is inside.
fn pose_distance(mid: Vec2, axis: Vec2, len: f64, width: f64, p: Vec2) -> f64 {
    let q = p - mid;
    let (a, b) = (q.dot(axis).abs() - len / 2.0, q.dot(axis.perp_left()).abs() - width / 2.0);
    if a <= 0.0 && b <= 0.0 {
        a.max(b)
    } else {
        Vec2::new(a.max(0.0), b.max(0.0)).length()
    }
}

/// One road end at a node (a road = link plus its reverse link).
#[derive(Clone, Debug)]
struct RoadEnd {
    /// Link entering the node (if any).
    inbound: Option<LinkId>,
    /// Link leaving the node (if any).
    outbound: Option<LinkId>,
    /// Unit direction from the node centre along the road.
    dir: Vec2,
    /// Half width of the road on the "left of dir" side and the "right of dir" side.
    half_left: f64,
    half_right: f64,
    sidewalk_left: f64,
    sidewalk_right: f64,
}

impl Network {
    /// The lane beside the kerb of a link (or beside the vehicles parked
    /// there).
    pub fn kerb_lane(&self, link: LinkId) -> LaneId {
        let lanes = &self.links[link].lanes;
        *lanes.iter().find(|&&q| self.lanes[q].modes != 0).unwrap_or(&lanes[0])
    }

    /// Sign that converts "towards kerb" into the left-positive geometric
    /// offset: right-hand traffic has the kerb on the right (negative).
    pub fn kerb_sign(&self) -> f64 {
        if self.left_hand_traffic {
            1.0
        } else {
            -1.0
        }
    }

    fn build(b: NetworkBuilder, params: &Params) -> Result<Network, BuildError> {
        let lht = params.sim.left_hand_traffic;
        let kerb = if lht { 1.0 } else { -1.0 };
        let mut net = Network {
            nodes: b
                .nodes
                .iter()
                .enumerate()
                .map(|(i, &(pos, control))| Node {
                    id: i,
                    pos,
                    control,
                    in_links: vec![],
                    out_links: vec![],
                    connectors: vec![],
                    crossings: vec![],
                    radius: 0.0,
                    boundary: false,
                    z: b.node_z.iter().rev().find(|e| e.0 == i).map_or(0.0, |e| e.1),
                })
                .collect(),
            links: Vec::new(),
            lanes: Vec::new(),
            crossings: Vec::new(),
            walk_nodes: Vec::new(),
            walk_edges: Vec::new(),
            signal_groups: Vec::new(),
            left_hand_traffic: lht,
            has_levels: false,
            scenery: Scenery::default(),
        };
        if let Some(&(n, _)) = b.node_z.iter().find(|e| e.0 >= b.nodes.len()) {
            return Err(BuildError(format!("set_node_z: no node {n}")));
        }
        if b.node_z.iter().chain(&b.walk_node_z).any(|e| !e.1.is_finite()) {
            return Err(BuildError("elevation must be finite".into()));
        }

        // 1. Links and their reference lines.
        for (i, s) in b.links.iter().enumerate() {
            if s.from >= net.nodes.len() || s.to >= net.nodes.len() || s.from == s.to {
                return Err(BuildError(format!("link {i}: bad nodes")));
            }
            if s.lanes.is_empty() {
                return Err(BuildError(format!("link {i}: no lanes")));
            }
            if !s.z.is_empty() && s.z.len() != s.shape.len() {
                return Err(BuildError(format!("link {i}: {} elevations for {} shape points", s.z.len(), s.shape.len())));
            }
            if s.z.iter().any(|z| !z.is_finite()) {
                return Err(BuildError(format!("link {i}: elevation must be finite")));
            }
            let mut pts = vec![net.nodes[s.from].pos];
            pts.extend(s.shape.iter().copied());
            pts.push(net.nodes[s.to].pos);
            if let Some(&(_, o0, o1)) = b.end_offsets.iter().find(|e| e.0 == i) {
                let n = pts.len();
                let d0 = (pts[1] - pts[0]).normalized();
                let d1 = (pts[n - 1] - pts[n - 2]).normalized();
                pts[0] = pts[0] + d0.perp_left() * o0;
                pts[n - 1] = pts[n - 1] + d1.perp_left() * o1;
            }
            let reference = Polyline::new(pts);
            let speed = s.lanes.iter().map(|l| l.speed_limit).fold(0.0, f64::max);
            net.links.push(Link {
                id: i,
                from: s.from,
                to: s.to,
                reference,
                lanes: vec![],
                priority: s.priority,
                sign: s.sign,
                reverse: None,
                length: 0.0,
                speed_limit: speed,
                sidewalk: s.sidewalk,
                sidewalk_edge: None,
                z: Vec::new(),
                structure: s.structure,
            });
            net.nodes[s.from].out_links.push(i);
            net.nodes[s.to].in_links.push(i);
        }
        // Reverse links: same node pair, opposite direction, same shape reversed.
        for i in 0..net.links.len() {
            let (f, t) = (net.links[i].from, net.links[i].to);
            let rev = (0..net.links.len()).find(|&j| {
                j != i && net.links[j].from == t && net.links[j].to == f && {
                    let a = net.links[i].reference.points();
                    let bpts = net.links[j].reference.points();
                    a.len() == bpts.len() && a.iter().zip(bpts.iter().rev()).all(|(p, q)| p.distance(*q) < 1e-6)
                }
            });
            net.links[i].reverse = rev;
        }

        // 2. Road ends per node, node radius, boundary flag.
        let road_ends: Vec<Vec<RoadEnd>> = (0..net.nodes.len()).map(|n| net.road_ends(n, &b.links)).collect();
        let crossing_nodes: Vec<bool> = (0..net.nodes.len()).map(|n| b.crossing_requests.iter().any(|&(cn, _)| cn == n)).collect();
        for n in 0..net.nodes.len() {
            let ends = &road_ends[n];
            let boundary = ends.len() <= 1;
            net.nodes[n].boundary = boundary;
            if boundary {
                net.nodes[n].radius = 0.0;
                continue;
            }
            let half = ends.iter().map(|e| e.half_left.max(e.half_right)).fold(0.0, f64::max);
            let extra = if crossing_nodes[n] { b.crossing_width + 1.5 } else { 1.5 };
            net.nodes[n].radius = if ends.len() == 2 && !crossing_nodes[n] {
                // A plain joint between two roads: small junction area, but
                // at a bend the inner lanes need room for a turn: at radius
                // w tan(deflection / 2) the inner lane ends of the two roads
                // meet (a zero-length connector). Deflection capped at 150 deg.
                let cos = ends[0].dir.dot(ends[1].dir).clamp(-1.0, 1.0);
                let deflection = (std::f64::consts::PI - cos.acos()).min(150f64.to_radians());
                (half * 0.5).max(1.0).max(half * (deflection / 2.0).tan() + 1.0)
            } else {
                half + extra
            };
        }
        // Per road end trim: at least the node radius. Two road ends that
        // meet at an acute angle are both set back until their bodies are
        // clear of each other (acute_end_setback), so a vehicle waiting at an
        // end keeps clear of the other road's lanes and the paths that merge
        // or diverge there are connectors (with conflict areas) for their
        // whole shared length (a roundabout entry, a skewed junction).
        let trims: Vec<Vec<f64>> = (0..net.nodes.len())
            .map(|n| {
                let ends = &road_ends[n];
                let r = net.nodes[n].radius;
                // Direction of each road just outside the junction area (not
                // at the node centre): side-by-side one-way roads that join
                // there (a ramp and a freeway) count as parallel.
                let far_dir = |e: &RoadEnd| -> Vec2 {
                    if let Some(l) = e.outbound {
                        let g = &net.links[l].reference;
                        g.tangent_at((r + 1.0).min(g.length()))
                    } else {
                        let g = &net.links[e.inbound.unwrap()].reference;
                        -g.tangent_at((g.length() - r - 1.0).max(0.0))
                    }
                };
                ends.iter()
                    .map(|ei| {
                        if net.nodes[n].boundary {
                            return r;
                        }
                        let mut t = r;
                        for ej in ends {
                            if std::ptr::eq(ei, ej) {
                                continue;
                            }
                            // With crossings, the sidewalk ends and the crossing
                            // ends must keep clear of the other road too.
                            let walk = |e: &RoadEnd| if crossing_nodes[n] { e.sidewalk_left.max(e.sidewalk_right) } else { 0.0 };
                            let hi = ei.half_left.max(ei.half_right) + walk(ei);
                            let hj = ej.half_left.max(ej.half_right) + walk(ej);
                            let cos = far_dir(ei).dot(far_dir(ej));
                            t = t.max(if ends.len() == 2 { fold_back_setback(cos, hi, hj) } else { acute_end_setback(cos, hi, hj) });
                        }
                        t
                    })
                    .collect()
            })
            .collect();
        let end_trim = |n: NodeId, l: LinkId| -> f64 {
            road_ends[n].iter().position(|e| e.inbound == Some(l) || e.outbound == Some(l)).map_or(net.nodes[n].radius, |k| trims[n][k])
        };

        // Elevation profiles: level at the node elevation inside each
        // junction area (the end trim), the given shape point elevations
        // between, linear in arc length.
        for li in 0..net.links.len() {
            let spec = &b.links[li];
            // A direction without values takes those of the reverse direction.
            let own: Vec<f64> = if spec.z.is_empty() {
                net.links[li].reverse.map(|r| b.links[r].z.iter().rev().copied().collect()).unwrap_or_default()
            } else {
                spec.z.clone()
            };
            let (z0, z1) = (net.nodes[spec.from].z, net.nodes[spec.to].z);
            if z0 == 0.0 && z1 == 0.0 && own.iter().all(|&z| z == 0.0) {
                continue;
            }
            let reference = &net.links[li].reference;
            let len = reference.length();
            let (r0, r1) = (end_trim(spec.from, li), end_trim(spec.to, li));
            let mut knots = vec![(0.0, z0), (r0, z0)];
            if own.len() == spec.shape.len() {
                // Arc length of each shape point along the given points: the
                // projection only searches near it, so that a line that passes
                // the same place twice (a helix) keeps all its knots.
                let mut along = net.nodes[spec.from].pos.distance(spec.shape.first().copied().unwrap_or(net.nodes[spec.to].pos));
                for (i, (p, &z)) in spec.shape.iter().zip(&own).enumerate() {
                    if i > 0 {
                        along += spec.shape[i - 1].distance(*p);
                    }
                    let s = reference.project_near(*p, along, KNOT_WINDOW).0;
                    if s > r0 + 1e-6 && s < len - r1 - 1e-6 && knots.last().is_some_and(|k| s > k.0 + 1e-6) {
                        knots.push((s, z));
                    }
                }
            }
            knots.push(((len - r1).max(r0), z1));
            knots.push((len, z1));
            net.links[li].z = knots;
        }

        // 3. Lanes of each link.
        for li in 0..net.links.len() {
            let spec = &b.links[li];
            let two_way = net.links[li].reverse.is_some();
            let total: f64 = spec.lanes.iter().map(|l| l.width).sum();
            let r_from = end_trim(spec.from, li);
            let r_to = end_trim(spec.to, li);
            let reference = net.links[li].reference.clone();
            let mut ids = Vec::new();
            for (idx, ls) in spec.lanes.iter().enumerate() {
                let inner_w: f64 = spec.lanes[idx + 1..].iter().map(|l| l.width).sum();
                let from_centre = inner_w + ls.width / 2.0;
                let off = if two_way { from_centre } else { from_centre - total / 2.0 };
                let full = reference.offset(kerb * off);
                let len = full.length();
                if len - r_from - r_to < 5.0 {
                    return Err(BuildError(format!("link {li}: too short ({len:.1} m) for junction radii {r_from:.1} + {r_to:.1} m")));
                }
                let geom = full.trimmed(r_from, len - r_to);
                let z = if net.links[li].z.is_empty() {
                    Vec::new()
                } else {
                    // Elevation of the reference line beside each point;
                    // the ends are in the level junction areas. The point's
                    // arc length on the reference is known roughly (the lane
                    // runs parallel), so the projection searches only near it.
                    let lk = &net.links[li];
                    let n = geom.points().len();
                    let cum = geom.cumulative();
                    let ref_per_lane = reference.length() / len.max(1e-9);
                    geom.points()
                        .iter()
                        .enumerate()
                        .map(|(k, p)| {
                            if k == 0 {
                                net.nodes[spec.from].z
                            } else if k == n - 1 {
                                net.nodes[spec.to].z
                            } else {
                                lk.z_at(reference.project_near(*p, (r_from + cum[k]) * ref_per_lane, KNOT_WINDOW).0)
                            }
                        })
                        .collect()
                };
                let id = net.lanes.len();
                net.lanes.push(Lane {
                    id,
                    kind: LaneKind::Road,
                    link: Some(li),
                    index: idx,
                    node: None,
                    length: geom.length(),
                    geom,
                    width: ls.width,
                    modes: ls.modes,
                    speed_limit: ls.speed_limit,
                    next: vec![],
                    prev: vec![],
                    inner: None,
                    outer: None,
                    from_lane: None,
                    to_lane: None,
                    turn: Turn::Straight,
                    signal_group: None,
                    sign: Sign::None,
                    conflicts: vec![],
                    swept: vec![],
                    swept_by: vec![],
                    stop_back: 0.0,
                    opens: 0.0,
                    long_limit: None,
                    gap: None,
                    major_lanes: 0,
                    diverge: vec![],
                    z,
                });
                ids.push(id);
            }
            for k in 0..ids.len() {
                if k > 0 {
                    net.lanes[ids[k]].outer = Some(ids[k - 1]);
                }
                if k + 1 < ids.len() {
                    net.lanes[ids[k]].inner = Some(ids[k + 1]);
                }
            }
            for &q in &ids {
                let l = &mut net.lanes[q];
                l.opens = if l.modes == 0 { l.length } else { 0.0 };
            }
            for (&q, ls) in ids.iter().zip(&spec.lanes).filter(|(_, ls)| ls.bay > 0.0) {
                net.lanes[q].opens = (net.lanes[q].length - ls.bay).max(MIN_BAY_START);
            }
            net.links[li].length = net.lanes[ids[0]].length;
            net.links[li].lanes = ids;
        }

        // 4. Connectors.
        let mut pairs: Vec<(LaneId, LaneId, ModeMask)> = Vec::new();
        let manual_nodes: Vec<NodeId> = b.manual_connections.iter().map(|&(il, _, _, _)| net.links[il].to).collect();
        for &(il, ia, ol, oa) in &b.manual_connections {
            if net.links[il].to != net.links[ol].from {
                return Err(BuildError(format!("manual connection {il}->{ol}: links do not meet")));
            }
            let a = *net.links[il].lanes.get(ia).ok_or_else(|| BuildError("bad in lane".into()))?;
            let c = *net.links[ol].lanes.get(oa).ok_or_else(|| BuildError("bad out lane".into()))?;
            let m = net.lanes[a].modes & net.lanes[c].modes;
            if m == 0 {
                return Err(BuildError(format!("manual connection {il}->{ol}: no common mode")));
            }
            pairs.push((a, c, m));
        }
        for n in 0..net.nodes.len() {
            if net.nodes[n].boundary || manual_nodes.contains(&n) {
                continue;
            }
            net.auto_connect(n, &b.banned_turns, &b.far_turn_lanes, &mut pairs);
        }
        for (a, c, m) in pairs {
            // Lane ends that (nearly) meet head on, for example a one-way
            // road that folds back on itself at a plain joint, leave no room
            // for a connector.
            let (pa, pc) = (net.lanes[a].geom.last(), net.lanes[c].geom.first());
            // A U-turn between two lanes whose ends are closer than their
            // half widths: the two road ends overlap (a road that folds back
            // too sharply), and connectors of a multi-lane fold-back cross.
            let u_turn = net.classify_turn(net.lanes[a].geom.end_dir(), net.lanes[c].geom.start_dir()) == Turn::UTurn;
            let body = (net.lanes[a].width + net.lanes[c].width) / 2.0 - OVERLAP_TOLERANCE;
            if pa.distance(pc) < MIN_CONNECTOR_CHORD || (u_turn && pa.distance(pc) < body) {
                let (il, ol) = (net.lanes[a].link.unwrap(), net.lanes[c].link.unwrap());
                return Err(BuildError(format!(
                    "links {il} and {ol} meet at node {} with lane ends {:.2} m apart: no room for a connector \
                     (a road that folds back on itself needs a bend or a junction)",
                    net.links[il].to,
                    pa.distance(pc)
                )));
            }
            net.add_connector(a, c, m, params);
        }
        // A bay that no turn starts from: parked vehicles to the end.
        for l in net.lanes.iter_mut().filter(|l| l.opens > 0.0 && l.next.is_empty()) {
            l.opens = l.length;
        }

        // 5. Walk graph: user nodes/edges, sidewalks, crossings.
        for p in &b.walk_nodes {
            let id = net.walk_nodes.len();
            let z = b.walk_node_z.iter().rev().find(|e| e.0 == id).map_or(0.0, |e| e.1);
            net.walk_nodes.push(WalkNode { id, pos: *p, edges: vec![], z });
        }
        for &(a, c, w) in &b.walk_edges {
            if a >= net.walk_nodes.len() || c >= net.walk_nodes.len() {
                return Err(BuildError("walk edge with bad node".into()));
            }
            if net.walk_nodes[a].pos.distance(net.walk_nodes[c].pos) < 1e-6 {
                return Err(BuildError(format!("walk edge {a}-{c}: the two nodes are at one point")));
            }
            let g = Polyline::new(vec![net.walk_nodes[a].pos, net.walk_nodes[c].pos]);
            net.add_walk_edge(a, c, g, w, None, None);
        }
        let crossing_ctl: Vec<Option<CrossingControl>> =
            (0..net.nodes.len()).map(|n| b.crossing_requests.iter().rev().find(|&&(cn, _)| cn == n).map(|&(_, c)| c)).collect();
        // Design vehicle for corner clearance: the longest truck or bus.
        let design = Design::new(&net, params);
        let car = Design::with_body(&net, modes::CAR, params.car.length.max, params.car.width);
        net.build_sidewalks_and_crossings(&road_ends, &trims, &crossing_ctl, b.crossing_width, &design);

        // 6. Conflicts.
        for n in 0..net.nodes.len() {
            net.compute_conflicts(n, &design, &car);
            net.compute_swept(n, &design);
            net.stop_before_crossings(n);
        }
        net.assign_gaps(params);
        // A tunnel or bridge without elevations still counts: its
        // structure changes driver behaviour (tunnel time gap).
        net.has_levels = net.nodes.iter().any(|n| n.z != 0.0)
            || net.links.iter().any(|l| l.structure != Structure::AtGrade)
            || net.lanes.iter().any(|l| !l.z.is_empty())
            || net.walk_edges.iter().any(|e| !e.z.is_empty());
        Ok(net)
    }

    /// Links whose reference lines cross in plan outside the junction areas
    /// of the nodes they share, at elevations closer than `LEVEL_SEPARATION`: there
    /// the roads would meet without a junction (vehicles would not see each
    /// other). Each pair once (two-way roads by their lower link id), with
    /// the smaller link id first. A correct network has none; the builder
    /// does not refuse them, so that an editor can show them.
    pub fn plan_crossings(&self) -> Vec<PlanCrossing> {
        // One link per road (two-way roads share a reference line).
        let reps: Vec<LinkId> = (0..self.links.len()).filter(|&l| self.links[l].reverse.is_none_or(|r| r > l)).collect();
        let bbox = |l: LinkId| {
            let pts = self.links[l].reference.points();
            pts.iter().fold((f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |b, p| {
                (b.0.min(p.x), b.1.min(p.y), b.2.max(p.x), b.3.max(p.y))
            })
        };
        let boxes: Vec<_> = reps.iter().map(|&l| bbox(l)).collect();
        let mut out = Vec::new();
        for (i, &a) in reps.iter().enumerate() {
            for (j, &b) in reps.iter().enumerate().skip(i + 1) {
                let (ba, bb) = (boxes[i], boxes[j]);
                if ba.0 > bb.2 || bb.0 > ba.2 || ba.1 > bb.3 || bb.1 > ba.3 {
                    continue;
                }
                let (la, lb) = (&self.links[a], &self.links[b]);
                for h in intersect(&la.reference, &lb.reference) {
                    // Inside the junction area of a node that both links
                    // meet at: the junction handles it.
                    let in_node = [la.from, la.to]
                        .iter()
                        .filter(|&&n| n == lb.from || n == lb.to)
                        .any(|&n| self.nodes[n].pos.distance(h.point) <= self.nodes[n].radius.max(0.5));
                    if in_node {
                        continue;
                    }
                    let dz = la.z_at(h.s_a) - lb.z_at(h.s_b);
                    if dz.abs() < LEVEL_SEPARATION {
                        out.push(PlanCrossing { a, b, pos: h.point, dz });
                    }
                }
            }
        }
        out
    }

    fn road_ends(&self, n: NodeId, specs: &[LinkSpec]) -> Vec<RoadEnd> {
        let mut ends: Vec<RoadEnd> = Vec::new();
        let kerb_right = !self.left_hand_traffic;
        let width = |l: LinkId| specs[l].lanes.iter().map(|x| x.width).sum::<f64>();
        let mut handle = |l: LinkId, inbound: bool| {
            let link = &self.links[l];
            let dir = if inbound { -link.reference.end_dir() } else { link.reference.start_dir() };
            if let Some(e) = ends.iter_mut().find(|e| {
                let other = e.inbound.or(e.outbound).unwrap();
                self.links[other].reverse == Some(l)
            }) {
                if inbound {
                    e.inbound = Some(l);
                } else {
                    e.outbound = Some(l);
                }
                return;
            }
            ends.push(RoadEnd {
                inbound: if inbound { Some(l) } else { None },
                outbound: if inbound { None } else { Some(l) },
                dir,
                half_left: 0.0,
                half_right: 0.0,
                sidewalk_left: 0.0,
                sidewalk_right: 0.0,
            });
        };
        for &l in &self.nodes[n].in_links {
            handle(l, true);
        }
        for &l in &self.nodes[n].out_links {
            handle(l, false);
        }
        // Widths. Looking from the node along `dir`: the outbound link drives
        // along dir, so its kerb is on the right of dir (RHT). The inbound link
        // drives against dir, so its kerb is on the left of dir (RHT).
        for e in &mut ends {
            let two_way = e.inbound.is_some() && e.outbound.is_some();
            let (l, r, sl, sr);
            if two_way {
                let wo = width(e.outbound.unwrap());
                let wi = width(e.inbound.unwrap());
                let so = specs[e.outbound.unwrap()].sidewalk;
                let si = specs[e.inbound.unwrap()].sidewalk;
                if kerb_right {
                    (r, l, sr, sl) = (wo, wi, so, si);
                } else {
                    (l, r, sl, sr) = (wo, wi, so, si);
                }
            } else {
                let link = e.inbound.or(e.outbound).unwrap();
                let w = width(link) / 2.0;
                let s = specs[link].sidewalk;
                // One-way road: sidewalk on both sides if requested.
                (l, r, sl, sr) = (w, w, s, s);
            }
            e.half_left = l;
            e.half_right = r;
            e.sidewalk_left = sl;
            e.sidewalk_right = sr;
        }
        ends
    }

    /// Turn type from the incoming direction to the outgoing direction.
    pub fn classify_turn(&self, d_in: Vec2, d_out: Vec2) -> Turn {
        let ang = signed_angle(d_in, d_out);
        let deg = ang.to_degrees();
        if deg.abs() < 30.0 {
            Turn::Straight
        } else if deg.abs() > 150.0 {
            Turn::UTurn
        } else {
            let left = deg > 0.0;
            // Right-hand traffic: left turn crosses opposing traffic (far).
            if left != self.left_hand_traffic {
                Turn::Far
            } else {
                Turn::Near
            }
        }
    }

    fn auto_connect(
        &self,
        n: NodeId,
        banned: &HashMap<(LinkId, LinkId), ModeMask>,
        far_turn_lanes: &HashSet<LinkId>,
        pairs: &mut Vec<(LaneId, LaneId, ModeMask)>,
    ) {
        let node = &self.nodes[n];
        let categories = [modes::MOTOR, modes::MICRO, modes::TRAM];
        let mut local: Vec<(LaneId, LaneId, ModeMask)> = Vec::new();
        for &il in &node.in_links {
            for &ol in &node.out_links {
                if self.links[il].reverse == Some(ol) {
                    continue; // no U-turns by default
                }
                let d_in = self.links[il].reference.end_dir();
                let d_out = self.links[ol].reference.start_dir();
                let turn = self.classify_turn(d_in, d_out);
                // A sharp bend (hairpin) where the road has no other way on
                // still connects; elsewhere a U-turn needs an explicit connect.
                let only_way_on = node.out_links.iter().filter(|&&o| self.links[il].reverse != Some(o)).count() == 1;
                if turn == Turn::UTurn && !only_way_on {
                    continue;
                }
                for &cat in &categories {
                    if banned.get(&(il, ol)).is_some_and(|m| m & cat != 0) {
                        continue;
                    }
                    let ins: Vec<LaneId> = self.links[il].lanes.iter().copied().filter(|&l| self.lanes[l].modes & cat != 0).collect();
                    let outs: Vec<LaneId> = self.links[ol]
                        .lanes
                        .iter()
                        .copied()
                        .filter(|&l| self.lanes[l].modes & cat != 0 && self.lanes[l].opens == 0.0)
                        .collect();
                    if ins.is_empty() || outs.is_empty() {
                        continue;
                    }
                    let mut add = |a: LaneId, c: LaneId| {
                        let m = self.lanes[a].modes & self.lanes[c].modes & cat;
                        if m == 0 {
                            return;
                        }
                        if let Some(e) = local.iter_mut().find(|e| e.0 == a && e.1 == c) {
                            e.2 |= m;
                        } else {
                            local.push((a, c, m));
                        }
                    };
                    // A cycle lane with general traffic lanes on the side
                    // of the turn (a left-side protected lane and a right
                    // turn) gets no turn connector: the rider would have to
                    // cross every traffic lane inside the junction. Real
                    // riders merge early or turn in two stages, which the
                    // model does not have; the router finds another way.
                    let crosses_motor = |a: LaneId, kerb_side: bool| -> bool {
                        let idx = self.lanes[a].index;
                        let lanes = &self.links[il].lanes;
                        let others: Vec<LaneId> = if kerb_side { lanes[..idx].to_vec() } else { lanes[idx + 1..].to_vec() };
                        cat == modes::MICRO && others.iter().any(|&q| self.lanes[q].modes & modes::MOTOR != 0)
                    };
                    // A cycle-only lane on the turn side of the motor lanes
                    // turns into the nearest out lane, so motor traffic turns
                    // into the next one (two turning lanes side by side,
                    // no merge).
                    let cycle_lane_beside = |a: LaneId, kerb_side: bool| -> bool {
                        let idx = self.lanes[a].index;
                        let lanes = &self.links[il].lanes;
                        let others = if kerb_side { &lanes[..idx] } else { &lanes[idx + 1..] };
                        cat == modes::MOTOR
                            && outs.len() >= 2
                            && others.iter().any(|&q| self.lanes[q].modes & modes::MICRO != 0 && self.lanes[q].modes & modes::MOTOR == 0)
                    };
                    match turn {
                        Turn::Near => {
                            if !crosses_motor(ins[0], true) {
                                let o = if cycle_lane_beside(ins[0], true) { outs[1] } else { outs[0] };
                                add(ins[0], o)
                            }
                        }
                        Turn::Far => {
                            let a = *ins.last().unwrap();
                            if !crosses_motor(a, false) {
                                let o = if cycle_lane_beside(a, false) { outs[outs.len() - 2] } else { *outs.last().unwrap() };
                                add(a, o)
                            }
                        }
                        // A hairpin (only reached at a plain joint): lane to lane, as straight on.
                        Turn::Straight | Turn::UTurn => {
                            let turn_lane = cat == modes::MOTOR && ins.len() > 1 && far_turn_lanes.contains(&il);
                            let through = ins[..ins.len() - turn_lane as usize].iter().filter(|&&a| self.lanes[a].opens == 0.0);
                            for (i, &a) in through.enumerate() {
                                let c = outs[i.min(outs.len() - 1)];
                                add(a, c);
                            }
                        }
                    }
                }
            }
        }
        pairs.extend(local);
    }

    fn add_connector(&mut self, a: LaneId, c: LaneId, m: ModeMask, params: &Params) {
        let la = &self.lanes[a];
        let lc = &self.lanes[c];
        let node = self.links[la.link.unwrap()].to;
        let p0 = la.geom.last();
        let d0 = la.geom.end_dir();
        let p3 = lc.geom.first();
        let d3 = lc.geom.start_dir();
        let geom = if signed_angle(d0, d3).abs() < 0.02 && signed_angle(d0, p3 - p0).abs() < 0.02 {
            Polyline::new(vec![p0, p3])
        } else {
            bezier_connector(p0, d0, p3, d3, 12)
        };
        let turn = self.classify_turn(d0, d3);
        let r = geom.min_radius();
        let limit = la.speed_limit.min(lc.speed_limit);
        let long_limit = limit.min((params.junction.turn_lateral_accel * r).sqrt()).max(2.0);
        let speed = limit.min(params.junction.turn_speed(r)).max(2.0);
        let in_link = la.link.unwrap();
        let sign = self.approach_sign(in_link);
        let id = self.lanes.len();
        let width = la.width;
        // Level junction area: from the end of one lane to the start of the
        // other (both at the node elevation).
        let (za, zc) = (la.z_at(la.length), lc.z_at(0.0));
        let z = if za == 0.0 && zc == 0.0 {
            Vec::new()
        } else {
            let (cum, total) = (geom.cumulative(), geom.length());
            cum.iter().map(|&s| za + (zc - za) * if total > 0.0 { s / total } else { 0.0 }).collect()
        };
        self.lanes.push(Lane {
            id,
            kind: LaneKind::Connector,
            link: None,
            index: 0,
            node: Some(node),
            length: geom.length(),
            geom,
            width,
            modes: m,
            speed_limit: speed,
            next: vec![c],
            prev: vec![a],
            inner: None,
            outer: None,
            from_lane: Some(a),
            to_lane: Some(c),
            turn,
            signal_group: None,
            sign,
            conflicts: vec![],
            swept: vec![],
            swept_by: vec![],
            stop_back: 0.0,
            opens: 0.0,
            long_limit: Some(long_limit),
            gap: None,
            major_lanes: 0,
            diverge: vec![],
            z,
        });
        self.lanes[a].next.push(id);
        self.lanes[c].prev.push(id);
        self.nodes[node].connectors.push(id);
    }

    /// Walk edge from `a` to `b`. Its elevation runs from that of `a` to that
    /// of `b`: along the surface of `along` (a sidewalk beside that link), or
    /// linearly in arc length.
    fn add_walk_edge(
        &mut self,
        a: WalkNodeId,
        b: WalkNodeId,
        geom: Polyline,
        width: f64,
        crossing: Option<CrossingId>,
        along: Option<LinkId>,
    ) -> WalkEdgeId {
        let id = self.walk_edges.len();
        let (za, zb) = (self.walk_nodes[a].z, self.walk_nodes[b].z);
        let profile = along.map(|l| &self.links[l]).filter(|l| !l.z.is_empty());
        let z = if za == 0.0 && zb == 0.0 && profile.is_none() {
            Vec::new()
        } else {
            let (cum, total, n) = (geom.cumulative(), geom.length(), geom.points().len());
            (0..n)
                .map(|k| match profile {
                    _ if k == 0 => za,
                    _ if k == n - 1 => zb,
                    Some(l) => l.z_at(l.reference.project(geom.points()[k]).0),
                    None => za + (zb - za) * if total > 0.0 { cum[k] / total } else { 0.0 },
                })
                .collect()
        };
        self.walk_edges.push(WalkEdge { id, a, b, geom, width, crossing, z });
        self.walk_nodes[a].edges.push(id);
        self.walk_nodes[b].edges.push(id);
        id
    }

    /// Walk node at `p` and elevation `z`: an existing one within 0.5 m on
    /// the same level, or a new one.
    fn walk_node_at(&mut self, p: Vec2, z: f64) -> WalkNodeId {
        if let Some(n) = self.walk_nodes.iter().find(|w| w.pos.distance(p) < 0.5 && (w.z - z).abs() < LEVEL_SEPARATION) {
            return n.id;
        }
        let id = self.walk_nodes.len();
        self.walk_nodes.push(WalkNode { id, pos: p, edges: vec![], z });
        id
    }

    /// Sidewalks along roads with `sidewalk > 0`, corners around junctions,
    /// and crossings where requested.
    fn build_sidewalks_and_crossings(
        &mut self,
        road_ends: &[Vec<RoadEnd>],
        trims: &[Vec<f64>],
        ctl: &[Option<CrossingControl>],
        cw: f64,
        design: &Design,
    ) {
        // Distance from node centre of the crossing centre line / sidewalk end.
        let end_dist = |net: &Network, n: NodeId, k: usize| -> f64 {
            let node = &net.nodes[n];
            if node.boundary {
                0.0
            } else if ctl[n].is_some() {
                (trims[n][k] - cw / 2.0 - 1.0).max(0.5)
            } else {
                trims[n][k]
            }
        };
        // Sidewalk corner points at node n for each road end: (left point, right point).
        let mut corner_pts: Vec<Vec<(Option<WalkNodeId>, Option<WalkNodeId>)>> = Vec::new();
        for n in 0..self.nodes.len() {
            let centre = self.nodes[n].pos;
            let mut v = Vec::new();
            for (k, e) in road_ends[n].iter().enumerate() {
                let d = end_dist(self, n, k);
                let left_n = e.dir.perp_left();
                // Inside the junction area the turning paths sweep the corners:
                // move the sidewalk end (and so the crossing end) outwards until
                // it keeps clear of every connector lane.
                // Lanes of the other roads at this node: a push must not move
                // the point onto one of them (a skewed road next to the
                // corner); then the point moves back along its own road.
                let others: Vec<LaneId> = road_ends[n]
                    .iter()
                    .enumerate()
                    .filter(|&(j, _)| j != k)
                    .flat_map(|(_, e2)| [e2.inbound, e2.outbound].into_iter().flatten())
                    .flat_map(|l| self.links[l].lanes.clone())
                    .collect();
                let on_road = |net: &Network, p: Vec2, half_w: f64| -> bool {
                    others.iter().any(|&q| net.lanes[q].geom.distance_to(p) < net.lanes[q].width / 2.0 + half_w + 0.2)
                };
                let clear = |net: &Network, mut p: Vec2, out: Vec2, half_w: f64| -> Vec2 {
                    for _ in 0..16 {
                        let need = net.connector_clearance_deficit(n, p, half_w, design);
                        if need <= 0.0 {
                            break;
                        }
                        let q = p + out * (need + 0.05);
                        // (A lane that goes slanted past the corner can come
                        // nearer on the way out: then back also.)
                        let no_way_out = on_road(net, q, half_w) || net.connector_clearance_deficit(n, q, half_w, design) > need;
                        p = if no_way_out { p + e.dir * (need + 0.05) } else { q };
                    }
                    p
                };
                // (At a road without a sidewalk: the end of its crossing, so
                // that people get to it from the corner beside it. The path
                // to it is as wide as the sidewalk of the other road.)
                let half = road_ends[n].iter().map(|e| e.sidewalk_left.max(e.sidewalk_right)).fold(1.0, f64::max) / 2.0;
                let lp = if e.sidewalk_left > 0.0 {
                    let p = centre + e.dir * d + left_n * (e.half_left + e.sidewalk_left / 2.0);
                    let p = clear(self, p, left_n, e.sidewalk_left / 2.0);
                    Some(self.walk_node_at(p, self.nodes[n].z))
                } else if ctl[n].is_some() {
                    let p = clear(self, centre + e.dir * d + left_n * (e.half_left + half.max(1.0)), left_n, half);
                    Some(self.walk_node_at(p, self.nodes[n].z))
                } else {
                    None
                };
                let rp = if e.sidewalk_right > 0.0 {
                    let p = centre + e.dir * d - left_n * (e.half_right + e.sidewalk_right / 2.0);
                    let p = clear(self, p, -left_n, e.sidewalk_right / 2.0);
                    Some(self.walk_node_at(p, self.nodes[n].z))
                } else if ctl[n].is_some() {
                    let p = clear(self, centre + e.dir * d - left_n * (e.half_right + half.max(1.0)), -left_n, half);
                    Some(self.walk_node_at(p, self.nodes[n].z))
                } else {
                    None
                };
                v.push((lp, rp));
            }
            corner_pts.push(v);
        }
        // Sidewalk edges along each road: one per side, between the two node ends.
        let mut done: Vec<LinkId> = Vec::new();
        for n in 0..self.nodes.len() {
            for (k, e) in road_ends[n].iter().enumerate() {
                let any = e.outbound.or(e.inbound).unwrap();
                let rep = self.links[any].reverse.map_or(any, |r| r.min(any));
                if done.contains(&rep) {
                    continue;
                }
                done.push(rep);
                let other = if self.links[any].from == n { self.links[any].to } else { self.links[any].from };
                // Find the road end at the other node.
                let Some(k2) = road_ends[other].iter().position(|e2| {
                    let a2 = e2.outbound.or(e2.inbound).unwrap();
                    a2 == any || self.links[any].reverse == Some(a2)
                }) else {
                    continue;
                };
                // Left of dir at n is right of dir at the other node.
                let pairs = [
                    (corner_pts[n][k].0, corner_pts[other][k2].1, e.sidewalk_left),
                    (corner_pts[n][k].1, corner_pts[other][k2].0, e.sidewalk_right),
                ];
                for (pa, pb, w) in pairs {
                    if let (Some(a), Some(b), true) = (pa, pb, w > 0.0) {
                        if a != b {
                            let g = sidewalk_geom(&self.links[any].reference, self.walk_nodes[a].pos, self.walk_nodes[b].pos);
                            let eid = self.add_walk_edge(a, b, g, w, None, Some(any));
                            // Remember the sidewalk on the kerb side of each link.
                            for l in [e.outbound, e.inbound].into_iter().flatten() {
                                if self.links[l].sidewalk_edge.is_none() {
                                    let mid = self.links[l].reference.point_at(self.links[l].reference.length() / 2.0);
                                    let (_, lat) = self.links[l]
                                        .reference
                                        .project(self.walk_edges[eid].geom.point_at(self.walk_edges[eid].geom.length() / 2.0));
                                    let _ = mid;
                                    if lat * self.kerb_sign() > 0.0 {
                                        self.links[l].sidewalk_edge = Some(eid);
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
        // Corners: connect the left point of road k with the right point of the
        // next road counter-clockwise.
        for n in 0..self.nodes.len() {
            let ends = &road_ends[n];
            if ends.len() < 2 {
                continue;
            }
            let walkers = ends.iter().any(|e| e.sidewalk_left.max(e.sidewalk_right) > 0.0);
            let mut order: Vec<usize> = (0..ends.len()).collect();
            order.sort_by(|&i, &j| ends[i].dir.angle().partial_cmp(&ends[j].dir.angle()).unwrap());
            for w in 0..order.len() {
                let i = order[w];
                let j = order[(w + 1) % order.len()];
                if i == j {
                    continue;
                }
                // Skip a corner larger than 180 degrees on a 2-road joint (the
                // other side is the corner too; both are needed for straight roads).
                if let (Some(a), Some(b)) = (corner_pts[n][i].0, corner_pts[n][j].1) {
                    let (wi, wj) = (ends[i].sidewalk_left, ends[j].sidewalk_right);
                    // (Between two crossings of roads without sidewalks: a narrow path.)
                    let width = if wi.min(wj) > 0.0 { wi.min(wj) } else { wi.max(wj).max(if walkers { 1.0 } else { 0.0 }) };
                    if a != b && width > 0.0 {
                        let (pa, pb) = (self.walk_nodes[a].pos, self.walk_nodes[b].pos);
                        // Follow the kerb: go back along each sidewalk centre line to
                        // their intersection (the corner), not across the diagonal,
                        // which cuts into the swept path of near turns.
                        let mut pts = vec![pa];
                        let (di, dj) = (ends[i].dir, ends[j].dir);
                        let denom = di.cross(dj);
                        if denom.abs() > 0.2 {
                            // pa - t di = pb - u dj
                            let w = pb - pa;
                            let t = -w.cross(dj) / denom;
                            let u = -w.cross(di) / denom;
                            if t > 0.0 && u > 0.0 && t < 30.0 && u < 30.0 {
                                let mut corner = pa - di * t;
                                // Keep clear of every connector at this node.
                                for _ in 0..8 {
                                    let need = self.connector_clearance_deficit(n, corner, width / 2.0, design);
                                    if need <= 0.0 {
                                        break;
                                    }
                                    let out = (corner - self.nodes[n].pos).normalized();
                                    corner = corner + out * (need + 0.05);
                                }
                                pts.push(corner);
                            }
                        }
                        pts.push(pb);
                        let g = Polyline::new(pts);
                        self.add_walk_edge(a, b, g, width, None, None);
                    }
                }
            }
        }
        // Crossings across each road end.
        for n in 0..self.nodes.len() {
            let Some(control) = ctl[n] else { continue };
            for (k, e) in road_ends[n].iter().enumerate() {
                let centre = self.nodes[n].pos;
                let d = end_dist(self, n, k);
                let left_n = e.dir.perp_left();
                let pa = corner_pts[n][k].1.map(|w| self.walk_nodes[w].pos).unwrap_or(centre + e.dir * d - left_n * (e.half_right + 1.0));
                let pb = corner_pts[n][k].0.map(|w| self.walk_nodes[w].pos).unwrap_or(centre + e.dir * d + left_n * (e.half_left + 1.0));
                let a = self.walk_node_at(pa, self.nodes[n].z);
                let bnode = self.walk_node_at(pb, self.nodes[n].z);
                let geom = Polyline::new(vec![self.walk_nodes[a].pos, self.walk_nodes[bnode].pos]);
                let cid = self.crossings.len();
                let edge = self.add_walk_edge(a, bnode, geom.clone(), cw, Some(cid), None);
                let road_links = [e.inbound, e.outbound].into_iter().flatten().collect();
                self.crossings.push(Crossing {
                    id: cid,
                    node: n,
                    length: geom.length(),
                    geom,
                    width: cw,
                    control,
                    design: CrossingDesign::default(),
                    signal_group: None,
                    walk_edge: edge,
                    conflicts: vec![],
                    road_links,
                });
                self.nodes[n].crossings.push(cid);
            }
        }
    }

    /// How far a walkway point with half width `half_w` must move to keep
    /// clear of the lanes of every connector at node `n` (0 if clear).
    /// Required clearance: lane half width + walkway half width + 0.2 m.
    fn connector_clearance_deficit(&self, n: NodeId, p: Vec2, half_w: f64, design: &Design) -> f64 {
        let mut need: f64 = 0.0;
        for c in &self.nodes[n].connectors {
            let l = &self.lanes[*c];
            let d = l.geom.distance_to(p);
            need = need.max(l.width / 2.0 + half_w + 0.2 - d);
            // Swept body of a design bus or truck: on a tight turn its ends
            // swing out beyond the lane. Only a small push is taken here (a
            // large one would move the corner into the next road); the
            // crossing conflict zones cover the full swept body.
            if l.allows(modes::TRUCK | modes::BUS) && design.len > 0.0 {
                let swept = half_w + 0.2 - design.swept_distance(*c, p);
                need = need.max(swept.min(MAX_SWEPT_CORNER_PUSH));
            }
        }
        need
    }

    /// Sign at the end of link `in_link`.
    fn approach_sign(&self, in_link: LinkId) -> Sign {
        let node = &self.nodes[self.links[in_link].to];
        match node.control {
            NodeControl::AllWayStop => Sign::Stop,
            NodeControl::Priority | NodeControl::Roundabout => {
                let max_p = node.in_links.iter().map(|&l| self.links[l].priority).max().unwrap_or(0);
                if self.links[in_link].priority < max_p {
                    self.links[in_link].sign
                } else {
                    Sign::None
                }
            }
            _ => Sign::None,
        }
    }

    /// Change the control of a built junction: signs, who yields to whom, and
    /// gaps. Its connectors and crossings leave their signal groups (see
    /// `join_signal_groups`); the control of the crossings is for the caller.
    pub(crate) fn set_node_control(&mut self, node: NodeId, control: NodeControl, params: &Params) {
        self.nodes[node].control = control;
        for x in self.nodes[node].crossings.clone() {
            self.crossings[x].signal_group = None;
        }
        let conns = self.nodes[node].connectors.clone();
        let place = |c: LaneId| conns.iter().position(|&q| q == c);
        for (i, &c) in conns.iter().enumerate() {
            let in_link = self.lanes[self.lanes[c].from_lane.unwrap()].link.unwrap();
            self.lanes[c].sign = self.approach_sign(in_link);
            self.lanes[c].signal_group = None;
            for k in 0..self.lanes[c].conflicts.len() {
                if let PathRef::Lane(o) = self.lanes[c].conflicts[k].other {
                    // (As in the build: the first of the two decides.)
                    let first = place(o).is_none_or(|j| i < j);
                    self.lanes[c].conflicts[k].i_yield = if first { self.connector_yields(c, o) } else { !self.connector_yields(o, c) };
                }
            }
        }
        for c in conns {
            (self.lanes[c].gap, self.lanes[c].major_lanes) = (None, 0);
            self.assign_gap(c, params);
        }
    }

    /// Put the connectors and crossings of `node` back into its signal groups.
    pub(crate) fn join_signal_groups(&mut self, node: NodeId) {
        for g in self.signal_groups.iter().filter(|g| g.node == node) {
            for &c in &g.connectors {
                self.lanes[c].signal_group = Some(g.id);
            }
            for &x in &g.crossings {
                self.crossings[x].signal_group = Some(g.id);
            }
        }
    }

    /// Precedence between two connectors at a node: true if `c1` yields to `c2`.
    fn connector_yields(&self, c1: LaneId, c2: LaneId) -> bool {
        let l1 = &self.lanes[c1];
        let l2 = &self.lanes[c2];
        let node = &self.nodes[l1.node.unwrap()];
        let in1 = self.lanes[l1.from_lane.unwrap()].link.unwrap();
        let in2 = self.lanes[l2.from_lane.unwrap()].link.unwrap();
        if node.control == NodeControl::AllWayStop {
            return false; // first come, first served at run time
        }
        if matches!(node.control, NodeControl::Priority | NodeControl::Roundabout) {
            let (p1, p2) = (self.links[in1].priority, self.links[in2].priority);
            if p1 != p2 {
                return p1 < p2;
            }
        }
        let (r1, r2) = (l1.turn.rank(), l2.turn.rank());
        let d1 = self.lanes[l1.from_lane.unwrap()].geom.end_dir();
        let d2 = self.lanes[l2.from_lane.unwrap()].geom.end_dir();
        let cross = d1.cross(d2);
        let same_or_opposite = cross.abs() < 0.5;
        if node.control == NodeControl::Uncontrolled && !same_or_opposite {
            // Priority to the kerb side: foe from the right (RHT) has cross > 0.
            let foe_from_kerb = if self.left_hand_traffic { cross < 0.0 } else { cross > 0.0 };
            return foe_from_kerb;
        }
        if r1 != r2 {
            return r1 > r2;
        }
        if !same_or_opposite {
            let foe_from_kerb = if self.left_hand_traffic { cross < 0.0 } else { cross > 0.0 };
            return foe_from_kerb;
        }
        // Same approach direction or opposite, same rank: kerb lane first, then id.
        let (i1, i2) = (self.lanes[l1.from_lane.unwrap()].index, self.lanes[l2.from_lane.unwrap()].index);
        if i1 != i2 {
            return i1 > i2;
        }
        c1 > c2
    }

    /// Swept zones of the design truck or bus on each connector of node `n`
    /// (see `Lane::swept`): over the other connectors (not those that share
    /// its from-lane or to-lane: diverge and merge zones cover those), over
    /// the last metres of the lanes that enter the node (a vehicle waiting
    /// at a stop line) and over the first metres of the lanes that leave it.
    fn compute_swept(&mut self, n: NodeId, design: &Design) {
        const END_PART: f64 = 20.0; // m of a road lane next to the junction
        const PIECE: f64 = 1.0; // m, sample step along the other path
        let conns = self.nodes[n].connectors.clone();
        let mut ends: Vec<(LaneId, f64, f64)> = Vec::new();
        for &l in &self.nodes[n].in_links {
            for &q in &self.links[l].lanes {
                let len = self.lanes[q].length;
                ends.push((q, (len - END_PART).max(0.0), len));
            }
        }
        for &l in &self.nodes[n].out_links {
            for &q in &self.links[l].lanes {
                ends.push((q, 0.0, self.lanes[q].length.min(END_PART)));
            }
        }
        let r_body = 0.5 * design.len.hypot(design.width);
        for &c in &conns {
            let poses = &design.poses[c];
            if poses.is_empty() {
                continue;
            }
            let (cf, ct) = (self.lanes[c].from_lane, self.lanes[c].to_lane);
            let steps = poses.len() - 1;
            let span = self.lanes[c].length + design.len;
            let front_at = |k: usize| span * k as f64 / steps.max(1) as f64;
            let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
            let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
            for &(m, _) in poses {
                lo = Vec2::new(lo.x.min(m.x - r_body), lo.y.min(m.y - r_body));
                hi = Vec2::new(hi.x.max(m.x + r_body), hi.y.max(m.y + r_body));
            }
            let others = conns
                .iter()
                .filter(|&&o| o != c && self.lanes[o].from_lane != cf && self.lanes[o].to_lane != ct)
                .map(|&o| (o, 0.0, self.lanes[o].length))
                .chain(ends.iter().copied().filter(|&(q, _, _)| Some(q) != cf && Some(q) != ct));
            let mut zones = Vec::new();
            for (o, t0, t1) in others {
                let ol = &self.lanes[o];
                let w = ol.width.min(design.width);
                let r_piece = 0.5 * PIECE.hypot(w);
                let (mut kmin, mut kmax, mut tmin, mut tmax) = (usize::MAX, 0, f64::INFINITY, f64::NEG_INFINITY);
                let mut t = t0 + PIECE / 2.0;
                while t < t1 {
                    let p = ol.geom.point_at(t);
                    if p.x >= lo.x && p.x <= hi.x && p.y >= lo.y && p.y <= hi.y {
                        let a = ol.geom.tangent_at(t);
                        for (k, &(m, ax)) in poses.iter().enumerate() {
                            if m.distance(p) < r_body + r_piece && boxes_overlap(m, ax, design.len, design.width, p, a, PIECE, w) {
                                kmin = kmin.min(k);
                                kmax = kmax.max(k);
                                tmin = tmin.min(t);
                                tmax = tmax.max(t);
                            }
                        }
                    }
                    t += PIECE;
                }
                if kmin <= kmax {
                    zones.push(SweptZone {
                        other: o,
                        my_begin: front_at(kmin),
                        my_end: front_at(kmax) - design.len,
                        other_begin: tmin - PIECE / 2.0,
                        other_end: tmax + PIECE / 2.0,
                    });
                }
            }
            // A zone over the start of a lane beside the to-lane: those who
            // come into that lane get a zone at the end of their connector.
            let to_link = ct.and_then(|l| self.lanes[l].link);
            let starts: Vec<SweptZone> =
                zones.iter().filter(|z| to_link.is_some() && self.lanes[z.other].link == to_link).cloned().collect();
            for start in &starts {
                for &o in conns.iter().filter(|&&o| self.lanes[o].to_lane == Some(start.other) && self.lanes[o].from_lane != cf) {
                    let len = self.lanes[o].length;
                    if let Some(z) = zones.iter_mut().find(|z| z.other == o) {
                        z.my_begin = z.my_begin.min(start.my_begin);
                        z.my_end = z.my_end.max(start.my_end);
                        z.other_end = len + start.other_end;
                    } else {
                        zones.push(SweptZone { other: o, other_begin: len, other_end: len + start.other_end, ..start.clone() });
                    }
                }
            }
            for (i, z) in zones.iter().enumerate() {
                self.lanes[z.other].swept_by.push((c, i));
                // A zone over the end of a lane into the junction moves its
                // stop line back.
                let ol = &self.lanes[z.other];
                if !ol.is_connector() && self.links[ol.link.unwrap()].to == n && z.other_end >= ol.length - 0.5 {
                    let back = (ol.length - z.other_begin).min(MAX_STOP_BACK).min(ol.length / 2.0);
                    let ol = &mut self.lanes[z.other];
                    ol.stop_back = ol.stop_back.max(back);
                }
            }
            self.lanes[c].swept = zones;
        }
    }

    /// Move the stop lines at node `n` back where a crossing reaches over a
    /// lane end (a crossing that is not square to the road, at a skewed
    /// junction): a vehicle that waits there keeps clear of the people.
    fn stop_before_crossings(&mut self, n: NodeId) {
        const CLEAR: f64 = 0.5; // m between a stop line and a crossing
        const STEP: f64 = 0.25;
        for x in 0..self.nodes[n].crossings.len() {
            let cr = &self.crossings[self.nodes[n].crossings[x]];
            let mut backs: Vec<(LaneId, f64)> = Vec::new();
            for &l in cr.road_links.iter().filter(|&&l| self.links[l].to == n) {
                for &q in &self.links[l].lanes {
                    let lane = &self.lanes[q];
                    let on_crossing = |back: f64| {
                        let s = lane.length - back;
                        let (p, side) = (lane.geom.point_at(s), lane.geom.tangent_at(s).perp_left() * (lane.width / 2.0));
                        [p + side, p, p - side].iter().any(|&q| {
                            let (t, d) = cr.geom.project(q);
                            t > 0.0 && t < cr.length && d.abs() < cr.width / 2.0 + CLEAR
                        })
                    };
                    let most = MAX_STOP_BACK.min(lane.length / 2.0);
                    let steps = (most / STEP) as usize;
                    if let Some(k) = (0..steps).rev().find(|&k| on_crossing(k as f64 * STEP)) {
                        backs.push((q, (k + 1) as f64 * STEP));
                    }
                }
            }
            for (q, back) in backs {
                self.lanes[q].stop_back = self.lanes[q].stop_back.max(back);
            }
        }
    }

    fn compute_conflicts(&mut self, n: NodeId, design: &Design, car: &Design) {
        let conns = self.nodes[n].connectors.clone();
        let mut new: Vec<(PathRef, Conflict)> = Vec::new();
        let mut diverges: Vec<(LaneId, LaneId, f64)> = Vec::new();
        for i in 0..conns.len() {
            for j in i + 1..conns.len() {
                let (a, b) = (conns[i], conns[j]);
                let (la, lb) = (&self.lanes[a], &self.lanes[b]);
                if la.from_lane == lb.from_lane {
                    // Diverge: one queue on the approach lane; the shared start
                    // zone is handled by the occupancy index (Lane::diverge).
                    // (Plus a margin: on a tight turn the ends of a body swing
                    // out beyond its lane, see swept_body_distance.)
                    let w = (la.width + lb.width) / 2.0 + DIVERGE_SWING_MARGIN;
                    let za = diverge_zone(&la.geom, &lb.geom, w);
                    let zb = diverge_zone(&lb.geom, &la.geom, w);
                    diverges.push((a, b, za));
                    diverges.push((b, a, zb));
                    continue;
                }
                let a_yields = self.connector_yields(a, b);
                if la.to_lane == lb.to_lane {
                    let za = merge_zone(&la.geom, &lb.geom, (la.width + lb.width) / 2.0);
                    let zb = merge_zone(&lb.geom, &la.geom, (la.width + lb.width) / 2.0);
                    new.push((
                        PathRef::Lane(a),
                        Conflict {
                            other: PathRef::Lane(b),
                            my_begin: za,
                            my_end: la.length,
                            other_begin: zb,
                            other_end: lb.length,
                            i_yield: a_yields,
                            kind: ConflictKind::Merge,
                            car_zone: None,
                        },
                    ));
                    new.push((
                        PathRef::Lane(b),
                        Conflict {
                            other: PathRef::Lane(a),
                            my_begin: zb,
                            my_end: lb.length,
                            other_begin: za,
                            other_end: la.length,
                            i_yield: !a_yields,
                            kind: ConflictKind::Merge,
                            car_zone: None,
                        },
                    ));
                    continue;
                }
                if let Some((za, zb)) = crossing_zone(&la.geom, la.width, &lb.geom, lb.width) {
                    new.push((
                        PathRef::Lane(a),
                        Conflict {
                            other: PathRef::Lane(b),
                            my_begin: za.0,
                            my_end: za.1,
                            other_begin: zb.0,
                            other_end: zb.1,
                            i_yield: a_yields,
                            kind: ConflictKind::Cross,
                            car_zone: None,
                        },
                    ));
                    new.push((
                        PathRef::Lane(b),
                        Conflict {
                            other: PathRef::Lane(a),
                            my_begin: zb.0,
                            my_end: zb.1,
                            other_begin: za.0,
                            other_end: za.1,
                            i_yield: !a_yields,
                            kind: ConflictKind::Cross,
                            car_zone: None,
                        },
                    ));
                }
            }
        }
        // Crossings vs connectors.
        for &cid in &self.nodes[n].crossings.clone() {
            let cr = &self.crossings[cid];
            for &c in &conns {
                let l = &self.lanes[c];
                if let Some((mut zl, mut zc)) = crossing_zone(&l.geom, l.width, &cr.geom, cr.width) {
                    // In a turn, a front corner comes onto the crossing before
                    // the zone of the two straight strips begins.
                    let steps = (zl.0 / 0.25).ceil() as usize;
                    let corner_on = |s: f64| {
                        let side = l.geom.tangent_at(s).perp_left() * (l.width / 2.0);
                        let on = |p: Vec2| {
                            let (t, d) = cr.geom.project(p);
                            t > 0.0 && t < cr.length && d.abs() < cr.width / 2.0
                        };
                        on(l.geom.point_at(s) + side) || on(l.geom.point_at(s) - side)
                    };
                    if let Some(s) = (0..steps).map(|k| k as f64 * 0.25).find(|&s| corner_on(s)) {
                        zl.0 = s;
                    }
                    // The body lies along the chord, not along the tangent.
                    if let Some(s) = car.first_contact(c, l.length, &cr.geom, cr.width) {
                        zl.0 = zl.0.min(s);
                    }
                    if let Some(s) = car.last_contact(c, l.length, &cr.geom, cr.width) {
                        zl.1 = zl.1.max(s);
                    }
                    // A long heavy vehicle swings out beyond its lane on a
                    // turn: the zone on the crossing covers its swept body.
                    let swept = |d: &Design, mut z: (f64, f64)| {
                        let steps = (cr.length / 0.25).ceil().max(1.0) as usize;
                        for t in (0..=steps).map(|k| cr.length * k as f64 / steps as f64) {
                            if d.swept_distance(c, cr.geom.point_at(t)) < cr.width / 2.0 {
                                z = (z.0.min(t), z.1.max(t));
                            }
                        }
                        z
                    };
                    zc = swept(design, zc);
                    // The body of a car needs less.
                    let z = swept(car, (f64::INFINITY, f64::NEG_INFINITY));
                    let car_zone = (z.0 < z.1).then_some((z.0.max(zc.0), z.1.min(zc.1)));
                    let veh_yields = matches!(cr.control, CrossingControl::Zebra | CrossingControl::Signal);
                    new.push((
                        PathRef::Lane(c),
                        Conflict {
                            other: PathRef::Crossing(cid),
                            my_begin: zl.0,
                            my_end: zl.1,
                            other_begin: zc.0,
                            other_end: zc.1,
                            i_yield: veh_yields,
                            kind: ConflictKind::Cross,
                            car_zone,
                        },
                    ));
                    new.push((
                        PathRef::Crossing(cid),
                        Conflict {
                            other: PathRef::Lane(c),
                            my_begin: zc.0,
                            my_end: zc.1,
                            other_begin: zl.0,
                            other_end: zl.1,
                            i_yield: !veh_yields,
                            kind: ConflictKind::Cross,
                            car_zone,
                        },
                    ));
                }
            }
        }
        for (a, b, z) in diverges {
            if z > 0.0 {
                self.lanes[a].diverge.push((b, z));
            }
        }
        for (p, c) in new {
            match p {
                PathRef::Lane(l) => self.lanes[l].conflicts.push(c),
                PathRef::Crossing(x) => self.crossings[x].conflicts.push(c),
            }
        }
    }

    /// Gap-acceptance parameters per connector (HCM movement types).
    fn assign_gaps(&mut self, params: &Params) {
        for c in 0..self.lanes.len() {
            if self.lanes[c].is_connector() {
                self.assign_gap(c, params);
            }
        }
    }

    fn assign_gap(&mut self, c: LaneId, params: &Params) {
        let jp = &params.junction;
        let yields_to_vehicle = self.lanes[c].conflicts.iter().any(|k| k.i_yield && matches!(k.other, PathRef::Lane(_)));
        if !yields_to_vehicle {
            return;
        }
        let node = self.lanes[c].node.unwrap();
        let in_link = self.lanes[self.lanes[c].from_lane.unwrap()].link.unwrap();
        let max_p = self.nodes[node].in_links.iter().map(|&l| self.links[l].priority).max().unwrap_or(0);
        let major = self.links[in_link].priority >= max_p;
        // Lanes per direction on the widest conflicting priority link.
        let mut major_lanes = 1;
        for k in &self.lanes[c].conflicts {
            if let PathRef::Lane(o) = k.other {
                if k.i_yield {
                    let ol = self.lanes[self.lanes[o].from_lane.unwrap()].link.unwrap();
                    major_lanes =
                        major_lanes.max(self.links[ol].lanes.iter().filter(|&&l| self.lanes[l].modes & modes::MOTOR != 0).count());
                }
            }
        }
        let gap = match (self.nodes[node].control, major, self.lanes[c].turn) {
            (NodeControl::Roundabout, false, _) if major_lanes >= 2 => jp.roundabout_entry_multi,
            (NodeControl::Roundabout, false, _) => jp.roundabout_entry,
            (NodeControl::Signal, _, _) => jp.major_far_turn,
            (_, true, _) => jp.major_far_turn,
            (_, false, Turn::Near) if major_lanes >= 2 => jp.minor_near_turn_multi,
            (_, false, Turn::Near) => jp.minor_near_turn,
            (_, false, Turn::Straight) => jp.minor_through,
            (_, false, _) => {
                let mut g = if major_lanes >= 2 { jp.minor_far_turn_multi } else { jp.minor_far_turn };
                // Three-leg junction (a T): no opposing minor approach.
                if self.node_legs(node) == 3 {
                    g.t_c += jp.three_leg_far_tc_add;
                }
                g
            }
        };
        self.lanes[c].gap = Some(gap);
        self.lanes[c].major_lanes = major_lanes;
    }

    /// Number of roads (legs) that meet at a node: neighbour nodes linked to it.
    fn node_legs(&self, n: NodeId) -> usize {
        let node = &self.nodes[n];
        let mut others: Vec<NodeId> =
            node.in_links.iter().map(|&l| self.links[l].from).chain(node.out_links.iter().map(|&l| self.links[l].to)).collect();
        others.sort_unstable();
        others.dedup();
        others.len()
    }

    /// Create a signal group at a node with the given connectors and crossings.
    pub fn add_signal_group(&mut self, node: NodeId, connectors: Vec<LaneId>, crossings: Vec<CrossingId>) -> GroupId {
        let id = self.signal_groups.len();
        for &c in &connectors {
            assert_eq!(self.lanes[c].node, Some(node), "connector not at node");
            self.lanes[c].signal_group = Some(id);
        }
        for &x in &crossings {
            assert_eq!(self.crossings[x].node, node, "crossing not at node");
            self.crossings[x].signal_group = Some(id);
        }
        self.signal_groups.push(SignalGroupDef { id, node, connectors, crossings });
        id
    }

    /// Connectors from `in_link` to `out_link`.
    pub fn connectors_between(&self, in_link: LinkId, out_link: LinkId) -> Vec<LaneId> {
        let node = self.links[in_link].to;
        self.nodes[node]
            .connectors
            .iter()
            .copied()
            .filter(|&c| {
                let l = &self.lanes[c];
                self.lanes[l.from_lane.unwrap()].link == Some(in_link) && self.lanes[l.to_lane.unwrap()].link == Some(out_link)
            })
            .collect()
    }

    /// Links reachable from `link` through any connector that allows mode `m`.
    pub fn successor_links(&self, link: LinkId, m: ModeMask) -> Vec<LinkId> {
        let mut out = Vec::new();
        self.successors_into(link, m, &mut out);
        out
    }

    /// `successor_links` into a list that is used again.
    pub(crate) fn successors_into(&self, link: LinkId, m: ModeMask, out: &mut Vec<LinkId>) {
        out.clear();
        for &lane in &self.links[link].lanes {
            for &c in &self.lanes[lane].next {
                if self.lanes[c].modes & m != 0 {
                    let to = self.lanes[self.lanes[c].to_lane.unwrap()].link.unwrap();
                    if !out.contains(&to) {
                        out.push(to);
                    }
                }
            }
        }
        out.sort_unstable();
    }

    /// World position and heading of a point on a lane with lateral offset
    /// `lat` (positive towards the road centre).
    pub fn lane_pose(&self, lane: LaneId, s: f64, lat: f64) -> (Vec2, f64) {
        let g = &self.lanes[lane].geom;
        let t = g.tangent_at(s);
        let p = g.point_at(s) + t.perp_left() * (-self.kerb_sign() * lat);
        (p, t.angle())
    }

    /// The street lane for `modes` at a point of the map (within `reach` m
    /// of the lane edge) and the position on it. Where streets cross at
    /// different levels, the top one: it is drawn over the others.
    pub fn lane_at(&self, at: Vec2, reach: f64, modes: ModeMask) -> Option<(LaneId, f64)> {
        let mut best: Option<([f64; 3], LaneId, f64)> = None;
        for (i, l) in self.lanes.iter().enumerate() {
            if l.link.is_none() || !l.allows(modes) {
                continue;
            }
            let (s, lat) = l.geom.project(at);
            // The true distance to the closest point (the lateral offset
            // alone misses a point beyond a segment end).
            let out = (l.geom.point_at(s).distance(at) - l.width / 2.0).max(0.0);
            if s <= l.opens || s >= l.length || out > reach {
                continue;
            }
            let key = [out, -(l.z_at(s) / LEVEL_SEPARATION).round(), lat.abs()];
            if best.is_none_or(|b| key < b.0) {
                best = Some((key, i, s));
            }
        }
        best.map(|(_, lane, s)| (lane, s))
    }

    /// Position on lane `b` beside position `s` on the neighbouring lane `a`
    /// (by projection, so lanes of different length along a bend or a kink
    /// stay side by side). Beyond either end the excess carries over.
    pub fn map_pos(&self, a: LaneId, s: f64, b: LaneId) -> f64 {
        let ga = &self.lanes[a].geom;
        let sc = s.clamp(0.0, ga.length());
        self.lanes[b].geom.project(ga.point_at(sc)).0 + (s - sc)
    }

    /// Total lateral distance between the centres of two neighbouring lanes.
    pub fn lane_spacing(&self, a: LaneId, b: LaneId) -> f64 {
        (self.lanes[a].width + self.lanes[b].width) / 2.0
    }
}

/// End of the shared start zone on `a` (arc length): from the start of `a`
/// until `a` is at least `d` away from `b`.
fn diverge_zone(a: &Polyline, b: &Polyline, d: f64) -> f64 {
    let len = a.length();
    let step = 0.25;
    let mut s = 0.0;
    while s < len {
        if b.distance_to(a.point_at(s)) >= d {
            return s;
        }
        s += step;
    }
    len
}

/// Start of the merge zone on `a` (arc length) where `a` comes within
/// distance `d` of `b` until its end.
/// Part [s0, s1] of path `a` where a body of width `wa` on `a` overlaps the
/// strip of width `wb` along path `b`: the distance to `b` is less than
/// wb/2 + (wa/2)|cos(theta)| - NEAR_MARGIN, where theta is the angle between
/// the two paths there. (Without the margin, at a crossing this gives the
/// same half length as the formula in `crossing_zone`.) Lane widths are
/// wider than the bodies (3.25 m lane, 1.8 m car), so the margin keeps two
/// parallel adjacent paths (distance = exactly the half-width sum) apart.
const NEAR_MARGIN: f64 = 0.5;

fn near_zone(a: &Polyline, wa: f64, b: &Polyline, wb: f64) -> Option<(f64, f64)> {
    let len = a.length();
    let n = (len / 0.25).ceil().max(1.0) as usize;
    let mut z = (f64::INFINITY, f64::NEG_INFINITY);
    // No point further than `reach` from the box of `b` can be in the zone
    // (cos <= 1): skip the projection for those (most samples at a node).
    let reach = wb / 2.0 + wa / 2.0 - NEAR_MARGIN;
    let (lo, hi) = b.bounds();
    for i in 0..=n {
        let s = len * i as f64 / n as f64;
        let p = a.point_at(s);
        if p.x < lo.x - reach || p.x > hi.x + reach || p.y < lo.y - reach || p.y > hi.y + reach {
            continue;
        }
        let (sb, _) = b.project(p);
        let d = p.distance(b.point_at(sb));
        let cos = a.tangent_at(s).dot(b.tangent_at(sb)).abs();
        if d < wb / 2.0 + wa / 2.0 * cos - NEAR_MARGIN {
            z = (z.0.min(s), z.1.max(s));
        }
    }
    (z.0 <= z.1).then_some(z)
}

fn merge_zone(a: &Polyline, b: &Polyline, d: f64) -> f64 {
    let len = a.length();
    let step = 0.5;
    let mut s = len;
    while s > 0.0 {
        let s_next = (s - step).max(0.0);
        if b.distance_to(a.point_at(s_next)) >= d {
            break;
        }
        s = s_next;
    }
    s.min(len - 1.0).max(0.0)
}

/// Conflict zone of two crossing paths. Returns ((a_begin, a_end), (b_begin, b_end)).
fn crossing_zone(a: &Polyline, wa: f64, b: &Polyline, wb: f64) -> Option<((f64, f64), (f64, f64))> {
    // Paths whose boxes are further apart than the two half widths can
    // neither cross nor touch.
    let (r, (alo, ahi), (blo, bhi)) = ((wa + wb) / 2.0, a.bounds(), b.bounds());
    if alo.x > bhi.x + r || blo.x > ahi.x + r || alo.y > bhi.y + r || blo.y > ahi.y + r {
        return None;
    }
    let hits = intersect(a, b);
    if hits.is_empty() {
        // The centrelines do not cross, but the bodies can still touch (for
        // example two opposing turns that pass close to each other).
        return Some((near_zone(a, wa, b, wb)?, near_zone(b, wb, a, wa)?));
    }
    let mut za = (f64::INFINITY, f64::NEG_INFINITY);
    let mut zb = (f64::INFINITY, f64::NEG_INFINITY);
    for h in hits {
        let sin = h.angle.sin().abs().max(0.2);
        let cot = (h.angle.cos() / sin).abs();
        let ea = ((wb / 2.0) / sin + (wa / 2.0) * cot).min(10.0);
        let eb = ((wa / 2.0) / sin + (wb / 2.0) * cot).min(10.0);
        za = (za.0.min(h.s_a - ea), za.1.max(h.s_a + ea));
        zb = (zb.0.min(h.s_b - eb), zb.1.max(h.s_b + eb));
    }
    let la = a.length();
    let lb = b.length();
    Some(((za.0.max(0.0), za.1.min(la)), (zb.0.max(0.0), zb.1.min(lb))))
}

/// Sidewalk path between its two end points `pa` and `pb`: it follows the
/// road reference line at the sidewalk's offset, so that on a curved road
/// the sidewalk follows the kerb (not the chord). A straight road gives the
/// straight segment.
fn sidewalk_geom(reference: &Polyline, pa: Vec2, pb: Vec2) -> Polyline {
    let pts = reference.points();
    if pts.len() <= 2 {
        return Polyline::new(vec![pa, pb]);
    }
    let (sa, la) = reference.project(pa);
    let (sb, lb) = reference.project(pb);
    let off = reference.offset((la + lb) / 2.0);
    if off.points().len() != pts.len() {
        return Polyline::new(vec![pa, pb]);
    }
    let (lo, hi) = (sa.min(sb) + 0.5, sa.max(sb) - 0.5);
    let mut mid: Vec<(f64, Vec2)> =
        (1..pts.len() - 1).map(|i| (reference.project(pts[i]).0, off.points()[i])).filter(|&(s, _)| s > lo && s < hi).collect();
    mid.sort_by(|x, y| x.0.partial_cmp(&y.0).unwrap());
    if sa > sb {
        mid.reverse();
    }
    let mut out = vec![pa];
    out.extend(mid.into_iter().map(|(_, p)| p));
    out.push(pb);
    Polyline::new(out)
}
