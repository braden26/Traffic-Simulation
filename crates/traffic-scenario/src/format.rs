//! The scenario file format, version 1 (JSON).
//!
//! A scenario file is plain data that the editor (`editor/`) writes and the
//! loader ([`crate::load`]) turns into a [`traffic_sim::Simulation`]. Units are
//! SI except where a field name says otherwise (`speed_kmh`, `per_hour`).
//! `x` is east and `y` is north, in metres, within 10 000 km (1e7 m) of the
//! origin.
//!
//! Objects refer to each other by string ids (`"n1"`, `"r3"`), not by index,
//! so that the editor can delete an object without renumbering the others.
//! Unknown fields are errors, so that a misspelt field name is not silently
//! ignored.

use serde::{Deserialize, Serialize};

/// The current format version. The loader refuses files with a newer version.
pub const FORMAT_VERSION: u32 = 1;

/// The value of the `format` field.
pub const FORMAT_NAME: &str = "traffic-scenario";

fn default_format() -> String {
    FORMAT_NAME.to_string()
}
fn default_version() -> u32 {
    FORMAT_VERSION
}
fn default_seed() -> u64 {
    1
}
fn default_duration() -> f64 {
    300.0
}
fn default_frame_interval() -> f64 {
    0.5
}
fn is_zero(v: &f64) -> bool {
    *v == 0.0
}
fn default_true() -> bool {
    true
}

/// A whole scenario.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Scenario {
    /// Always `"traffic-scenario"`.
    #[serde(default = "default_format")]
    pub format: String,
    /// Format version (currently 1).
    #[serde(default = "default_version")]
    pub version: u32,
    #[serde(default)]
    pub name: String,
    /// Random seed. Same seed and same file give the same result. Keep it at
    /// most 2^53 - 1: the editor (JavaScript) cannot keep larger seeds exactly.
    #[serde(default = "default_seed")]
    pub seed: u64,
    /// Simulated time to record after the warm-up (s).
    #[serde(default = "default_duration")]
    pub duration: f64,
    /// Time simulated before recording starts (s), so that the network fills.
    #[serde(default)]
    pub warm_up: f64,
    /// Time between recorded frames (s).
    #[serde(default = "default_frame_interval")]
    pub frame_interval: f64,
    #[serde(default)]
    pub nodes: Vec<Node>,
    #[serde(default)]
    pub roads: Vec<Road>,
    /// Turns that motor vehicles must not make.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub turn_bans: Vec<TurnBan>,
    /// Poisson vehicle flows between two road ends.
    #[serde(default)]
    pub flows: Vec<Flow>,
    /// Single vehicle trips with a departure time.
    #[serde(default)]
    pub trips: Vec<Trip>,
    /// Vehicles placed on a lane at time 0.
    #[serde(default)]
    pub vehicles: Vec<PlacedVehicle>,
    /// Poisson pedestrian flows between two points on the sidewalk network.
    #[serde(default)]
    pub pedestrian_flows: Vec<PedFlow>,
    /// Single pedestrian trips with a departure time.
    #[serde(default)]
    pub pedestrian_trips: Vec<PedTrip>,
    /// Bus and tram stops.
    #[serde(default)]
    pub stops: Vec<Stop>,
    /// Bus and tram lines.
    #[serde(default)]
    pub lines: Vec<Line>,
    /// Segregated rail lines (metro, light rail on own track).
    #[serde(default)]
    pub rail_lines: Vec<RailLine>,
}

impl Default for Scenario {
    fn default() -> Self {
        Scenario {
            format: default_format(),
            version: FORMAT_VERSION,
            name: String::new(),
            seed: default_seed(),
            duration: default_duration(),
            warm_up: 0.0,
            frame_interval: default_frame_interval(),
            nodes: vec![],
            roads: vec![],
            flows: vec![],
            trips: vec![],
            vehicles: vec![],
            pedestrian_flows: vec![],
            pedestrian_trips: vec![],
            stops: vec![],
            lines: vec![],
            rail_lines: vec![],
            turn_bans: vec![],
        }
    }
}

/// How a junction is controlled.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Control {
    /// Major / minor priority by road `priority`; minor roads have signs.
    #[default]
    Priority,
    /// Traffic signals (plan made automatically, see [`Signal`]).
    Signal,
    AllWayStop,
    /// No signs: priority to the vehicle from the kerb side.
    Uncontrolled,
    /// Roundabout node: give the circulating roads a higher `priority`.
    Roundabout,
}

/// Pedestrian crossings at a junction (one across every road).
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Crossings {
    #[default]
    None,
    Zebra,
    /// Signalised crossings. Only at signal junctions.
    Signal,
    Uncontrolled,
}

/// Signal timing mode. The phase plan is made by `signals::auto_plan`.
#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq)]
#[serde(tag = "mode", rename_all = "snake_case", deny_unknown_fields)]
pub enum Signal {
    FixedTime,
    Actuated {
        #[serde(default = "default_passage")]
        passage_time: f64,
    },
    MaxPressure {
        #[serde(default = "default_decision")]
        decision_interval: f64,
        #[serde(default)]
        threshold: f64,
    },
}
fn default_passage() -> f64 {
    3.0
}
fn default_decision() -> f64 {
    5.0
}
impl Default for Signal {
    fn default() -> Self {
        Signal::Actuated {
            passage_time: default_passage(),
        }
    }
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Node {
    pub id: String,
    pub x: f64,
    pub y: f64,
    /// Height of the road surface above the ground (m): a bridge is above 0,
    /// a tunnel below 0. A road goes at one grade from node to node.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub z: f64,
    #[serde(default)]
    pub control: Control,
    /// Signal mode. Used only when `control` is `signal`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub signal: Option<Signal>,
    #[serde(default)]
    pub crossings: Crossings,
}

/// Lane presets (the same as `LaneSpec::road()` and so on in the core).
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum LaneType {
    /// General traffic: cars, trucks, buses, bicycles, e-scooters.
    #[default]
    Road,
    /// Motor traffic only.
    Motor,
    /// Cycle lane: bicycles and e-scooters.
    Bike,
    /// Bus lane: buses, bicycles and e-scooters.
    Bus,
    /// Segregated tram track.
    Tram,
    /// Shared lane with embedded tram track: motor traffic and trams.
    RoadTram,
}

#[derive(Clone, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Lane {
    #[serde(rename = "type", default)]
    pub kind: LaneType,
    /// Speed limit (km/h). Default: the preset value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_kmh: Option<f64>,
    /// Lane width (m). Default: the preset value.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width: Option<f64>,
}

/// Sign at the downstream end of a minor approach.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Sign {
    None,
    #[default]
    Yield,
    Stop,
}

/// A road between two nodes. `forward` lanes run from `from` to `to`,
/// `backward` lanes from `to` to `from`. Lane 0 is the kerb lane.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Road {
    pub id: String,
    pub from: String,
    pub to: String,
    /// Bend points between the two nodes, `[x, y]`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub shape: Vec<[f64; 2]>,
    pub forward: Vec<Lane>,
    /// Empty for a one-way road.
    #[serde(default)]
    pub backward: Vec<Lane>,
    /// Priority at junctions (higher wins). Major roads get a higher value.
    #[serde(default)]
    pub priority: i32,
    #[serde(default)]
    pub sign_forward: Sign,
    #[serde(default)]
    pub sign_backward: Sign,
    /// Sidewalk width on each kerb side (m). 0 = no sidewalk.
    #[serde(default)]
    pub sidewalk: f64,
}

/// A sign "no turn": at this node, motor vehicles that come from one road must
/// not go into the other. Bicycles, e-scooters and trams may.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(deny_unknown_fields)]
pub struct TurnBan {
    pub node: String,
    /// Road that the vehicles come from.
    pub from: String,
    /// Road that they must not go into.
    pub to: String,
}

/// Direction along a road.
#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(rename_all = "snake_case")]
pub enum Dir {
    #[default]
    Forward,
    Backward,
}

/// One direction of a road (one core link).
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq, Eq, Hash)]
#[serde(deny_unknown_fields)]
pub struct RoadRef {
    pub road: String,
    #[serde(default)]
    pub dir: Dir,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum VehicleClass {
    #[default]
    Car,
    Truck,
    Bus,
    Tram,
    Bicycle,
    #[serde(alias = "e_scooter")]
    Escooter,
}

impl VehicleClass {
    pub fn to_core(self) -> traffic_sim::vehicle::VehicleClass {
        use traffic_sim::vehicle::VehicleClass as C;
        match self {
            VehicleClass::Car => C::Car,
            VehicleClass::Truck => C::Truck,
            VehicleClass::Bus => C::Bus,
            VehicleClass::Tram => C::Tram,
            VehicleClass::Bicycle => C::Bicycle,
            VehicleClass::Escooter => C::EScooter,
        }
    }
    pub fn name(self) -> &'static str {
        match self {
            VehicleClass::Car => "car",
            VehicleClass::Truck => "truck",
            VehicleClass::Bus => "bus",
            VehicleClass::Tram => "tram",
            VehicleClass::Bicycle => "bicycle",
            VehicleClass::Escooter => "escooter",
        }
    }
}

/// Vehicles enter at the start of `from` and leave at the end of `to`.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Flow {
    #[serde(default)]
    pub class: VehicleClass,
    pub from: RoadRef,
    pub to: RoadRef,
    pub per_hour: f64,
    #[serde(default)]
    pub start: f64,
    /// Default: the end of the run (warm-up + duration).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Trip {
    #[serde(default)]
    pub class: VehicleClass,
    pub from: RoadRef,
    pub to: RoadRef,
    #[serde(default)]
    pub depart: f64,
}

/// A vehicle placed on a lane at time 0.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PlacedVehicle {
    #[serde(default)]
    pub class: VehicleClass,
    pub at: RoadRef,
    /// Lane index (0 = kerb lane).
    #[serde(default)]
    pub lane: usize,
    /// Position of the vehicle front along the road, in the direction of
    /// travel: 0 where this direction starts, 1 where it ends (node to node,
    /// as drawn). A position inside a junction area moves to the lane end.
    pub pos: f64,
    #[serde(default)]
    pub speed_kmh: f64,
    /// Destination. Default: the end of the road it is placed on.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub to: Option<RoadRef>,
}

/// End points snap to the nearest node of the walking network within 40 m:
/// the ends of sidewalk segments (at junction corners and road ends) and
/// crossing ends.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PedFlow {
    pub from: [f64; 2],
    pub to: [f64; 2],
    pub per_hour: f64,
    #[serde(default)]
    pub start: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub end: Option<f64>,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct PedTrip {
    pub from: [f64; 2],
    pub to: [f64; 2],
    #[serde(default)]
    pub depart: f64,
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Stop {
    pub id: String,
    #[serde(default)]
    pub name: String,
    pub at: RoadRef,
    /// Lane index (0 = kerb lane). The lane must allow the line's class.
    #[serde(default)]
    pub lane: usize,
    /// Stop position along the road, in the direction of travel: 0 where
    /// this direction starts, 1 where it ends (node to node, as drawn).
    pub pos: f64,
    /// Bus bay (off the running lane).
    #[serde(default)]
    pub bay: bool,
}

#[derive(Clone, Copy, Debug, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum Fare {
    SmartCard,
    Cash,
    Free,
}

/// A bus or tram line. Vehicles enter at the start of the first route road
/// and leave at the end of the last.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct Line {
    #[serde(default)]
    pub name: String,
    /// `bus` or `tram`.
    pub class: VehicleClass,
    /// Connected road directions, in order.
    pub route: Vec<RoadRef>,
    /// Stop ids in route order.
    #[serde(default)]
    pub stops: Vec<String>,
    /// Time between departures (s).
    pub headway: f64,
    /// Time of the first departure (s).
    #[serde(default)]
    pub first_departure: f64,
    /// Passenger arrivals at each stop of this line (passengers/h).
    #[serde(default)]
    pub demand_per_hour: f64,
    /// Default by class: bus 80, tram 200.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capacity: Option<u32>,
    /// Default by class: bus 30, tram 60.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub seats: Option<u32>,
    /// Door streams for boarding and alighting. Default: bus 1, tram 4.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub door_streams: Option<u32>,
    /// Default: bus smart_card, tram free.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fare: Option<Fare>,
    #[serde(default = "default_true")]
    pub signal_priority: bool,
}

#[derive(Clone, Copy, Debug, Default, Serialize, Deserialize, PartialEq)]
#[serde(tag = "type", rename_all = "snake_case", deny_unknown_fields)]
pub enum Signalling {
    /// Moving block (CBTC).
    #[default]
    MovingBlock,
    FixedBlock {
        block_length: f64,
    },
}

#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct RailStation {
    #[serde(default)]
    pub name: String,
    /// Position along the drawn line, 0 (first point) to 1 (last point).
    pub pos: f64,
    /// Passenger arrivals per hour, in each direction.
    #[serde(default = "default_station_demand")]
    pub demand_per_hour: f64,
}
fn default_station_demand() -> f64 {
    360.0
}

fn default_rail_speed() -> f64 {
    60.0
}
fn default_trains() -> u32 {
    2
}
fn default_train_length() -> f64 {
    75.0
}
fn default_train_capacity() -> u32 {
    600
}
fn default_train_doors() -> u32 {
    12
}

/// A rail line drawn as an open polyline. The loader makes a double track
/// (outbound on one side, return on the other) and joins the ends, so the
/// trains run a loop: out to the last point, back to the first.
#[derive(Clone, Debug, Serialize, Deserialize, PartialEq)]
#[serde(deny_unknown_fields)]
pub struct RailLine {
    #[serde(default)]
    pub name: String,
    pub points: Vec<[f64; 2]>,
    #[serde(default)]
    pub signalling: Signalling,
    #[serde(default = "default_rail_speed")]
    pub speed_kmh: f64,
    #[serde(default)]
    pub stations: Vec<RailStation>,
    #[serde(default = "default_trains")]
    pub trains: u32,
    #[serde(default = "default_train_length")]
    pub train_length: f64,
    #[serde(default = "default_train_capacity")]
    pub train_capacity: u32,
    /// Door streams over the whole train.
    #[serde(default = "default_train_doors")]
    pub door_streams: u32,
}
