//! Read-only view data for the traffic simulation.
//!
//! The simulation core fills these plain data types from its own state. A
//! viewer (the browser debug view in `viewer/`, or a game engine later) reads
//! them. Nothing in this crate depends on the simulation core, and the core
//! does not depend on any viewer, so either side can be replaced.
//!
//! # Conventions
//! - Units: metres, seconds, metres per second, radians.
//! - Axes: `x` points east, `y` points north (right-handed, y up).
//!   Viewers that draw with y down must flip `y`.
//! - `heading` is measured counter-clockwise from the +x axis, in radians.
//! - An agent's `(x, y)` is the centre of its footprint rectangle.
//!
//! # Recording format (JSON Lines)
//! A recording is UTF-8 text, one JSON object per line:
//! - line 1: `{"type":"network", ...NetworkView}`
//! - every later line: `{"type":"frame", ...FrameView}`, in time order.
//!
//! Use [`RecordingWriter`] to write one and [`read_recording`] to read one.

use serde::{Deserialize, Serialize};
use std::io::{self, BufRead, Write};

/// Version of the view schema. Increase it when a change breaks old readers.
pub const SCHEMA_VERSION: u32 = 1;

/// A 2D point in world metres: `[x, y]`.
pub type Point = [f64; 2];

// ---------------------------------------------------------------------------
// Static network
// ---------------------------------------------------------------------------

/// The static layout. Send it once, and again only if the network changes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct NetworkView {
    pub schema_version: u32,
    /// True where traffic keeps left (UK, Japan, India, ...).
    #[serde(default, skip_serializing_if = "is_false")]
    pub left_hand_traffic: bool,
    #[serde(default)]
    pub lanes: Vec<LaneView>,
    #[serde(default)]
    pub junctions: Vec<JunctionView>,
    #[serde(default)]
    pub stops: Vec<StopView>,
    #[serde(default)]
    pub signals: Vec<SignalView>,
    /// Junction conflict points (debug only).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub conflicts: Vec<ConflictView>,
    /// Traffic signs (stop, yield, speed limit, ...).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub signs: Vec<SignView>,
    /// Buildings (footprints). Optional: viewers may draw their own
    /// decoration where this is empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub buildings: Vec<BuildingView>,
    /// Ground areas under the roads and buildings, in drawing order.
    /// Optional: viewers have their own ground where this is empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub grounds: Vec<GroundView>,
    /// Share of the cars that are taxis (0 to 1), for their colour.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub taxi_share: Option<f64>,
    /// Network errors: points where two roads cross in plan with no
    /// junction and less than [`LEVEL_SEPARATION`] between their levels.
    /// Viewers mark them. A correct network has none.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub plan_crossings: Vec<Point>,
}

impl Default for NetworkView {
    fn default() -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            left_hand_traffic: false,
            lanes: Vec::new(),
            junctions: Vec::new(),
            stops: Vec::new(),
            signals: Vec::new(),
            conflicts: Vec::new(),
            signs: Vec::new(),
            buildings: Vec::new(),
            grounds: Vec::new(),
            taxi_share: None,
            plan_crossings: Vec::new(),
        }
    }
}

/// One lane (or path) as a centre-line polyline.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LaneView {
    pub id: u32,
    pub kind: LaneKind,
    /// Full lane width in metres.
    pub width: f64,
    /// Centre line, in the direction of travel (for one-way lanes).
    pub points: Vec<Point>,
    /// For [`LaneKind::Crosswalk`]: how the crossing is controlled.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub crossing: Option<CrossingControl>,
    /// True for a movement lane inside a junction (turn or through path).
    /// Viewers draw these thin, because they overlap each other.
    #[serde(default, skip_serializing_if = "is_false")]
    pub connector: bool,
    /// Speed limit, m/s.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub speed_limit: Option<f64>,
    /// For a connector: the movement it makes through the junction.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub turn: Option<TurnKind>,
    /// Height of the lane surface above the surrounding ground at each
    /// point of `points`, metres (negative = below ground). Same length as
    /// `points`. Absent means at ground level, except for
    /// [`LaneKind::Rail`], where absent means underground (old recordings).
    /// Viewers draw bridges, embankments, cuttings and tunnels from it.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub elevation: Option<Vec<f64>>,
    /// What the lane is built on, where it is not plain ground. Viewers
    /// draw the sunken parts of a `Tunnel` lane as covered (also when they
    /// are less than 4 m deep). `Bridge` is for information: a bridge link
    /// often includes its ramps, so viewers draw it by its height.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub structure: Option<StructureKind>,
    /// Parts of the lane where vehicles stand parked: `[from, to]` in metres
    /// along `points`. They are scenery: no agent stands for them, and
    /// viewers choose the vehicles.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parking: Vec<[f64; 2]>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StructureKind {
    Bridge,
    Tunnel,
    /// A kind this version does not know (drawn from the elevation only).
    #[serde(other)]
    Other,
}

/// Elevation of a [`LaneKind::Rail`] lane that has no (valid) `elevation`:
/// old recordings had subway lines only. Viewers use the same value.
pub const LEGACY_RAIL_ELEVATION: f64 = -12.0;

impl LaneView {
    /// Elevation at distance `s` along the centre line (linear between
    /// points; clamped at the ends). When `elevation` is absent or its
    /// length is not the length of `points`: [`LEGACY_RAIL_ELEVATION`] for a
    /// rail lane, else 0.
    pub fn elevation_at(&self, s: f64) -> f64 {
        let Some(z) = self
            .elevation
            .as_ref()
            .filter(|z| z.len() == self.points.len() && !z.is_empty())
        else {
            return if self.kind == LaneKind::Rail {
                LEGACY_RAIL_ELEVATION
            } else {
                0.0
            };
        };
        let mut acc = 0.0;
        for i in 1..self.points.len() {
            let (a, b) = (self.points[i - 1], self.points[i]);
            let seg = (b[0] - a[0]).hypot(b[1] - a[1]);
            if s <= acc + seg {
                let t = if seg > 0.0 {
                    ((s - acc) / seg).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                return z[i - 1] + (z[i] - z[i - 1]) * t;
            }
            acc += seg;
        }
        z[z.len() - 1]
    }
}

/// An area of ground.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GroundView {
    pub kind: GroundKind,
    /// Outline, metres. Not closed.
    pub polygon: Vec<Point>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum GroundKind {
    /// Paved ground of a city block.
    Paved,
    Park,
    Water,
    #[serde(other)]
    Other,
}

/// A building footprint.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BuildingView {
    pub id: u32,
    pub kind: BuildingKind,
    /// Outline, counter-clockwise, metres. Not closed (the last point is
    /// not a copy of the first).
    pub footprint: Vec<Point>,
    /// Height to the roof (eaves for a pitched roof), metres.
    pub height: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub roof: Option<RoofKind>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum BuildingKind {
    House,
    Shop,
    Apartment,
    Office,
    Industrial,
    /// School, hospital, town hall, ...
    Civic,
    Station,
    Parking,
    /// A building kind that this version of the schema does not know.
    #[serde(other)]
    Other,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RoofKind {
    Flat,
    /// Two slopes, ridge along the longer side.
    Gable,
    /// Four slopes.
    Hip,
    #[serde(other)]
    Other,
}

/// Movement of a junction connector, as seen by the driver.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum TurnKind {
    Straight,
    Left,
    Right,
    UTurn,
}

/// A traffic sign on a post.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SignView {
    pub id: u32,
    pub kind: SignKind,
    /// Post position, metres.
    pub position: Point,
    /// Travel direction of the traffic that the sign is for, radians from
    /// +x. The sign face looks the other way, towards that traffic.
    pub heading: f64,
    /// Lane the sign is for, if it is for one approach lane.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lane: Option<u32>,
    /// For [`SignKind::SpeedLimit`]: the limit in m/s. Viewers convert to
    /// km/h or mph for display.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub value: Option<f64>,
    /// Height of the road surface at the post, metres (as
    /// [`LaneView::elevation`]); absent = 0. Viewers draw signs on a bridge
    /// with the deck and hide signs in a tunnel.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SignKind {
    Stop,
    /// Stop sign with an "ALL WAY" plaque (all approaches stop).
    AllWayStop,
    Yield,
    SpeedLimit,
    NoEntry,
    PedestrianCrossing,
    /// Crossbuck at a level (grade) crossing with a railway.
    RailwayCrossing,
    /// A sign kind that this version of the schema does not know.
    #[serde(other)]
    Other,
}

fn is_false(v: &bool) -> bool {
    !*v
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CrossingControl {
    /// Zebra: pedestrians have priority.
    Zebra,
    /// Controlled by a pedestrian signal.
    Signalised,
    /// No priority for pedestrians (gap acceptance).
    Uncontrolled,
}

/// A point where two movements through a junction conflict (debug only).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ConflictView {
    pub id: u32,
    pub position: Point,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LaneKind {
    /// General traffic lane.
    Road,
    /// Bus-only lane.
    Bus,
    /// Cycle lane or cycle track.
    Bike,
    /// Footway or sidewalk.
    Sidewalk,
    /// Pedestrian crossing over a road.
    Crosswalk,
    /// Street-running or segregated tram / light-rail track.
    Tram,
    /// Heavy rail, metro or subway track.
    Rail,
    /// Shared space (pedestrians, cycles and slow vehicles mix).
    Shared,
}

/// The area of a junction, as a closed polygon (do not repeat the first point).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct JunctionView {
    pub id: u32,
    pub polygon: Vec<Point>,
}

/// A transit stop or station platform.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StopView {
    pub id: u32,
    pub kind: StopKind,
    pub position: Point,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// Height of the stop, metres (as [`LaneView::elevation`]); absent = 0
    /// (subway stops: underground).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum StopKind {
    Bus,
    Tram,
    Rail,
    Subway,
}

/// A signal head (or stop line with a signal). Its state is in each frame.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SignalView {
    pub id: u32,
    /// Where to draw the head (usually the middle of the stop line).
    pub position: Point,
    /// Direction that the controlled traffic faces, radians from +x.
    pub heading: f64,
    /// Which traffic this head controls.
    pub controls: SignalTarget,
    /// Height of the road surface at the head, metres; absent = 0.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SignalTarget {
    Vehicle,
    Bike,
    Pedestrian,
    Tram,
}

// ---------------------------------------------------------------------------
// Dynamic frames
// ---------------------------------------------------------------------------

/// All moving state at one simulation time.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct FrameView {
    /// Simulation time in seconds.
    pub t: f64,
    #[serde(default)]
    pub agents: Vec<AgentView>,
    /// States of the signals in [`NetworkView::signals`], by id. A signal
    /// that is not listed keeps its last state.
    #[serde(default)]
    pub signals: Vec<SignalStateView>,
}

/// One moving agent. `id` must stay the same for the agent's whole life,
/// so that viewers can interpolate between frames.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AgentView {
    pub id: u64,
    pub kind: AgentKind,
    pub x: f64,
    pub y: f64,
    /// Radians, counter-clockwise from +x.
    pub heading: f64,
    /// Footprint length along `heading`, metres.
    pub length: f64,
    /// Footprint width, metres.
    pub width: f64,
    /// Speed, m/s (not negative).
    pub speed: f64,
    /// Bit set of `flags::*` values.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub flags: u32,
    /// Lane the agent is on, if any ([`LaneView::id`]).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lane: Option<u32>,
    /// Distance along that lane's centre line, metres.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub s: Option<f64>,
    /// Lateral offset from the centre line, metres, positive to the left.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub offset: Option<f64>,
    /// Transit only: passengers on board.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub load: Option<u32>,
    /// Transit only: total capacity (seated plus standing).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capacity: Option<u32>,
    /// Acceleration, m/s^2 (negative when braking).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub accel: Option<f64>,
    /// Height above the ground, metres (on a bridge: positive; in a
    /// tunnel: negative). Absent means 0.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub z: Option<f64>,
}

fn is_zero(v: &u32) -> bool {
    *v == 0
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AgentKind {
    Car,
    Truck,
    Bus,
    Bike,
    /// E-scooter or other small electric micromobility.
    EScooter,
    Pedestrian,
    Tram,
    /// Light rail, metro, subway or heavy-rail train (one consist).
    Train,
}

/// Bit flags for [`AgentView::flags`].
pub mod flags {
    /// Agent decelerates harder than comfortable braking.
    pub const BRAKING: u32 = 1 << 0;
    /// Agent waits (queue, red signal, gap acceptance).
    pub const WAITING: u32 = 1 << 1;
    /// Agent changes lane now.
    pub const LANE_CHANGE: u32 = 1 << 2;
    /// Transit vehicle has doors open (dwell at a stop).
    pub const DOORS_OPEN: u32 = 1 << 3;
    /// Agent is inside a junction conflict area.
    pub const IN_JUNCTION: u32 = 1 << 4;
    /// Agent is underground (subway); viewers may draw it faded.
    pub const UNDERGROUND: u32 = 1 << 5;
    /// Transit vehicle dwells at a stop (doors may still be closed).
    pub const DWELLING: u32 = 1 << 6;
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SignalStateView {
    pub id: u32,
    pub state: SignalState,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SignalState {
    Red,
    /// Amber / yellow change interval.
    Amber,
    Green,
    /// Red and amber together (used in some countries before green).
    RedAmber,
    /// Pedestrian "walk".
    Walk,
    /// Pedestrian clearance ("flashing don't walk").
    Flashing,
    /// Pedestrian "don't walk".
    DontWalk,
    Off,
}

// ---------------------------------------------------------------------------
// Interface for the core
// ---------------------------------------------------------------------------

/// Implement this on the simulation state to make it viewable.
/// Both methods only read the simulation.
pub trait ViewSource {
    /// The static network layout.
    fn network_view(&self) -> NetworkView;
    /// Fill `out` with the current frame. `out` is cleared first by the
    /// caller-facing helper [`ViewSource::frame_view`]; implementors may
    /// reuse its allocations.
    fn fill_frame_view(&self, out: &mut FrameView);

    /// The current frame as a new value.
    fn frame_view(&self) -> FrameView {
        let mut f = FrameView::default();
        self.fill_frame_view(&mut f);
        f
    }
}

// ---------------------------------------------------------------------------
// Recording
// ---------------------------------------------------------------------------

/// One line of a recording.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
pub enum Record {
    Network(NetworkView),
    Frame(FrameView),
}

/// Writes a JSON Lines recording. The network line is written at creation.
///
/// By default, frames are rounded with [`round_frame`] before they are
/// written (1 mm, 0.0001 rad), which makes recordings about 3 times smaller.
/// Call [`RecordingWriter::exact`] to write full `f64` precision.
///
/// The writer refuses (with [`io::ErrorKind::InvalidInput`]) values that a
/// JSON reader cannot get back: non-finite numbers (JSON has no NaN or
/// infinity) and agent ids above [`MAX_SAFE_ID`].
pub struct RecordingWriter<W: Write> {
    out: W,
    last_t: f64,
    round: bool,
    scratch: FrameView,
}

/// Largest id that a JavaScript viewer reads exactly (2^53 - 1).
pub const MAX_SAFE_ID: u64 = (1 << 53) - 1;

fn invalid(msg: String) -> io::Error {
    io::Error::new(io::ErrorKind::InvalidInput, msg)
}

fn check_network(n: &NetworkView) -> io::Result<()> {
    // Every number in the network: JSON has no NaN or infinity (serde_json
    // writes null, which cannot be read back).
    fn pt(p: &Point) -> bool {
        p[0].is_finite() && p[1].is_finite()
    }
    fn opt(v: Option<f64>) -> bool {
        v.is_none_or(f64::is_finite)
    }
    let bad = |what: &str, id: u32| Err(invalid(format!("{what} {id} has a non-finite number")));
    for l in &n.lanes {
        if !(l.points.iter().all(pt)
            && l.elevation.iter().flatten().all(|z| z.is_finite())
            && l.width.is_finite()
            && opt(l.speed_limit))
        {
            return bad("lane", l.id);
        }
    }
    for j in &n.junctions {
        if !j.polygon.iter().all(pt) {
            return bad("junction", j.id);
        }
    }
    for s in &n.stops {
        if !(pt(&s.position) && opt(s.z)) {
            return bad("stop", s.id);
        }
    }
    for s in &n.signals {
        if !(pt(&s.position) && s.heading.is_finite() && opt(s.z)) {
            return bad("signal", s.id);
        }
    }
    for c in &n.conflicts {
        if !pt(&c.position) {
            return bad("conflict", c.id);
        }
    }
    for s in &n.signs {
        if !(pt(&s.position) && s.heading.is_finite() && opt(s.value) && opt(s.z)) {
            return bad("sign", s.id);
        }
    }
    for b in &n.buildings {
        if !(b.height.is_finite() && b.footprint.iter().all(pt)) {
            return bad("building", b.id);
        }
    }
    if !n.plan_crossings.iter().all(pt) {
        return Err(invalid("a plan crossing has a non-finite number".into()));
    }
    Ok(())
}

fn check_agent(a: &AgentView) -> io::Result<()> {
    if a.id > MAX_SAFE_ID {
        return Err(invalid(format!("agent id {} is above {MAX_SAFE_ID}", a.id)));
    }
    let opt = |v: Option<f64>| v.is_none_or(f64::is_finite);
    let finite = [a.x, a.y, a.heading, a.length, a.width, a.speed]
        .iter()
        .all(|v| v.is_finite())
        && opt(a.s)
        && opt(a.offset)
        && opt(a.accel)
        && opt(a.z);
    if !finite {
        return Err(invalid(format!("agent {} has a non-finite number", a.id)));
    }
    Ok(())
}

impl<W: Write> RecordingWriter<W> {
    pub fn new(mut out: W, network: &NetworkView) -> io::Result<Self> {
        check_network(network)?;
        write_record(&mut out, &Record::Network(network.clone()))?;
        Ok(Self {
            out,
            last_t: f64::NEG_INFINITY,
            round: true,
            scratch: FrameView::default(),
        })
    }

    /// Write frames with full precision (no rounding).
    pub fn exact(mut self) -> Self {
        self.round = false;
        self
    }

    /// Write one frame. Frames must be in non-decreasing time order.
    pub fn write_frame(&mut self, frame: &FrameView) -> io::Result<()> {
        if !frame.t.is_finite() {
            return Err(invalid(format!("frame time {} is not finite", frame.t)));
        }
        if frame.t < self.last_t {
            return Err(invalid(format!(
                "frame time {} is before previous {}",
                frame.t, self.last_t
            )));
        }
        for a in &frame.agents {
            check_agent(a)?;
        }
        self.last_t = frame.t;
        let mut f = std::mem::take(&mut self.scratch);
        f.clone_from(frame);
        if self.round {
            round_frame(&mut f);
        }
        let rec = Record::Frame(f);
        let res = write_record(&mut self.out, &rec);
        if let Record::Frame(f) = rec {
            self.scratch = f;
        }
        res
    }

    pub fn finish(mut self) -> io::Result<W> {
        self.out.flush()?;
        Ok(self.out)
    }
}

/// Round a frame for storage: positions, `s` and `offset` to 1 mm, heading
/// to 0.0001 rad, speed and acceleration to 0.001. Time is not changed.
pub fn round_frame(f: &mut FrameView) {
    fn r(x: f64, q: f64) -> f64 {
        (x / q).round() * q
    }
    for a in &mut f.agents {
        a.x = r(a.x, 1e-3);
        a.y = r(a.y, 1e-3);
        a.heading = r(a.heading, 1e-4);
        a.speed = r(a.speed, 1e-3);
        a.length = r(a.length, 1e-3);
        a.width = r(a.width, 1e-3);
        a.s = a.s.map(|v| r(v, 1e-3));
        a.offset = a.offset.map(|v| r(v, 1e-3));
        a.accel = a.accel.map(|v| r(v, 1e-3));
        a.z = a.z.map(|v| r(v, 1e-3));
    }
}

fn write_record<W: Write>(out: &mut W, rec: &Record) -> io::Result<()> {
    serde_json::to_writer(&mut *out, rec)?;
    out.write_all(b"\n")
}

/// A recording read back into memory.
#[derive(Debug, Clone, PartialEq)]
pub struct Recording {
    pub network: NetworkView,
    pub frames: Vec<FrameView>,
}

/// Read a JSON Lines recording. Blank lines are ignored.
pub fn read_recording<R: BufRead>(input: R) -> io::Result<Recording> {
    let mut network = None;
    let mut frames = Vec::new();
    for (i, line) in input.lines().enumerate() {
        let line = line?;
        if line.trim().is_empty() {
            continue;
        }
        let rec: Record = serde_json::from_str(&line).map_err(|e| {
            io::Error::new(io::ErrorKind::InvalidData, format!("line {}: {e}", i + 1))
        })?;
        match rec {
            Record::Network(n) => {
                if n.schema_version > SCHEMA_VERSION {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        format!(
                            "schema version {} is newer than supported {}",
                            n.schema_version, SCHEMA_VERSION
                        ),
                    ));
                }
                network = Some(n);
            }
            Record::Frame(f) => frames.push(f),
        }
    }
    let network = network.ok_or_else(|| {
        io::Error::new(io::ErrorKind::InvalidData, "recording has no network line")
    })?;
    Ok(Recording { network, frames })
}

// ---------------------------------------------------------------------------
// Debug checks
// ---------------------------------------------------------------------------

/// The four corners of an agent's footprint rectangle.
pub fn footprint(a: &AgentView) -> [Point; 4] {
    let (s, c) = a.heading.sin_cos();
    let hl = a.length * 0.5;
    let hw = a.width * 0.5;
    let fx = [c * hl, s * hl];
    let sx = [-s * hw, c * hw];
    [
        [a.x + fx[0] + sx[0], a.y + fx[1] + sx[1]],
        [a.x + fx[0] - sx[0], a.y + fx[1] - sx[1]],
        [a.x - fx[0] - sx[0], a.y - fx[1] - sx[1]],
        [a.x - fx[0] + sx[0], a.y - fx[1] + sx[1]],
    ]
}

/// True if the footprints of `a` and `b` overlap (separating axis test).
/// Rectangles that only touch at an edge do not overlap.
pub fn footprints_overlap(a: &AgentView, b: &AgentView) -> bool {
    let pa = footprint(a);
    let pb = footprint(b);
    for poly in [&pa, &pb] {
        for i in 0..2 {
            let e = [poly[i + 1][0] - poly[i][0], poly[i + 1][1] - poly[i][1]];
            let axis = [-e[1], e[0]];
            let proj = |p: &Point| p[0] * axis[0] + p[1] * axis[1];
            let (mut amin, mut amax) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in &pa {
                let v = proj(p);
                amin = amin.min(v);
                amax = amax.max(v);
            }
            let (mut bmin, mut bmax) = (f64::INFINITY, f64::NEG_INFINITY);
            for p in &pb {
                let v = proj(p);
                bmin = bmin.min(v);
                bmax = bmax.max(v);
            }
            if amax <= bmin || bmax <= amin {
                return false;
            }
        }
    }
    true
}

/// True if an overlap between these two kinds is a fault to report.
/// Pedestrians may crowd each other, and units of a train or tram are drawn
/// as one agent, so only overlaps that involve a vehicle are faults.
pub fn overlap_is_fault(a: AgentKind, b: AgentKind) -> bool {
    !(a == AgentKind::Pedestrian && b == AgentKind::Pedestrian)
}

/// Height difference (metres) at or above which two agents are on
/// different levels (a bridge and the road below it) and cannot collide.
pub const LEVEL_SEPARATION: f64 = 2.5;

/// Pairs of agent ids whose footprints overlap, where [`overlap_is_fault`]
/// is true and both agents are on the same level: both or neither have
/// [`flags::UNDERGROUND`], and their `z` values differ by less than
/// [`LEVEL_SEPARATION`]. Each pair is reported once, smaller id first. Uses a uniform
/// grid, so the cost is close to linear in the number of agents.
pub fn find_overlaps(frame: &FrameView) -> Vec<(u64, u64)> {
    use std::collections::HashMap;
    const CELL: f64 = 8.0;
    let mut grid: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
    for (i, a) in frame.agents.iter().enumerate() {
        let r = 0.5 * a.length.hypot(a.width);
        let x0 = ((a.x - r) / CELL).floor() as i64;
        let x1 = ((a.x + r) / CELL).floor() as i64;
        let y0 = ((a.y - r) / CELL).floor() as i64;
        let y1 = ((a.y + r) / CELL).floor() as i64;
        for cx in x0..=x1 {
            for cy in y0..=y1 {
                grid.entry((cx, cy)).or_default().push(i);
            }
        }
    }
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::new();
    for cell in grid.values() {
        for (k, &i) in cell.iter().enumerate() {
            for &j in &cell[k + 1..] {
                let (a, b) = (&frame.agents[i], &frame.agents[j]);
                if !overlap_is_fault(a.kind, b.kind)
                    || (a.flags ^ b.flags) & flags::UNDERGROUND != 0
                    || (a.z.unwrap_or(0.0) - b.z.unwrap_or(0.0)).abs() >= LEVEL_SEPARATION
                {
                    continue;
                }
                let key = if a.id < b.id {
                    (a.id, b.id)
                } else {
                    (b.id, a.id)
                };
                if seen.contains(&key) {
                    continue;
                }
                if footprints_overlap(a, b) {
                    seen.insert(key);
                    out.push(key);
                }
            }
        }
    }
    out.sort_unstable();
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car(id: u64, x: f64, y: f64, heading: f64) -> AgentView {
        AgentView {
            id,
            kind: AgentKind::Car,
            x,
            y,
            heading,
            length: 4.5,
            width: 1.8,
            speed: 10.0,
            flags: 0,
            lane: None,
            s: None,
            offset: None,
            load: None,
            capacity: None,
            accel: None,
            z: None,
        }
    }

    #[test]
    fn footprint_corners_are_correct() {
        let c = footprint(&car(1, 0.0, 0.0, 0.0));
        assert_eq!(c[0], [2.25, 0.9]);
        assert_eq!(c[2], [-2.25, -0.9]);
        let r = footprint(&car(1, 0.0, 0.0, std::f64::consts::FRAC_PI_2));
        assert!((r[0][0] - -0.9).abs() < 1e-12 && (r[0][1] - 2.25).abs() < 1e-12);
    }

    #[test]
    fn overlap_detection() {
        // Bumper to bumper with 0.1 m gap: no overlap.
        assert!(!footprints_overlap(
            &car(1, 0.0, 0.0, 0.0),
            &car(2, 4.6, 0.0, 0.0)
        ));
        // Exactly touching: no overlap.
        assert!(!footprints_overlap(
            &car(1, 0.0, 0.0, 0.0),
            &car(2, 4.5, 0.0, 0.0)
        ));
        // 0.1 m into each other: overlap.
        assert!(footprints_overlap(
            &car(1, 0.0, 0.0, 0.0),
            &car(2, 4.4, 0.0, 0.0)
        ));
        // Adjacent lanes 3.5 m apart: no overlap.
        assert!(!footprints_overlap(
            &car(1, 0.0, 0.0, 0.0),
            &car(2, 1.0, 3.5, 0.0)
        ));
        // Crossing at right angles in a junction: overlap.
        assert!(footprints_overlap(
            &car(1, 0.0, 0.0, 0.0),
            &car(2, 0.0, 0.0, std::f64::consts::FRAC_PI_2)
        ));
        // Rotated case where bounding boxes overlap but rectangles do not.
        assert!(!footprints_overlap(
            &car(1, 0.0, 0.0, std::f64::consts::FRAC_PI_4),
            &car(2, 2.6, -2.6, std::f64::consts::FRAC_PI_4)
        ));
    }

    #[test]
    fn find_overlaps_skips_pedestrian_pairs_and_dedups() {
        let mut p1 = car(10, 100.0, 100.0, 0.0);
        p1.kind = AgentKind::Pedestrian;
        p1.length = 0.5;
        p1.width = 0.5;
        let mut p2 = p1.clone();
        p2.id = 11;
        p2.x += 0.1;
        let frame = FrameView {
            t: 0.0,
            agents: vec![
                car(3, 0.0, 0.0, 0.0),
                car(1, 7.9, 0.0, 0.0), // spans a grid cell edge, overlaps id 2
                car(2, 4.0, 0.0, 0.0),
                p1,
                p2,
            ],
            signals: vec![],
        };
        assert_eq!(find_overlaps(&frame), vec![(1, 2), (2, 3)]);
    }

    #[test]
    fn recording_round_trip() {
        let net = NetworkView {
            lanes: vec![LaneView {
                id: 1,
                kind: LaneKind::Road,
                width: 3.5,
                points: vec![[0.0, 0.0], [100.0, 0.0]],
                crossing: None,
                connector: false,
                speed_limit: Some(13.9),
                turn: None,
                elevation: None,
                structure: None,
                parking: Vec::new(),
            }],
            signals: vec![SignalView {
                id: 7,
                position: [90.0, 0.0],
                heading: 0.0,
                controls: SignalTarget::Vehicle,
                z: None,
            }],
            ..Default::default()
        };
        let mut w = RecordingWriter::new(Vec::new(), &net).unwrap().exact();
        let f0 = FrameView {
            t: 0.0,
            agents: vec![car(1, 5.0, 0.0, 0.0)],
            signals: vec![SignalStateView {
                id: 7,
                state: SignalState::Red,
            }],
        };
        let mut f1 = f0.clone();
        f1.t = 0.25;
        w.write_frame(&f0).unwrap();
        w.write_frame(&f1).unwrap();
        assert!(w.write_frame(&f0).is_err(), "time order is enforced");
        let bytes = w.finish().unwrap();
        let text = String::from_utf8(bytes.clone()).unwrap();
        assert!(text
            .lines()
            .next()
            .unwrap()
            .starts_with(r#"{"type":"network""#));
        let rec = read_recording(&bytes[..]).unwrap();
        assert_eq!(rec.network, net);
        assert_eq!(rec.frames, vec![f0, f1]);
    }

    #[test]
    fn rounding_keeps_values_within_tolerance() {
        let mut a = car(1, 1234.5678912, -0.0004, 1.23456789);
        a.accel = Some(-1.234_56);
        let mut f = FrameView {
            t: 0.25,
            agents: vec![a.clone()],
            signals: vec![],
        };
        round_frame(&mut f);
        let b = &f.agents[0];
        assert!((b.x - a.x).abs() <= 0.0005 + 1e-9);
        assert!((b.y - a.y).abs() <= 0.0005 + 1e-9);
        assert!((b.heading - a.heading).abs() <= 0.00005 + 1e-9);
        assert!((b.accel.unwrap() - -1.235).abs() < 1e-9);
        assert_eq!(f.t, 0.25);
    }

    #[test]
    fn signs_round_trip_and_unknown_kind_reads_as_other() {
        let net = NetworkView {
            signs: vec![SignView {
                id: 3,
                kind: SignKind::SpeedLimit,
                position: [1.0, 2.0],
                heading: 0.5,
                lane: Some(4),
                value: Some(13.4112),
                z: None,
            }],
            ..Default::default()
        };
        let w = RecordingWriter::new(Vec::new(), &net).unwrap();
        let bytes = w.finish().unwrap();
        let text = String::from_utf8(bytes.clone()).unwrap();
        assert!(text.contains(r#""kind":"speed_limit""#), "{text}");
        let mut f = bytes.clone();
        f.extend_from_slice(b"{\"type\":\"frame\",\"t\":0.0}\n");
        assert_eq!(read_recording(&f[..]).unwrap().network, net);
        let newer = text.replace("speed_limit", "school_zone");
        let rec = read_recording(newer.as_bytes()).unwrap();
        assert_eq!(rec.network.signs[0].kind, SignKind::Other);
    }

    #[test]
    fn rejects_newer_schema() {
        let line = format!(
            "{{\"type\":\"network\",\"schema_version\":{}}}\n",
            SCHEMA_VERSION + 1
        );
        assert!(read_recording(line.as_bytes()).is_err());
    }

    #[test]
    fn agents_on_different_levels_do_not_overlap() {
        let mut below = car(1, 0.0, 0.0, 0.0);
        let mut above = car(2, 0.5, 0.0, 0.0);
        let frame = |a: &AgentView, b: &AgentView| FrameView {
            t: 0.0,
            agents: vec![a.clone(), b.clone()],
            signals: vec![],
        };
        assert_eq!(find_overlaps(&frame(&below, &above)), vec![(1, 2)]);
        above.z = Some(6.0);
        assert!(
            find_overlaps(&frame(&below, &above)).is_empty(),
            "bridge over road"
        );
        below.z = Some(4.0);
        assert_eq!(
            find_overlaps(&frame(&below, &above)),
            vec![(1, 2)],
            "2 m apart is the same level"
        );
    }

    #[test]
    fn elevation_at_interpolates_and_clamps() {
        let mut l = LaneView {
            id: 0,
            kind: LaneKind::Road,
            width: 3.0,
            points: vec![[0.0, 0.0], [100.0, 0.0], [100.0, 50.0]],
            crossing: None,
            connector: false,
            speed_limit: None,
            turn: None,
            elevation: None,
            structure: None,
            parking: Vec::new(),
        };
        assert_eq!(l.elevation_at(30.0), 0.0);
        l.elevation = Some(vec![0.0, 6.0, 6.0]);
        assert!((l.elevation_at(50.0) - 3.0).abs() < 1e-9);
        assert!((l.elevation_at(120.0) - 6.0).abs() < 1e-9);
        assert!((l.elevation_at(-5.0) - 0.0).abs() < 1e-9);
        assert!((l.elevation_at(999.0) - 6.0).abs() < 1e-9);
        // A wrong length is ignored, not a panic.
        l.elevation = Some(vec![1.0]);
        assert_eq!(l.elevation_at(10.0), 0.0);
        // Rail without elevation is underground, as in the viewer.
        l.kind = LaneKind::Rail;
        assert_eq!(l.elevation_at(10.0), LEGACY_RAIL_ELEVATION);
        l.elevation = None;
        assert_eq!(l.elevation_at(10.0), LEGACY_RAIL_ELEVATION);
        l.elevation = Some(vec![5.0, 5.0, 5.0]);
        assert_eq!(l.elevation_at(10.0), 5.0);
    }

    #[test]
    fn writer_refuses_values_json_cannot_hold() {
        let agent = |id: u64| AgentView {
            id,
            kind: AgentKind::Car,
            x: 0.0,
            y: 0.0,
            heading: 0.0,
            length: 4.5,
            width: 1.8,
            speed: 0.0,
            flags: 0,
            lane: None,
            s: None,
            offset: None,
            load: None,
            capacity: None,
            accel: None,
            z: None,
        };
        let frame = |t: f64, a: AgentView| FrameView {
            t,
            agents: vec![a],
            ..FrameView::default()
        };
        let mut w = RecordingWriter::new(Vec::new(), &NetworkView::default()).unwrap();
        for bad in [f64::INFINITY, f64::NAN] {
            let e = w.write_frame(&frame(bad, agent(1))).unwrap_err();
            assert_eq!(e.kind(), io::ErrorKind::InvalidInput);
        }
        let mut a = agent(1);
        a.z = Some(f64::NAN);
        assert_eq!(
            w.write_frame(&frame(0.0, a)).unwrap_err().kind(),
            io::ErrorKind::InvalidInput
        );
        let mut a = agent(1);
        a.speed = f64::NEG_INFINITY;
        assert!(w.write_frame(&frame(0.0, a)).is_err());
        assert!(w.write_frame(&frame(0.0, agent(MAX_SAFE_ID + 1))).is_err());
        w.write_frame(&frame(0.0, agent(MAX_SAFE_ID))).unwrap();
        // A refused frame does not move the clock.
        w.write_frame(&frame(0.0, agent(2))).unwrap();

        let mut net = NetworkView::default();
        net.lanes.push(LaneView {
            id: 0,
            kind: LaneKind::Road,
            width: 3.0,
            points: vec![[0.0, 0.0], [10.0, 0.0]],
            crossing: None,
            connector: false,
            speed_limit: None,
            turn: None,
            elevation: Some(vec![0.0, f64::INFINITY]),
            structure: None,
            parking: Vec::new(),
        });
        assert!(RecordingWriter::new(Vec::new(), &net).is_err());
        // Every other network number is checked too.
        let cases: [fn(&mut NetworkView); 7] = [
            |n| {
                n.junctions.push(JunctionView {
                    id: 1,
                    polygon: vec![[0.0, f64::NAN]],
                })
            },
            |n| {
                n.stops.push(StopView {
                    id: 1,
                    kind: StopKind::Bus,
                    position: [f64::NAN, 0.0],
                    name: None,
                    z: None,
                })
            },
            |n| {
                n.stops.push(StopView {
                    id: 1,
                    kind: StopKind::Bus,
                    position: [0.0, 0.0],
                    name: None,
                    z: Some(f64::NAN),
                })
            },
            |n| {
                n.signals.push(SignalView {
                    id: 1,
                    position: [0.0, 0.0],
                    heading: f64::NAN,
                    controls: SignalTarget::Vehicle,
                    z: None,
                })
            },
            |n| {
                n.conflicts.push(ConflictView {
                    id: 1,
                    position: [f64::INFINITY, 0.0],
                })
            },
            |n| {
                n.signs.push(SignView {
                    id: 1,
                    kind: SignKind::SpeedLimit,
                    position: [0.0, 0.0],
                    heading: 0.0,
                    lane: None,
                    value: Some(f64::NAN),
                    z: None,
                })
            },
            |n| n.plan_crossings.push([f64::NAN, 0.0]),
        ];
        for (i, add) in cases.iter().enumerate() {
            let mut n = NetworkView::default();
            add(&mut n);
            assert!(RecordingWriter::new(Vec::new(), &n).is_err(), "case {i}");
        }
    }

    #[test]
    fn buildings_and_new_fields_round_trip() {
        let net = NetworkView {
            buildings: vec![BuildingView {
                id: 3,
                kind: BuildingKind::Apartment,
                footprint: vec![[0.0, 0.0], [20.0, 0.0], [20.0, 12.0], [0.0, 12.0]],
                height: 18.0,
                roof: Some(RoofKind::Flat),
                name: None,
            }],
            signs: vec![SignView {
                id: 0,
                kind: SignKind::RailwayCrossing,
                position: [1.0, 2.0],
                heading: 0.0,
                lane: None,
                value: None,
                z: None,
            }],
            ..Default::default()
        };
        let text = serde_json::to_string(&net).unwrap();
        assert!(
            text.contains("\"apartment\"") && text.contains("\"railway_crossing\""),
            "{text}"
        );
        let back: NetworkView = serde_json::from_str(&text).unwrap();
        assert_eq!(back, net);
        // Unknown kinds from a newer writer still read.
        let b: BuildingView =
            serde_json::from_str(r#"{"id":1,"kind":"stadium","footprint":[[0,0],[1,0],[1,1]],"height":30,"roof":"dome"}"#).unwrap();
        assert_eq!(
            (b.kind, b.roof),
            (BuildingKind::Other, Some(RoofKind::Other))
        );
        // Old files without the new fields still read.
        let old: NetworkView = serde_json::from_str(r#"{"schema_version":1,"lanes":[]}"#).unwrap();
        assert!(old.buildings.is_empty());
    }
}
