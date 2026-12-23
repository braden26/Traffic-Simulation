//! Midtown Manhattan demonstration scenario: river to river from 34th Street
//! to 57th Street (12th Avenue to 1st Avenue).
//!
//! Sources (downloaded 2026-12-20):
//! - NYC street centerline (CSCL, NYC Open Data `inkn-q76z`): traffic
//!   direction and number of travel lanes of each block, posted speeds,
//!   missing blocks (Javits Center, Bryant Park, Grand Central Terminal,
//!   DeWitt Clinton Park), the grade-level tunnel approach streets.
//! - NYC bike routes (`mzxg-pwib`): protected lanes on 1st, 2nd, 3rd, 6th,
//!   7th, 8th, 9th, 10th and 11th Avenues and on Broadway.
//! - OpenStreetMap: positions of the avenues and streets, Broadway (open to
//!   cars from 57th to 47th St and in two short parts south of 42nd St).
//!
//! Frame: metres, origin at Times Square (40.7580 N, 73.9855 W), axes turned
//! 29 degrees so that +y points up the avenues ("Manhattan north") and +x
//! points along the streets to the East River.
//!
//! Simplifications (see docs/ARCHITECTURE.md, Manhattan demo):
//! - Roads on more than one level: the Park Avenue Viaduct is modelled (a
//!   bridge from 40th St over 41st and 42nd St, around Grand Central and
//!   over 45th St to 46th St; elevations are design values). Still left out:
//!   the First Avenue tunnel (its lanes are added to the surface road), FDR
//!   Drive and the Lincoln Tunnel helix. Each tunnel is a gateway at its
//!   grade-level portal road.
//! - Trips start and end at the edges of the area; many cars stop at an
//!   address on their way. Parked vehicles are scenery and do not move. No
//!   bus lanes (the core does not yet let cars enter a bus lane to turn).
//!   Trucks double-park for deliveries (`sim::kerb`).
//! - Subway lines are drawn under four avenues only: lines that cross each
//!   other at other depths (the 7 and the E/M) are left out because the
//!   viewer has one underground level.

use crate::demand::RoadCharge;
use crate::geom::{Polyline, Vec2};
use crate::network::{CrossingControl, LaneSpec, LinkId, LinkSpec, NetworkBuilder, NodeControl, NodeId, Structure};
use crate::params::Params;
use crate::rail::{RailLine, Signalling, Station};
use crate::scenarios::DemoCity;
use crate::signals::{auto_plan, ControlMode, Controller, Phase};
use crate::sim::Simulation;
use crate::transit::{Fare, Line};
use crate::vehicle::VehicleClass;
use std::collections::HashMap;

mod blocks;

const MPH: f64 = 0.44704;
/// NYC signals in Midtown run a fixed 90 s cycle.
pub const CYCLE: f64 = 90.0;
/// 12th Avenue (Route 9A) is so wide that the walk across it takes half of a
/// 90 s cycle, and it has no wave with the streets: a longer cycle [D].
const CYCLE_TWELFTH: f64 = 120.0;
/// Green of the left-turn arrow from 12th Avenue (s). [D]
const LEFT_GREEN: f64 = 14.0;
/// Speed of the green wave on one-way avenues (the 25 mph limit).
const PROGRESSION_SPEED: f64 = 25.0 * MPH;

/// Streets: (number, y of the centre line in m).
pub const STREETS: [(u32, f64); 24] = [
    (34, -888.5),
    (35, -805.0),
    (36, -727.0),
    (37, -649.0),
    (38, -571.5),
    (39, -491.5),
    (40, -413.0),
    (41, -335.0),
    (42, -250.3),
    (43, -164.5),
    (44, -85.1),
    (45, -5.6),
    (46, 73.7),
    (47, 153.0),
    (48, 232.4),
    (49, 312.0),
    (50, 391.7),
    (51, 470.7),
    (52, 551.0),
    (53, 629.3),
    (54, 709.4),
    (55, 790.0),
    (56, 868.0),
    (57, 954.8),
];

/// x of 12th Avenue at each street (it bends between 41st and 45th St and
/// again north of 54th St).
const TWELFTH_X: [f64; 24] = [
    -1378.0, -1378.0, -1378.0, -1378.0, -1378.0, -1378.0, -1378.0, -1378.0, -1370.0, -1346.0, -1321.0, -1305.0, -1305.0, -1305.0, -1305.0,
    -1305.0, -1305.0, -1305.0, -1305.0, -1305.0, -1305.0, -1320.0, -1352.0, -1380.0,
];

struct Avenue {
    name: &'static str,
    x: f64,
    /// 23 blocks (34th-35th ... 56th-57th): "N4" northbound 4 lanes, "S3",
    /// "T3" two-way 3 lanes each way, "T4/3" two-way 4 lanes northbound and
    /// 3 southbound, "-" no road. "N4*18" repeats a token.
    blocks: &'static str,
    /// Protected bike lane on the left side of the one-way blocks.
    bike: bool,
}

const AVENUES: [Avenue; 14] = [
    Avenue { name: "12th Ave", x: -1378.0, blocks: "T4*23", bike: false },
    Avenue { name: "11th Ave", x: -1094.0, blocks: "T3*6 S5*4 S4*13", bike: true },
    Avenue { name: "10th Ave", x: -822.0, blocks: "N4*18 N3*5", bike: true },
    Avenue { name: "9th Ave", x: -549.0, blocks: "S4*23", bike: true },
    Avenue { name: "8th Ave", x: -275.0, blocks: "N4*23", bike: true },
    Avenue { name: "7th Ave", x: -1.0, blocks: "S3*6 S4*5 S5 S2 S3 S4*9", bike: true },
    Avenue { name: "6th Ave", x: 273.0, blocks: "N4*11 N3*12", bike: true },
    Avenue { name: "5th Ave", x: 584.0, blocks: "S4*23", bike: false },
    Avenue { name: "Madison Ave", x: 738.0, blocks: "N2*8 N4*15", bike: false },
    // 40th-46th St: the Park Avenue Viaduct (added in step 4).
    Avenue { name: "Park Ave", x: 893.0, blocks: "T2*6 -*6 T3*11", bike: false },
    Avenue { name: "Lexington Ave", x: 1049.0, blocks: "S3*23", bike: false },
    Avenue { name: "3rd Ave", x: 1201.0, blocks: "N4*22 N3", bike: true },
    Avenue { name: "2nd Ave", x: 1418.0, blocks: "S5 S4 S6 S4*5 S5*12 S4 S5*2", bike: true },
    Avenue { name: "1st Ave", x: 1647.0, blocks: "N4*23", bike: true },
];

/// Street blocks, 13 per street, west to east (12th-11th ... 2nd-1st):
/// "E1" eastbound 1 lane, "W2", "T2" two-way 2 lanes each way, "-" none.
const STREET_BLOCKS: [&str; 24] = [
    "T2*4 T1 T2*8",             // 34th (wide two-way crosstown street)
    "- W2*5 W1*5 W2 W1",        // 35th (Javits Center west of 11th)
    "- E2*7 E1*3 E3 E2",        // 36th
    "- W2*7 W1*3 W2 W3",        // 37th
    "- E2*7 E1*4 E2",           // 38th
    "- W2 W1*11",               // 39th
    "T1 E2*3 E1*9",             // 40th
    "W2*3 W1*3 - E1*3 E3 T1*2", // 41st (Bryant Park; eastbound east of 5th)
    "T2*13",                    // 42nd
    "W2*2 W1*6 -*2 W1*3",       // 43rd (Grand Central Terminal)
    "E1*8 -*2 E1*3",            // 44th (Grand Central Terminal)
    "W1*2 W2*9 W1*2",           // 45th (passes under the viaduct)
    "E1*3 E2 E1*9",             // 46th
    "W1*13",                    // 47th
    "E1*2 E2*4 E1*7",           // 48th
    "W1*5 W2*8",                // 49th
    "E1*13",                    // 50th
    "W1*13",                    // 51st
    "E1*13",                    // 52nd
    "- W1*12",                  // 53rd (DeWitt Clinton Park)
    "E1*10 E2 E1*2",            // 54th
    "W1*13",                    // 55th
    "E1*13",                    // 56th
    "T2*13",                    // 57th
];

/// Streets that continue east of 1st Avenue (to York Ave, Sutton Pl, FDR
/// Drive): (street, token of the boundary stub).
const EAST_STUBS: [(u32, &str); 17] = [
    (34, "T2"),
    (35, "W1"),
    (36, "E1"),
    (37, "W2"),
    (38, "T1"),
    (41, "W2"),
    (42, "E2"),
    (48, "E2"),
    (49, "W2"),
    (50, "E1"),
    (51, "W1"),
    (52, "T1"),
    (53, "W1"),
    (54, "E1"),
    (55, "W1"),
    (56, "E1"),
    (57, "T2"),
];

/// Broadway, southbound, where cars may use it: (street, x).
const BROADWAY_NORTH: [(u32, f64); 11] = [
    (57, -182.0),
    (56, -148.0),
    (55, -126.0),
    (54, -107.0),
    (53, -99.0),
    (52, -90.0),
    (51, -86.0),
    (50, -83.0),
    (49, -79.0),
    (48, -64.0),
    (47, -51.0),
];
const BROADWAY_SOUTH_A: [(u32, f64); 3] = [(42, 49.0), (41, 73.0), (40, 95.0)];
const BROADWAY_SOUTH_B: [(u32, f64); 4] = [(39, 120.0), (38, 140.0), (37, 163.0), (36, 192.0)];

#[derive(Clone, Copy, Debug, PartialEq)]
enum Dir {
    /// North or east (the "forward" direction).
    Fwd,
    /// South or west.
    Back,
    Two,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Block {
    dir: Dir,
    /// Lanes north- or eastbound.
    fwd: usize,
    /// Lanes south- or westbound.
    back: usize,
}

fn parse_token(t: &str) -> Option<Block> {
    if t == "-" {
        return None;
    }
    let (c, rest) = t.split_at(1);
    let (a, b) = match rest.split_once('/') {
        Some((a, b)) => (a.parse::<usize>().unwrap(), b.parse::<usize>().unwrap()),
        None => {
            let n = rest.parse::<usize>().unwrap();
            (n, n)
        }
    };
    Some(match c {
        "N" | "E" => Block { dir: Dir::Fwd, fwd: a, back: 0 },
        "S" | "W" => Block { dir: Dir::Back, fwd: 0, back: a },
        "T" => Block { dir: Dir::Two, fwd: a, back: b },
        _ => panic!("bad block token {t}"),
    })
}

fn expand(s: &str) -> Vec<Option<Block>> {
    let mut out = Vec::new();
    for t in s.split_whitespace() {
        let (tok, n) = match t.split_once('*') {
            Some((tok, n)) => (tok, n.parse::<usize>().unwrap()),
            None => (t, 1),
        };
        for _ in 0..n {
            out.push(parse_token(tok));
        }
    }
    out
}

fn avenue_x(i: usize, j: usize) -> f64 {
    if i == 0 {
        TWELFTH_X[j]
    } else {
        AVENUES[i].x
    }
}

fn street_index(num: u32) -> usize {
    STREETS.iter().position(|s| s.0 == num).expect("street in the model")
}

/// Kinds of road, for lanes and sidewalks.
#[derive(Clone, Copy, PartialEq)]
enum Kind {
    Avenue {
        bike: bool,
    },
    Twelfth,
    Street {
        one_way: bool,
    },
    Broadway {
        bike: bool,
    },
    /// Tunnel approach road (no bicycles).
    Tunnel,
    /// Park Avenue Viaduct (cars only, no walkway).
    Viaduct,
}

/// Length (m) of the left turn lanes beside the bicycle lanes of the avenues
/// (NYC DOT, 8th and 9th Avenue: approximately six parking spaces; upstream
/// of them is parking).
const TURN_BAY: f64 = 40.0;

fn lanes(kind: Kind, n: usize) -> Vec<LaneSpec> {
    let v = 25.0 * MPH;
    match kind {
        Kind::Avenue { bike: true } | Kind::Broadway { bike: true } => {
            let mut l = vec![LaneSpec::motor().with_speed(v); n];
            l.push(LaneSpec::motor().with_speed(v).with_bay(TURN_BAY));
            l.push(LaneSpec::bike().with_width(2.0));
            l
        }
        Kind::Avenue { bike: false } | Kind::Broadway { bike: false } => vec![LaneSpec::road().with_speed(v); n],
        // Vehicles are parked at both kerbs (a one-way street is 9-10 m wide).
        Kind::Street { one_way } => {
            let mut l = vec![LaneSpec::parking()];
            l.extend(vec![LaneSpec::road().with_speed(v); n]);
            l.extend(one_way.then(LaneSpec::parking));
            l
        }
        Kind::Twelfth => vec![LaneSpec::road().with_width(3.4).with_speed(30.0 * MPH); n],
        Kind::Tunnel => vec![LaneSpec::motor().with_width(3.4).with_speed(v); n],
        Kind::Viaduct => vec![LaneSpec::motor().with_speed(v); n],
    }
}

fn sidewalk(kind: Kind) -> f64 {
    match kind {
        Kind::Avenue { .. } => 4.5,
        Kind::Broadway { .. } => 4.0,
        Kind::Street { .. } => 3.5,
        Kind::Twelfth => 3.0,
        Kind::Tunnel | Kind::Viaduct => 0.0,
    }
}

/// The Midtown network while it is built.
struct Builder {
    b: NetworkBuilder,
    /// Links by (from node, to node).
    link_of: HashMap<(NodeId, NodeId), LinkId>,
    entries: Vec<LinkId>,
    exits: Vec<LinkId>,
    /// Signalised nodes.
    signals: Vec<NodeId>,
    /// Progression distance (m) of each signalised node along its one-way
    /// main road, if it has one (None: no green wave).
    wave: HashMap<NodeId, f64>,
    /// Share of the vehicle green for the main road at each signalised node.
    main_share: HashMap<NodeId, f64>,
}

impl Builder {
    fn link(&mut self, from: NodeId, to: NodeId, kind: Kind, n: usize) -> LinkId {
        let mut s = LinkSpec::new(from, to, lanes(kind, n));
        s.sidewalk = sidewalk(kind);
        let l = self.b.add_link(s);
        let old = self.link_of.insert((from, to), l);
        assert!(old.is_none(), "two links between nodes {from} and {to}");
        l
    }

    /// Links for one block (or a run of blocks) from `a` (south / west end)
    /// to `c` (north / east end).
    fn block_links(&mut self, a: NodeId, c: NodeId, blk: Block, kind: Kind) {
        match blk.dir {
            Dir::Fwd => {
                self.link(a, c, kind, blk.fwd);
            }
            Dir::Back => {
                self.link(c, a, kind, blk.back);
            }
            Dir::Two => {
                // Bike lanes are only on one-way blocks.
                let k = match kind {
                    Kind::Avenue { .. } => Kind::Avenue { bike: false },
                    other => other,
                };
                self.link(a, c, k, blk.fwd);
                self.link(c, a, k, blk.back);
            }
        }
    }

    /// Boundary stub from `n` to a new node at `end`. `inbound` and
    /// `outbound` lane counts (0 = no link that way).
    fn stub(&mut self, n: NodeId, end: Vec2, kind: Kind, inbound: usize, outbound: usize) -> (Option<LinkId>, Option<LinkId>) {
        let e = self.b.add_node(end, NodeControl::Priority);
        let i = (inbound > 0).then(|| self.link(e, n, kind, inbound));
        let o = (outbound > 0).then(|| self.link(n, e, kind, outbound));
        if let Some(i) = i {
            self.entries.push(i);
        }
        if let Some(o) = o {
            self.exits.push(o);
        }
        (i, o)
    }
}

/// Road surface elevations of the Park Avenue Viaduct (m) [D]: no source
/// gives them. Over the near edge of a cross street: 4.3 m (14 ft) clear
/// plus about 0.6 m of deck. At the T junction north of 42nd St: higher.
const VIADUCT_DECK: f64 = 7.0;
const VIADUCT_OVER_STREET: f64 = 4.9;

/// The Park Avenue Viaduct (Wikipedia, "Park Avenue Viaduct"): from Park
/// Ave at 40th St a two-way ramp rises over 41st and 42nd St (Pershing
/// Square Viaduct) to a T junction just north of 42nd St. There it splits:
/// the northbound leg passes east of Grand Central Terminal (over Depew
/// Place), the southbound leg west of it (over Vanderbilt Ave); both pass
/// over 45th St and come down through the Helmsley Building to Park Ave at
/// 46th St. Two lanes each way [D]; the deck widths are 60 ft south of the
/// T, 35 ft (west leg) and 33-53 ft (east leg). The surface service roads
/// of Pershing Square (40th-42nd St) are left out.
fn park_avenue_viaduct(m: &mut Builder, grid: &[Vec<Option<NodeId>>]) {
    let ip = AVENUES.iter().position(|a| a.name == "Park Ave").expect("Park Ave");
    let x = AVENUES[ip].x;
    let at = |num: u32| grid[ip][street_index(num)].expect("Park Ave node");
    let (p40, p46) = (at(40), at(46));
    let y = |num: u32| STREETS[street_index(num)].1;
    let t = m.b.add_node(Vec2::new(x, y(42) + 25.0), NodeControl::Priority);
    m.b.set_node_z(t, VIADUCT_DECK);
    // Two-way ramp, 40th St to the T.
    let up = m.link(p40, t, Kind::Viaduct, 2);
    let down = m.link(t, p40, Kind::Viaduct, 2);
    let over_41 = Vec2::new(x, y(41) - 10.0);
    for l in [up, down] {
        let spec = m.b.link_spec_mut(l);
        spec.shape = vec![over_41];
        spec.structure = Structure::Bridge;
    }
    m.b.link_spec_mut(up).z = vec![VIADUCT_OVER_STREET];
    // The legs around the terminal, about 45 m from the avenue centre. At
    // 46th St they arrive side by side, one lane pair each side of the
    // avenue centre line. Corners are rounded (radius 30 m [D]): lanes on a
    // sharp kink do not run parallel, and vehicles that change lane there
    // would not keep their places.
    let leg = |side: f64| -> (Vec<Vec2>, Vec<f64>) {
        let key = [
            Vec2::new(x, y(42) + 25.0),
            Vec2::new(x + side * 40.0, y(42) + 50.0),
            Vec2::new(x + side * 45.0, y(45) + 10.0),
            Vec2::new(x + side * 12.0, y(45) + 55.0),
            Vec2::new(x, y(46)),
        ];
        let pts = rounded_corners(&key, 30.0, 6.0);
        // Elevation: deck level to the first curve, down to over 45th St,
        // then at one grade to street level at the edge of the junction area
        // at 46th St (about 16 m before the node centre); linear in distance
        // along the rounded line between these places.
        let mut all = vec![key[0]];
        all.extend(pts.iter().copied());
        all.push(key[4]);
        let line = Polyline::new(all);
        let at = |p: Vec2| line.project(p).0;
        let knots = [(0.0, VIADUCT_DECK), (at(key[1]), VIADUCT_DECK), (at(key[2]), VIADUCT_OVER_STREET), (line.length() - 16.0, 0.0)];
        let z_of = |s: f64| {
            let i = knots.windows(2).position(|w| s <= w[1].0).unwrap_or(knots.len() - 2);
            let (a, b) = (knots[i], knots[i + 1]);
            (a.1 + (b.1 - a.1) * ((s - a.0) / (b.0 - a.0)).clamp(0.0, 1.0)).max(0.0)
        };
        let z = pts.iter().map(|&p| z_of(at(p))).collect();
        (pts, z)
    };
    let half = 2.0 * 3.25 / 2.0;
    let nb = m.link(t, p46, Kind::Viaduct, 2);
    let (pts, z) = leg(1.0);
    let spec = m.b.link_spec_mut(nb);
    spec.shape = pts;
    spec.z = z;
    spec.structure = Structure::Bridge;
    m.b.set_end_offsets(nb, 0.0, -half);
    let sb = m.link(p46, t, Kind::Viaduct, 2);
    let (mut pts, mut z) = leg(-1.0);
    pts.reverse();
    z.reverse();
    let spec = m.b.link_spec_mut(sb);
    spec.shape = pts;
    spec.z = z;
    spec.structure = Structure::Bridge;
    m.b.set_end_offsets(sb, -half, 0.0);
}

/// Inner points of the polyline `pts` (ends left out) with each corner
/// replaced by a circular arc of radius `r` (smaller where the segments are
/// short), sampled at most every `step_deg` degrees.
fn rounded_corners(pts: &[Vec2], r: f64, step_deg: f64) -> Vec<Vec2> {
    let mut out = Vec::new();
    for i in 1..pts.len() - 1 {
        let (a, b, c) = (pts[i - 1], pts[i], pts[i + 1]);
        let (d0, d1) = ((b - a).normalized(), (c - b).normalized());
        let turn = d0.cross(d1).atan2(d0.dot(d1));
        if turn.abs() < 1e-3 {
            out.push(b);
            continue;
        }
        // Tangent length; at most 45 % of each segment.
        let half = turn.abs() / 2.0;
        let tl = (r * half.tan()).min(0.45 * a.distance(b)).min(0.45 * b.distance(c));
        let rr = tl / half.tan();
        let p0 = b - d0 * tl;
        let centre = p0 + if turn > 0.0 { d0.perp_left() } else { -d0.perp_left() } * rr;
        let n = (turn.abs().to_degrees() / step_deg).ceil().max(1.0) as usize;
        let a0 = (p0 - centre).angle();
        for k in 0..=n {
            let ang = a0 + turn * k as f64 / n as f64;
            out.push(centre + Vec2::new(ang.cos(), ang.sin()) * rr);
        }
    }
    out
}

/// "No turn" signs for motor vehicles.
/// - THRU Streets (NYC DOT, since 2002; weekdays 10:00-18:00): from 36th,
///   37th, 45th, 46th, 49th, 50th, 53rd and 54th St no turns between Third
///   and Sixth Avenue, except into Park Avenue. [V]
/// - No left turn across oncoming traffic from the wide two-way streets
///   (34th, 42nd, 57th). [D: without a turn lane one waiting car blocks a
///   through lane]
/// - From 12th Avenue left turns only southbound at 34th and 42nd Street,
///   with an own lane and signal phase (`lead_left_phase`). [D: there are
///   more (770 Eleventh Avenue FEIS, chapter 13), but the cars that turn
///   from the street before into the left lane of the avenue fill it]
/// - 57th Street at 12th Avenue: no left turn, either way (the same FEIS
///   lists only right turns from 57th Street). [V]
fn turn_bans(m: &mut Builder) {
    const THRU: [u32; 8] = [36, 37, 45, 46, 49, 50, 53, 54];
    let links: Vec<(NodeId, NodeId, LinkId)> = m.link_of.iter().map(|(&(a, c), &l)| (a, c, l)).collect();
    let is_ave = |x: f64, name: &str| AVENUES.iter().any(|a| a.name == name && (a.x - x).abs() < 1.0);
    let mut bans = Vec::new();
    for &(a, n, l) in &links {
        let at = m.b.node_pos(n);
        let d = (at - m.b.node_pos(a)).normalized();
        let street = STREETS.iter().find(|s| (s.1 - at.y).abs() < 1.0).map(|s| s.0);
        let oncoming = links.iter().any(|&(q, to, _)| to == n && q != a && (at - m.b.node_pos(q)).normalized().dot(d) < -0.9);
        for &(from, to, out) in &links {
            if from != n || to == a {
                continue;
            }
            let side = d.cross((m.b.node_pos(to) - at).normalized());
            if side.abs() < 0.7 {
                continue; // straight on
            }
            let thru = d.x.abs() > 0.9
                && street.is_some_and(|s| THRU.contains(&s))
                && ["5th Ave", "Madison Ave", "Lexington Ave"].iter().any(|v| is_ave(at.x, v));
            let wide = street.is_some_and(|s| matches!(s, 34 | 42 | 57));
            let on_twelfth = at.x < -1290.0 && d.y.abs() > 0.9;
            let twelfth_left = d.y < 0.0 && matches!(street, Some(34 | 42));
            let end_of_57th = at.x < -1290.0 && d.x < -0.9 && street == Some(57);
            let across = side > 0.0 && (end_of_57th || oncoming && ((d.x.abs() > 0.9 && wide) || (on_twelfth && !twelfth_left)));
            if thru || across {
                bans.push((l, out, across));
            }
        }
    }
    for (l, out, across) in bans {
        m.b.ban_turn(l, out);
        if across {
            // A rider who waits for a gap in the middle of the road stops a
            // traffic lane too: riders turn at another street.
            m.b.ban_turn_for(l, out, crate::network::modes::MICRO);
        }
    }
    // The left turns from 12th Avenue have their own lane.
    for &(a, n, l) in &links {
        let (from, at) = (m.b.node_pos(a), m.b.node_pos(n));
        let turns = STREETS.iter().any(|s| matches!(s.0, 34 | 42) && (s.1 - at.y).abs() < 1.0);
        if at.x < -1290.0 && turns && (at - from).normalized().y < -0.9 {
            m.b.far_turn_lane(l);
        }
    }
}

/// Bus line definition: name, route as node chain, headway (s), first dispatch (s), SBS.
struct BusPlan {
    name: String,
    nodes: Vec<NodeId>,
    headway: f64,
    first: f64,
    select: bool,
}

/// Midday volumes of the avenues at the south edge (34th St) and the north
/// edge (57th St): vehicles per hour `[into the area, out of it]`, from 12th
/// to 1st Avenue. Sources: NYC DOT Automated Traffic Volume Counts (weekday
/// 12:00-14:00, `data/midtown_targets.json`) and, at the north edge, the 2024
/// Hub Bound day volumes at 60th St (doc 10 Section 2.1b) x 4.7 % for a
/// midday hour. [V] Without a count near by ([D]): 11th Avenue south, 12th
/// Avenue southbound, Madison and Park Avenue south.
const AVENUE_VOLUMES: [([f64; 2], [f64; 2]); 14] = [
    ([2300.0, 2300.0], [2300.0, 2300.0]), // 12th
    ([300.0, 670.0], [600.0, 0.0]),       // 11th
    ([1000.0, 0.0], [0.0, 1200.0]),       // 10th
    ([0.0, 890.0], [1100.0, 0.0]),        // 9th
    ([1400.0, 0.0], [0.0, 1000.0]),       // 8th
    ([0.0, 1560.0], [900.0, 0.0]),        // 7th
    ([1650.0, 0.0], [0.0, 1400.0]),       // 6th
    ([0.0, 980.0], [1100.0, 0.0]),        // 5th
    ([900.0, 0.0], [0.0, 900.0]),         // Madison
    ([500.0, 500.0], [750.0, 750.0]),     // Park
    ([0.0, 1000.0], [1100.0, 0.0]),       // Lexington
    ([1320.0, 0.0], [0.0, 900.0]),        // 3rd
    ([0.0, 2100.0], [2000.0, 0.0]),       // 2nd
    ([1070.0, 0.0], [0.0, 1250.0]),       // 1st
];
/// Broadway at Columbus Circle (Hub Bound 2024 day volume x 4.7 %). [V]
const BROADWAY_VOLUME: f64 = 550.0;
/// The tunnels, `[into the area, out of it]`: Hub Bound 2024 day volumes x
/// 4.7 % are 2,300 / 2,600 (Lincoln) and 2,250 / 1,770 (Queens-Midtown); a
/// part uses the approach roads south of 34th Street [D: 40 %].
const LINCOLN_VOLUME: [f64; 2] = [1400.0, 1550.0];
const QMT_VOLUME: [f64; 2] = [1350.0, 1050.0];
/// Volumes of today against the measured volumes above, for motor vehicles.
/// Most street counts are from 2012-2019 (median year 2017). The vehicles
/// into the CBD on a fall weekday went from 727,934 (2019) to 618,970 (2024),
/// NYMTC Hub Bound: x 0.85, and the congestion toll of 2025 took another
/// 11 % off (MTA, January 2026): x 0.76. The volumes at the north edge and of
/// the tunnels are of 2024: x 0.89. [V, one value for all is D]
const VOLUME_OF_TODAY: f64 = 0.77;
/// Part of that volume that wants to enter. The streets of the model carry
/// about 0.6 of it with the real number of people on foot [open: why real
/// streets carry more; see docs/research/12-midtown-traffic-calibration.md];
/// `FULL_VEHICLES` keeps the rest of the drivers away.
const VOLUME_WANTED: f64 = 0.9;
/// Vehicles in the area at which half of the drivers stay away, at scale 1.0
/// (`Simulation::set_full_at`). The measured flow and speed of the avenues
/// give about 30 vehicles for each km of lane (doc 12); the model has 200 km
/// of lanes, bicycle lanes not included. With more than about 5,500 vehicles
/// the speed falls below the measured one. [D]
const FULL_VEHICLES: f64 = 5500.0;
/// Weight of a trip that stays on its avenue, against 1 for other trips
/// ahead (fitted to the counts on avenues and cross streets). [D]
const SAME_AVENUE_WEIGHT: f64 = 6.0;

/// Share of trucks in the motor vehicle demand (see `midtown_scaled`).
pub const TRUCK_SHARE: f64 = 0.05;
/// People per hour on both sidewalks together of each avenue, 12th to 1st
/// (order of `AVENUES`), weekday 12:30-13:30: means of the pedestrian model of
/// Sevtsuk et al. (Nature Cities 2025, fitted to 1,011 counts), which agrees
/// with the NYC DOT Bi-Annual Pedestrian Counts of 2026 within 4 % (sum of 14
/// places). See docs/research/12. [V] 12th Avenue and Broadway: [D].
const AVENUE_WALKERS: [f64; 14] =
    [300.0, 580.0, 740.0, 1670.0, 2770.0, 3490.0, 3770.0, 3810.0, 3820.0, 2430.0, 3230.0, 2860.0, 1510.0, 615.0];
const BROADWAY_WALKERS: f64 = 3500.0;
/// Blocks of one walk along an avenue, and along a street.
const WALK_BLOCKS_AVENUE: usize = 5;
const WALK_BLOCKS_STREET: usize = 2;

/// The same for the block of street `num` that starts at avenue `i` (index
/// in `AVENUES`): 3,000-4,000 between 6th and Lexington Avenue, about 2,700
/// from 8th to 6th (fitted to the people on the crosswalks), 300-1,000 at
/// the rivers, 1,300-2,100 in the mean; 34th, 42nd and 57th Street more [V].
fn street_walkers(num: u32, i: usize) -> f64 {
    let block = match i {
        6..=9 => 3300.0,
        4..=5 => 2700.0,
        3..=11 => 1900.0,
        _ => 600.0,
    };
    block * if matches!(num, 34 | 42 | 57) { 1.25 } else { 1.0 }
}

/// Passenger stops per car trip (see step 10).
const PASSENGER_STOP_SHARE: f64 = 0.7;
/// Share of trucks that double-park once for a delivery (doc 06 Section
/// 2.6: about 40 % of commercial vehicles park where they may not).
pub const DOUBLE_PARK_SHARE: f64 = 0.4;

/// Midtown Manhattan with all road and pedestrian demand multiplied by
/// `demand_scale` (1.0 = normal weekday midday, see
/// `FULL_VEHICLES`). Transit timetables do not change.
pub fn midtown_scaled(mut params: Params, seed: u64, until: f64, demand_scale: f64) -> DemoCity {
    assert!(demand_scale >= 0.0, "demand_scale must not be negative");
    // New York City: no turn on red (NYC Traffic Rules 4-03(a)(2)).
    params.signal.turn_on_red = false;
    // Fixed-time signals that do not react to emergency vehicles [D].
    params.signal.emergency_preemption = false;
    // Trucks in Midtown are single-unit box trucks and large vans (53 ft
    // trailers keep to through truck routes) [D]: 6.5-10 m, mean 8 m.
    params.truck.length = crate::params::Normal::new(8.0, 1.0, 6.5, 10.0);
    let k = demand_scale;
    let kv = k * VOLUME_OF_TODAY * VOLUME_WANTED;
    let (ni, nj) = (AVENUES.len(), STREETS.len());
    let ave_blocks: Vec<Vec<Option<Block>>> = AVENUES.iter().map(|a| expand(a.blocks)).collect();
    let st_blocks: Vec<Vec<Option<Block>>> = STREET_BLOCKS.iter().map(|s| expand(s)).collect();
    for (a, v) in AVENUES.iter().zip(&ave_blocks) {
        assert_eq!(v.len(), nj - 1, "{}: block count", a.name);
    }
    for (s, v) in STREETS.iter().zip(&st_blocks) {
        assert_eq!(v.len(), ni - 1, "street {}: block count", s.0);
    }
    let y = |j: usize| STREETS[j].1;
    let mut m = Builder {
        b: NetworkBuilder::new(),
        link_of: HashMap::new(),
        entries: vec![],
        exits: vec![],
        signals: vec![],
        wave: HashMap::new(),
        main_share: HashMap::new(),
    };

    // Crosswalks of about 15 ft, usual on busy streets (3 m is too narrow for
    // 1,000-2,000 people per hour) [D].
    m.b.crossing_width = 4.5;

    // 1. Grid nodes: where an avenue and a street both reach the point.
    let ave_at = |i: usize, j: usize| (j > 0 && ave_blocks[i][j - 1].is_some()) || (j < nj - 1 && ave_blocks[i][j].is_some());
    let east_stub = |j: usize| EAST_STUBS.iter().find(|e| e.0 == STREETS[j].0).map(|e| e.1);
    let st_at = |j: usize, i: usize| {
        (i > 0 && st_blocks[j][i - 1].is_some()) || (i < ni - 1 && st_blocks[j][i].is_some()) || (i == ni - 1 && east_stub(j).is_some())
    };
    let mut grid = vec![vec![None; nj]; ni];
    for i in 0..ni {
        for j in 0..nj {
            if ave_at(i, j) && st_at(j, i) {
                let n = m.b.add_node(Vec2::new(avenue_x(i, j), y(j)), NodeControl::Signal);
                grid[i][j] = Some(n);
                m.signals.push(n);
            }
        }
    }
    // Points along each street: (x, node), west to east.
    let mut street_pts: Vec<Vec<(f64, NodeId)>> =
        (0..nj).map(|j| (0..ni).filter_map(|i| grid[i][j].map(|n| (avenue_x(i, j), n))).collect()).collect();
    let mut extra = |m: &mut Builder, num: u32, x: f64| -> NodeId {
        let j = street_index(num);
        let n = m.b.add_node(Vec2::new(x, y(j)), NodeControl::Signal);
        m.signals.push(n);
        street_pts[j].push((x, n));
        n
    };
    let bw_n: Vec<NodeId> = BROADWAY_NORTH.iter().map(|&(s, x)| extra(&mut m, s, x)).collect();
    let bw_a: Vec<NodeId> = BROADWAY_SOUTH_A.iter().map(|&(s, x)| extra(&mut m, s, x)).collect();
    let bw_b: Vec<NodeId> = BROADWAY_SOUTH_B.iter().map(|&(s, x)| extra(&mut m, s, x)).collect();
    // Lincoln Tunnel: Dyer Ave (exit, northbound 39th-42nd St) and Galvin
    // Ave (entrance, southbound 41st-40th St). Queens-Midtown Tunnel: Tunnel
    // Exit St (northbound 37th-41st St) and Tunnel Approach St (southbound
    // 40th-37th St).
    let dyer: Vec<NodeId> = [39, 40, 41, 42].iter().map(|&s| extra(&mut m, s, -670.0)).collect();
    let galvin: Vec<NodeId> = [(41, -918.0), (40, -932.0)].iter().map(|&(s, x)| extra(&mut m, s, x)).collect();
    let qmt_exit: Vec<NodeId> = [37, 38, 39, 40, 41].iter().map(|&s| extra(&mut m, s, 1287.0)).collect();
    let qmt_appr: Vec<NodeId> = [40, 39, 38, 37].iter().map(|&s| extra(&mut m, s, 1502.0)).collect();
    for p in &mut street_pts {
        p.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    }

    // 2. Street links between consecutive points, where every block in
    // between has the same road.
    for j in 0..nj {
        let pts = street_pts[j].clone();
        for w in pts.windows(2) {
            let ((xa, a), (xc, c)) = (w[0], w[1]);
            let spanned: Vec<Option<Block>> =
                (0..ni - 1).filter(|&q| avenue_x(q, j) < xc - 1.0 && avenue_x(q + 1, j) > xa + 1.0).map(|q| st_blocks[j][q]).collect();
            if spanned.iter().any(|b| b.is_none()) {
                continue;
            }
            let blk = spanned[0].unwrap();
            assert!(spanned.iter().all(|b| *b == Some(blk)), "street {}: mixed blocks between nodes", STREETS[j].0);
            m.block_links(a, c, blk, Kind::Street { one_way: blk.dir != Dir::Two });
            // Main road at a Broadway or tunnel-road node is that road; on
            // the grid it is the avenue (set below).
        }
    }
    // 3. Avenue links.
    for i in 0..ni {
        let kind = if i == 0 { Kind::Twelfth } else { Kind::Avenue { bike: AVENUES[i].bike } };
        let pts: Vec<(usize, NodeId)> = (0..nj).filter_map(|j| grid[i][j].map(|n| (j, n))).collect();
        for w in pts.windows(2) {
            let ((ja, a), (jc, c)) = (w[0], w[1]);
            let spanned = &ave_blocks[i][ja..jc];
            if spanned.iter().any(|b| b.is_none()) {
                continue;
            }
            let blk = spanned[0].unwrap();
            assert!(spanned.iter().all(|b| *b == Some(blk)), "{}: mixed blocks between nodes", AVENUES[i].name);
            m.block_links(a, c, blk, kind);
        }
    }
    // 4. Broadway (southbound) and the tunnel roads.
    for (q, w) in bw_n.windows(2).enumerate() {
        let n = if q < 6 { 2 } else { 1 }; // 2 lanes from 57th to 51st St
        m.link(w[0], w[1], Kind::Broadway { bike: true }, n);
    }
    for part in [&bw_a, &bw_b] {
        for w in part.windows(2) {
            m.link(w[0], w[1], Kind::Broadway { bike: false }, 1);
        }
    }
    for w in dyer.windows(2) {
        m.link(w[0], w[1], Kind::Tunnel, 3);
    }
    m.link(galvin[0], galvin[1], Kind::Tunnel, 3);
    for w in qmt_exit.windows(2) {
        m.link(w[0], w[1], Kind::Tunnel, 3);
    }
    for w in qmt_appr.windows(2) {
        m.link(w[0], w[1], Kind::Tunnel, 2);
    }
    park_avenue_viaduct(&mut m, &grid);

    // 5. Boundary stubs. Avenues south of 34th and north of 57th St.
    let mut south_stub = vec![(None, None); ni];
    let mut north_stub = vec![(None, None); ni];
    for i in 0..ni {
        let kind = if i == 0 { Kind::Twelfth } else { Kind::Avenue { bike: AVENUES[i].bike } };
        let kind2 = |b: &Block| if b.dir == Dir::Two && i != 0 { Kind::Avenue { bike: false } } else { kind };
        if let (Some(n), Some(b0)) = (grid[i][0], ave_blocks[i][0]) {
            let end = Vec2::new(avenue_x(i, 0), y(0) - 80.0);
            south_stub[i] = m.stub(n, end, kind2(&b0), b0.fwd, b0.back);
        }
        if let (Some(n), Some(bl)) = (grid[i][nj - 1], ave_blocks[i][nj - 2]) {
            let dir = if i == 0 { Vec2::new(-15.0, 89.0).normalized() } else { Vec2::new(0.0, 1.0) };
            let end = Vec2::new(avenue_x(i, nj - 1), y(nj - 1)) + dir * if i == 0 { 200.0 } else { 80.0 };
            north_stub[i] = m.stub(n, end, kind2(&bl), bl.back, bl.fwd);
        }
    }
    // Broadway from Columbus Circle.
    let bw_entry =
        m.stub(bw_n[0], Vec2::new(-182.0, 954.8) + Vec2::new(-34.0, 87.0).normalized() * 90.0, Kind::Broadway { bike: true }, 2, 0).0;
    // Streets east of 1st Avenue.
    let mut east = HashMap::new();
    for &(num, tok) in &EAST_STUBS {
        let j = street_index(num);
        let n = grid[ni - 1][j].expect("1st Ave node");
        let b = parse_token(tok).unwrap();
        // Eastbound lanes leave the area, westbound lanes enter it.
        east.insert(num, m.stub(n, Vec2::new(AVENUES[ni - 1].x + 110.0, y(j)), Kind::Street { one_way: b.dir != Dir::Two }, b.back, b.fwd));
    }
    // West 42nd St at Pier 83 (Circle Line), west of 12th Ave: the M42
    // terminal.
    let j42 = street_index(42);
    let pier83 = m.stub(
        grid[0][j42].expect("12th Ave at 42nd St"),
        Vec2::new(avenue_x(0, j42) - 80.0, y(j42)),
        Kind::Street { one_way: false },
        1,
        1,
    );
    // Tunnel portals.
    let lincoln_out = m.stub(dyer[0], Vec2::new(-670.0, -540.0), Kind::Tunnel, 3, 0).0.unwrap();
    let lincoln_in =
        m.stub(galvin[1], Vec2::new(-932.0, -413.0) + Vec2::new(-14.0, -78.0).normalized() * 50.0, Kind::Tunnel, 0, 3).1.unwrap();
    let qmt_out = m.stub(qmt_exit[0], Vec2::new(1287.0, -700.0), Kind::Tunnel, 3, 0).0.unwrap();
    let qmt_in = m.stub(qmt_appr[3], Vec2::new(1502.0, -700.0), Kind::Tunnel, 0, 2).1.unwrap();

    turn_bans(&mut m);

    // 6. Green waves and splits. One-way avenues: progression distance from
    // the upstream end of the area. Broadway: from 57th St.
    for i in 0..ni {
        for j in 0..nj {
            let Some(n) = grid[i][j] else { continue };
            let blk = ave_blocks[i][j.min(nj - 2)].or(ave_blocks[i][j.saturating_sub(1)]);
            let major_street = matches!(STREETS[j].0, 34 | 42 | 57);
            // Vehicle green of the avenue at 9th Avenue (NYC DOT, Hell's
            // Kitchen study 2014, 90 s cycle): 40-46 s at 42nd St, 45 s at
            // 43rd and 44th St. [V] 12th Avenue is Route 9A: longer. [D]
            let share = match (i, major_street) {
                (0, _) => 0.65,
                (_, true) => 0.53,
                _ => 0.57,
            };
            m.main_share.insert(n, share);
            match blk.map(|b| b.dir) {
                Some(Dir::Fwd) => {
                    m.wave.insert(n, y(j) - y(0));
                }
                Some(Dir::Back) => {
                    m.wave.insert(n, y(nj - 1) - y(j));
                }
                // Two-way avenues: all signals together [D].
                Some(Dir::Two) => {
                    m.wave.insert(n, 0.0);
                }
                None => {}
            }
        }
    }
    for (q, &n) in bw_n.iter().enumerate() {
        m.wave.insert(n, y(street_index(BROADWAY_NORTH[0].0)) - y(street_index(BROADWAY_NORTH[q].0)));
        m.main_share.insert(n, 0.5);
    }
    for &n in bw_a.iter().chain(&bw_b).chain(&dyer).chain(&galvin).chain(&qmt_exit).chain(&qmt_appr) {
        m.main_share.insert(n, 0.5);
    }

    for &n in &m.signals {
        m.b.add_crossings(n, CrossingControl::Signal);
    }
    let Builder { b, link_of, entries, exits, signals, wave, main_share } = m;
    let mut net = b.build(&params).expect("Midtown network builds");
    net.scenery = blocks::midtown(&net);

    // 7. Fixed-time signals.
    let twelfth: Vec<NodeId> = grid[0].iter().flatten().copied().collect();
    let dt = params.sim.dt;
    let mut controllers = Vec::new();
    for &n in &signals {
        let mut c = auto_plan(&mut net, n, ControlMode::FixedTime, &params);
        let main = main_phase(&net, &c);
        let cycle = if twelfth.contains(&n) { CYCLE_TWELFTH } else { CYCLE };
        set_split(&mut c, main, main_share[&n], cycle);
        let main = if twelfth.contains(&n) { lead_left_phase(&mut net, &mut c, main) } else { main };
        if let Some(&d) = wave.get(&n) {
            let start = c.time_to_phase_start(main, dt);
            let offset = (d / PROGRESSION_SPEED).rem_euclid(cycle);
            c.advance((start - offset).rem_euclid(cycle), dt);
        }
        controllers.push(c);
    }
    let corner_walk_nodes: Vec<usize> = net.walk_nodes.iter().filter(|w| w.edges.len() >= 2).map(|w| w.id).collect();
    let walk_nodes: Vec<usize> = net.walk_nodes.iter().filter(|w| w.edges.len() == 1).map(|w| w.id).collect();
    let mut sim = Simulation::new(net, params, seed);
    sim.set_kerb_deliveries(DOUBLE_PARK_SHARE);
    for c in controllers {
        sim.add_controller(c);
    }

    // 8. Buses. Local routes on the avenue pairs and Select Bus Service
    // crosstown on 34th St; M42 and M57 crosstown.
    let ave_chain = |i: usize, north: bool| -> Vec<NodeId> {
        let mut v: Vec<NodeId> = (0..nj).filter_map(|j| grid[i][j]).collect();
        if !north {
            v.reverse();
        }
        v
    };
    let street_chain = |j: usize, eastward: bool| -> Vec<NodeId> {
        let mut v: Vec<NodeId> = street_pts[j].iter().map(|p| p.1).collect();
        if !eastward {
            v.reverse();
        }
        v
    };
    let stub_node = |l: Option<LinkId>, entry: bool| -> NodeId {
        let l = l.expect("stub link");
        if entry {
            sim.net.links[l].from
        } else {
            sim.net.links[l].to
        }
    };
    let (j34, j57) = (street_index(34), street_index(57));
    let along = |a: Vec<NodeId>, b: Vec<NodeId>| -> Vec<NodeId> {
        let mut v = a;
        for n in b {
            if v.last() != Some(&n) {
                v.push(n);
            }
        }
        v
    };
    let ave_run = |i: usize, j0: usize, j1: usize| -> Vec<NodeId> {
        let v: Vec<NodeId> =
            if j0 <= j1 { (j0..=j1).filter_map(|j| grid[i][j]).collect() } else { (j1..=j0).rev().filter_map(|j| grid[i][j]).collect() };
        v
    };
    let mut plans = Vec::new();
    let pair = |name: &str, up: usize, down: usize, headway: f64, select: bool, plans: &mut Vec<BusPlan>| {
        plans.push(BusPlan {
            name: format!("{name} north"),
            nodes: along(along(vec![stub_node(south_stub[up].0, true)], ave_chain(up, true)), vec![stub_node(north_stub[up].1, false)]),
            headway,
            first: 10.0,
            select,
        });
        plans.push(BusPlan {
            name: format!("{name} south"),
            nodes: along(
                along(vec![stub_node(north_stub[down].0, true)], ave_chain(down, false)),
                vec![stub_node(south_stub[down].1, false)],
            ),
            headway,
            first: 10.0 + headway / 2.0,
            select,
        });
    };
    pair("M15 SBS", 13, 12, 360.0, true, &mut plans);
    pair("M101", 11, 10, 480.0, false, &mut plans);
    pair("M5", 6, 7, 600.0, false, &mut plans);
    pair("M11", 2, 3, 600.0, false, &mut plans);
    let e34 = east[&34];
    let e42 = east[&42];
    let e57 = east[&57];
    // M34 SBS: 12th Ave (from the south) - 34th St - east end, and back.
    plans.push(BusPlan {
        name: "M34 SBS east".into(),
        nodes: along(vec![stub_node(south_stub[0].0, true)], along(street_chain(j34, true), vec![stub_node(e34.1, false)])),
        headway: 420.0,
        first: 30.0,
        select: true,
    });
    plans.push(BusPlan {
        name: "M34 SBS west".into(),
        nodes: along(along(vec![stub_node(e34.0, true)], street_chain(j34, false)), vec![stub_node(south_stub[0].1, false)]),
        headway: 420.0,
        first: 240.0,
        select: true,
    });
    // M42: Pier 83 - 42nd St - United Nations (east of 1st Ave). The
    // stub east of 1st Ave only leads out of the area, so westbound buses
    // come down 2nd Ave and turn right into 42nd St.
    let i2 = ni - 2;
    plans.push(BusPlan {
        name: "M42 east".into(),
        nodes: along(vec![stub_node(pier83.0, true)], along(street_chain(j42, true), vec![stub_node(e42.1, false)])),
        headway: 600.0,
        first: 60.0,
        select: false,
    });
    plans.push(BusPlan {
        name: "M42 west".into(),
        nodes: along(
            along(vec![stub_node(north_stub[i2].0, true)], ave_run(i2, nj - 1, j42)),
            along(
                street_chain(j42, false).into_iter().skip_while(|&n| Some(n) != grid[i2][j42]).collect(),
                vec![stub_node(pier83.1, false)],
            ),
        ),
        headway: 600.0,
        first: 360.0,
        select: false,
    });
    // M57: 11th Ave (from the north, West End Ave) - 57th St - east end, and
    // back to 12th Ave.
    plans.push(BusPlan {
        name: "M57 east".into(),
        nodes: along(
            vec![stub_node(north_stub[1].0, true)],
            along(street_chain(j57, true).into_iter().skip_while(|&n| Some(n) != grid[1][j57]).collect(), vec![stub_node(e57.1, false)]),
        ),
        headway: 600.0,
        first: 90.0,
        select: false,
    });
    plans.push(BusPlan {
        name: "M57 west".into(),
        nodes: along(along(vec![stub_node(e57.0, true)], street_chain(j57, false)), vec![stub_node(north_stub[0].1, false)]),
        headway: 600.0,
        first: 390.0,
        select: false,
    });
    let mut schedule = Vec::new();
    for plan in plans {
        let route: Vec<LinkId> = plan
            .nodes
            .windows(2)
            .map(|w| *link_of.get(&(w[0], w[1])).unwrap_or_else(|| panic!("{}: no link {} -> {}", plan.name, w[0], w[1])))
            .collect();
        // Stops about every 250 m (every second avenue on crosstown routes),
        // in the kerb lane at 55 % of the block, not on the boundary stubs.
        let mut stops = Vec::new();
        let mut since = 0.0;
        for (q, &l) in route.iter().enumerate() {
            let lane = sim.net.kerb_lane(l);
            let len = sim.net.lanes[lane].length;
            since += len;
            // No stop where the bus must leave the kerb lane for its next
            // turn (it would have to cross every lane after the stop).
            let kerb_turns = route.get(q + 1).is_some_and(|&nl| {
                sim.net.lanes[lane].next.iter().any(|&c| sim.net.lanes[c].to_lane.and_then(|t| sim.net.lanes[t].link) == Some(nl))
            });
            if q > 0 && q + 1 < route.len() && len >= 50.0 && since >= 230.0 && kerb_turns {
                let name = format!("{} {}", plan.name, stops.len() + 1);
                stops.push(sim.add_stop(&name, lane, len * 0.55, false));
                since = 0.0;
            }
        }
        let line = sim.add_line(Line {
            id: 0,
            name: plan.name.clone(),
            class: VehicleClass::Bus,
            route,
            stops: stops.clone(),
            // Select Bus Service: pay before boarding, all doors.
            fare: if plan.select { Fare::Free } else { Fare::SmartCard },
            board_streams: if plan.select { 3 } else { 1 },
            alight_streams: 2,
            capacity: if plan.select { 110 } else { 70 },
            seats: if plan.select { 50 } else { 35 },
            alight_share: 0.15,
            signal_priority: false,
        });
        for &s in &stops {
            sim.set_stop_demand(s, line, 40.0);
        }
        schedule.push((line, plan.headway, plan.first));
    }

    // 9. Subway: four north-south lines under the avenues, both tracks as
    // one loop (northbound on the east track). Stations: (name, y of the
    // platform centre).
    let subway = |sim: &mut Simulation, name: &str, x: f64, stations: &[(&str, f64)], train_len: f64, cap: u32, doors: u32| {
        let (ys, yn, half) = (-1150.0, 1250.0, 5.0);
        let shape = vec![
            Vec2::new(x + half, ys),
            Vec2::new(x + half, yn),
            Vec2::new(x - half, yn),
            Vec2::new(x - half, ys),
            Vec2::new(x + half, ys),
        ];
        let side = yn - ys;
        let length = 2.0 * side + 4.0 * half;
        let mut st = Vec::new();
        for &(s, yc) in stations {
            // The train front stops half a train past the platform centre.
            st.push(Station { name: format!("{s} (N)"), pos: yc + train_len / 2.0 - ys, waiting: 0, arrival_rate: 0.3, alight_share: 0.2 });
            st.push(Station {
                name: format!("{s} (S)"),
                pos: side + 2.0 * half + (yn - (yc - train_len / 2.0)),
                waiting: 0,
                arrival_rate: 0.3,
                alight_share: 0.2,
            });
        }
        let l = sim.rail.add_line(RailLine {
            name: name.into(),
            length,
            signalling: Signalling::MovingBlock,
            speed_limit: 40.0 * MPH,
            stations: st,
            shape,
        });
        for q in 0..4 {
            sim.rail.add_train(l, q as f64 * length / 4.0, train_len, cap, doors);
        }
    };
    subway(
        &mut sim,
        "4 5 6 Lexington Ave",
        1049.0,
        &[("33 St", -968.0), ("Grand Central-42 St", -250.0), ("51 St", 471.0), ("59 St", 1104.0)],
        156.0,
        1100,
        30,
    );
    subway(
        &mut sim,
        "1 2 3 7th Ave",
        -1.0,
        &[("34 St-Penn Station", -930.0), ("Times Sq-42 St", -250.0), ("50 St", 392.0)],
        156.0,
        1100,
        30,
    );
    subway(
        &mut sim,
        "A C E 8th Ave",
        -275.0,
        &[("34 St-Penn Station", -930.0), ("42 St-Port Authority", -250.0), ("50 St", 392.0), ("59 St-Columbus Circle", 1104.0)],
        183.0,
        1400,
        40,
    );
    subway(
        &mut sim,
        "B D F M 6th Ave",
        273.0,
        &[("34 St-Herald Sq", -888.0), ("42 St-Bryant Park", -250.0), ("47-50 Sts-Rockefeller Ctr", 270.0), ("57 St", 955.0)],
        183.0,
        1400,
        40,
    );

    // 10. Road demand (veh/h at scale 1.0): the measured midday volumes of
    // the entries and exits (`AVENUE_VOLUMES` and so on), joined to trips.
    let volume = |l: LinkId, out: bool| -> f64 {
        let k = out as usize;
        if l == lincoln_out || l == lincoln_in {
            return LINCOLN_VOLUME[k];
        }
        if l == qmt_out || l == qmt_in {
            return QMT_VOLUME[k];
        }
        if Some(l) == bw_entry {
            return BROADWAY_VOLUME;
        }
        for i in 0..ni {
            if [south_stub[i].0, south_stub[i].1].contains(&Some(l)) {
                return AVENUE_VOLUMES[i].0[k];
            }
            if [north_stub[i].0, north_stub[i].1].contains(&Some(l)) {
                return AVENUE_VOLUMES[i].1[k];
            }
        }
        match east.iter().find(|(_, s)| s.0 == Some(l) || s.1 == Some(l)) {
            Some((34 | 42 | 57, _)) => 550.0,
            Some(_) => 250.0,
            None => 50.0, // Pier 83
        }
    };
    // Which trips: each entry-exit pair starts with a weight for its
    // direction (through trips weigh most, trips back the least), then the
    // table is scaled to the volumes of the entries and the exits in turn.
    let ahead = |e: LinkId, x: LinkId| -> f64 {
        let r = &sim.net.links[e].reference;
        let (p0, u) = (r.last(), r.end_dir());
        let q = sim.net.links[x].reference.first();
        let c = (q - p0).normalized().dot(u);
        // Along the same avenue: over 12th Avenue (Route 9A) most traffic
        // only goes through.
        if c > 0.9 && (q.x - p0.x).abs() < 40.0 {
            return if p0.x < avenue_x(0, nj - 1) + 100.0 { 60.0 } else { SAME_AVENUE_WEIGHT };
        }
        c.max(0.0).powi(2) + 0.05
    };
    let tunnels = [lincoln_out, lincoln_in, qmt_out, qmt_in];
    let mut table: Vec<Vec<f64>> = entries
        .iter()
        .map(|&e| {
            // No trip back out where it came in (same boundary node), and no
            // tunnel to tunnel trips.
            let ok = |x: LinkId| sim.net.links[x].to != sim.net.links[e].from && !(tunnels.contains(&e) && tunnels.contains(&x));
            exits.iter().map(|&x| if ok(x) { ahead(e, x) } else { 0.0 }).collect()
        })
        .collect();
    let into: Vec<f64> = entries.iter().map(|&e| volume(e, false)).collect();
    let mut out: Vec<f64> = exits.iter().map(|&x| volume(x, true)).collect();
    let fit = into.iter().sum::<f64>() / out.iter().sum::<f64>();
    out.iter_mut().for_each(|v| *v *= fit);
    for _ in 0..50 {
        for (x, &want) in out.iter().enumerate() {
            let have: f64 = table.iter().map(|row| row[x]).sum();
            table.iter_mut().for_each(|row| row[x] *= want / have);
        }
        for (row, &want) in table.iter_mut().zip(&into) {
            let have: f64 = row.iter().sum();
            row.iter_mut().for_each(|w| *w *= want / have);
        }
    }
    let mut flows = Vec::new();
    for (&e, row) in entries.iter().zip(&table) {
        // Trucks: about 5 % of the motor vehicles. MTA counts for the
        // Congestion Relief Zone (January 2025, average weekday): cars,
        // pickups and vans 57 %, taxis and for-hire vehicles 36 % of entries,
        // so trucks, buses and motorcycles share the other 7 % [D].
        for (&x, &rate) in exits.iter().zip(row) {
            flows.push((VehicleClass::Car, e, x, (1.0 - TRUCK_SHARE) * kv * rate));
            flows.push((VehicleClass::Truck, e, x, TRUCK_SHARE * kv * rate));
        }
    }
    // Bicycles: from avenue and street entries with bike access to exits with
    // bike access, about 60 per hour per entry at scale 1.0.
    let bikes_ok = |l: LinkId| sim.net.links[l].lanes.iter().any(|&q| sim.net.lanes[q].allows(crate::network::modes::BICYCLE));
    let bike_entries: Vec<LinkId> = entries.iter().copied().filter(|&e| bikes_ok(e)).collect();
    let bike_exits: Vec<LinkId> = exits.iter().copied().filter(|&x| bikes_ok(x)).collect();
    for (q, &e) in bike_entries.iter().enumerate() {
        let origin_node = sim.net.links[e].from;
        let targets: Vec<LinkId> = bike_exits.iter().copied().filter(|&x| sim.net.links[x].to != origin_node).collect();
        for (r, off) in [5usize, 11, 17].into_iter().enumerate() {
            let x = targets[(q + off) % targets.len()];
            flows.push((if r == 2 { VehicleClass::EScooter } else { VehicleClass::Bicycle }, e, x, if r == 2 { 10.0 } else { 25.0 } * k));
        }
    }
    // Taxis and for-hire cars: about 9,000 pick-ups and drop-offs per hour
    // (TLC, May 2026, 12-14 h) for about 12,500 cars at scale 1.0. The
    // addresses are on all streets and avenues inside the area, by length.
    let inside = |l: &crate::network::Link| {
        !entries.contains(&l.id) && !exits.contains(&l.id) && l.sidewalk > 0.0 && sim.net.lanes[sim.net.kerb_lane(l.id)].length >= 45.0
    };
    let addresses: Vec<(LinkId, f64)> =
        sim.net.links.iter().filter(|l| inside(l)).map(|l| (l.id, sim.net.lanes[sim.net.kerb_lane(l.id)].length)).collect();
    sim.set_addresses(&addresses);
    sim.set_passenger_stops(PASSENGER_STOP_SHARE);
    for (class, e, x, rate) in flows {
        if rate > 0.0 {
            sim.add_flow(class, e, x, rate, 0.0, until);
        }
    }
    // The congestion charge: all of the area is in the zone, but trips that
    // stay on 12th Avenue (Route 9A) are free.
    let twelfth = [south_stub[0].0, south_stub[0].1, north_stub[0].0, north_stub[0].1];
    sim.set_road_charge(RoadCharge::new_york_2025(), |e, x| twelfth.contains(&Some(e)) && twelfth.contains(&Some(x)));
    // Pedestrians: straight walks of about 400-500 m on the sidewalks of the
    // avenues and streets, both sides and both ways, so that each block has
    // its measured number of people (`AVENUE_WALKERS`, `street_walkers`).
    let corners = CornerIndex::new(&sim.net, &corner_walk_nodes);
    let mut walks: Vec<(usize, usize, f64)> = Vec::new();
    // Each point: place, people per hour, and whether the block after it exists.
    for i in 0..ni {
        let goes_on = |j: usize| ave_blocks[i].get(j).is_some_and(|b| b.is_some());
        let point = |j: usize| grid[i][j].map(|_| (Vec2::new(avenue_x(i, j), y(j)), AVENUE_WALKERS[i], goes_on(j)));
        corners.straight_walks(&(0..nj).filter_map(point).collect::<Vec<_>>(), WALK_BLOCKS_AVENUE, &mut walks);
    }
    let broadway = |(num, x): (u32, f64)| (Vec2::new(x, y(street_index(num))), BROADWAY_WALKERS, true);
    corners.straight_walks(&BROADWAY_NORTH.map(broadway), WALK_BLOCKS_AVENUE, &mut walks);
    for (j, st) in STREETS.iter().enumerate() {
        let goes_on = |i: usize| st_blocks[j].get(i).is_some_and(|b| b.is_some());
        let point = |i: usize| grid[i][j].map(|_| (Vec2::new(avenue_x(i, j), y(j)), street_walkers(st.0, i), goes_on(i)));
        corners.straight_walks(&(0..ni).filter_map(point).collect::<Vec<_>>(), WALK_BLOCKS_STREET, &mut walks);
    }
    for (a, c, per_hour) in walks {
        sim.add_ped_flow(a, c, k * per_hour, 0.0, until);
    }
    let w = walk_nodes.len();
    for q in 0..w {
        sim.add_ped_flow(walk_nodes[q], walk_nodes[(q + w / 2) % w], k * 10.0, 0.0, until);
    }
    sim.set_full_at((k > 0.0).then_some(FULL_VEHICLES * k));
    let mut all_entries = entries;
    all_entries.sort_unstable();
    let mut all_exits = exits;
    all_exits.sort_unstable();
    DemoCity { sim, entries: all_entries, exits: all_exits, walk_nodes, schedule }
}

/// Finds sidewalk corners by place.
struct CornerIndex<'a> {
    net: &'a crate::network::Network,
    corners: &'a [usize],
}

impl<'a> CornerIndex<'a> {
    fn new(net: &'a crate::network::Network, corners: &'a [usize]) -> Self {
        Self { net, corners }
    }

    fn nearest(&self, p: Vec2) -> usize {
        let d = |w: usize| self.net.walk_nodes[w].pos.distance(p);
        *self.corners.iter().min_by(|&&a, &&b| d(a).total_cmp(&d(b))).unwrap()
    }

    /// Adds walks (from, to, per hour) along a line of junctions, each with
    /// the people per hour of the block after it and whether that block
    /// exists: both sidewalks, both ways, `blocks` blocks long, one start at
    /// each junction. Walks that start or end outside the line are cut at its
    /// ends. So are those at a missing block (the Park Avenue Viaduct, Grand
    /// Central Terminal): else they lead around it, over the next avenue.
    fn straight_walks(&self, line: &[(Vec2, f64, bool)], blocks: usize, out: &mut Vec<(usize, usize, f64)>) {
        for part in line.split_inclusive(|p| !p.2) {
            self.unbroken_walks(part, blocks, out);
        }
    }

    fn unbroken_walks(&self, line: &[(Vec2, f64, bool)], blocks: usize, out: &mut Vec<(usize, usize, f64)>) {
        let n = line.len();
        if n < 2 {
            return;
        }
        for side in [1.0, -1.0] {
            // The corner after junction q (towards q + 1) and the one before.
            let corner = |q: usize, after: bool| {
                let o = if q + 1 < n { q + 1 } else { q - 1 };
                let u = (line[o].0 - line[q].0).normalized() * if o > q { 1.0 } else { -1.0 };
                self.nearest(line[q].0 + u.perp_left() * (side * 9.0) + u * if after { 9.0 } else { -9.0 })
            };
            for first in 0..n + blocks - 1 {
                let (a, b) = ((first + 1).saturating_sub(blocks), (first + 1).min(n - 1));
                if a >= b {
                    continue;
                }
                let mean = line[a..b].iter().map(|p| p.1).sum::<f64>() / (b - a) as f64;
                let rate = mean / (4 * blocks) as f64;
                // A walk crosses the road at its start, not that at its end:
                // as many people cross each road as walk to it.
                out.push((corner(a, false), corner(b, false), rate));
                out.push((corner(b, true), corner(a, true), rate));
            }
        }
    }
}

/// The phase that serves the main road: avenue (north-south), Broadway or a
/// tunnel road; the phase with a north-south approach. Phases of
/// pedestrians only are never main.
fn main_phase(net: &crate::network::Network, c: &Controller) -> usize {
    let ns = |p: usize| {
        c.phases[p].groups.iter().any(|&g| {
            net.signal_groups[g].connectors.first().is_some_and(|&conn| {
                let l = net.lanes[net.lanes[conn].from_lane.unwrap()].link.unwrap();
                net.links[l].reference.end_dir().y.abs() > 0.7
            })
        })
    };
    (0..c.phases.len()).find(|&p| ns(p)).unwrap_or(0)
}

/// Split the cycle: the vehicles of the main phase get `share` of the vehicle
/// green (walk time plus pedestrian clearance, in which they stay green).
fn set_split(c: &mut Controller, main: usize, share: f64, cycle: f64) {
    for p in &mut c.phases {
        p.green = 0.0;
    }
    let n = c.phases.len();
    let clear: Vec<f64> = (0..n).map(|i| c.phase_clearance(i)).collect();
    let green = cycle - c.cycle_time() + clear.iter().sum::<f64>();
    let least = |q: usize| c.phases[q].min_green + clear[q];
    let others: f64 = (0..n).filter(|&q| q != main).map(least).sum();
    let main_green = if n == 1 { green } else { (green * share).min(green - others).max(least(main)) };
    let rest = if n == 1 { 0.0 } else { (green - main_green) / (n - 1) as f64 };
    let greens: Vec<f64> = (0..n).map(|q| (if q == main { main_green } else { rest }).max(least(q)) - clear[q]).collect();
    for (p, g) in c.phases.iter_mut().zip(greens) {
        p.green = g;
    }
}

/// Give the left turns across oncoming traffic out of the main road an own
/// phase before the main phase `main` (together with the straight traffic of
/// their side); they do not go in the main phase. The time comes out of the
/// main phase. Returns the phase that is the start of the main green.
fn lead_left_phase(net: &mut crate::network::Network, c: &mut Controller, main: usize) -> usize {
    use crate::network::Turn;
    let approaches: Vec<usize> = c.phases[main].groups.iter().copied().filter(|&g| !net.signal_groups[g].connectors.is_empty()).collect();
    if approaches.len() < 2 {
        return main; // no oncoming traffic
    }
    for g in approaches {
        let (left, rest): (Vec<_>, Vec<_>) = net.signal_groups[g].connectors.iter().partition(|&&q| net.lanes[q].turn == Turn::Far);
        // (Riders may turn where the sign stops motor vehicles.)
        if rest.is_empty() || !left.iter().any(|&q: &usize| net.lanes[q].allows(crate::network::modes::CAR)) {
            continue;
        }
        net.signal_groups[g].connectors = rest;
        let lg = net.add_signal_group(c.node, left, vec![]);
        c.phases[main].green -= LEFT_GREEN + c.yellow + c.all_red.max(c.red_amber);
        let lead = Phase { groups: vec![g, lg], green: LEFT_GREEN, min_green: 5.0, max_green: LEFT_GREEN };
        c.phases.insert(main, lead);
        c.current = 0;
        c.next = 1;
        return main;
    }
    main
}

/// Midtown Manhattan at normal demand.
pub fn midtown(params: Params, seed: u64, until: f64) -> DemoCity {
    midtown_scaled(params, seed, until, 1.0)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::routing::walk_path;

    #[test]
    fn walks_lead_straight_along_their_street() {
        // A walk around a missing block, or around a road that nobody can
        // cross, puts its people on the crossings of the next avenue.
        let sim = midtown(Params::default(), 1, 1.0).sim;
        let net = &sim.net;
        let along_a_street = sim.ped_flows.iter().filter(|f| f.2 * 3600.0 > 10.5);
        let mut walks = 0;
        for &(a, b, ..) in along_a_street {
            let way = walk_path(net, a, b).expect("a walk along a street has a way");
            let length: f64 = way.iter().map(|&e| net.walk_edges[e].geom.length()).sum();
            let (from, to) = (net.walk_nodes[a].pos, net.walk_nodes[b].pos);
            let straight = from.distance(to);
            assert!(length < 1.2 * straight + 30.0, "{length:.0} m for {straight:.0} m, from {from:?} to {to:?}");
            walks += 1;
        }
        assert!(walks > 1000, "{walks} walks");
        // Every crossing is joined to the sidewalks.
        for cr in &net.crossings {
            let e = &net.walk_edges[cr.walk_edge];
            for end in [e.a, e.b] {
                assert!(net.walk_nodes[end].edges.len() > 1, "crossing {} ends nowhere", cr.id);
            }
        }
    }
}
