//! Roads that cross, or end on, another road without a junction. All roads
//! are on one level, so road users on the two roads would drive through each
//! other. The core cannot see this: it knows only the junctions that it gets.

use traffic_sim::geom::{intersect, Polyline, Vec2};

use crate::format::{Lane, Road};
use crate::load::lane_width;

/// Near a node that the two roads share (m), the junction holds the crossing.
const NEAR_SHARED_NODE: f64 = 15.0;

/// A road as drawn: its line, how far its lanes reach to each side, and a
/// box around it.
struct Strip {
    line: Polyline,
    right: f64,
    left: f64,
    min: Vec2,
    max: Vec2,
}

impl Strip {
    fn new(r: &Road, pts: Vec<Vec2>) -> Self {
        let width = |lanes: &[Lane]| lanes.iter().map(lane_width).sum::<f64>();
        let (f, b) = (width(&r.forward), width(&r.backward));
        // A one-way road is centred on its line.
        let (right, left) = if r.backward.is_empty() {
            (f / 2.0, f / 2.0)
        } else {
            (f, b)
        };
        let (mut min, mut max) = (pts[0], pts[0]);
        for p in &pts {
            min = Vec2::new(min.x.min(p.x), min.y.min(p.y));
            max = Vec2::new(max.x.max(p.x), max.y.max(p.y));
        }
        let m = Vec2::new(right.max(left), right.max(left));
        Strip {
            line: Polyline::new(pts),
            right,
            left,
            min: min - m,
            max: max + m,
        }
    }

    fn near(&self, o: &Strip) -> bool {
        self.min.x <= o.max.x
            && o.min.x <= self.max.x
            && self.min.y <= o.max.y
            && o.min.y <= self.max.y
    }

    fn ends(&self) -> [Vec2; 2] {
        [self.line.first(), self.line.last()]
    }

    /// True when `p` is on the lanes (not beside them, not past the ends).
    fn covers(&self, p: Vec2) -> bool {
        self.line.points().windows(2).any(|w| {
            let d = w[1] - w[0];
            let l = d.length();
            let along = (p - w[0]).dot(d) / l;
            let left = d.cross(p - w[0]) / l;
            (0.0..=l).contains(&along) && left < self.left && left > -self.right
        })
    }
}

/// Where roads `a` and `b` meet with no junction, if they do. `shared`: the
/// nodes that they both use.
fn meet(a: &Strip, b: &Strip, shared: &[Vec2]) -> Option<Vec2> {
    let free = |p: &Vec2| shared.iter().all(|n| n.distance(*p) > NEAR_SHARED_NODE);
    let cross = intersect(&a.line, &b.line).into_iter().map(|h| h.point);
    // An end of one road on the lanes of the other one.
    let a_end = a.ends().into_iter().filter(|&p| b.covers(p));
    let b_end = b.ends().into_iter().filter(|&p| a.covers(p));
    cross.chain(a_end).chain(b_end).find(free)
}

/// Where a road crosses itself, if it does.
fn meets_itself(a: &Strip) -> Option<Vec2> {
    let hits = intersect(&a.line, &a.line).into_iter();
    let mut apart = hits.filter(|h| (h.s_a - h.s_b).abs() > NEAR_SHARED_NODE);
    apart.next().map(|h| h.point)
}

/// A road that crosses other roads, or itself, without a junction.
pub(crate) struct Crossed {
    /// Index of the road.
    pub road: usize,
    /// The first road that it crosses (can be itself), and where.
    pub other: usize,
    pub at: Vec2,
    /// Number of roads that it crosses (itself, and those before it in the file).
    pub count: usize,
}

/// Every road that crosses, or ends on, itself or a road before it in the
/// file with no junction there. `pts` holds the points of each road, node to
/// node (no repeated points, at least two).
pub(crate) fn without_junction(roads: &[Road], pts: Vec<Vec<Vec2>>) -> Vec<Crossed> {
    let strips: Vec<Strip> = roads
        .iter()
        .zip(pts)
        .map(|(r, p)| Strip::new(r, p))
        .collect();
    let mut out = Vec::new();
    for (j, b) in strips.iter().enumerate() {
        let own = meets_itself(b).map(|p| (j, p));
        let others = strips[..j].iter().enumerate().filter_map(|(i, a)| {
            if !a.near(b) {
                return None;
            }
            let [from, to] = a.ends();
            let shared: Vec<Vec2> = [(&roads[i].from, from), (&roads[i].to, to)]
                .into_iter()
                .filter(|(id, _)| **id == roads[j].from || **id == roads[j].to)
                .map(|(_, p)| p)
                .collect();
            meet(a, b, &shared).map(|p| (i, p))
        });
        let found: Vec<(usize, Vec2)> = own.into_iter().chain(others).collect();
        if let Some(&(other, at)) = found.first() {
            out.push(Crossed {
                road: j,
                other,
                at,
                count: found.len(),
            });
        }
    }
    out
}
