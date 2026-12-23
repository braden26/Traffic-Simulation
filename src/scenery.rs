//! Things that a map shows and that take no part in the traffic: the ground
//! (paved blocks, parks, water) and buildings. The simulation does not read
//! them. A scenario may put them in [`Network::scenery`]
//! (`crate::network::Network`); viewers draw them.

use crate::geom::Vec2;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum GroundKind {
    /// Paved ground of a city block.
    Paved,
    Park,
    Water,
}

/// An area of ground. Later areas lie on top of earlier ones.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Ground {
    pub kind: GroundKind,
    pub polygon: Vec<Vec2>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum BuildingKind {
    Shop,
    Apartment,
    Office,
    Civic,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Building {
    pub kind: BuildingKind,
    /// Outline, counter-clockwise (m).
    pub footprint: Vec<Vec2>,
    /// Height of the roof (m).
    pub height: f64,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Scenery {
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub grounds: Vec<Ground>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub buildings: Vec<Building>,
    /// Share of the cars that are taxis, for their colour (0 = not known).
    #[serde(default)]
    pub taxi_share: f64,
}

impl Scenery {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}

/// A strip that must stay free of buildings: the line `a`-`b`, `half` metres
/// to each side.
#[derive(Clone, Copy, Debug)]
pub struct Strip {
    pub a: Vec2,
    pub b: Vec2,
    pub half: f64,
}

/// Area of a polygon (m²), positive if counter-clockwise.
pub fn polygon_area(p: &[Vec2]) -> f64 {
    (0..p.len()).map(|i| p[i].cross(p[(i + 1) % p.len()])).sum::<f64>() / 2.0
}

/// The part of a convex polygon on the left of the line through `o` in the
/// direction `d`.
fn left_part(poly: &[Vec2], o: Vec2, d: Vec2) -> Vec<Vec2> {
    let side = |p: Vec2| d.cross(p - o);
    let mut out = Vec::with_capacity(poly.len() + 1);
    for i in 0..poly.len() {
        let (p, q) = (poly[i], poly[(i + 1) % poly.len()]);
        let (sp, sq) = (side(p), side(q));
        if sp >= 0.0 {
            out.push(p);
        }
        if (sp > 0.0 && sq < 0.0) || (sp < 0.0 && sq > 0.0) {
            out.push(p + (q - p) * (sp / (sp - sq)));
        }
    }
    out
}

/// True if the rectangle of `s` reaches into the convex polygon by more than
/// 1 cm (test of the separating axes).
pub fn strip_touches(poly: &[Vec2], s: &Strip) -> bool {
    let d = (s.b - s.a).normalized();
    let n = d.perp_left();
    let w = n * s.half;
    let rect = [s.a - w, s.b - w, s.b + w, s.a + w];
    let apart = |axis: Vec2| {
        let range = |ps: &[Vec2]| ps.iter().fold((f64::MAX, f64::MIN), |r, p| (r.0.min(p.dot(axis)), r.1.max(p.dot(axis))));
        let (a, b) = (range(poly), range(&rect));
        a.1 <= b.0 + 0.01 || b.1 <= a.0 + 0.01
    };
    let edges = (0..poly.len()).map(|i| (poly[(i + 1) % poly.len()] - poly[i]).normalized().perp_left());
    !(apart(d) || apart(n) || edges.into_iter().any(apart))
}

/// Cuts the strips out of a convex polygon. Each part that is left is convex
/// and has at least `min_area` m².
pub fn cut_strips(poly: Vec<Vec2>, strips: &[Strip], min_area: f64) -> Vec<Vec<Vec2>> {
    let mut done = Vec::new();
    let mut todo = vec![(poly, 0)];
    while let Some((p, first)) = todo.pop() {
        if p.len() < 3 || polygon_area(&p) < min_area {
            continue;
        }
        match (first..strips.len()).find(|&i| strip_touches(&p, &strips[i])) {
            None => done.push(p),
            Some(i) => {
                let s = &strips[i];
                let d = (s.b - s.a).normalized();
                let w = d.perp_left() * s.half;
                todo.push((left_part(&p, s.a + w, d), i + 1));
                todo.push((left_part(&p, s.a - w, -d), i + 1));
            }
        }
    }
    done
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_strip_cuts_a_lot_in_two_parts_that_it_does_not_touch() {
        let v = Vec2::new;
        let lot = vec![v(0.0, 0.0), v(40.0, 0.0), v(40.0, 30.0), v(0.0, 30.0)];
        let s = Strip { a: v(10.0, -20.0), b: v(30.0, 60.0), half: 5.0 };
        let parts = cut_strips(lot.clone(), &[s], 20.0);
        assert_eq!(parts.len(), 2);
        assert!(parts.iter().all(|p| !strip_touches(p, &s) && polygon_area(p) > 20.0));
        let cut = 2.0 * s.half * 30.0 / (s.b - s.a).normalized().y;
        let left: f64 = parts.iter().map(|p| polygon_area(p)).sum();
        assert!((left - (1200.0 - cut)).abs() < 1e-6, "{left}");
        let far = Strip { a: v(60.0, 0.0), b: v(60.0, 9.0), half: 5.0 };
        assert_eq!(cut_strips(lot.clone(), &[far], 20.0), vec![lot]);
    }
}
