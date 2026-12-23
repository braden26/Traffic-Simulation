//! 2D geometry: vectors and polylines with arc-length parameterisation.

use serde::{Deserialize, Serialize};
use std::ops::{Add, Mul, Neg, Sub};

#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Vec2 {
    pub x: f64,
    pub y: f64,
}

impl Vec2 {
    pub const ZERO: Vec2 = Vec2 { x: 0.0, y: 0.0 };

    #[inline]
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y }
    }
    #[inline]
    pub fn dot(self, o: Vec2) -> f64 {
        self.x * o.x + self.y * o.y
    }
    /// z-component of the 3D cross product. Positive when `o` is
    /// counter-clockwise (to the left) of `self`.
    #[inline]
    pub fn cross(self, o: Vec2) -> f64 {
        self.x * o.y - self.y * o.x
    }
    #[inline]
    pub fn length(self) -> f64 {
        self.dot(self).sqrt()
    }
    #[inline]
    pub fn length_sq(self) -> f64 {
        self.dot(self)
    }
    #[inline]
    pub fn normalized(self) -> Vec2 {
        let l = self.length();
        if l > 1e-12 {
            self * (1.0 / l)
        } else {
            Vec2::ZERO
        }
    }
    /// Left-hand perpendicular (rotate +90 degrees).
    #[inline]
    pub fn perp_left(self) -> Vec2 {
        Vec2::new(-self.y, self.x)
    }
    #[inline]
    pub fn distance(self, o: Vec2) -> f64 {
        (self - o).length()
    }
    /// Heading angle in radians, counter-clockwise from +x.
    #[inline]
    pub fn angle(self) -> f64 {
        self.y.atan2(self.x)
    }
    #[inline]
    pub fn lerp(self, o: Vec2, t: f64) -> Vec2 {
        self + (o - self) * t
    }
}

impl Add for Vec2 {
    type Output = Vec2;
    #[inline]
    fn add(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x + o.x, self.y + o.y)
    }
}
impl Sub for Vec2 {
    type Output = Vec2;
    #[inline]
    fn sub(self, o: Vec2) -> Vec2 {
        Vec2::new(self.x - o.x, self.y - o.y)
    }
}
impl Mul<f64> for Vec2 {
    type Output = Vec2;
    #[inline]
    fn mul(self, k: f64) -> Vec2 {
        Vec2::new(self.x * k, self.y * k)
    }
}
impl Neg for Vec2 {
    type Output = Vec2;
    #[inline]
    fn neg(self) -> Vec2 {
        Vec2::new(-self.x, -self.y)
    }
}

/// Signed angle from direction `a` to direction `b`, in (-pi, pi].
/// Positive means a left (counter-clockwise) turn.
pub fn signed_angle(a: Vec2, b: Vec2) -> f64 {
    a.cross(b).atan2(a.dot(b))
}

/// A polyline with cumulative arc lengths.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Polyline {
    pts: Vec<Vec2>,
    cum: Vec<f64>,
}

impl Polyline {
    /// Build a polyline. Consecutive duplicate points are removed.
    /// Panics if fewer than two distinct points remain.
    pub fn new(points: Vec<Vec2>) -> Self {
        let mut pts: Vec<Vec2> = Vec::with_capacity(points.len());
        for p in points {
            if pts.last().is_none_or(|q: &Vec2| q.distance(p) > 1e-6) {
                pts.push(p);
            }
        }
        assert!(pts.len() >= 2, "polyline needs at least two distinct points");
        let mut cum = Vec::with_capacity(pts.len());
        cum.push(0.0);
        for i in 1..pts.len() {
            let d = pts[i].distance(pts[i - 1]);
            cum.push(cum[i - 1] + d);
        }
        Self { pts, cum }
    }

    pub fn points(&self) -> &[Vec2] {
        &self.pts
    }

    /// Bounding box (lowest corner, highest corner). The segments lie in
    /// it, as they lie between their points.
    pub fn bounds(&self) -> (Vec2, Vec2) {
        let mut lo = Vec2::new(f64::INFINITY, f64::INFINITY);
        let mut hi = Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
        for p in &self.pts {
            lo = Vec2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Vec2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
        (lo, hi)
    }

    pub fn length(&self) -> f64 {
        *self.cum.last().unwrap()
    }

    /// Cumulative arc length at each point (first 0, last = length).
    pub fn cumulative(&self) -> &[f64] {
        &self.cum
    }

    /// Value at arc length `s` of a profile given per point (`vals[i]` at
    /// point i), linear between points and clamped at the ends. An empty
    /// profile (or one whose length does not match the points) is 0.
    pub fn profile_at(&self, vals: &[f64], s: f64) -> f64 {
        if vals.len() != self.pts.len() {
            return 0.0;
        }
        let s = s.clamp(0.0, self.length());
        let i = self.segment_at(s);
        let seg = self.cum[i + 1] - self.cum[i];
        let t = if seg > 0.0 { (s - self.cum[i]) / seg } else { 0.0 };
        vals[i] + (vals[i + 1] - vals[i]) * t
    }

    /// Slope d(value)/ds at arc length `s` of a per-point profile (0 for an
    /// empty profile).
    pub fn profile_slope_at(&self, vals: &[f64], s: f64) -> f64 {
        if vals.len() != self.pts.len() {
            return 0.0;
        }
        let i = self.segment_at(s.clamp(0.0, self.length()));
        let seg = self.cum[i + 1] - self.cum[i];
        if seg > 1e-9 {
            (vals[i + 1] - vals[i]) / seg
        } else {
            0.0
        }
    }

    /// Index i of the segment [i, i+1] that contains arc length s.
    fn segment_at(&self, s: f64) -> usize {
        let n = self.pts.len();
        if s <= 0.0 {
            return 0;
        }
        if s >= self.length() {
            return n - 2;
        }
        // Largest i with cum[i] <= s.
        let i = match self.cum.binary_search_by(|c| c.partial_cmp(&s).unwrap()) {
            Ok(i) => i,
            Err(i) => i - 1,
        };
        i.min(n - 2)
    }

    /// Point at arc length s (clamped to the polyline).
    pub fn point_at(&self, s: f64) -> Vec2 {
        let s = s.clamp(0.0, self.length());
        let i = self.segment_at(s);
        let seg = self.cum[i + 1] - self.cum[i];
        let t = if seg > 0.0 { (s - self.cum[i]) / seg } else { 0.0 };
        self.pts[i].lerp(self.pts[i + 1], t)
    }

    /// Unit tangent at arc length s.
    pub fn tangent_at(&self, s: f64) -> Vec2 {
        let i = self.segment_at(s.clamp(0.0, self.length()));
        (self.pts[i + 1] - self.pts[i]).normalized()
    }

    pub fn start_dir(&self) -> Vec2 {
        (self.pts[1] - self.pts[0]).normalized()
    }

    pub fn end_dir(&self) -> Vec2 {
        let n = self.pts.len();
        (self.pts[n - 1] - self.pts[n - 2]).normalized()
    }

    pub fn first(&self) -> Vec2 {
        self.pts[0]
    }

    pub fn last(&self) -> Vec2 {
        *self.pts.last().unwrap()
    }

    /// Parallel polyline at signed lateral distance `d` (positive = left).
    /// Uses mitred joins; the miter factor is limited to avoid spikes at
    /// sharp corners.
    pub fn offset(&self, d: f64) -> Polyline {
        if d == 0.0 {
            return self.clone();
        }
        let n = self.pts.len();
        let seg_normal = |i: usize| (self.pts[i + 1] - self.pts[i]).normalized().perp_left();
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let p = if i == 0 {
                self.pts[0] + seg_normal(0) * d
            } else if i == n - 1 {
                self.pts[n - 1] + seg_normal(n - 2) * d
            } else {
                let n0 = seg_normal(i - 1);
                let n1 = seg_normal(i);
                let m = (n0 + n1).normalized();
                let cos_half = m.dot(n1).max(0.25);
                self.pts[i] + m * (d / cos_half)
            };
            out.push(p);
        }
        Polyline::new(out)
    }

    /// Sub-polyline between arc lengths s0 < s1.
    pub fn trimmed(&self, s0: f64, s1: f64) -> Polyline {
        let l = self.length();
        let s0 = s0.clamp(0.0, l);
        let s1 = s1.clamp(0.0, l);
        assert!(s1 > s0, "trim range is empty");
        let mut pts = vec![self.point_at(s0)];
        for i in 0..self.pts.len() {
            if self.cum[i] > s0 && self.cum[i] < s1 {
                pts.push(self.pts[i]);
            }
        }
        pts.push(self.point_at(s1));
        Polyline::new(pts)
    }

    /// Reverse direction.
    pub fn reversed(&self) -> Polyline {
        let mut p = self.pts.clone();
        p.reverse();
        Polyline::new(p)
    }

    /// Closest point: returns (arc length s, signed lateral offset, positive left).
    pub fn project(&self, p: Vec2) -> (f64, f64) {
        // Most lines (sidewalks, crossings, straight lanes) are one segment.
        if let [a, b] = self.pts[..] {
            let ab = b - a;
            let len2 = ab.length_sq();
            let t = if len2 > 0.0 { ((p - a).dot(ab) / len2).clamp(0.0, 1.0) } else { 0.0 };
            return (t * len2.sqrt(), ab.normalized().cross(p - a));
        }
        self.project_in(p, 0.0, f64::INFINITY)
    }

    /// Closest point among the segments that reach arc lengths within
    /// `window` of `near`. Use it where the line passes the same place in plan
    /// more than once (a helix or a loop), and the arc length is known
    /// roughly. Falls back to `project` if no segment is in the window.
    pub fn project_near(&self, p: Vec2, near: f64, window: f64) -> (f64, f64) {
        let r = self.project_in(p, near - window, near + window);
        if r.0.is_nan() {
            self.project(p)
        } else {
            r
        }
    }

    /// Closest point on the segments that overlap arc lengths [lo, hi];
    /// (NaN, NaN) if none.
    fn project_in(&self, p: Vec2, lo: f64, hi: f64) -> (f64, f64) {
        let mut best = (f64::NAN, f64::NAN);
        let mut best_d2 = f64::INFINITY;
        let mut seg = usize::MAX;
        for i in 0..self.pts.len() - 1 {
            if self.cum[i + 1] < lo || self.cum[i] > hi {
                continue;
            }
            let a = self.pts[i];
            let b = self.pts[i + 1];
            let ab = b - a;
            let len2 = ab.length_sq();
            let t = if len2 > 0.0 { ((p - a).dot(ab) / len2).clamp(0.0, 1.0) } else { 0.0 };
            let q = a + ab * t;
            let d2 = (p - q).length_sq();
            if d2 < best_d2 {
                best_d2 = d2;
                best.0 = self.cum[i] + t * len2.sqrt();
                seg = i;
            }
        }
        if seg != usize::MAX {
            let a = self.pts[seg];
            best.1 = (self.pts[seg + 1] - a).normalized().cross(p - a);
        }
        best
    }

    /// Distance from a point to the polyline.
    pub fn distance_to(&self, p: Vec2) -> f64 {
        let (s, _) = self.project(p);
        self.point_at(s).distance(p)
    }

    /// Minimum radius of curvature estimated from vertex turning angles.
    /// Returns infinity for a straight line.
    pub fn min_radius(&self) -> f64 {
        let mut r = f64::INFINITY;
        for i in 1..self.pts.len() - 1 {
            let d0 = self.pts[i] - self.pts[i - 1];
            let d1 = self.pts[i + 1] - self.pts[i];
            let ang = signed_angle(d0, d1).abs();
            if ang > 1e-6 {
                let seg = 0.5 * (d0.length() + d1.length());
                r = r.min(seg / ang);
            }
        }
        r
    }
}

/// One intersection between two polylines.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub s_a: f64,
    pub s_b: f64,
    pub point: Vec2,
    /// Unsigned angle between the two tangents at the hit, in [0, pi].
    pub angle: f64,
}

/// All proper intersections between two polylines.
pub fn intersect(a: &Polyline, b: &Polyline) -> Vec<Hit> {
    let mut hits = Vec::new();
    let pa = a.points();
    let pb = b.points();
    for i in 0..pa.len() - 1 {
        let p = pa[i];
        let r = pa[i + 1] - p;
        for j in 0..pb.len() - 1 {
            let q = pb[j];
            let s = pb[j + 1] - q;
            let denom = r.cross(s);
            if denom.abs() < 1e-12 {
                continue; // parallel or collinear: treated as no crossing
            }
            let t = (q - p).cross(s) / denom;
            let u = (q - p).cross(r) / denom;
            if (0.0..=1.0).contains(&t) && (0.0..=1.0).contains(&u) {
                let point = p + r * t;
                let s_a = a.cum[i] + t * r.length();
                let s_b = b.cum[j] + u * s.length();
                // Skip duplicates at shared vertices.
                if hits.iter().any(|h: &Hit| (h.s_a - s_a).abs() < 1e-6 && (h.s_b - s_b).abs() < 1e-6) {
                    continue;
                }
                let angle = signed_angle(r, s).abs();
                hits.push(Hit { s_a, s_b, point, angle });
            }
        }
    }
    hits
}

/// Sampled cubic Bezier curve from p0 (leaving in direction d0) to p3
/// (arriving in direction d3). Control length is 0.4 x chord, which keeps
/// turns round for 90 degree corners.
pub fn bezier_connector(p0: Vec2, d0: Vec2, p3: Vec2, d3: Vec2, samples: usize) -> Polyline {
    let chord = p0.distance(p3);
    let k = 0.4 * chord;
    let p1 = p0 + d0.normalized() * k;
    let p2 = p3 - d3.normalized() * k;
    let n = samples.max(2);
    let mut pts = Vec::with_capacity(n + 1);
    for i in 0..=n {
        let t = i as f64 / n as f64;
        let mt = 1.0 - t;
        let p = p0 * (mt * mt * mt) + p1 * (3.0 * mt * mt * t) + p2 * (3.0 * mt * t * t) + p3 * (t * t * t);
        pts.push(p);
    }
    Polyline::new(pts)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn length_point_tangent() {
        let p = Polyline::new(vec![Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(10.0, 5.0)]);
        assert!((p.length() - 15.0).abs() < 1e-12);
        let q = p.point_at(12.0);
        assert!((q.x - 10.0).abs() < 1e-12 && (q.y - 2.0).abs() < 1e-12);
        let t = p.tangent_at(3.0);
        assert!((t.x - 1.0).abs() < 1e-12);
        assert_eq!(p.point_at(-1.0), Vec2::new(0.0, 0.0));
        assert_eq!(p.point_at(100.0), Vec2::new(10.0, 5.0));
    }

    #[test]
    fn offset_is_parallel() {
        let p = Polyline::new(vec![Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0)]);
        let o = p.offset(2.0);
        assert_eq!(o.first(), Vec2::new(0.0, 2.0));
        let r = p.offset(-2.0);
        assert_eq!(r.first(), Vec2::new(0.0, -2.0));
        // 90 degree corner: miter keeps distance 2 from both legs.
        let c = Polyline::new(vec![Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(10.0, 10.0)]);
        let co = c.offset(-2.0); // right side = outside of a left turn
        let mid = co.points()[1];
        assert!((mid.x - 12.0).abs() < 1e-9 && (mid.y + 2.0).abs() < 1e-9, "{mid:?}");
    }

    #[test]
    fn intersection_found() {
        let a = Polyline::new(vec![Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0)]);
        let b = Polyline::new(vec![Vec2::new(4.0, -5.0), Vec2::new(4.0, 5.0)]);
        let h = intersect(&a, &b);
        assert_eq!(h.len(), 1);
        assert!((h[0].s_a - 4.0).abs() < 1e-9);
        assert!((h[0].s_b - 5.0).abs() < 1e-9);
        assert!((h[0].angle - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn project_gives_signed_lateral() {
        let a = Polyline::new(vec![Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0)]);
        let (s, lat) = a.project(Vec2::new(3.0, 1.5));
        assert!((s - 3.0).abs() < 1e-12 && (lat - 1.5).abs() < 1e-12);
        let (_, lat) = a.project(Vec2::new(3.0, -1.5));
        assert!((lat + 1.5).abs() < 1e-12);
    }

    #[test]
    fn trimmed_and_bezier() {
        let a = Polyline::new(vec![Vec2::new(0.0, 0.0), Vec2::new(10.0, 0.0), Vec2::new(20.0, 0.0)]);
        let t = a.trimmed(2.0, 15.0);
        assert!((t.length() - 13.0).abs() < 1e-9);
        let b = bezier_connector(Vec2::new(0.0, 0.0), Vec2::new(1.0, 0.0), Vec2::new(10.0, 10.0), Vec2::new(0.0, 1.0), 16);
        assert_eq!(b.first(), Vec2::new(0.0, 0.0));
        assert!((b.last() - Vec2::new(10.0, 10.0)).length() < 1e-9);
        // Quarter circle of radius 10 has length 15.7; the Bezier is close.
        assert!((b.length() - 15.7).abs() < 0.6, "{}", b.length());
    }
}
