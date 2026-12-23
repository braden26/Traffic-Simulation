//! What stands between the streets of Midtown, for the picture only: paved
//! blocks, parks, the two rivers and buildings.
//!
//! The blocks come from the road grid. Footprints and heights of the
//! buildings are made by rule, not from a map [D]: lots of 14-45 m at the
//! streets, two rows for each block, high in the middle of Midtown and lower
//! towards the rivers. A few large places are put in by hand: Bryant Park
//! and the New York Public Library, DeWitt Clinton Park, the Javits Center,
//! Grand Central Terminal and the plazas of Broadway.

use super::{avenue_x, street_index, AVENUES, STREETS};
use crate::geom::Vec2;
use crate::network::Network;
use crate::scenery::{cut_strips, polygon_area, Building, BuildingKind, Ground, GroundKind, Scenery, Strip};

/// Yellow taxis among the cars [D]: taxis and for-hire vehicles are 36 % of
/// the entries of the Congestion Relief Zone (MTA, January 2025) and yellow
/// taxis make about a third of the pick-ups in Midtown (doc 13 Section 5).
const TAXI_SHARE: f64 = 0.12;
/// Space between a sidewalk and the walls (m).
const WALL_GAP: f64 = 0.4;
/// The blocks go on for this far outside the outer streets, as the roads do (m).
const EDGE: f64 = 80.0;
/// Smallest footprint (m²).
const MIN_AREA: f64 = 60.0;
/// Broadway where it is closed to cars (Times Square and south of it).
const PLAZAS: [(Vec2, Vec2); 2] =
    [(Vec2 { x: -51.0, y: 153.0 }, Vec2 { x: 49.0, y: -250.3 }), (Vec2 { x: 95.0, y: -413.0 }, Vec2 { x: 120.0, y: -491.5 })];

/// Numbers from 0 to 1 that depend only on the seed.
struct Dice(u64);

impl Dice {
    fn roll(&mut self) -> f64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let z = (self.0 ^ (self.0 >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        let z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        (z ^ (z >> 31)) as f64 / u64::MAX as f64
    }

    fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.roll()
    }
}

/// Kind and height (m) of a building at `p`. `corner`: on an avenue.
fn building_at(p: Vec2, corner: bool, dice: &mut Dice) -> (BuildingKind, f64) {
    let core = p.x > -300.0 && p.x < 1100.0 && p.y > -420.0;
    let (kind, low, high) = match (core, corner) {
        (true, true) => (BuildingKind::Office, 70.0, 210.0),
        (true, false) => (if dice.roll() < 0.6 { BuildingKind::Office } else { BuildingKind::Apartment }, 25.0, 120.0),
        // The garment district and the south: loft buildings.
        (false, _) if p.x > -300.0 && p.x < 1100.0 => (BuildingKind::Office, 35.0, 110.0),
        // East side and west side: apartment houses, towers at the avenues.
        (false, true) => (BuildingKind::Apartment, 20.0, if p.x > 0.0 { 110.0 } else { 70.0 }),
        (false, false) => (if dice.roll() < 0.12 { BuildingKind::Shop } else { BuildingKind::Apartment }, 15.0, 25.0),
    };
    // Most buildings are lower than the middle of the range.
    (kind, low + (high - low) * dice.roll().powi(2))
}

fn rect(x0: f64, x1: f64, y0: f64, y1: f64) -> Vec<Vec2> {
    vec![Vec2::new(x0, y0), Vec2::new(x1, y0), Vec2::new(x1, y1), Vec2::new(x0, y1)]
}

/// Every piece of road and sidewalk as strips.
fn strips(net: &Network) -> Vec<Strip> {
    let mut out = Vec::new();
    let roads = net.lanes.iter().map(|l| (&l.geom, l.width));
    let walks = net.walk_edges.iter().map(|e| (&e.geom, e.width));
    for (line, width) in roads.chain(walks) {
        out.extend(line.points().windows(2).map(|w| Strip { a: w[0], b: w[1], half: width / 2.0 + WALL_GAP }));
    }
    out.extend(PLAZAS.map(|(a, b)| Strip { a, b, half: 11.0 }));
    out.retain(|s| s.a.distance(s.b) > 0.05);
    out
}

/// Distance from the centre line `at` (x of an avenue, or y of a street) to
/// the outer edge of the road and its sidewalk on the side `sign`, between
/// `from` and `to` along it. 0 if there is no road.
fn road_edge(near: &[Strip], avenue: bool, at: f64, sign: f64, from: f64, to: f64) -> f64 {
    let along = |p: Vec2| if avenue { p.y } else { p.x };
    let across = |p: Vec2| if avenue { p.x } else { p.y };
    let mid = (from + to) / 2.0;
    let reach = |s: &&Strip| {
        let (p, q) = (along(s.a).min(along(s.b)), along(s.a).max(along(s.b)));
        let straight = (across(s.b) - across(s.a)).abs() < 0.45 * (q - p);
        straight && p <= mid + 8.0 && q >= mid - 8.0 && (across(s.a) - at).abs() < 32.0
    };
    let outside = |s: &Strip| (sign * (across(s.a) - at)).max(sign * (across(s.b) - at)) + s.half;
    near.iter().filter(reach).map(outside).fold(0.0, f64::max)
}

pub(super) fn midtown(net: &Network) -> Scenery {
    let mut out = Scenery { taxi_share: TAXI_SHARE, ..Scenery::default() };
    let strips = strips(net);
    let (ni, nj) = (AVENUES.len(), STREETS.len());
    let y = |j: usize| STREETS[j].1;
    let (south, north) = (y(0) - EDGE, y(nj - 1) + EDGE);
    let far = 4000.0;

    // The ground: the island, then the rivers and the parks on it.
    out.grounds.push(Ground { kind: GroundKind::Paved, polygon: rect(-far, far, south - far, north + far) });
    // The Hudson, about 65 m west of 12th Avenue with a green strip at the
    // bank, and the East River about 260 m east of 1st Avenue [D].
    let bank = |off: f64| -> Vec<Vec2> {
        let mut line = vec![Vec2::new(avenue_x(0, 0) - off, south - far)];
        line.extend((0..nj).map(|j| Vec2::new(avenue_x(0, j) - off, y(j))));
        line.push(Vec2::new(avenue_x(0, nj - 1) - off - 35.0, north + 120.0));
        line.push(Vec2::new(avenue_x(0, nj - 1) - off - 35.0, north + far));
        line
    };
    for (kind, off) in [(GroundKind::Park, 24.0), (GroundKind::Water, 62.0)] {
        let mut polygon = bank(off);
        polygon.extend([Vec2::new(-far, north + far), Vec2::new(-far, south - far)]);
        out.grounds.push(Ground { kind, polygon });
    }
    let river = AVENUES[ni - 1].x + 260.0;
    out.grounds.push(Ground { kind: GroundKind::Water, polygon: rect(river, far, south - far, north + far) });
    // Pier 83 at 42nd Street.
    let (pier, y42) = (avenue_x(0, street_index(42)), y(street_index(42)));
    out.grounds.push(Ground { kind: GroundKind::Paved, polygon: rect(pier - 190.0, pier - 24.0, y42 - 14.0, y42 + 14.0) });

    // One cell between each two avenues and streets, and one row outside.
    for i in 0..ni {
        for j in 0..=nj {
            let row = j.clamp(1, nj - 1);
            let (ya, yb) = (if j == 0 { south } else { y(j - 1) }, if j == nj { north } else { y(j) });
            let west = |j: usize| avenue_x(i, j);
            let (xa0, xa1) = (west(row - 1), west(row));
            let xb = if i + 1 < ni { avenue_x(i + 1, row) } else { AVENUES[i].x + 225.0 };
            let xa = xa0.max(xa1);
            let near: Vec<Strip> = strips
                .iter()
                .filter(|s| {
                    let (lo, hi) = (Vec2::new(s.a.x.min(s.b.x), s.a.y.min(s.b.y)), Vec2::new(s.a.x.max(s.b.x), s.a.y.max(s.b.y)));
                    hi.x > xa0.min(xa1) - 40.0 && lo.x < xb + 40.0 && hi.y > ya - 40.0 && lo.y < yb + 40.0
                })
                .copied()
                .collect();
            let x0 = xa + road_edge(&near, true, xa, 1.0, ya, yb);
            let x1 = if i + 1 < ni { xb - road_edge(&near, true, xb, -1.0, ya, yb) } else { xb };
            // East of 1st Avenue the streets are short: look near the avenue.
            let xe = if i + 1 < ni { xb } else { xa + 110.0 };
            let y0 = if j == 0 { ya } else { ya + road_edge(&near, false, ya, 1.0, xa, xe) };
            let y1 = if j == nj { yb } else { yb - road_edge(&near, false, yb, -1.0, xa, xe) };
            if x1 - x0 < 10.0 || y1 - y0 < 10.0 {
                continue;
            }
            let block = Cell { x0, x1, y0, y1, near };
            let north_street = (j < nj).then(|| STREETS[j].0);
            block.fill(i, north_street, &mut out, ((i as u64) << 32) | j as u64);
        }
    }
    out
}

struct Cell {
    x0: f64,
    x1: f64,
    y0: f64,
    y1: f64,
    /// Roads and sidewalks near the block.
    near: Vec<Strip>,
}

impl Cell {
    /// Puts a building on each part of `lot` that no road or sidewalk uses.
    fn build(&self, lot: Vec<Vec2>, kind: BuildingKind, height: f64, out: &mut Scenery) {
        for part in cut_strips(lot, &self.near, MIN_AREA) {
            // No thin slices along a road that runs across the block.
            let thin = (0..part.len()).map(|k| part[k].distance(part[(k + 1) % part.len()])).fold(0.0, f64::max);
            if polygon_area(&part) / thin > 5.0 {
                out.buildings.push(Building { kind, footprint: part, height });
            }
        }
    }

    /// `street`: the street at the north side.
    fn fill(&self, avenue: usize, street: Option<u32>, out: &mut Scenery, seed: u64) {
        let Cell { x0, x1, y0, y1, .. } = *self;
        let is = |name: &str| AVENUES[avenue].name == name;
        let park = |x0: f64, x1: f64| Ground { kind: GroundKind::Park, polygon: rect(x0, x1, y0, y1) };
        match street {
            // DeWitt Clinton Park, 52nd to 54th Street.
            Some(53 | 54) if is("12th Ave") => return out.grounds.push(park(x0, x1)),
            // Bryant Park, with the library at 5th Avenue.
            Some(41 | 42) if is("6th Ave") => {
                out.grounds.push(park(x0, x1 - 130.0));
                return self.build(rect(x1 - 118.0, x1 - 14.0, y0, y1), BuildingKind::Civic, 24.0, out);
            }
            // The Javits Center has no streets through it.
            Some(35..=39) if is("12th Ave") => return self.build(rect(x0 + 12.0, x1 - 20.0, y0, y1), BuildingKind::Civic, 40.0, out),
            _ => {}
        }
        // Grand Central Terminal and the towers north of it.
        if matches!(street, Some(43..=45)) && (is("Madison Ave") || is("Park Ave")) {
            let park_ave = AVENUES[AVENUES.iter().position(|a| a.name == "Park Ave").unwrap()].x;
            let (a, b) = if is("Park Ave") { (park_ave, park_ave + 30.0) } else { (park_ave - 30.0, park_ave) };
            self.build(rect(a, b, y0, y1), BuildingKind::Civic, if street == Some(45) { 246.0 } else { 38.0 }, out);
            let (c, d) = if is("Park Ave") { (b + 26.0, x1) } else { (x0, a - 26.0) };
            return self.lots(c, d, out, seed);
        }
        self.lots(x0, x1, out, seed);
    }

    /// Two rows of lots between `x0` and `x1`; at the avenues and for some
    /// large buildings one lot takes the full depth of the block.
    fn lots(&self, x0: f64, x1: f64, out: &mut Scenery, seed: u64) {
        let (y0, y1) = (self.y0, self.y1);
        let mut dice = Dice(seed);
        let mut row = |a: f64, b: f64, ya: f64, yb: f64, small: f64, large: f64, dice: &mut Dice| {
            let mut x = a;
            while x < b - 1.0 {
                let mut w = dice.range(small, large);
                if b - x - w < small {
                    w = b - x;
                }
                let corner = x < x0 + 1.0 || x + w > x1 - 1.0;
                let (kind, height) = building_at(Vec2::new(x, ya), corner, dice);
                self.build(rect(x, x + w, ya, yb), kind, height, out);
                x += w;
            }
        };
        let mut x = x0;
        while x < x1 - 1.0 {
            // A part of the block: one building, or two rows.
            let deep = dice.roll() < if x < x0 + 1.0 { 0.6 } else { 0.25 };
            let mut w = if deep { dice.range(26.0, 60.0) } else { dice.range(40.0, 100.0) };
            if x1 - x - w < 20.0 {
                w = x1 - x;
            }
            if deep || y1 - y0 < 30.0 {
                row(x, x + w, y0, y1, w, w + 1.0, &mut dice);
            } else {
                let mid = (y0 + y1) / 2.0;
                // Courts between the two rows.
                let court = dice.range(0.0, 8.0);
                row(x, x + w, y0, mid - court / 2.0, 14.0, 34.0, &mut dice);
                row(x, x + w, mid + court / 2.0, y1, 14.0, 34.0, &mut dice);
            }
            x += w;
        }
    }
}
