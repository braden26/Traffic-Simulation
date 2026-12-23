// Detailed top-down style for the traffic viewer.
//
// viewer.js calls these functions with the canvas already in world
// coordinates (metres, y up). Nothing here changes the recording or the
// checks. The debug style in viewer.js stays available.
//
// Regions ("us" or "intl") change only how things look:
//   us   - US MUTCD 11th edition (2023) conventions: yellow centre lines
//          (double yellow between opposing traffic), yellow left edge on
//          one-way and divided roads, white lane lines 10 ft / 30 ft
//          (3.05 m / 9.14 m), stop bars 18 in (0.46 m, allowed 12-24 in),
//          continental crosswalk bars 24 in with 24 in gaps, yield line
//          triangles (base 18 in, height 1.5 x base), "BUS ONLY" words 6 ft
//          (1.83 m) high, signs R1-1 STOP 30 in, R1-2 YIELD 36 in,
//          R2-1 speed limit 24 x 30 in in mph.
//   intl - white lines everywhere, Vienna-convention signs, km/h.
// Line widths are 6 in (0.15 m), inside the MUTCD normal range of 4-6 in.
//
// What is derived (the recording does not carry it):
// - Lane markings come from lane geometry. Two lanes whose edges touch get a
//   line between them. A lane edge with no neighbour gets an edge line.
// - Turn arrows use the connector `turn` field when present, otherwise the
//   connector geometry. Arrow size (5 m long) is approximate.
// - Stop bars: at a signal head, or at a stop sign. Yield lines at a yield
//   sign. No line where a lane has priority.
// - Trees, street lights, bus shelters and pedestrian variety (children,
//   prams, wheelchairs, bags) are decoration: the simulation does not model
//   them. They can be turned off.
"use strict";

(function () {
  const PAL = {
    ground: "#5f7a52",
    asphalt: "#3b3d42",
    asphaltJunction: "#3f4146",
    busLane: "#7a3530",
    bikeLane: "#3d6650",
    tramBed: "#4a4650",
    sidewalk: "#b8b3a6",
    kerb: "#8e897d",
    white: "rgba(240,240,232,0.95)",
    yellow: "rgba(236,190,48,0.97)",
    rail: "#9aa0a8",
    tunnel: "rgba(20,20,24,0.35)",
    signRed: "#c8102e",
  };
  const IN = 0.0254; // one inch in metres
  const FT = 0.3048;
  const LINE_W = 6 * IN;
  const CAR_PAINT = ["#e9e9e6", "#e9e9e6", "#1d1e20", "#1d1e20", "#8d9196", "#b9bcc0", "#b9bcc0",
    "#2f4f7f", "#8c1f1f", "#5a6b58", "#c9b48a", "#3a3f6b", "#d26a1e"];
  // Ground areas of the network (`grounds`).
  const GROUND = { paved: "#a19c91", park: "#64804f", water: "#48718a", other: "#a19c91" };
  const TAXI = "#f2b705";
  const CLOTHES = ["#2d3e63", "#7a2e2e", "#3f5f3f", "#d9d0c0", "#202020", "#6b4f8a", "#c07a2a", "#4f7f9f", "#9c3f62", "#556070"];
  const HAIR = ["#2b1d14", "#1a1a1a", "#6b4a2b", "#c9a46a", "#8a8a8a", "#a0522d"];
  const SKIN = ["#f1c9a5", "#e0ac7e", "#c68642", "#8d5524", "#5c3a21"];
  const BUS_PAINT = "#c8372d";
  const TRAM_PAINT = "#e7e3ef";
  const TRAIN_PAINT = "#d8c24a";

  function hash(id) {
    // Small integer hash so looks stay the same for an agent's whole life.
    // Ids can be above 2^32 (pedestrians are 2^40 + key), so mix both halves.
    const n = Math.floor(Math.abs(Number(id)));
    let x = ((n % 4294967296) ^ Math.floor(n / 4294967296)) >>> 0;
    x = Math.imul(x ^ (x >>> 16), 0x45d9f3b);
    x = Math.imul(x ^ (x >>> 16), 0x45d9f3b);
    return (x ^ (x >>> 16)) >>> 0;
  }

  // ------------------------------------------------------------ geometry
  function offsetPolyline(pts, off) {
    const out = [];
    for (let i = 0; i < pts.length; i++) {
      let nx = 0, ny = 0;
      for (const [a, b] of [[pts[i - 1], pts[i]], [pts[i], pts[i + 1]]]) {
        if (!a || !b) continue;
        const dx = b[0] - a[0], dy = b[1] - a[1], l = Math.hypot(dx, dy) || 1;
        nx += -dy / l; ny += dx / l;
      }
      const l = Math.hypot(nx, ny) || 1;
      let k = 1;
      if (i > 0 && i < pts.length - 1) {
        const dx = pts[i + 1][0] - pts[i][0], dy = pts[i + 1][1] - pts[i][1], dl = Math.hypot(dx, dy) || 1;
        const c = ((-dy / dl) * nx + (dx / dl) * ny) / l;
        k = 1 / Math.max(0.5, c);
      }
      out.push([pts[i][0] + (nx / l) * off * k, pts[i][1] + (ny / l) * off * k]);
    }
    return out;
  }
  function polyLength(pts) {
    let s = 0;
    for (let i = 1; i < pts.length; i++) s += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
    return s;
  }
  // Point and unit direction at distance s along a polyline (clamped).
  function pointAt(pts, s) {
    let want = Math.max(0, s);
    let dir = [1, 0];
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i], seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (seg <= 0) continue; // repeated point
      dir = [(b[0] - a[0]) / seg, (b[1] - a[1]) / seg];
      if (want <= seg) return { p: [a[0] + (b[0] - a[0]) * (want / seg), a[1] + (b[1] - a[1]) * (want / seg)], d: dir };
      want -= seg;
    }
    // Past the end (or the line ends in repeated points): clamp to the end.
    return { p: pts[pts.length - 1] || [0, 0], d: dir };
  }
  function nearest(pts, p) {
    let best = Infinity, dir = [1, 0], inside = false, at = pts[0];
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy || 1;
      const t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2;
      const tc = Math.max(0, Math.min(1, t));
      const q = [a[0] + dx * tc, a[1] + dy * tc];
      const d = Math.hypot(p[0] - q[0], p[1] - q[1]);
      if (d < best) { best = d; const l = Math.sqrt(l2); dir = [dx / l, dy / l]; inside = t >= -0.01 && t <= 1.01; at = q; }
    }
    return { d: best, dir, inside, at };
  }
  function endInfo(pts) {
    const n = pts.length, a = pts[n - 2], b = pts[n - 1];
    const l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return { p: b, d: [(b[0] - a[0]) / l, (b[1] - a[1]) / l] };
  }
  function startInfo(pts) {
    const a = pts[0], b = pts[1];
    const l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return { p: a, d: [(b[0] - a[0]) / l, (b[1] - a[1]) / l] };
  }
  // Part of a polyline between distances s0 and s1.
  function subPolyline(pts, s0, s1) {
    const out = [pointAt(pts, s0).p];
    let acc = 0;
    for (let i = 1; i < pts.length; i++) {
      acc += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
      if (acc > s0 && acc < s1) out.push(pts[i]);
    }
    out.push(pointAt(pts, s1).p);
    return out;
  }
  // Turn of a connector from its geometry: sign of the turn angle.
  function geometricTurn(pts) {
    const s = startInfo(pts).d, e = endInfo(pts).d;
    const cross = s[0] * e[1] - s[1] * e[0], dot = s[0] * e[0] + s[1] * e[1];
    if (dot < -0.7) return "u_turn";
    if (cross > 0.35) return "left";
    if (cross < -0.35) return "right";
    return "straight";
  }

  // ------------------------------------------------------------ polygons
  function convexHull(pts) {
    const p = pts.slice().sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    if (p.length < 3) return p;
    const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    const lo = [], hi = [];
    for (const q of p) { while (lo.length >= 2 && cross(lo[lo.length - 2], lo[lo.length - 1], q) <= 0) lo.pop(); lo.push(q); }
    for (let i = p.length - 1; i >= 0; i--) { const q = p[i]; while (hi.length >= 2 && cross(hi[hi.length - 2], hi[hi.length - 1], q) <= 0) hi.pop(); hi.push(q); }
    return lo.slice(0, -1).concat(hi.slice(0, -1));
  }
  // Separating-axis test for two convex polygons (gap = required clearance).
  function polysOverlap(a, b, gap) {
    for (const poly of [a, b]) {
      for (let i = 0; i < poly.length; i++) {
        const p = poly[i], q = poly[(i + 1) % poly.length];
        const nx = -(q[1] - p[1]), ny = q[0] - p[0], nl = Math.hypot(nx, ny) || 1;
        let amin = Infinity, amax = -Infinity, bmin = Infinity, bmax = -Infinity;
        for (const v of a) { const d = (v[0] * nx + v[1] * ny) / nl; amin = Math.min(amin, d); amax = Math.max(amax, d); }
        for (const v of b) { const d = (v[0] * nx + v[1] * ny) / nl; bmin = Math.min(bmin, d); bmax = Math.max(bmax, d); }
        if (amax + (gap || 0) <= bmin || bmax + (gap || 0) <= amin) return false;
      }
    }
    return true;
  }
  function pointInPoly(p, poly) {
    let inside = false;
    for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
      const a = poly[i], b = poly[j];
      if ((a[1] > p[1]) !== (b[1] > p[1]) && p[0] < ((b[0] - a[0]) * (p[1] - a[1])) / (b[1] - a[1]) + a[0]) inside = !inside;
    }
    return inside;
  }
  // Rectangle centred on c, long axis u (unit), half sizes hu (along u) and hv.
  function rectPoly(c, u, hu, hv) {
    const v = [-u[1], u[0]];
    return [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => [c[0] + u[0] * hu * a + v[0] * hv * b, c[1] + u[1] * hu * a + v[1] * hv * b]);
  }
  // Local frame of a polygon: direction of its longest edge, and the box
  // around it in that frame.
  function polyFrame(poly) {
    let best = 0, u = [1, 0];
    for (let i = 0; i < poly.length; i++) {
      const p = poly[i], q = poly[(i + 1) % poly.length], l = Math.hypot(q[0] - p[0], q[1] - p[1]);
      if (l > best) { best = l; u = [(q[0] - p[0]) / l, (q[1] - p[1]) / l]; }
    }
    const v = [-u[1], u[0]];
    let a0 = Infinity, a1 = -Infinity, b0 = Infinity, b1 = -Infinity;
    for (const p of poly) {
      const a = p[0] * u[0] + p[1] * u[1], b = p[0] * v[0] + p[1] * v[1];
      a0 = Math.min(a0, a); a1 = Math.max(a1, a); b0 = Math.min(b0, b); b1 = Math.max(b1, b);
    }
    const ca = (a0 + a1) / 2, cb = (b0 + b1) / 2;
    return { c: [u[0] * ca + v[0] * cb, u[1] * ca + v[1] * cb], u, v, hu: (a1 - a0) / 2, hv: (b1 - b0) / 2 };
  }

  // ------------------------------------------------------------ indexes
  // Uniform grids, so that "what is near this point" does not scan every
  // lane (big maps have 10 000 lanes and more).
  function gridIndex(cell) {
    const g = new Map();
    return {
      add(item, x0, y0, x1, y1) {
        for (let x = Math.floor(x0 / cell); x <= Math.floor(x1 / cell); x++) {
          for (let y = Math.floor(y0 / cell); y <= Math.floor(y1 / cell); y++) {
            const k = x + "," + y;
            let c = g.get(k); if (!c) g.set(k, (c = [])); c.push(item);
          }
        }
      },
      // Items whose box may come within r of p (each item once).
      near(p, r) {
        const out = new Set();
        for (let x = Math.floor((p[0] - r) / cell); x <= Math.floor((p[0] + r) / cell); x++) {
          for (let y = Math.floor((p[1] - r) / cell); y <= Math.floor((p[1] + r) / cell); y++) {
            const c = g.get(x + "," + y);
            if (c) for (const it of c) out.add(it);
          }
        }
        return out;
      },
    };
  }
  function laneIndex(list, margin) {
    const idx = gridIndex(20);
    for (const l of list) {
      const r = l.width / 2 + (margin || 0);
      for (let i = 1; i < l.points.length; i++) {
        const a = l.points[i - 1], b = l.points[i];
        idx.add(l, Math.min(a[0], b[0]) - r, Math.min(a[1], b[1]) - r, Math.max(a[0], b[0]) + r, Math.max(a[1], b[1]) + r);
      }
    }
    return idx;
  }
  function pointIndex(items, pos) {
    const idx = gridIndex(20);
    for (const it of items) { const p = pos(it); idx.add(it, p[0], p[1], p[0], p[1]); }
    return idx;
  }
  function polyIndex(polys) {
    const idx = gridIndex(20);
    for (const poly of polys) {
      let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
      for (const q of poly) { x0 = Math.min(x0, q[0]); y0 = Math.min(y0, q[1]); x1 = Math.max(x1, q[0]); y1 = Math.max(y1, q[1]); }
      idx.add(poly, x0, y0, x1, y1);
    }
    return idx;
  }

  // ------------------------------------------------------------ elevation
  // Depth given to rail lanes that carry no elevation (old recordings: all
  // rail was subway).
  const LEGACY_RAIL_Z = -12;
  // Bands of lane height above the local ground (metres):
  //   tunnel  z < -4      covered, drawn only as an outline
  //   cut    -4 .. -0.5   open cutting between retaining walls
  //   ground -0.5 .. 0.5
  //   raised  0.5 .. 3    embankment or ramp, earth slopes at the sides
  //   bridge  z >= 3      deck on piers, parapets, shadow on the ground
  const Z_BANDS = [-4, -0.5, 0.5, 3];
  function bandOf(z) {
    if (z < -4) return "tunnel";
    if (z < -0.5) return "cut";
    if (z < 0.5) return "ground";
    if (z < 3) return "raised";
    return "bridge";
  }
  const LAYER_OF = { tunnel: "under", cut: "ground", ground: "ground", raised: "upper", bridge: "upper" };
  function elevationOf(l) {
    const z = l.elevation;
    if (Array.isArray(z) && z.length === l.points.length) return z;
    if (l.kind === "rail") return l.points.map(() => LEGACY_RAIL_Z);
    return null;
  }
  // Split a lane into pieces of one height band each. Every piece has its
  // points, the height at each point, and its distance range s0..s1.
  function splitLane(l) {
    const zs = elevationOf(l);
    const L = polyLength(l.points);
    if (!zs) return [{ lane: l, pts: l.points, zs: null, s0: 0, s1: L, band: "ground", layer: "ground" }];
    // Points with distance and height, with extra points where the height
    // crosses a band limit.
    const q = [{ p: l.points[0], z: zs[0], s: 0 }];
    let s = 0;
    for (let i = 1; i < l.points.length; i++) {
      const a = l.points[i - 1], b = l.points[i], za = zs[i - 1], zb = zs[i];
      const seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      const cuts = [];
      for (const t of Z_BANDS) if ((za - t) * (zb - t) < 0) cuts.push((t - za) / (zb - za));
      cuts.sort((x, y) => x - y);
      for (const u of cuts) q.push({ p: [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u], z: za + (zb - za) * u, s: s + seg * u });
      s += seg;
      q.push({ p: b, z: zb, s });
    }
    // A sunken part of a tunnel lane is covered also above 4 m deep. (A
    // bridge lane is drawn by its height: core links marked as bridges
    // include their ramps, which are embankments where low.)
    const bandAt = (z) => {
      const b = bandOf(z);
      if (l.structure === "tunnel" && b === "cut") return "tunnel";
      return b;
    };
    const pieces = [];
    let cur = null;
    for (let i = 1; i < q.length; i++) {
      if (q[i].s - q[i - 1].s < 1e-9) continue;
      const band = bandAt((q[i].z + q[i - 1].z) / 2);
      if (!cur || cur.band !== band) {
        cur = { lane: l, pts: [q[i - 1].p], zs: [q[i - 1].z], s0: q[i - 1].s, s1: q[i - 1].s, band, layer: LAYER_OF[band] };
        pieces.push(cur);
      }
      cur.pts.push(q[i].p); cur.zs.push(q[i].z); cur.s1 = q[i].s;
    }
    return pieces.length ? pieces : [{ lane: l, pts: l.points, zs, s0: 0, s1: L, band: bandAt(zs[0]), layer: LAYER_OF[bandAt(zs[0])] }];
  }
  // First crossing of polyline a by polyline b: point, distance along a,
  // and the unit direction of b there. Null if they do not cross.
  // Every point where polyline a crosses polyline b, in order along a.
  function polylineHits(a, b) {
    const out = [];
    let sa = 0;
    for (let i = 1; i < a.length; i++) {
      const p = a[i - 1], r = [a[i][0] - p[0], a[i][1] - p[1]], la = Math.hypot(r[0], r[1]);
      for (let j = 1; j < b.length; j++) {
        const q = b[j - 1], s = [b[j][0] - q[0], b[j][1] - q[1]];
        const den = r[0] * s[1] - r[1] * s[0];
        if (Math.abs(den) < 1e-12) continue;
        const t = ((q[0] - p[0]) * s[1] - (q[1] - p[1]) * s[0]) / den;
        const u = ((q[0] - p[0]) * r[1] - (q[1] - p[1]) * r[0]) / den;
        if (t < 0 || t > 1 || u < 0 || u > 1) continue;
        const ls = Math.hypot(s[0], s[1]) || 1;
        const h = { p: [p[0] + r[0] * t, p[1] + r[1] * t], sa: sa + la * t, db: [s[0] / ls, s[1] / ls] };
        // A hit on a shared vertex is found twice: keep one.
        if (!out.some((o) => Math.abs(o.sa - h.sa) < 1e-6)) out.push(h);
      }
      sa += la;
    }
    return out.sort((x, y) => x.sa - y.sa);
  }

  // ------------------------------------------------------------ buildings
  // Shadow offset per metre of height (light from the north-west, as for
  // the other shadows).
  const SHADOW = [0.15, -0.15];
  // Bridge decks are thin and high: a longer, clearer shadow.
  const BRIDGE_SHADOW = [0.4, -0.4];
  const BALLAST_W = 4.0; // ballast top width, metres (sleepers 2.6 m)
  const ROOF = {
    house: ["#8b4a3c", "#5b5f66", "#6e5a4a", "#7d6a5a", "#4e5a4c", "#9a5b42"],
    shop: ["#9a9890", "#8f8c84", "#a6a39a"],
    apartment: ["#b0aca4", "#9d9891", "#bdb6aa", "#a39a8e"],
    office: ["#7f8893", "#8a929c", "#6f7984"],
    industrial: ["#a7a9ab", "#9ea2a6"],
    civic: ["#c2b59b", "#b8a98d"],
    station: ["#9fa7ad"],
    parking: ["#7b7d80"],
    other: ["#a09a90"],
  };
  const AWNING = ["#b23a32", "#2f6b45", "#2a5d9f", "#d0a030", "#6b4f8a", "#333"];
  function makeBuilding(b) {
    const kind = ROOF[b.kind] ? b.kind : "other";
    const poly = b.footprint.map((p) => [p[0], p[1]]);
    const h = Math.max(0, +b.height || 0);
    const rect = poly.length === 4 && isRectangle(poly);
    let roof = b.roof || (kind === "house" ? "gable" : "flat");
    if (roof !== "flat" && !rect) roof = "flat"; // pitched roofs only on rectangles
    const id = b.id | 0;
    const pal = ROOF[kind];
    return {
      id, kind, poly, h, roof, rect, frame: polyFrame(poly), hull: convexHull(poly), name: b.name || "",
      colour: pal[hash(id * 7 + 3) % pal.length], front: b.front || null, auto: !!b.auto,
    };
  }
  function isRectangle(p) {
    for (let i = 0; i < 4; i++) {
      const a = p[i], b = p[(i + 1) % 4], c = p[(i + 2) % 4];
      const u = [b[0] - a[0], b[1] - a[1]], v = [c[0] - b[0], c[1] - b[1]];
      const dot = (u[0] * v[0] + u[1] * v[1]) / ((Math.hypot(u[0], u[1]) * Math.hypot(v[0], v[1])) || 1);
      if (Math.abs(dot) > 0.05) return false;
    }
    return true;
  }
  // Lot sizes by kind: [width, depth, setback, gap, height] ranges.
  const LOTS = {
    house: { w: [9, 13], d: [8, 11], set: [5, 7], gap: [4, 6], h: [6, 8] },
    shop: { w: [7, 14], d: [12, 18], set: [0.6, 0.6], gap: [0.3, 0.3], h: [4, 6] },
    apartment: { w: [16, 28], d: [12, 16], set: [2.5, 4], gap: [3, 3], h: [12, 24] },
    office: { w: [20, 34], d: [18, 26], set: [3, 3], gap: [4, 4], h: [25, 55] },
    industrial: { w: [24, 40], d: [20, 30], set: [6, 6], gap: [6, 6], h: [8, 10] },
    parking: { w: [20, 30], d: [16, 24], set: [1, 1], gap: [2, 2], h: [0, 0] },
  };
  // Decorative buildings along the outer side of sidewalks, where the
  // recording has none. Near transit stops: shops, apartments, offices;
  // near a railway: industry; elsewhere mostly houses.
  function placeBuildings(walks, grid, blocked, postIdx, net, railways, layerAt) {
    const out = [];
    const cell = 30, bgrid = new Map();
    const near = (poly, gap) => {
      const f = polyFrame(poly);
      const r = Math.hypot(f.hu, f.hv);
      const cx = Math.floor(f.c[0] / cell), cy = Math.floor(f.c[1] / cell), k = Math.ceil(r / cell) + 1;
      for (let x = cx - k; x <= cx + k; x++) for (let y = cy - k; y <= cy + k; y++) {
        for (const b of bgrid.get(x + "," + y) || []) if (polysOverlap(poly, b.poly, gap)) return true;
      }
      return false;
    };
    const add = (b) => {
      out.push(b);
      const k = Math.floor(b.frame.c[0] / cell) + "," + Math.floor(b.frame.c[1] / cell);
      let c = bgrid.get(k); if (!c) bgrid.set(k, (c = [])); c.push(b);
    };
    const stopIdx = pointIndex((net.stops || []).map((s) => s.position), (q) => q);
    const blockIdx = polyIndex(blocked);
    const groundRails = railways.filter((r) => r.layer === "ground");
    const rnd = (seed, [a, b]) => a + ((hash(seed) % 1000) / 999) * (b - a);
    const clearOf = (poly, f) => {
      for (let i = -2; i <= 2; i++) for (let j = -2; j <= 2; j++) {
        const p = [f.c[0] + f.u[0] * f.hu * i / 2 + f.v[0] * f.hv * j / 2, f.c[1] + f.u[1] * f.hu * i / 2 + f.v[1] * f.hv * j / 2];
        if (grid.clearance(p) < 0.5) return false;
      }
      const r = Math.hypot(f.hu, f.hv);
      return ![...postIdx.near(f.c, r)].some((q) => pointInPoly(q, poly)) && ![...blockIdx.near(f.c, r + 1)].some((bp) => polysOverlap(poly, bp, 0.5));
    };
    let id = 2e9;
    for (const w of walks) {
      const len = polyLength(w.points);
      if (len < 15) continue;
      for (const side of [1, -1]) {
        let s = 3, k = 0;
        while (s < len - 3 && out.length < 30000) {
          const seed = hash(w.id * 97 + (side > 0 ? 1 : 2)) ^ (k * 2654435761);
          k++;
          const at = pointAt(w.points, Math.min(len, s + 6));
          if (layerAt(w.id, s) !== "ground") { s += 5; continue; }
          const busy = [...stopIdx.near(at.p, 90)].some((q) => Math.hypot(q[0] - at.p[0], q[1] - at.p[1]) < 90);
          const railNear = groundRails.some((r) => nearest(r.pts, at.p).d < 45);
          const u = hash(seed) % 100;
          const kind = railNear ? (u < 70 ? "industrial" : "parking")
            : busy ? (u < 40 ? "shop" : u < 70 ? "apartment" : u < 90 ? "office" : "parking")
            : (u < 82 ? "house" : u < 95 ? "apartment" : "shop");
          const L = LOTS[kind];
          const bw = rnd(seed + 1, L.w), set = rnd(seed + 3, L.set), gap = rnd(seed + 4, L.gap);
          if (s + bw > len - 1) break;
          let placed = false;
          for (const shrink of [1, 0.7]) {
            const bd = rnd(seed + 2, L.d) * shrink;
            const mid = pointAt(w.points, s + bw / 2);
            const n = [-mid.d[1] * side, mid.d[0] * side];
            const off = w.width / 2 + set + bd / 2;
            const c = [mid.p[0] + n[0] * off, mid.p[1] + n[1] * off];
            const poly = rectPoly(c, mid.d, bw / 2, bd / 2);
            const f = polyFrame(poly);
            if (!clearOf(poly, f) || near(poly, kind === "shop" ? 0.2 : 1.5)) continue;
            const h = Math.round(rnd(seed + 5, L.h) * 2) / 2;
            const roof = kind === "house" ? (hash(seed + 6) % 3 === 0 ? "hip" : "gable") : "flat";
            add(makeBuilding({ id: id++, kind, footprint: poly, height: h, roof, front: [-n[0], -n[1]], auto: true }));
            placed = true;
            break;
          }
          s += placed ? bw + gap : 4;
        }
      }
    }
    return out;
  }

  // World box that the canvas shows now (from the current transform), grown
  // by `pad` metres. Used to skip drawing what is off screen.
  function viewBox(ctx, pad) {
    const m = ctx.getTransform && ctx.getTransform();
    const cv = ctx.canvas;
    if (!m || !cv || !m.inverse) return null;
    const inv = m.inverse();
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const [cx, cy] of [[0, 0], [cv.width, 0], [0, cv.height], [cv.width, cv.height]]) {
      const x = inv.a * cx + inv.c * cy + inv.e, y = inv.b * cx + inv.d * cy + inv.f;
      x0 = Math.min(x0, x); x1 = Math.max(x1, x); y0 = Math.min(y0, y); y1 = Math.max(y1, y);
    }
    return [x0 - pad, y0 - pad, x1 + pad, y1 + pad];
  }
  const inBox = (vb, p) => !vb || (p[0] >= vb[0] && p[0] <= vb[2] && p[1] >= vb[1] && p[1] <= vb[3]);
  // True if the polyline `pts` of a prepared item can touch the box. The
  // bounds are kept on the item.
  function inView(vb, item, pts) {
    if (!vb) return true;
    let b = item.bounds;
    if (!b) {
      b = [Infinity, Infinity, -Infinity, -Infinity];
      for (const p of pts) {
        b[0] = Math.min(b[0], p[0]); b[1] = Math.min(b[1], p[1]);
        b[2] = Math.max(b[2], p[0]); b[3] = Math.max(b[3], p[1]);
      }
      item.bounds = b;
    }
    return b[0] <= vb[2] && b[2] >= vb[0] && b[1] <= vb[3] && b[3] >= vb[1];
  }
  function drawBuildings(ctx, prep, o) {
    const vb = viewBox(ctx, 80);
    // Buildings placed as decoration go with the other decoration option.
    const bs = prep.buildings.filter((b) => (!b.auto || o.decor !== false) && inBox(vb, b.frame.c));
    if (!bs.length) return;
    // Shadows first, so no shadow falls on a roof drawn before it.
    ctx.fillStyle = "rgba(0,0,0,0.22)";
    for (const b of bs) {
      if (b.h <= 0.5) continue;
      // A tower would throw its shadow over the whole street: at most 55 m.
      const h = Math.min(b.h, 55);
      if (!b.shadow) b.shadow = convexHull(b.hull.concat(b.hull.map((p) => [p[0] + SHADOW[0] * h, p[1] + SHADOW[1] * h])));
      path(ctx, b.shadow); ctx.closePath(); ctx.fill();
    }
    // Zoomed out: plain footprints (roof detail would be under a pixel).
    if (o.scale < 1.5) {
      for (const b of bs) { ctx.fillStyle = b.kind === "parking" && b.h < 3 ? "#46484c" : b.colour; path(ctx, b.poly); ctx.closePath(); ctx.fill(); }
      return;
    }
    for (const b of bs) drawBuilding(ctx, b, o);
  }
  function shade(hex, k) {
    const n = parseInt(hex.slice(1), 16);
    const c = [(n >> 16) & 255, (n >> 8) & 255, n & 255].map((v) => Math.max(0, Math.min(255, Math.round(v * k))));
    return `rgb(${c[0]},${c[1]},${c[2]})`;
  }
  // Brightness of a roof face with outward normal n (light from the NW).
  function faceLight(n) { return 0.86 + 0.22 * ((-n[0] + n[1]) / Math.SQRT2); }
  function drawBuilding(ctx, b, o) {
    const f = b.frame, col = b.colour;
    const fill = (poly, c) => { ctx.fillStyle = c; path(ctx, poly); ctx.closePath(); ctx.fill(); };
    if (b.kind === "parking" && b.h < 3) {
      // Surface car park: asphalt, 2.7 m x 5.5 m stalls in two rows.
      fill(b.poly, "#46484c");
      drawStalls(ctx, f);
      return;
    }
    if (b.roof === "gable" && b.rect) {
      // Ridge along the long axis; two slopes lit differently.
      const { c, u, v, hu, hv } = f;
      const P = (a, bb) => [c[0] + u[0] * a + v[0] * bb, c[1] + u[1] * a + v[1] * bb];
      fill([P(-hu, 0), P(hu, 0), P(hu, hv), P(-hu, hv)], shade(col, faceLight(v)));
      fill([P(-hu, 0), P(hu, 0), P(hu, -hv), P(-hu, -hv)], shade(col, faceLight([-v[0], -v[1]])));
      stroke(ctx, [P(-hu, 0), P(hu, 0)], shade(col, 0.7), 0.12);
      stroke(ctx, [P(-hu, -hv), P(hu, -hv), P(hu, hv), P(-hu, hv), P(-hu, -hv)], shade(col, 0.75), 0.1);
      drawChimney(ctx, b, P);
      return;
    }
    if (b.roof === "hip" && b.rect) {
      const { c, u, v, hu, hv } = f;
      const P = (a, bb) => [c[0] + u[0] * a + v[0] * bb, c[1] + u[1] * a + v[1] * bb];
      const r = Math.max(0, hu - hv); // ridge half length
      const A = P(-r, 0), B = P(r, 0);
      fill([P(-hu, hv), P(hu, hv), B, A], shade(col, faceLight(v)));
      fill([P(-hu, -hv), P(hu, -hv), B, A], shade(col, faceLight([-v[0], -v[1]])));
      fill([P(hu, -hv), P(hu, hv), B], shade(col, faceLight(u)));
      fill([P(-hu, -hv), P(-hu, hv), A], shade(col, faceLight([-u[0], -u[1]])));
      ctx.strokeStyle = shade(col, 0.7); ctx.lineWidth = 0.1; ctx.setLineDash([]);
      ctx.beginPath();
      for (const q of [P(-hu, hv), P(-hu, -hv)]) { ctx.moveTo(q[0], q[1]); ctx.lineTo(A[0], A[1]); }
      for (const q of [P(hu, hv), P(hu, -hv)]) { ctx.moveTo(q[0], q[1]); ctx.lineTo(B[0], B[1]); }
      ctx.moveTo(A[0], A[1]); ctx.lineTo(B[0], B[1]);
      ctx.stroke();
      drawChimney(ctx, b, P);
      return;
    }
    // Flat roof: parapet, roof membrane, rooftop plant.
    fill(b.poly, shade(col, 0.82));
    const inset = insetPoly(b.poly, Math.min(0.45, Math.min(f.hu, f.hv) * 0.2));
    if (inset) fill(inset, col);
    const { c, u, v, hu, hv } = f;
    const P = (a, bb) => [c[0] + u[0] * a + v[0] * bb, c[1] + u[1] * a + v[1] * bb];
    const box = (a, bb, wa, wb, colour) => {
      const q = [P(a - wa, bb - wb), P(a + wa, bb - wb), P(a + wa, bb + wb), P(a - wa, bb + wb)];
      if (!q.every((p) => pointInPoly(p, b.poly))) return;
      ctx.fillStyle = "rgba(0,0,0,0.25)";
      path(ctx, q.map((p) => [p[0] + 0.25, p[1] - 0.25])); ctx.closePath(); ctx.fill();
      fill(q, colour);
    };
    const hsh = hash(b.id * 13 + 5);
    if (b.kind === "office" || b.kind === "apartment" || b.kind === "civic" || b.kind === "station") {
      // Stair and lift housing.
      box(-hu * 0.25, hv * 0.1, Math.min(3, hu * 0.25), Math.min(2.2, hv * 0.3), shade(col, 0.9));
    }
    if (b.kind === "office") {
      // Glazed edge band.
      stroke(ctx, b.poly.concat([b.poly[0]]), "rgba(120,160,190,0.55)", 0.5);
    }
    if (b.kind === "parking") {
      drawStalls(ctx, { c, u, v, hu: hu - 0.6, hv: hv - 0.6 });
      box(hu * 0.7, hv * 0.6, Math.min(2.5, hu * 0.12), Math.min(2.5, hv * 0.2), "#5a5c60");
      return;
    }
    if (b.kind === "industrial") {
      // Corrugated sheet roof: ribs across the short side.
      ctx.strokeStyle = "rgba(0,0,0,0.12)"; ctx.lineWidth = 0.08; ctx.setLineDash([]);
      ctx.beginPath();
      for (let a = -hu + 1; a < hu - 0.5; a += 1.0) { const p = P(a, -hv + 0.5), q = P(a, hv - 0.5); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); }
      ctx.stroke();
      for (let i = 0; i < 3; i++) box(-hu * 0.6 + i * hu * 0.6, -hv * 0.55, 0.6, 0.6, "#c9cbce");
    } else {
      // Air handling units.
      const n = 1 + (hsh % 3);
      for (let i = 0; i < n; i++) box(hu * (0.15 + 0.22 * i), -hv * 0.35 + (i % 2) * hv * 0.5, Math.min(1.2, hu * 0.08), Math.min(0.8, hv * 0.12), "#d6d8da");
    }
    if (b.kind === "shop" && b.front) {
      // Awning over the shop front, 1.2 m deep.
      const fr = b.front;
      // Front face: the side of the box that faces the street.
      const dv = fr[0] * v[0] + fr[1] * v[1], du = fr[0] * u[0] + fr[1] * u[1];
      const F = Math.abs(dv) >= Math.abs(du)
        ? (a, d) => P(a * hu, Math.sign(dv) * (hv + d)) // a in -1..1 along the front
        : (a, d) => P(Math.sign(du) * (hu + d), a * hv);
      const span = Math.abs(dv) >= Math.abs(du) ? hu : hv, k = (span - 0.4) / span;
      const q = [F(-k, 0), F(k, 0), F(k, 1.2), F(-k, 1.2)];
      fill(q, AWNING[hsh % AWNING.length]);
      ctx.strokeStyle = "rgba(255,255,255,0.35)"; ctx.lineWidth = 0.25; ctx.setLineDash([0.4, 0.4]);
      path(ctx, [F(-k, 1.05), F(k, 1.05)]); ctx.stroke();
      ctx.setLineDash([]);
    }
  }
  function drawChimney(ctx, b, P) {
    if (hash(b.id) % 3 === 0) return;
    const f = b.frame, a = f.hu * 0.45, bb = f.hv * 0.35;
    const q = [P(a - 0.35, bb - 0.35), P(a + 0.35, bb - 0.35), P(a + 0.35, bb + 0.35), P(a - 0.35, bb + 0.35)];
    ctx.fillStyle = "rgba(0,0,0,0.3)";
    path(ctx, q.map((p) => [p[0] + 0.3, p[1] - 0.3])); ctx.closePath(); ctx.fill();
    ctx.fillStyle = "#6d4b3e"; path(ctx, q); ctx.closePath(); ctx.fill();
  }
  function drawStalls(ctx, f) {
    const { c, u, v, hu, hv } = f;
    const P = (a, bb) => [c[0] + u[0] * a + v[0] * bb, c[1] + u[1] * a + v[1] * bb];
    ctx.strokeStyle = "rgba(240,240,232,0.8)"; ctx.lineWidth = 0.1; ctx.setLineDash([]);
    ctx.beginPath();
    // Two rows of stalls (5.5 m deep) on the long sides, aisle between.
    if (hv * 2 >= 11 + 6) {
      for (const sgn of [1, -1]) {
        for (let a = -hu + 0.5; a <= hu - 0.5 + 1e-9; a += 2.7) {
          const p = P(a, sgn * hv), q = P(a, sgn * (hv - 5.5)); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]);
        }
      }
    }
    ctx.stroke();
  }
  // Polygon shrunk by d (convex polygons; null if it vanishes).
  function insetPoly(poly, d) {
    const f = polyFrame(poly);
    if (Math.min(f.hu, f.hv) <= d * 1.5) return null;
    // Scale towards the frame centre: exact for rectangles, close enough
    // for other convex footprints.
    const ku = (f.hu - d) / f.hu, kv = (f.hv - d) / f.hv;
    return poly.map((p) => {
      const dx = p[0] - f.c[0], dy = p[1] - f.c[1];
      const a = dx * f.u[0] + dy * f.u[1], bb = dx * f.v[0] + dy * f.v[1];
      return [f.c[0] + f.u[0] * a * ku + f.v[0] * bb * kv, f.c[1] + f.u[1] * a * ku + f.v[1] * bb * kv];
    });
  }

  const VEHICLE_LANES = new Set(["road", "bus", "bike", "tram", "shared"]);

  // Uniform grid of polyline segments, for "how far is this point from the
  // nearest lane surface".
  function segmentGrid(lanes, cell) {
    const g = new Map();
    for (const l of lanes) {
      for (let i = 1; i < l.points.length; i++) {
        const a = l.points[i - 1], b = l.points[i];
        const x0 = Math.floor(Math.min(a[0], b[0]) / cell) - 1, x1 = Math.floor(Math.max(a[0], b[0]) / cell) + 1;
        const y0 = Math.floor(Math.min(a[1], b[1]) / cell) - 1, y1 = Math.floor(Math.max(a[1], b[1]) / cell) + 1;
        for (let x = x0; x <= x1; x++) for (let y = y0; y <= y1; y++) {
          const k = x + "," + y;
          let c = g.get(k); if (!c) g.set(k, (c = [])); c.push([a, b, l.width / 2]);
        }
      }
    }
    return {
      // Smallest (distance to centre line - half width) over lanes within
      // one cell; Infinity if none is near.
      clearance(p) {
        const c = g.get(Math.floor(p[0] / cell) + "," + Math.floor(p[1] / cell));
        let best = Infinity;
        if (!c) return best;
        for (const [a, b, hw] of c) {
          const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy || 1;
          const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2));
          best = Math.min(best, Math.hypot(p[0] - a[0] - dx * t, p[1] - a[1] - dy * t) - hw);
        }
        return best;
      },
    };
  }

  // ------------------------------------------------------------ prepare
  // Work out markings, arrows and decoration once per recording.
  function prepare(net) {
    const lht = !!net.left_hand_traffic;
    const lanes = net.lanes.filter((l) => l.points.length >= 2);
    const veh = lanes.filter((l) => !l.connector && VEHICLE_LANES.has(l.kind));
    const conns = lanes.filter((l) => l.connector);
    const vehIdx = laneIndex(veh, 1);
    // Height bands of every lane (see Z_BANDS).
    const allPieces = [];
    const piecesById = new Map();
    for (const l of lanes) { const ps = splitLane(l); piecesById.set(l.id, ps); allPieces.push(...ps); }
    const piecesOf = (id) => piecesById.get(id) || [];
    const layerAt = (id, s) => {
      const ps = piecesById.get(id);
      if (!ps || !ps.length) return "ground";
      for (const p of ps) if (s <= p.s1 + 1e-9) return p.layer;
      return ps[ps.length - 1].layer;
    };
    const laneById = new Map(lanes.map((l) => [l.id, l]));
    // Height at distance s along a lane (0 without elevation data).
    const zAt = (id, s) => {
      const l = laneById.get(id), zs = l && elevationOf(l);
      return zs ? interpZ(l.points, zs, s || 0) : 0;
    };
    // Cut a polyline that runs along a lane (an edge line) into the lane's
    // height bands, by distance fraction.
    const splitByLane = (id, pts) => {
      const ps = piecesOf(id);
      if (ps.length <= 1) return [{ pts, layer: ps.length ? ps[0].layer : "ground" }];
      const L = ps[ps.length - 1].s1 || 1, len = polyLength(pts);
      return ps.map((p) => ({ pts: subPolyline(pts, (p.s0 / L) * len, (p.s1 / L) * len), layer: p.layer }));
    };
    // side = +1 is the left edge in the travel direction, -1 the right edge.
    const kerbSide = lht ? 1 : -1;
    const rawLines = [];  // { lane, pts, style }
    const kerbEdges = []; // edges on the kerb side, for street lights
    for (const l of veh) {
      for (const side of [1, -1]) {
        const edge = offsetPolyline(l.points, (side * l.width) / 2);
        const m = pointAt(edge, polyLength(edge) / 2);
        let nb = null;
        for (const o of vehIdx.near(m.p, 1)) {
          if (o === l) continue;
          const q = nearest(o.points, m.p);
          if (!q.inside || Math.abs(q.d - o.width / 2) > 0.3) continue;
          const dot = q.dir[0] * m.d[0] + q.dir[1] * m.d[1];
          if (Math.abs(dot) < 0.95) continue;
          nb = { lane: o, same: dot > 0 };
          break;
        }
        const motor = l.kind === "road" || l.kind === "bus" || l.kind === "shared";
        if (!nb) {
          if (!motor) continue;
          const inset = side * (l.width / 2 - LINE_W / 2 - 0.1);
          if (side === kerbSide) {
            rawLines.push({ lane: l.id, pts: offsetPolyline(l.points, inset), style: "edgeKerb" });
            kerbEdges.push({ lane: l, pts: edge });
          } else {
            // Edge on the centre side with no lane beyond: one-way street
            // or divided road. US: yellow; elsewhere white.
            rawLines.push({ lane: l.id, pts: offsetPolyline(l.points, inset), style: "edgeMedian" });
          }
          continue;
        }
        const o = nb.lane;
        const aBike = l.kind === "bike", bBike = o.kind === "bike";
        if (aBike !== bBike) {
          if (!aBike) {
            rawLines.push({ lane: l.id, pts: edge, style: "bikeSep" });
            if (side === kerbSide) kerbEdges.push({ lane: l, pts: edge, bike: true });
          }
          continue;
        }
        if (l.id > o.id) continue; // each shared edge once
        // A bus lane next to a general lane in the same direction: wide solid
        // white line (MUTCD preferential lane marking).
        if (nb.same && (l.kind === "bus") !== (o.kind === "bus")) rawLines.push({ lane: l.id, pts: edge, style: "busSep" });
        else if (nb.same) rawLines.push({ lane: l.id, pts: edge, style: aBike ? "bikeLane" : "lane" });
        else rawLines.push({ lane: l.id, pts: edge, style: aBike ? "bikeLane" : "centre" });
      }
    }

    // Lines in tunnels are not drawn; lines on bridges go with the deck.
    const lines = [];
    for (const m of rawLines) for (const q of splitByLane(m.lane, m.pts)) if (q.layer !== "under") lines.push({ style: m.style, pts: q.pts, layer: q.layer });

    // Movements out of each lane end, from connectors that start there.
    const outTurns = new Map();
    const connTurn = new Map();
    const endIdx = pointIndex(veh, (l) => endInfo(l.points).p);
    for (const c of conns) {
      const turn = c.turn || geometricTurn(c.points);
      connTurn.set(c.id, turn);
      const s = c.points[0];
      for (const l of endIdx.near(s, 1)) {
        const e = endInfo(l.points).p;
        if (Math.hypot(e[0] - s[0], e[1] - s[1]) > 1.0) continue;
        let set = outTurns.get(l.id);
        if (!set) outTurns.set(l.id, (set = new Set()));
        set.add(turn);
      }
    }

    // Traffic control at each lane end: signal head, stop or yield sign.
    const heads = (net.signals || []).filter((s) => s.controls !== "pedestrian");
    const signs = net.signs || [];
    const headIdx = pointIndex(heads, (h) => h.position);
    const signIdx = pointIndex(signs, (q) => q.position);
    const stops = [];
    const arrows = [];
    for (const l of veh) {
      if (l.kind === "tram" || !outTurns.has(l.id)) continue;
      const e = endInfo(l.points);
      const signal = [...headIdx.near(e.p, 2)].some((h) => Math.hypot(h.position[0] - e.p[0], h.position[1] - e.p[1]) < 2.0);
      let control = signal ? "signal" : null;
      if (!control) {
        for (const sg of signIdx.near(e.p, 13)) {
          if (sg.kind !== "stop" && sg.kind !== "all_way_stop" && sg.kind !== "yield") continue;
          const hd = [Math.cos(sg.heading), Math.sin(sg.heading)];
          if (hd[0] * e.d[0] + hd[1] * e.d[1] < 0.95) continue;
          // The sign must stand abreast of the lane end (within 2 m along
          // the road) and within 12 m across it.
          const dx = sg.position[0] - e.p[0], dy = sg.position[1] - e.p[1];
          const along = dx * e.d[0] + dy * e.d[1], across = Math.abs(-dx * e.d[1] + dy * e.d[0]);
          if (Math.abs(along) > 2.0 || across > 12) continue;
          control = sg.kind === "yield" ? "yield" : "stop";
          break;
        }
      }
      const nx = -e.d[1], ny = e.d[0], hw = l.width / 2 - 0.05;
      if (control) {
        const depth = control === "yield" ? 1.5 * 18 * IN : 18 * IN;
        const c = [e.p[0] - e.d[0] * (depth / 2 + 0.1), e.p[1] - e.d[1] * (depth / 2 + 0.1)];
        stops.push({
          a: [c[0] + nx * hw, c[1] + ny * hw], b: [c[0] - nx * hw, c[1] - ny * hw], d: e.d,
          kind: control === "yield" ? "yield" : "bar", depth, layer: layerAt(l.id, polyLength(l.points)),
        });
      }
      // Turn arrow, its head 6 m before the lane end, on general and bus lanes.
      const len = polyLength(l.points);
      // A lane that allows left, straight and right gets no arrow: the
      // arrow would tell the driver nothing.
      const tt = outTurns.get(l.id);
      const all = tt.has("left") && tt.has("straight") && tt.has("right");
      if ((l.kind === "road" || l.kind === "bus") && len >= 25 && !all) {
        const at = pointAt(l.points, len - 6 - 2.5);
        arrows.push({ p: at.p, d: at.d, turns: [...tt], lht, layer: layerAt(l.id, len - 8.5) });
      }
    }

    // Word and symbol markings along lanes.
    const words = [];
    for (const l of veh) {
      const len = polyLength(l.points);
      if (l.kind === "bus" && len >= 40) {
        for (let s = 12; s < len - 20; s += 80) words.push({ lane: l, at: pointAt(l.points, s), kind: "bus", s, layer: layerAt(l.id, s) });
      }
      if (l.kind === "bike" && len >= 20) {
        for (let s = 8; s < len - 6; s += 50) words.push({ lane: l, at: pointAt(l.points, s), kind: "bike", s, layer: layerAt(l.id, s) });
      }
    }

    // Tram track (in the street) and rail track, standard gauge 1.435 m
    // between the rail heads' inner faces (centre to centre about 1.50 m).
    const rails = [];      // tram, and rail in tunnels (outline only)
    const railways = [];   // rail at or above ground: ballast, sleepers, rails
    for (const l of lanes) {
      if (l.kind === "tram") {
        // By height, as the tram lane surface: in the street, on a bridge
        // (with the deck) or in a tunnel (faint, with the tunnel outline).
        for (const pc of piecesOf(l.id)) {
          rails.push({ kind: "tram", layer: pc.layer, a: offsetPolyline(pc.pts, -0.75), b: offsetPolyline(pc.pts, 0.75), centre: pc.pts, width: l.width });
        }
        continue;
      }
      if (l.kind !== "rail") continue;
      for (const pc of piecesOf(l.id)) {
        if (pc.layer === "under") rails.push({ kind: "rail", centre: pc.pts, width: l.width, a: offsetPolyline(pc.pts, -0.75), b: offsetPolyline(pc.pts, 0.75) });
        else railways.push({ lane: l, pts: pc.pts, zs: pc.zs, layer: pc.layer, a: offsetPolyline(pc.pts, -0.75), b: offsetPolyline(pc.pts, 0.75) });
      }
    }

    // Structure edges: lane edges with no lane beside them, on pieces that
    // are not at ground level. Bridges get parapets, embankments get earth
    // slopes, cuttings get retaining walls. Tunnel ends get portals.
    const structural = lanes.filter((l) => !l.connector && l.kind !== "crosswalk");
    const structIdx = laneIndex(structural.filter((l) => l.kind !== "rail"), 1);
    for (const l of structural) if (l.kind === "rail") structIdx.add(l, ...railBox(l));
    const halfW = (l) => (l.kind === "rail" ? Math.max(l.width, BALLAST_W) : l.width) / 2;
    const structures = [];
    const portals = [];
    for (const l of structural) {
      const ps = piecesOf(l.id);
      if (ps.every((p) => p.band === "ground")) continue;
      for (const side of [1, -1]) {
        const edge = offsetPolyline(l.points, side * halfW(l));
        const m = pointAt(edge, polyLength(edge) / 2);
        const covered = [...structIdx.near(m.p, BALLAST_W)].some((o) => {
          if (o === l) return false;
          const q = nearest(o.points, m.p);
          if (!q.inside || Math.abs(q.d - halfW(o)) > 0.3) return false;
          return Math.abs(q.dir[0] * m.d[0] + q.dir[1] * m.d[1]) > 0.95;
        });
        if (covered) continue;
        for (const pc of ps) {
          if (pc.band === "ground" || pc.band === "tunnel") continue;
          structures.push({ band: pc.band, layer: pc.layer, side, lane: l, pts: offsetPolyline(pc.pts, side * halfW(l)), zs: pc.zs });
        }
      }
      for (let i = 1; i < ps.length; i++) {
        const a = ps[i - 1], b = ps[i];
        if ((a.band === "tunnel") === (b.band === "tunnel")) continue;
        const at = pointAt(l.points, a.s1);
        // into = +1: the tunnel is ahead in the lane direction.
        portals.push({ p: at.p, d: at.d, w: 2 * halfW(l), into: b.band === "tunnel" ? 1 : -1 });
      }
    }

    // Level crossings: a rail at ground level that crosses a lane at ground
    // level.
    const levelCrossings = [];
    const crossedBy = lanes.filter((l) => l.kind !== "rail" && l.kind !== "tram" && !l.connector);
    for (const rw of railways) {
      if (rw.layer !== "ground") continue;
      for (const l of crossedBy) {
        for (const pc of piecesOf(l.id)) {
          if (pc.layer !== "ground") continue;
          for (const hit of polylineHits(pc.pts, rw.pts)) {
            const sx = pc.s0 + hit.sa;
            const ld = pointAt(l.points, sx).d;
            const sin = Math.abs(ld[0] * hit.db[1] - ld[1] * hit.db[0]);
            if (sin < 0.3) continue; // nearly parallel: not a crossing
            levelCrossings.push({ lane: l, rail: rw, p: hit.p, s: sx, d: ld, rd: hit.db, sin });
          }
        }
      }
    }
    // Approach treatment for each road approach (one direction of travel):
    // stop line 20 ft (6.1 m) before the nearest rail (MUTCD 8B.28: 8 ft
    // before the gate and at least 15 ft from the rail), gate 12 ft
    // (3.7 m) before the rail, crossbuck and flashing lights on the gate
    // post at the kerb, RXR marking ahead (Figure 8B-6; its distance from
    // the crossing here is approximate).
    const xings = [];
    const groups = [];
    // One group per approach: lanes in the same direction that cross the
    // same tracks. Along one lane, rail hits less than 15 m apart (parallel
    // tracks) are one crossing, and the first hit of each crossing is kept.
    // prevS is where the lane leaves the crossing before it (0 if none): the
    // approach treatment must lie after it.
    const hitsByLane = new Map();
    for (const c of levelCrossings) {
      if (!(c.lane.kind === "road" || c.lane.kind === "bus" || c.lane.kind === "shared")) continue;
      if (!hitsByLane.has(c.lane.id)) hitsByLane.set(c.lane.id, []);
      hitsByLane.get(c.lane.id).push(c);
    }
    const approaches = [];
    for (const hs of hitsByLane.values()) {
      hs.sort((a, b) => a.s - b.s);
      let last = null;
      for (const c of hs) {
        if (last && c.s - last.s < 15) { last = c; continue; }
        c.prevS = last ? last.s + 2 : 0;
        approaches.push(c);
        last = c;
      }
    }
    for (const c of approaches) {
      const g = groups.find((q) => q.d[0] * c.d[0] + q.d[1] * c.d[1] > 0.9 && Math.hypot(q.p[0] - c.p[0], q.p[1] - c.p[1]) < 15);
      if (g) g.items.push(c);
      else groups.push({ rail: c.rail, d: c.d, p: c.p, items: [c] });
    }
    const kerbN = (d) => (lht ? [-d[1], d[0]] : [d[1], -d[0]]);
    const extraSigns = [];
    let signId = 1e9;
    for (const g of groups) {
      const d = g.d, n = kerbN(d);
      // Lanes ordered from the kerb out.
      g.items.sort((a, b) => ((b.p[0] - a.p[0]) * n[0] + (b.p[1] - a.p[1]) * n[1]));
      const kerb = g.items[0], far = g.items[g.items.length - 1];
      const nearRail = (0.75 + 0.04) / kerb.sin;
      const sGate = kerb.s - nearRail - 3.7;
      const barStops = [];
      for (const c of g.items) {
        const ss = c.s - nearRail - 6.1;
        if (ss < c.prevS + 1) continue;
        const at = pointAt(c.lane.points, ss);
        const nx = -at.d[1], ny = at.d[0], hw = c.lane.width / 2 - 0.05;
        stops.push({ a: [at.p[0] + nx * hw, at.p[1] + ny * hw], b: [at.p[0] - nx * hw, at.p[1] - ny * hw], d: at.d, kind: "bar", depth: 24 * IN, layer: "ground" });
        const sx = ss - 25; // RXR: nearest transverse line 25 m before the stop line
        if (sx - 15.24 >= c.prevS + 2) barStops.push({ lane: c.lane, s: sx });
      }
      if (sGate < kerb.prevS + 0.5) continue;
      const gp = pointAt(kerb.lane.points, sGate);
      const post = [gp.p[0] + n[0] * (kerb.lane.width / 2 + 0.6), gp.p[1] + n[1] * (kerb.lane.width / 2 + 0.6)];
      const farAt = pointAt(far.lane.points, Math.max(0, far.s - nearRail - 3.7)).p;
      const reach = (farAt[0] - post[0]) * -n[0] + (farAt[1] - post[1]) * -n[1] + far.lane.width / 2 - 0.3;
      xings.push({ post, d: gp.d, n, arm: Math.max(2, reach), rail: g.rail, p: g.p, rxr: barStops });
      extraSigns.push({ id: signId++, kind: "railway_crossing", position: [post[0] + n[0] * 0.5, post[1] + n[1] * 0.5], heading: Math.atan2(d[1], d[0]), derived: true });
    }
    // Lanes that the rail crosses get a crossing panel under the rails.
    const panels = levelCrossings.map((c) => ({ p: c.p, rd: c.rd, w: c.lane.width / c.sin, depth: 2.6 }));

    // Decoration: street trees on the outer side of sidewalks, street lights
    // at the kerb, bus shelters, rail platforms, subway entrances,
    // buildings.
    const surface = lanes.filter((l) => l.kind !== "rail");
    for (const rw of railways) surface.push({ points: rw.pts, width: BALLAST_W + 1 });
    const grid = segmentGrid(surface, 10);
    const walks = lanes.filter((l) => l.kind === "sidewalk");
    const walkIdx = laneIndex(walks, 0);
    const onWalk = (p) => onAny(walkIdx.near(p, 0.5), p);
    const groundAt = (id, s) => layerAt(id, s) === "ground";
    const lights = [];
    for (const k of kerbEdges) {
      if (k.bike) continue;
      const len = polyLength(k.pts);
      if (len < 30) continue;
      for (let s = 15; s <= len - 10; s += 30) {
        if (!groundAt(k.lane.id, s)) continue;
        const at = pointAt(k.pts, s);
        const out = lht ? [-at.d[1], at.d[0]] : [at.d[1], -at.d[0]];
        const p = [at.p[0] + out[0] * 0.5, at.p[1] + out[1] * 0.5];
        // Never on a carriageway or crossing: on grass, or on a sidewalk.
        if (grid.clearance(p) < 0 && !onWalk(p)) continue;
        lights.push({ p, toward: [-out[0], -out[1]] });
      }
    }
    const shelters = [];
    const entrances = [];
    for (const st of net.stops || []) {
      if (st.kind === "rail") continue;
      let best = null;
      for (const w of walkIdx.near(st.position, 40)) {
        const q = nearest(w.points, st.position);
        if (q.d < (st.kind === "subway" ? 40 : 12) && (!best || q.d < best.q.d)) best = { w, q };
      }
      if (!best) continue;
      const { w, q } = best;
      // Outer side of the sidewalk: away from the stop.
      let n = [-q.dir[1], q.dir[0]];
      if ((st.position[0] - q.at[0]) * n[0] + (st.position[1] - q.at[1]) * n[1] > 0) n = [-n[0], -n[1]];
      if (st.kind === "subway") {
        // Stair entrance, 2.8 m x 6.4 m, beside the sidewalk on the side
        // away from the road.
        const off = w.width / 2 + 1.6;
        const cands = [n, [-n[0], -n[1]]].map((m) => ({ m, p: [q.at[0] + m[0] * off, q.at[1] + m[1] * off] }));
        cands.forEach((c) => (c.cl = grid.clearance(c.p)));
        cands.sort((a, b) => b.cl - a.cl);
        if (cands[0].cl < 1.5) continue;
        entrances.push({ p: cands[0].p, d: q.dir, n: cands[0].m, name: st.name || "" });
        continue;
      }
      const p = [q.at[0] + n[0] * (w.width / 2 + 0.9), q.at[1] + n[1] * (w.width / 2 + 0.9)];
      if (grid.clearance(p) < 0.8) continue;
      shelters.push({ p, d: q.dir, n, kind: st.kind });
    }
    // Rail platforms: 200 m long (or the length of the track there), 4.5 m
    // wide, edge 1.7 m from the track centre, on the side of the stop.
    const platforms = [];
    for (const st of net.stops || []) {
      if (st.kind !== "rail") continue;
      let best = null;
      for (const rw of railways) {
        const q = nearest(rw.pts, st.position);
        if (q.d < 15 && (!best || q.d < best.q.d)) best = { rw, q };
      }
      if (!best) continue;
      const { rw, q } = best;
      let n = [-q.dir[1], q.dir[0]];
      const off = (st.position[0] - q.at[0]) * n[0] + (st.position[1] - q.at[1]) * n[1];
      if (off < -0.5 || (Math.abs(off) <= 0.5 && !lht)) n = [-n[0], -n[1]];
      const len = Math.min(200, polyLength(rw.pts));
      const W = 4.5, edge = 1.7;
      const c = [q.at[0] + n[0] * (edge + W / 2), q.at[1] + n[1] * (edge + W / 2)];
      platforms.push({ poly: rectPoly(c, q.dir, len / 2, W / 2), c, u: q.dir, n, len, W, name: st.name || "", layer: rw.layer || "ground" });
    }

    // Buildings: from the network, or (decoration) along the sidewalks.
    const blocked = [
      ...shelters.map((s) => rectPoly(s.p, s.d, 2.2, 1.0)),
      ...entrances.map((e) => rectPoly(e.p, e.d, 3.2, 1.4)),
      ...platforms.map((p) => p.poly),
    ];
    const posts = [...(net.signs || []).map((q) => q.position), ...extraSigns.map((q) => q.position),
      ...(net.signals || []).map((q) => q.position), ...lights.map((q) => q.p)];
    const buildings = (net.buildings || []).filter((b) => b.footprint && b.footprint.length >= 3).map((b) => makeBuilding(b));
    const postIdx = pointIndex(posts, (q) => q);
    const autoBuildings = buildings.length ? [] : placeBuildings(walks, grid, blocked, postIdx, net, railways, layerAt);

    const trees = [];
    const parkBox = [Infinity, Infinity, -Infinity, -Infinity]; // near the roads
    for (const l of lanes) for (const p of l.points) {
      parkBox[0] = Math.min(parkBox[0], p[0] - 60); parkBox[1] = Math.min(parkBox[1], p[1] - 60);
      parkBox[2] = Math.max(parkBox[2], p[0] + 60); parkBox[3] = Math.max(parkBox[3], p[1] + 60);
    }
    const treeGrid = new Map();
    const tooCloseToTree = (p, r) => {
      const cx = Math.floor(p[0] / 8), cy = Math.floor(p[1] / 8);
      for (let x = cx - 1; x <= cx + 1; x++) for (let y = cy - 1; y <= cy + 1; y++) {
        for (const t of treeGrid.get(x + "," + y) || []) if (Math.hypot(t.p[0] - p[0], t.p[1] - p[1]) < t.r + r + 0.5) return true;
      }
      return false;
    };
    const solidIdx = polyIndex([...blocked, ...buildings.map((b) => b.hull), ...autoBuildings.map((b) => b.hull)]);
    for (const w of walks) {
      const len = polyLength(w.points);
      if (len < 20) continue;
      for (let s = 8; s <= len - 8; s += 11) {
        if (!groundAt(w.id, s)) continue;
        const at = pointAt(w.points, s);
        const n = [-at.d[1], at.d[0]];
        for (const side of [1, -1]) {
          const r = 2.2 + (hash(w.id * 1000 + Math.round(s)) % 9) * 0.12;
          const off = w.width / 2 + r * 0.85 + 0.75;
          const p = [at.p[0] + n[0] * side * off, at.p[1] + n[1] * side * off];
          // Keep the crown clear of every lane, path and crossing.
          if (grid.clearance(p) < r * 0.85 + 0.5) continue;
          if (tooCloseToTree(p, r)) continue;
          // Keep signs, signal heads and light poles in the open.
          if ([...postIdx.near(p, r + 0.4)].some((q) => Math.hypot(q[0] - p[0], q[1] - p[1]) < r + 0.4)) continue;
          // Not on a building, shelter, platform or stair.
          const crown = rectPoly(p, [1, 0], r * 0.8, r * 0.8);
          if ([...solidIdx.near(p, r + 0.3)].some((poly) => polysOverlap(crown, poly, 0.3))) continue;
          const t = { p, r, shade: hash(w.id * 31 + Math.round(s) * 7 + side + 2) % 3 };
          trees.push(t);
          const k = Math.floor(p[0] / 8) + "," + Math.floor(p[1] / 8);
          let c = treeGrid.get(k); if (!c) treeGrid.set(k, (c = [])); c.push(t);
        }
      }
    }
    // Trees in the parks of the network.
    for (const g of net.grounds || []) {
      if (g.kind !== "park" || g.polygon.length < 3) continue;
      const xs = g.polygon.map((p) => p[0]), ys = g.polygon.map((p) => p[1]);
      const y0 = Math.max(Math.min(...ys), parkBox[1]), y1 = Math.min(Math.max(...ys), parkBox[3]);
      const x0 = Math.max(Math.min(...xs), parkBox[0]), x1 = Math.min(Math.max(...xs), parkBox[2]);
      const water = (p) => (net.grounds || []).some((w) => w.kind === "water" && pointInPoly(p, w.polygon));
      for (let y = y0, k = 0; y < y1; y += 9) for (let x = x0; x < x1; x += 9, k++) {
        const h = hash(k * 7919 + Math.round(x0));
        if (h % 100 < 35) continue;
        const r = 2.4 + (h >>> 8) % 100 / 60;
        const p = [x + (h >>> 14) % 100 / 14, y + (h >>> 21) % 100 / 14];
        if (!pointInPoly(p, g.polygon) || water(p) || grid.clearance(p) < r + 0.3) continue;
        if ([...solidIdx.near(p, r)].some((poly) => polysOverlap(rectPoly(p, [1, 0], r * 0.8, r * 0.8), poly, 0.3))) continue;
        trees.push({ p, r, shade: h % 3 });
      }
    }
    // Crosswalk paint only on the carriageway: cut off the ends that lie on
    // a sidewalk (the recording often runs a crossing from sidewalk centre
    // to sidewalk centre).
    const crossings = [];
    for (const l of lanes) {
      if (l.kind !== "crosswalk") continue;
      const len = polyLength(l.points);
      let s0 = 0, s1 = len;
      while (s0 < len && onWalk(pointAt(l.points, s0).p)) s0 += 0.1;
      while (s1 > s0 && onWalk(pointAt(l.points, s1).p)) s1 -= 0.1;
      if (s1 - s0 < 0.5) continue;
      crossings.push({ lane: l, pts: subPolyline(l.points, s0, s1), layer: layerAt(l.id, (s0 + s1) / 2) });
    }
    return {
      lines, stops, arrows, words, rails, railways, crossings, trees, lights, shelters, entrances, platforms,
      structures, portals, xings, panels, extraSigns, buildings: buildings.concat(autoBuildings), lht, connTurn,
      parked: lanes.flatMap(parkedVehicles),
      pieces: allPieces, zAt, layerAt,
    };
  }
  function railBox(l) {
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const q of l.points) { x0 = Math.min(x0, q[0]); y0 = Math.min(y0, q[1]); x1 = Math.max(x1, q[0]); y1 = Math.max(y1, q[1]); }
    const r = BALLAST_W;
    return [x0 - r, y0 - r, x1 + r, y1 + r];
  }
  function onAny(walks, p) {
    for (const w of walks) if (nearest(w.points, p).d <= w.width / 2) return true;
    return false;
  }

  // ------------------------------------------------------------ drawing helpers
  function path(ctx, pts) {
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
  }
  function stroke(ctx, pts, colour, width, dash, cap) {
    ctx.strokeStyle = colour;
    ctx.lineWidth = width;
    ctx.lineCap = cap || "butt";
    ctx.setLineDash(dash || []);
    path(ctx, pts);
    ctx.stroke();
  }
  function roundRect(ctx, x, y, w, h, r) {
    r = Math.max(0, Math.min(r, w / 2, h / 2));
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.lineTo(x + w - r, y);
    ctx.arcTo(x + w, y, x + w, y + r, r);
    ctx.lineTo(x + w, y + h - r);
    ctx.arcTo(x + w, y + h, x + w - r, y + h, r);
    ctx.lineTo(x + r, y + h);
    ctx.arcTo(x, y + h, x, y + h - r, r);
    ctx.lineTo(x, y + r);
    ctx.arcTo(x, y, x + r, y, r);
    ctx.closePath();
  }
  function circle(ctx, x, y, r) { ctx.beginPath(); ctx.arc(x, y, r, 0, Math.PI * 2); }
  // Text in world units, upright in the local frame (y up), so the text is
  // flipped for the y-up canvas.
  function text(ctx, s, x, y, height, colour, opts) {
    opts = opts || {};
    ctx.save();
    ctx.translate(x, y);
    const k = height / 72; // cap height of Arial is about 0.72 em
    ctx.scale(k * (opts.stretch || 1), -k);
    ctx.font = `${opts.weight || "bold"} 100px Arial, Helvetica, sans-serif`;
    ctx.textAlign = "center";
    ctx.textBaseline = "alphabetic";
    ctx.fillStyle = colour;
    ctx.fillText(s, 0, 36); // baseline half a cap height below the centre
    ctx.restore();
  }
  // A double line: two lines of width LINE_W with a LINE_W gap (MUTCD: the
  // gap should not exceed twice the line width).
  function doubleLine(ctx, pts, colour) {
    for (const s of [-LINE_W, LINE_W]) stroke(ctx, offsetPolyline(pts, s), colour, LINE_W);
  }

  // ------------------------------------------------------------ network
  const LANE_FILL = { road: PAL.asphalt, bus: PAL.busLane, bike: PAL.bikeLane, tram: PAL.tramBed };
  // Lane surfaces and markings of one layer ("ground" or "upper").
  function drawSurface(ctx, net, prep, o, layer) {
    const px = o.px;
    const us = o.region !== "intl";
    const vb = viewBox(ctx, 12); // wider than half of any lane or marking
    const pcs = prep.pieces.filter((p) => p.layer === layer && p.pts.length >= 2 && inView(vb, p, p.pts));
    for (const p of pcs) {
      if (p.lane.kind !== "sidewalk" && p.lane.kind !== "shared") continue;
      stroke(ctx, p.pts, PAL.kerb, p.lane.width + 0.3, [], "round");
    }
    for (const p of pcs) {
      if (p.lane.kind !== "sidewalk" && p.lane.kind !== "shared") continue;
      stroke(ctx, p.pts, p.lane.kind === "shared" ? "#b0a58c" : PAL.sidewalk, p.lane.width, [], "round");
    }
    for (const rw of prep.railways) if (rw.layer === layer) drawRailBed(ctx, rw, o);
    for (const p of pcs) {
      if (!p.lane.connector) continue;
      stroke(ctx, p.pts, PAL.asphaltJunction, p.lane.width + 0.6, [], "round");
    }
    if (layer === "ground") {
      for (const j of net.junctions || []) {
        if (j.polygon.length < 3) continue;
        ctx.fillStyle = PAL.asphaltJunction;
        path(ctx, j.polygon); ctx.closePath(); ctx.fill();
      }
    }
    for (const p of pcs) {
      if (p.lane.connector) continue;
      const c = LANE_FILL[p.lane.kind];
      if (c) stroke(ctx, p.pts, c, p.lane.width + 0.02, [], "butt");
    }
    for (const c of prep.crossings || []) {
      if (c.layer !== layer || !inView(vb, c, c.pts)) continue;
      const l = c.lane, pts = c.pts;
      stroke(ctx, pts, PAL.asphalt, l.width, [], "butt");
      if (l.crossing === "zebra" || l.crossing == null) {
        // Continental bars 24 in wide with 24 in gaps, parallel to traffic.
        stroke(ctx, pts, PAL.white, Math.max(0, l.width - 0.1), [24 * IN, 24 * IN]);
      } else if (l.crossing === "signalised") {
        for (const s of [1, -1]) {
          const e = offsetPolyline(pts, s * (l.width / 2 - 6 * IN));
          if (us) stroke(ctx, e, PAL.white, 12 * IN); // transverse lines 12 in
          else stroke(ctx, e, PAL.white, 0.2, [0.5, 0.5]);
        }
      }
      // Uncontrolled crossings are unmarked.
    }
    if (layer === "ground") {
      // Level crossing panels: concrete between and beside the rails.
      for (const pn of prep.panels) {
        const u = pn.rd, c = pn.p;
        ctx.fillStyle = "#8d8b85";
        path(ctx, rectPoly(c, u, pn.w / 2, pn.depth / 2)); ctx.closePath(); ctx.fill();
        ctx.strokeStyle = "rgba(0,0,0,0.25)"; ctx.lineWidth = 0.05; ctx.setLineDash([]);
        path(ctx, rectPoly(c, u, pn.w / 2, pn.depth / 2)); ctx.closePath(); ctx.stroke();
      }
    }
    if (o.scale > 1.2) {
      for (const m of prep.lines) {
        if (m.layer !== layer || !inView(vb, m, m.pts)) continue;
        switch (m.style) {
          case "lane": stroke(ctx, m.pts, PAL.white, LINE_W, us ? [10 * FT, 30 * FT] : [3, 6]); break;
          case "bikeLane": stroke(ctx, m.pts, PAL.white, LINE_W * 0.7, [3 * FT, 9 * FT]); break;
          case "edgeKerb": stroke(ctx, m.pts, PAL.white, LINE_W); break;
          case "edgeMedian": stroke(ctx, m.pts, us ? PAL.yellow : PAL.white, LINE_W); break;
          case "bikeSep": // wide solid line (twice the normal width)
          case "busSep": stroke(ctx, m.pts, PAL.white, 2 * LINE_W); break;
          case "centre":
            if (us) doubleLine(ctx, m.pts, PAL.yellow);
            else stroke(ctx, m.pts, PAL.white, LINE_W);
            break;
        }
      }
      for (const s of prep.stops) {
        if ((s.layer || "ground") !== layer || !inView(vb, s, [s.a, s.b])) continue;
        if (s.kind === "bar") stroke(ctx, [s.a, s.b], PAL.white, s.depth);
        else drawYieldLine(ctx, s);
      }
    }
    if (o.scale > 2.5) {
      for (const a of prep.arrows) if ((a.layer || "ground") === layer) drawArrow(ctx, a, PAL.white);
      for (const w of prep.words) {
        if ((w.layer || "ground") !== layer || !inBox(vb, w.at.p)) continue;
        if (w.kind === "bus") drawBusWords(ctx, w, us);
        else drawBikeSymbol(ctx, w);
      }
      if (layer === "ground" && us) for (const x of prep.xings) for (const r of x.rxr) drawRxr(ctx, r);
    }
    for (const r of prep.rails) {
      if (r.kind !== "tram" || (r.layer || "ground") !== layer || !inView(vb, r, r.centre)) continue;
      stroke(ctx, r.a, "rgba(0,0,0,0.35)", 0.25);
      stroke(ctx, r.b, "rgba(0,0,0,0.35)", 0.25);
      const w = Math.max(0.1, 0.8 * px);
      stroke(ctx, r.a, PAL.rail, w);
      stroke(ctx, r.b, PAL.rail, w);
    }
    for (const rw of prep.railways) if (rw.layer === layer) drawRailRails(ctx, rw, o);
    if (o.showGuides) {
      for (const p of pcs) {
        if (!p.lane.connector) continue;
        stroke(ctx, p.pts, "rgba(255,255,255,0.18)", Math.max(0.08, px), [], "round");
      }
    }
    ctx.setLineDash([]);
  }

  // Ground level: tunnels (outline), lanes, markings, cuttings, platforms,
  // buildings and decoration. Bridges come later, in drawUpper.
  function drawNetwork(ctx, net, prep, o) {
    ctx.save();
    ctx.lineJoin = "round";
    for (const g of net.grounds || []) {
      if (g.polygon.length < 3) continue;
      ctx.fillStyle = GROUND[g.kind] || GROUND.other;
      path(ctx, g.polygon); ctx.closePath(); ctx.fill();
    }
    if (o.showUnder) {
      for (const r of prep.rails) {
        const tram = r.kind === "tram";
        if (tram && r.layer !== "under") continue;
        // Tram tunnels get their outline with the other lanes (below).
        if (!tram) for (const s of [-1, 1]) stroke(ctx, offsetPolyline(r.centre, (s * (r.width + 1)) / 2), PAL.tunnel, 0.25, [2, 2]);
        ctx.globalAlpha = 0.45;
        const w = Math.max(0.1, 0.8 * o.px);
        stroke(ctx, r.a, PAL.rail, w);
        stroke(ctx, r.b, PAL.rail, w);
        ctx.globalAlpha = 1;
      }
      for (const p of prep.pieces) {
        if (p.layer !== "under" || p.lane.kind === "rail" || p.lane.connector) continue;
        for (const s of [-1, 1]) stroke(ctx, offsetPolyline(p.pts, (s * p.lane.width) / 2), PAL.tunnel, 0.2, [2, 2]);
      }
    }
    drawSurface(ctx, net, prep, o, "ground");
    if (o.decor !== false) drawParked(ctx, prep, o);
    drawCuttings(ctx, prep, o);
    for (const pf of prep.platforms) if (pf.layer !== "upper") drawPlatform(ctx, pf, o);
    for (const e of prep.entrances) drawEntrance(ctx, e);
    drawBuildings(ctx, prep, o);
    if (o.decor) drawDecor(ctx, prep, o);
    ctx.restore();
  }

  // Raised roads, ramps and bridges: their shadows on the ground, earth
  // slopes, the deck, markings and parapets. Draw after the agents at
  // ground level and before the agents on top.
  function hasUpper(net, prep) {
    return prep.pieces.some((p) => p.layer === "upper") || prep.railways.some((r) => r.layer === "upper") ||
      prep.platforms.some((p) => p.layer === "upper") || (net.signs || []).some((s) => levelOfZ(s.z) === "upper");
  }
  function drawUpper(ctx, net, prep, o) {
    const vb = viewBox(ctx, 40); // shadows and slopes reach past the edge
    const up = prep.pieces.filter((p) => p.layer === "upper" && p.pts.length >= 2 && inView(vb, p, p.pts));
    const rup = prep.railways.filter((r) => r.layer === "upper" && inView(vb, r, r.pts));
    const pup = prep.platforms.filter((pf) => pf.layer === "upper" && inView(vb, pf, pf.poly));
    const structures = prep.structures.filter((s) => inView(vb, s, s.pts));
    if (!up.length && !rup.length && !pup.length) return;
    ctx.save();
    ctx.lineJoin = "round";
    // One shadow path, filled once, so that overlaps do not darken twice.
    ctx.fillStyle = "rgba(0,0,0,0.25)";
    ctx.beginPath();
    for (const p of up) {
      if (p.band !== "bridge" || p.lane.connector && p.lane.kind === "sidewalk") continue;
      const w = (p.lane.kind === "rail" ? BALLAST_W : p.lane.width) / 2 + 0.4;
      const l = offsetPolyline(p.pts, w), r = offsetPolyline(p.pts, -w);
      const sh = (q, i) => [q[0] + BRIDGE_SHADOW[0] * p.zs[i], q[1] + BRIDGE_SHADOW[1] * p.zs[i]];
      const ring = l.map(sh).concat(r.map(sh).reverse());
      ctx.moveTo(ring[0][0], ring[0][1]);
      for (let i = 1; i < ring.length; i++) ctx.lineTo(ring[i][0], ring[i][1]);
      ctx.closePath();
    }
    ctx.fill("nonzero");
    // Embankment slopes (1.5 horizontal to 1 vertical) at raised edges.
    for (const s of structures) if (s.band === "raised") drawSlope(ctx, s, o);
    // Deck edge: concrete fascia under the parapet.
    for (const s of structures) {
      if (s.band !== "bridge") continue;
      stroke(ctx, offsetPolyline(s.pts, s.side * 0.35), "#9c988e", 0.7);
    }
    drawSurface(ctx, net, prep, o, "upper");
    for (const pf of pup) drawPlatform(ctx, pf, o); // elevated station
    // Parapets: 0.35 m concrete walls on bridge edges, kerbs on ramps.
    for (const s of structures) {
      if (s.band === "bridge") {
        stroke(ctx, offsetPolyline(s.pts, s.side * 0.2), "#55534e", 0.45);
        stroke(ctx, offsetPolyline(s.pts, s.side * 0.2), "#dcd8ce", 0.31);
      } else if (s.band === "raised") {
        stroke(ctx, offsetPolyline(s.pts, s.side * 0.1), PAL.kerb, 0.2);
      }
    }
    if (o.scale > 4) for (const s of structures) if (s.layer === "upper") drawGrade(ctx, s);
    ctx.restore();
  }

  function drawSlope(ctx, s, o) {
    const zs = s.zs, pts = s.pts;
    const outer = pts.map((p, i) => {
      const n = normalAt(pts, i);
      const w = Math.min(4.5, 1.5 * Math.max(0, zs[i]));
      return [p[0] + n[0] * s.side * w, p[1] + n[1] * s.side * w];
    });
    ctx.fillStyle = "#56704a";
    path(ctx, pts.concat(outer.slice().reverse())); ctx.closePath(); ctx.fill();
    if (o.scale < 2) return;
    // Slope hatching: ticks from the top edge, long and short in turn.
    ctx.strokeStyle = "rgba(30,45,25,0.55)"; ctx.lineWidth = 0.08; ctx.setLineDash([]);
    ctx.beginPath();
    const L = polyLength(pts);
    let k = 0;
    for (let d = 0.5; d < L; d += 1.0, k++) {
      const a = pointAt(pts, d), z = interpZ(pts, zs, d);
      const w = Math.min(4.5, 1.5 * Math.max(0, z)) * (k % 2 ? 0.5 : 0.9);
      if (w < 0.2) continue;
      const n = [-a.d[1] * s.side, a.d[0] * s.side];
      ctx.moveTo(a.p[0], a.p[1]); ctx.lineTo(a.p[0] + n[0] * w, a.p[1] + n[1] * w);
    }
    ctx.stroke();
  }
  function normalAt(pts, i) {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)];
    const l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return [-(b[1] - a[1]) / l, (b[0] - a[0]) / l];
  }
  function interpZ(pts, zs, s) {
    let acc = 0;
    for (let i = 1; i < pts.length; i++) {
      const seg = Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
      if (s <= acc + seg) return zs[i - 1] + (zs[i] - zs[i - 1]) * (seg > 0 ? (s - acc) / seg : 0);
      acc += seg;
    }
    return zs[zs.length - 1];
  }
  // Grade label ("6 %") with an arrow pointing uphill, beside a sloped
  // structure edge. Only where the grade is 2 % or more.
  function drawGrade(ctx, s) {
    const L = polyLength(s.pts);
    if (L < 12) return;
    const g = (s.zs[s.zs.length - 1] - s.zs[0]) / L;
    if (Math.abs(g) < 0.02) return;
    const a = pointAt(s.pts, L / 2);
    const up = g > 0 ? a.d : [-a.d[0], -a.d[1]];
    const n = [-a.d[1] * s.side, a.d[0] * s.side];
    const z = interpZ(s.pts, s.zs, L / 2);
    const off = s.band === "raised" ? Math.min(4.5, 1.5 * Math.max(0, z)) + 1.2 : 1.4;
    const c = [a.p[0] + n[0] * off, a.p[1] + n[1] * off];
    ctx.save();
    ctx.translate(c[0], c[1]);
    ctx.fillStyle = "rgba(20,20,20,0.65)";
    roundRect(ctx, -1.9, -0.65, 3.8, 1.3, 0.3); ctx.fill();
    text(ctx, `${Math.round(Math.abs(g) * 100)}%`, -0.55, 0, 0.7, "#fff");
    // Arrow pointing uphill.
    ctx.translate(1.1, 0);
    ctx.rotate(Math.atan2(up[1], up[0]));
    ctx.fillStyle = "#fff";
    ctx.beginPath(); ctx.moveTo(0.45, 0); ctx.lineTo(-0.25, 0.32); ctx.lineTo(-0.25, -0.32); ctx.closePath(); ctx.fill();
    ctx.restore();
  }
  // Cuttings: retaining walls along the open edges, and portals at tunnel
  // mouths.
  function drawCuttings(ctx, prep, o) {
    for (const s of prep.structures) {
      if (s.band !== "cut") continue;
      // Shadow of the wall on the road, then the wall top.
      stroke(ctx, offsetPolyline(s.pts, -s.side * 0.35), "rgba(0,0,0,0.25)", 0.7);
      stroke(ctx, offsetPolyline(s.pts, s.side * 0.2), "#bdb8ad", 0.4);
    }
    if (o.scale > 2) for (const s of prep.structures) if (s.band === "cut") drawGrade(ctx, s);
    for (const p of prep.portals) {
      // Headwall across the mouth, and a dark entrance behind it.
      const inward = [p.d[0] * p.into, p.d[1] * p.into];
      const c0 = [p.p[0] + inward[0] * 1.5, p.p[1] + inward[1] * 1.5];
      ctx.fillStyle = "rgba(10,10,12,0.75)";
      path(ctx, rectPoly(c0, p.d, 1.5, p.w / 2)); ctx.closePath(); ctx.fill();
      const c1 = [p.p[0] + inward[0] * 0.4, p.p[1] + inward[1] * 0.4];
      ctx.fillStyle = "#b5b0a5";
      path(ctx, rectPoly(c1, p.d, 0.4, p.w / 2 + 0.5)); ctx.closePath(); ctx.fill();
      ctx.strokeStyle = "rgba(0,0,0,0.3)"; ctx.lineWidth = 0.05; ctx.setLineDash([]);
      path(ctx, rectPoly(c1, p.d, 0.4, p.w / 2 + 0.5)); ctx.closePath(); ctx.stroke();
    }
  }

  // ------------------------------------------------------------ railways
  function drawRailBed(ctx, rw, o) {
    // Ballast (crushed stone), then sleepers: 2.6 m (8.5 ft) long, 0.23 m
    // wide, every 0.5 m (19.5 in centres).
    stroke(ctx, rw.pts, "#8a8378", BALLAST_W + 0.6, [], "butt");
    stroke(ctx, rw.pts, "#a19a8e", BALLAST_W, [], "butt");
    if (o.scale > 3) stroke(ctx, rw.pts, "#6b5a48", 2.6, [0.23, 0.265], "butt");
    else stroke(ctx, rw.pts, "rgba(107,90,72,0.5)", 2.6, [], "butt");
  }
  function drawRailRails(ctx, rw, o) {
    const w = Math.max(0.072, 0.7 * o.px); // rail head 72 mm
    stroke(ctx, rw.a, "#5d6168", w + 0.04);
    stroke(ctx, rw.b, "#5d6168", w + 0.04);
    stroke(ctx, rw.a, "#c3c8cf", w);
    stroke(ctx, rw.b, "#c3c8cf", w);
  }
  // RXR marking (MUTCD Figure 8B-6): X 20 ft long with 16 in lines, R 6 ft
  // high each side, 24 in transverse lines 50 ft apart (outer edges).
  // `r.s` is the transverse line nearer the crossing.
  function drawRxr(ctx, r) {
    const l = r.lane, Ltot = 50 * FT, near = r.s, far = r.s - Ltot;
    const tl = (s) => {
      const a = pointAt(l.points, s), n = [-a.d[1], a.d[0]], hw = l.width / 2 - 0.1;
      stroke(ctx, [[a.p[0] + n[0] * hw, a.p[1] + n[1] * hw], [a.p[0] - n[0] * hw, a.p[1] - n[1] * hw]], PAL.white, 24 * IN);
    };
    tl(near - 12 * IN);
    tl(far + 12 * IN);
    const mid = pointAt(l.points, (near + far) / 2);
    ctx.save();
    ctx.translate(mid.p[0], mid.p[1]);
    ctx.rotate(Math.atan2(mid.d[1], mid.d[0]) - Math.PI / 2); // +y = forward
    const hx = Math.min(8 * FT, l.width - 0.4) / 2, hy = 10 * FT;
    ctx.strokeStyle = PAL.white; ctx.lineWidth = 16 * IN; ctx.lineCap = "butt"; ctx.setLineDash([]);
    ctx.beginPath(); ctx.moveTo(-hx, -hy); ctx.lineTo(hx, hy); ctx.moveTo(hx, -hy); ctx.lineTo(-hx, hy); ctx.stroke();
    for (const sx of [-1, 1]) text(ctx, "R", sx * hx * 0.62, 0, 6 * FT, PAL.white, { stretch: 0.42 });
    ctx.restore();
  }
  // Gates and flashing lights at level crossings. A crossing is active when
  // a train is near: within 25 s at its speed, or 150 m.
  function drawCrossingGates(ctx, prep, agents, o) {
    if (!prep.xings.length) return;
    const trains = (agents || []).filter((a) => a.kind === "train" && !((a.flags | 0) & 32));
    const flash = Math.floor((o.now || 0) / 500) % 2;
    for (const x of prep.xings) {
      const active = trains.some((t) => Math.hypot(t.x - x.p[0], t.y - x.p[1]) - t.length / 2 < Math.max(150, t.speed * 25));
      const across = [-x.n[0], -x.n[1]];
      ctx.save();
      ctx.lineCap = "butt"; ctx.setLineDash([]);
      // Arm: red and white stripes 16 in apart (MUTCD 8C.04), down across
      // the approach lanes, or up (seen from above: a short stub).
      const L = active ? x.arm : 0.8;
      const e = [x.post[0] + across[0] * L, x.post[1] + across[1] * L];
      ctx.strokeStyle = "rgba(0,0,0,0.3)"; ctx.lineWidth = 0.18;
      ctx.beginPath(); ctx.moveTo(x.post[0] + 0.12, x.post[1] - 0.12); ctx.lineTo(e[0] + 0.12, e[1] - 0.12); ctx.stroke();
      ctx.strokeStyle = "#f2f2ee"; ctx.lineWidth = 0.14;
      ctx.beginPath(); ctx.moveTo(x.post[0], x.post[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
      ctx.strokeStyle = "#d0202a"; ctx.setLineDash([16 * IN, 16 * IN]);
      ctx.beginPath(); ctx.moveTo(x.post[0], x.post[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
      ctx.setLineDash([]);
      // Post with two red lamps that flash in turn.
      ctx.fillStyle = "#2a2c30";
      circle(ctx, x.post[0], x.post[1], 0.18); ctx.fill();
      for (const k of [-1, 1]) {
        const lp = [x.post[0] + x.d[0] * k * 0.3, x.post[1] + x.d[1] * k * 0.3];
        const on = active && (k > 0) === (flash === 1);
        if (on) { ctx.fillStyle = "rgba(255,40,30,0.3)"; circle(ctx, lp[0], lp[1], 0.45); ctx.fill(); }
        ctx.fillStyle = on ? "#ff3b30" : "#4a1512";
        circle(ctx, lp[0], lp[1], 0.12); ctx.fill();
      }
      ctx.restore();
    }
  }
  function drawPlatform(ctx, pf, o) {
    const { c, u, n, len, W } = pf;
    const P = (a, b) => [c[0] + u[0] * a + n[0] * b, c[1] + u[1] * a + n[1] * b];
    const fill = (poly, col) => { ctx.fillStyle = col; path(ctx, poly); ctx.closePath(); ctx.fill(); };
    const h = len / 2, hw = W / 2;
    fill([P(-h, -hw), P(h, -hw), P(h, hw), P(-h, hw)], "#c9c4b8");
    // Tactile warning strip, 24 in, at the track edge (yellow).
    fill([P(-h, -hw), P(h, -hw), P(h, -hw + 24 * IN), P(-h, -hw + 24 * IN)], "#e5c12c");
    // Canopy over the middle 40 %, with its shadow.
    const ch = len * 0.2;
    fill([P(-ch, -hw + 0.9), P(ch, -hw + 0.9), P(ch, hw - 0.3), P(-ch, hw - 0.3)].map((p) => [p[0] + 0.8, p[1] - 0.8]), "rgba(0,0,0,0.2)");
    fill([P(-ch, -hw + 0.9), P(ch, -hw + 0.9), P(ch, hw - 0.3), P(-ch, hw - 0.3)], "#56616b");
    ctx.strokeStyle = "rgba(255,255,255,0.15)"; ctx.lineWidth = 0.06; ctx.setLineDash([]);
    ctx.beginPath();
    for (let a = -ch + 2; a < ch; a += 2) { const p = P(a, -hw + 0.9), q = P(a, hw - 0.3); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); }
    ctx.stroke();
    if (pf.name && o.scale > 3) {
      ctx.save(); ctx.translate(...P(0, hw * 0.2)); text(ctx, pf.name, 0, 0, 0.8, "#fff"); ctx.restore();
    }
  }
  function drawEntrance(ctx, e) {
    // Stair down to a subway station: 2.4 m x 6 m, treads, side walls.
    const P = (a, b) => [e.p[0] + e.d[0] * a + e.n[0] * b, e.p[1] + e.d[1] * a + e.n[1] * b];
    const fill = (poly, col) => { ctx.fillStyle = col; path(ctx, poly); ctx.closePath(); ctx.fill(); };
    fill([P(-3.2, -1.4), P(3.2, -1.4), P(3.2, 1.4), P(-3.2, 1.4)], "#5b5f63");
    fill([P(-3, -1.2), P(3, -1.2), P(3, 1.2), P(-3, 1.2)], "#2f3236");
    ctx.strokeStyle = "#8d9196"; ctx.lineWidth = 0.05; ctx.setLineDash([]);
    ctx.beginPath();
    for (let a = -2.7; a <= 2.7; a += 0.3) { const p = P(a, -1.15), q = P(a, 1.15); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); }
    ctx.stroke();
    // Station sign on a post at the top of the stair.
    const s = P(-3.6, 1.0);
    ctx.fillStyle = "#2a2c30"; circle(ctx, s[0], s[1], 0.08); ctx.fill();
    ctx.fillStyle = "#1f8f4e"; circle(ctx, s[0], s[1] + 0.5, 0.35); ctx.fill();
    text(ctx, "M", s[0], s[1] + 0.5, 0.35, "#fff");
  }

  function drawYieldLine(ctx, s) {
    // Triangles: base 18 in, height 1.5 x base, 6 in apart, apex pointing at
    // the approaching driver (MUTCD 3B.19).
    const base = 18 * IN, h = 1.5 * base, gap = 6 * IN;
    const L = Math.hypot(s.b[0] - s.a[0], s.b[1] - s.a[1]);
    if (!(L > 0)) return;
    const u = [(s.b[0] - s.a[0]) / L, (s.b[1] - s.a[1]) / L];
    const n = Math.floor((L + gap) / (base + gap));
    const start = (L - (n * base + (n - 1) * gap)) / 2;
    ctx.fillStyle = PAL.white;
    for (let i = 0; i < n; i++) {
      const t0 = start + i * (base + gap);
      // Base line on the junction side of the band, apex h back from it.
      const b0 = [s.a[0] + u[0] * t0 + s.d[0] * h / 2, s.a[1] + u[1] * t0 + s.d[1] * h / 2];
      const b1 = [b0[0] + u[0] * base, b0[1] + u[1] * base];
      const apex = [(b0[0] + b1[0]) / 2 - s.d[0] * h, (b0[1] + b1[1]) / 2 - s.d[1] * h];
      ctx.beginPath(); ctx.moveTo(b0[0], b0[1]); ctx.lineTo(b1[0], b1[1]); ctx.lineTo(apex[0], apex[1]); ctx.closePath(); ctx.fill();
    }
  }

  // Lane-use arrow, 5 m long, 0.15 m stems. Local frame: x along travel, y
  // to the left.
  function drawArrow(ctx, a, colour) {
    ctx.save();
    ctx.translate(a.p[0], a.p[1]);
    ctx.rotate(Math.atan2(a.d[1], a.d[0]));
    ctx.strokeStyle = colour;
    ctx.fillStyle = colour;
    ctx.lineWidth = 0.15;
    ctx.lineCap = "butt";
    const L = 5, head = 1.0, hw = 0.45;
    const tip = (x, y, ang) => {
      // Arrow head with its point at (x, y), pointing along `ang`.
      ctx.save(); ctx.translate(x, y); ctx.rotate(ang);
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(-head, hw); ctx.lineTo(-head, -hw); ctx.closePath(); ctx.fill();
      ctx.restore();
    };
    const turns = new Set(a.turns);
    const sx = -L / 2;
    const bx = sx + 2.0; // where turn branches leave the stem
    const stemEnd = turns.has("straight") ? L / 2 - head + 0.05 : bx;
    ctx.beginPath(); ctx.moveTo(sx, 0); ctx.lineTo(stemEnd, 0); ctx.stroke();
    if (turns.has("straight")) tip(L / 2, 0, 0);
    for (const [t, side] of [["left", 1], ["right", -1]]) {
      if (!turns.has(t)) continue;
      // Curve out of the stem, then a head pointing sideways.
      // Branch curves out of the stem; its head points sideways. The tip
      // is 1.25 m from the lane centre, inside a 3 m lane.
      ctx.beginPath(); ctx.moveTo(bx - 1.0, 0); ctx.quadraticCurveTo(bx + 0.3, 0, bx + 0.3, side * 0.55); ctx.stroke();
      ctx.save(); ctx.translate(bx + 0.3, side * 1.25); ctx.rotate(side * Math.PI / 2);
      ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(-0.75, 0.38); ctx.lineTo(-0.75, -0.38); ctx.closePath(); ctx.fill();
      ctx.restore();
    }
    if (turns.has("u_turn")) {
      // Hook back towards the far side of the road (left in right-hand
      // traffic, right in left-hand traffic).
      const side = a.lht ? -1 : 1, ux = sx + 3.0, r = 0.55;
      ctx.beginPath(); ctx.moveTo(ux - 1.0, 0); ctx.lineTo(ux, 0);
      ctx.arc(ux, side * r, r, side > 0 ? -Math.PI / 2 : Math.PI / 2, side > 0 ? Math.PI / 2 : -Math.PI / 2, side < 0);
      ctx.lineTo(ux - 0.4, side * 2 * r); ctx.stroke();
      tip(ux - 0.4 - head, side * 2 * r, Math.PI);
    }
    ctx.restore();
  }

  function drawBusWords(ctx, w, us) {
    // Letters 6 ft (1.83 m) high, elongated; the second word is 4 letter
    // heights further on (MUTCD 3B.20). Read near to far.
    const h = 6 * FT;
    const len = polyLength(w.lane.points);
    const place = (s, word) => {
      if (s > len - 3) return;
      const at = pointAt(w.lane.points, s);
      ctx.save();
      ctx.translate(at.p[0], at.p[1]);
      // Letter "up" points along the travel direction.
      ctx.rotate(Math.atan2(at.d[1], at.d[0]) - Math.PI / 2);
      text(ctx, word, 0, 0, h, PAL.white, { stretch: 0.45 });
      ctx.restore();
    };
    place(w.s, "BUS");
    if (us) place(w.s + 5 * h, "ONLY");
  }

  function drawBikeSymbol(ctx, w) {
    // Bicycle-and-rider symbol as seen by an approaching cyclist: the rider
    // stands "up" the lane (head furthest away), wheels across the lane. It
    // is elongated along the lane, and has a direction arrow ahead.
    const at = w.at;
    ctx.save();
    ctx.translate(at.p[0], at.p[1]);
    ctx.rotate(Math.atan2(at.d[1], at.d[0]) - Math.PI / 2); // local +y = forward
    ctx.strokeStyle = PAL.white;
    ctx.fillStyle = PAL.white;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    ctx.save();
    ctx.scale(0.75, 1.2);
    ctx.lineWidth = 0.07;
    const r = 0.26;
    circle(ctx, -0.5, 0, r); ctx.stroke();  // rear wheel
    circle(ctx, 0.5, 0, r); ctx.stroke();   // front wheel
    ctx.lineWidth = 0.06;
    ctx.beginPath();
    ctx.moveTo(-0.5, 0); ctx.lineTo(-0.1, 0); ctx.lineTo(0.32, 0.3); ctx.lineTo(-0.18, 0.3); ctx.closePath(); // frame
    ctx.moveTo(0.5, 0); ctx.lineTo(0.36, 0.42);    // fork to the bars
    ctx.moveTo(-0.18, 0.36); ctx.lineTo(0.02, 0.72); // rider's back
    ctx.moveTo(0.04, 0.68); ctx.lineTo(0.36, 0.44);  // arm to the bars
    ctx.moveTo(-0.16, 0.36); ctx.lineTo(0.0, 0.12);  // leg
    ctx.stroke();
    circle(ctx, 0.1, 0.84, 0.1); ctx.fill(); // head
    ctx.restore();
    ctx.lineWidth = 0.1;
    ctx.beginPath(); ctx.moveTo(0, 1.9); ctx.lineTo(0, 2.6); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(0, 3.0); ctx.lineTo(-0.22, 2.55); ctx.lineTo(0.22, 2.55); ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  // ------------------------------------------------------------ decoration
  function drawDecor(ctx, prep, o) {
    const vb = viewBox(ctx, 10);
    if (o.scale < 0.6) return; // trees and shelters would be a pixel or less
    for (const s of prep.shelters) {
      if (!inBox(vb, s.p)) continue;
      ctx.save();
      ctx.translate(s.p[0], s.p[1]);
      ctx.rotate(Math.atan2(s.d[1], s.d[0]));
      ctx.fillStyle = "rgba(0,0,0,0.25)";
      roundRect(ctx, -1.9, -0.8, 4.0, 1.4, 0.1); ctx.fill();
      ctx.fillStyle = "#4b5966";
      roundRect(ctx, -2.0, -0.7, 4.0, 1.4, 0.1); ctx.fill();          // roof frame
      ctx.fillStyle = "rgba(170,210,230,0.55)";
      roundRect(ctx, -1.85, -0.55, 3.7, 1.1, 0.06); ctx.fill();       // glass roof
      ctx.fillStyle = "#2c333a";
      ctx.fillRect(-1.2, -0.15, 2.4, 0.3);                             // bench
      ctx.restore();
    }
    if (o.scale > 2) {
      for (const l of prep.lights) {
        if (!inBox(vb, l.p)) continue;
        // Pole at the kerb and an arm 1.5 m over the road with the lamp.
        ctx.fillStyle = "rgba(0,0,0,0.25)";
        circle(ctx, l.p[0] + 0.15, l.p[1] - 0.15, 0.16); ctx.fill();
        ctx.strokeStyle = "#3a3c40"; ctx.lineWidth = 0.09; ctx.lineCap = "round"; ctx.setLineDash([]);
        const e = [l.p[0] + l.toward[0] * 1.5, l.p[1] + l.toward[1] * 1.5];
        ctx.beginPath(); ctx.moveTo(l.p[0], l.p[1]); ctx.lineTo(e[0], e[1]); ctx.stroke();
        ctx.fillStyle = "#3a3c40"; circle(ctx, l.p[0], l.p[1], 0.14); ctx.fill();
        ctx.fillStyle = "#e9e4c8"; circle(ctx, e[0], e[1], 0.16); ctx.fill();
      }
    }
    const greens = [["#3f6b35", "#4f8042", "#2f5528"], ["#466f3a", "#5a8a4a", "#365a2d"], ["#3b6640", "#4d7c50", "#2c5131"]];
    for (const t of prep.trees) {
      if (!inBox(vb, t.p)) continue;
      const [mid, light, dark] = greens[t.shade];
      ctx.fillStyle = "rgba(0,0,0,0.22)";
      circle(ctx, t.p[0] + t.r * 0.25, t.p[1] - t.r * 0.25, t.r); ctx.fill();
      ctx.fillStyle = dark; circle(ctx, t.p[0], t.p[1], t.r); ctx.fill();
      ctx.fillStyle = mid; circle(ctx, t.p[0] - t.r * 0.12, t.p[1] + t.r * 0.12, t.r * 0.78); ctx.fill();
      ctx.fillStyle = light; circle(ctx, t.p[0] - t.r * 0.3, t.p[1] + t.r * 0.3, t.r * 0.38); ctx.fill();
    }
  }

  // ------------------------------------------------------------ signals
  const LAMP = { red: "#ff3b30", amber: "#ffb000", green: "#2fdc62" };
  const DIM = { red: "#4a1512", amber: "#4a3a10", green: "#123d20" };
  function drawSignalHead(ctx, s, st, blink, k) {
    ctx.save();
    ctx.translate(s.position[0], s.position[1]);
    ctx.rotate(s.heading);
    if (k && k !== 1) ctx.scale(k, k);
    if (s.controls === "pedestrian") {
      // Pedestrian head: walking person (white) or raised hand (orange). A
      // flashing hand is the clearance interval.
      ctx.fillStyle = "#16181b";
      roundRect(ctx, -0.25, -0.25, 0.5, 0.5, 0.06); ctx.fill();
      const show = st === "walk" ? "walk" : st === "off" || (st === "flashing" && blink) ? null : "hand";
      ctx.rotate(-Math.PI / 2); // icon upright for the walker who faces it
      if (show === "walk") drawWalkIcon(ctx, "#f4f4f4");
      else if (show === "hand") drawHandIcon(ctx, "#ff7a1a");
      ctx.restore();
      return;
    }
    // Vehicle head: three 12 in lenses in a housing; red furthest along the
    // travel direction, green nearest the driver.
    ctx.fillStyle = "#121416";
    roundRect(ctx, -0.55, -0.2, 1.1, 0.4, 0.08); ctx.fill();
    const lit = { red: st === "red" || st === "red_amber", amber: st === "amber" || st === "red_amber", green: st === "green" };
    const xs = { red: 0.34, amber: 0, green: -0.34 };
    for (const c of ["red", "amber", "green"]) {
      if (lit[c]) {
        ctx.fillStyle = LAMP[c]; ctx.globalAlpha = 0.28;
        circle(ctx, xs[c], 0, 0.32); ctx.fill();
        ctx.globalAlpha = 1;
      }
      ctx.fillStyle = lit[c] ? LAMP[c] : DIM[c];
      circle(ctx, xs[c], 0, 0.14); ctx.fill();
    }
    ctx.restore();
  }
  function drawWalkIcon(ctx, c) {
    ctx.fillStyle = c; ctx.strokeStyle = c; ctx.lineWidth = 0.045; ctx.lineCap = "round";
    circle(ctx, 0.02, 0.15, 0.045); ctx.fill();
    ctx.beginPath();
    ctx.moveTo(0, 0.1); ctx.lineTo(-0.02, -0.03);
    ctx.moveTo(-0.02, -0.03); ctx.lineTo(-0.1, -0.17);
    ctx.moveTo(-0.02, -0.03); ctx.lineTo(0.07, -0.17);
    ctx.moveTo(-0.01, 0.07); ctx.lineTo(-0.09, 0.0);
    ctx.moveTo(-0.01, 0.07); ctx.lineTo(0.08, 0.01);
    ctx.stroke();
  }
  function drawHandIcon(ctx, c) {
    ctx.fillStyle = c;
    roundRect(ctx, -0.09, -0.16, 0.18, 0.2, 0.04); ctx.fill();
    for (let i = 0; i < 4; i++) { roundRect(ctx, -0.09 + i * 0.047, 0.02, 0.04, 0.13, 0.02); ctx.fill(); }
    roundRect(ctx, -0.15, -0.1, 0.07, 0.11, 0.03); ctx.fill();
  }
  // Level of a sign, signal or stop from its height: "upper" (on a bridge
  // or ramp, drawn with the deck), "under" (in a tunnel: not drawn) or
  // "ground". o.level picks the level to draw (default "ground").
  function levelOfZ(z) {
    z = z || 0;
    return z >= 0.5 ? "upper" : z < -4 ? "under" : "ground";
  }
  const onLevel = (item, o) => levelOfZ(item.z) === ((o && o.level) || "ground");
  function drawSignals(ctx, net, states, o) {
    const blink = Math.floor(o.now / 500) % 2 === 1;
    // True size when zoomed in; up to 3x larger when zoomed out so the
    // state stays visible (a head is at least about 12 px long).
    const k = o.scale ? Math.min(3, Math.max(1, 12 / (1.1 * o.scale))) : 1;
    const vb = viewBox(ctx, 4);
    if (o.scale && o.scale < SIGNAL_DOT_SCALE) { drawSignalDots(ctx, net, states, o, vb, blink); return; }
    for (const s of net.signals || []) if (onLevel(s, o) && inBox(vb, s.position)) drawSignalHead(ctx, s, states.get(s.id) || "off", blink, k);
  }

  // Zoomed out, a head is only a few pixels long: one dot in the colour of
  // the lit lamp shows the same thing and is many times faster. Pedestrian
  // heads are left out where they would be under two pixels.
  const SIGNAL_DOT_SCALE = 2;
  const PED_DOT_SCALE = 1.2;
  const DOT = {
    red: LAMP.red, red_amber: LAMP.red, amber: LAMP.amber, green: LAMP.green,
    walk: "#f4f4f4", dont_walk: "#ff7a1a", flashing: "#ff7a1a",
  };
  function drawSignalDots(ctx, net, states, o, vb, blink) {
    const rv = Math.max(0.9, 1.2 / o.scale), rp = 0.6;
    for (const s of net.signals || []) {
      const ped = s.controls === "pedestrian";
      if (ped && o.scale < PED_DOT_SCALE) continue;
      if (!onLevel(s, o) || !inBox(vb, s.position)) continue;
      const st = states.get(s.id) || "off";
      ctx.fillStyle = (st === "flashing" && blink ? null : DOT[st]) || "#121416";
      const r = ped ? rp : rv;
      // Under about 2 px across, a square looks the same as a circle.
      if (r * o.scale < 1.5) ctx.fillRect(s.position[0] - r, s.position[1] - r, 2 * r, 2 * r);
      else { circle(ctx, s.position[0], s.position[1], r); ctx.fill(); }
    }
  }

  // Network errors: roads that cross in plan with no junction and on one
  // level. A red ring and "!" at a fixed screen size, on top of everything.
  function drawPlanCrossings(ctx, net, o) {
    const pcs = net.plan_crossings || [];
    if (!pcs.length) return;
    const r = 9 / o.scale;
    ctx.save();
    ctx.lineWidth = 2.5 / o.scale;
    ctx.setLineDash([]);
    for (const p of pcs) {
      ctx.fillStyle = "rgba(230,30,30,0.25)";
      ctx.strokeStyle = "#e01e1e";
      ctx.beginPath(); ctx.arc(p[0], p[1], r, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
      text(ctx, "!", p[0], p[1], r * 1.1, "#e01e1e");
    }
    ctx.restore();
  }

  // ------------------------------------------------------------ signs
  // Sign faces are drawn upright on the screen, at true size or at least
  // `signPx` pixels, on a post at the sign position.
  function signSize(kind, us) {
    // Face width and height in metres (MUTCD Table 2B-1, single lane;
    // Vienna-convention disc 750 mm for intl).
    if (kind === "stop" || kind === "all_way_stop") return [30 * IN, 30 * IN];
    if (kind === "yield") return [36 * IN, 36 * IN * Math.sqrt(3) / 2];
    if (kind === "speed_limit") return us ? [24 * IN, 30 * IN] : [0.75, 0.75];
    if (kind === "no_entry") return us ? [30 * IN, 30 * IN] : [0.75, 0.75];
    // R15-1 crossbuck: two 48 x 9 in blades at right angles. Its box is
    // 48 / sqrt 2 + 9 / sqrt 2 = 40 in wide.
    if (kind === "railway_crossing") return us ? [40 * IN, 40 * IN] : [1.0, 1.0];
    if (kind === "pedestrian_crossing") return us ? [30 * IN, 30 * IN] : [0.75, 0.75];
    return [0.6, 0.6];
  }
  function drawSignFace(ctx, kind, value, us, w, h) {
    // Local frame: y up, origin at the face centre, w x h metres.
    const octagon = (r) => {
      ctx.beginPath();
      for (let i = 0; i < 8; i++) {
        const a = Math.PI / 8 + (i * Math.PI) / 4;
        ctx.lineTo(Math.cos(a) * r, Math.sin(a) * r);
      }
      ctx.closePath();
    };
    switch (kind) {
      case "stop":
      case "all_way_stop": {
        const R = w / 2 / Math.cos(Math.PI / 8); // width across flats = w
        ctx.fillStyle = "#ffffff"; octagon(R); ctx.fill();
        ctx.fillStyle = PAL.signRed; octagon(R * 0.92); ctx.fill();
        // Letters 10 in high on a 30 in sign (one third of the height).
        text(ctx, "STOP", 0, 0, h / 3, "#ffffff", { stretch: 0.62 });
        if (kind === "all_way_stop" && us) {
          // R1-3P plaque, 18 x 6 in, under the sign.
          const pw = 18 * IN, ph = 6 * IN, py = -h / 2 - ph / 2 - 0.03;
          ctx.fillStyle = "#ffffff"; ctx.fillRect(-pw / 2, py - ph / 2, pw, ph);
          ctx.fillStyle = PAL.signRed; ctx.fillRect(-pw / 2 + 0.01, py - ph / 2 + 0.01, pw - 0.02, ph - 0.02);
          text(ctx, "ALL WAY", 0, py, ph * 0.55, "#ffffff", { stretch: 0.8 });
        }
        break;
      }
      case "yield": {
        // Equilateral triangle, point down; red border band, white centre.
        const th = w * Math.sqrt(3) / 2;
        const tri = (s) => {
          const t = s * Math.sqrt(3) / 2;
          ctx.beginPath();
          ctx.moveTo(-s / 2, t / 3); ctx.lineTo(s / 2, t / 3); ctx.lineTo(0, (-2 * t) / 3); ctx.closePath();
        };
        ctx.save(); ctx.translate(0, th / 2 - th / 3); // centre the triangle's box on the origin
        ctx.fillStyle = PAL.signRed; tri(w); ctx.fill();
        ctx.fillStyle = "#ffffff"; tri(w * 0.62); ctx.fill();
        if (us) text(ctx, "YIELD", 0, th / 3 - w * 0.2, w * 0.1, PAL.signRed, { stretch: 0.9 });
        ctx.restore();
        break;
      }
      case "speed_limit": {
        if (us) {
          const mph = Math.round((value * 2.23694) / 5) * 5; // posted limits are multiples of 5 mph
          ctx.fillStyle = "#111"; ctx.fillRect(-w / 2, -h / 2, w, h);
          ctx.fillStyle = "#fff"; ctx.fillRect(-w / 2 + 0.02, -h / 2 + 0.02, w - 0.04, h - 0.04);
          text(ctx, "SPEED", 0, h * 0.3, h * 0.12, "#111");
          text(ctx, "LIMIT", 0, h * 0.12, h * 0.12, "#111");
          text(ctx, String(mph), 0, -h * 0.17, h * 0.34, "#111", { stretch: 0.85 });
        } else {
          const kmh = Math.round((value * 3.6) / 5) * 5;
          ctx.fillStyle = PAL.signRed; circle(ctx, 0, 0, w / 2); ctx.fill();
          ctx.fillStyle = "#fff"; circle(ctx, 0, 0, (w / 2) * 0.78); ctx.fill();
          text(ctx, String(kmh), 0, 0, w * 0.32, "#111", { stretch: 0.85 });
        }
        break;
      }
      case "no_entry": {
        if (us) {
          // R5-1 DO NOT ENTER: white square, red disc, white bar and words.
          ctx.fillStyle = "#fff"; ctx.fillRect(-w / 2, -h / 2, w, h);
          ctx.fillStyle = PAL.signRed; circle(ctx, 0, 0, w * 0.46); ctx.fill();
          ctx.fillStyle = "#fff"; ctx.fillRect(-w * 0.36, -w * 0.07, w * 0.72, w * 0.14);
          text(ctx, "DO NOT", 0, w * 0.22, w * 0.11, "#fff", { stretch: 0.8 });
          text(ctx, "ENTER", 0, -w * 0.22, w * 0.11, "#fff", { stretch: 0.8 });
        } else {
          ctx.fillStyle = PAL.signRed; circle(ctx, 0, 0, w / 2); ctx.fill();
          ctx.fillStyle = "#fff"; ctx.fillRect(-w * 0.36, -w * 0.09, w * 0.72, w * 0.18);
        }
        break;
      }
      case "pedestrian_crossing": {
        if (us) {
          // W11-2: fluorescent yellow-green diamond, black border and symbol.
          const d = w / 2;
          const diamond = (r) => { ctx.beginPath(); ctx.moveTo(0, r); ctx.lineTo(r, 0); ctx.lineTo(0, -r); ctx.lineTo(-r, 0); ctx.closePath(); };
          ctx.fillStyle = "#111"; diamond(d); ctx.fill();
          ctx.fillStyle = "#c5e01b"; diamond(d * 0.93); ctx.fill();
          ctx.save(); ctx.scale(w * 2.0, w * 2.0); drawWalkIcon(ctx, "#111"); ctx.restore();
        } else {
          // Vienna E,12a: blue square, white triangle, black person.
          ctx.fillStyle = "#1f5fbf"; ctx.fillRect(-w / 2, -h / 2, w, h);
          ctx.fillStyle = "#fff";
          ctx.beginPath(); ctx.moveTo(0, h * 0.4); ctx.lineTo(w * 0.42, -h * 0.34); ctx.lineTo(-w * 0.42, -h * 0.34); ctx.closePath(); ctx.fill();
          ctx.save(); ctx.translate(0, -h * 0.06); ctx.scale(w * 1.5, w * 1.5); drawWalkIcon(ctx, "#111"); ctx.restore();
        }
        break;
      }
      case "railway_crossing": {
        // US R15-1: white blades, black border and RAILROAD / CROSSING.
        // Vienna A,28: white blades with a red border.
        const L = us ? 48 * IN : 1.2, B = us ? 9 * IN : 0.18;
        for (const ang of [Math.PI / 4, -Math.PI / 4]) {
          ctx.save(); ctx.rotate(ang);
          ctx.fillStyle = us ? "#111" : PAL.signRed; ctx.fillRect(-L / 2, -B / 2, L, B);
          ctx.fillStyle = "#fff"; ctx.fillRect(-L / 2 + 0.02, -B / 2 + 0.02, L - 0.04, B - 0.04);
          ctx.restore();
        }
        // As on R15-1: RAIL ROAD across the top arms, CROSS ING across the
        // bottom arms, so no letter is under the other blade.
        if (us) {
          const x = L / 4 + B / 4;
          for (const [ang, w1, w2] of [[Math.PI / 4, "CROSS", "ROAD"], [-Math.PI / 4, "RAIL", "ING"]]) {
            ctx.save(); ctx.rotate(ang);
            text(ctx, w1, -x, 0, B * 0.5, "#111", { stretch: 0.8 });
            text(ctx, w2, x, 0, B * 0.5, "#111", { stretch: 0.8 });
            ctx.restore();
          }
        }
        break;
      }
      default:
        ctx.fillStyle = "#ddd"; ctx.fillRect(-w / 2, -h / 2, w, h);
        text(ctx, "?", 0, 0, h * 0.6, "#333");
    }
  }
  function drawSigns(ctx, net, o, prep) {
    const us = o.region !== "intl";
    // Below 1.5 px/m signs are hidden; zoomed out they are drawn smaller.
    if (o.scale < 1.5) return;
    const minPx = o.signPx || Math.max(8, Math.min(18, 18 * o.scale / 8));
    // Derived crossbucks only where the recording has none of its own.
    const own = (net.signs || []).some((s) => s.kind === "railway_crossing");
    const all = (net.signs || []).concat(prep && !own ? prep.extraSigns || [] : []);
    const vb = viewBox(ctx, 4 + 2 * minPx / o.scale); // the face stands above its post
    for (const s of all) {
      if (!onLevel(s, o) || !inBox(vb, s.position)) continue;
      const [w, h] = signSize(s.kind, us);
      const k = Math.max(1, minPx / (Math.max(w, h) * o.scale));
      ctx.fillStyle = "rgba(0,0,0,0.3)";
      circle(ctx, s.position[0] + 0.05, s.position[1] - 0.05, 0.07); ctx.fill();
      ctx.fillStyle = "#6b6e73";
      circle(ctx, s.position[0], s.position[1], 0.06); ctx.fill();
      // Face lifted above the post so the post stays visible.
      const lift = (h * k) / 2 + 0.15;
      ctx.save();
      ctx.translate(s.position[0], s.position[1] + lift);
      ctx.scale(k, k);
      drawSignFace(ctx, s.kind, s.value || 0, us, w, h);
      ctx.restore();
    }
  }

  // ------------------------------------------------------------ agents
  function shadow(ctx, w, l) {
    ctx.fillStyle = "rgba(0,0,0,0.28)";
    roundRect(ctx, -l / 2 + 0.25, -w / 2 - 0.25, l, w, Math.min(0.6, w / 3));
    ctx.fill();
  }
  function lights(ctx, l, w, braking, blinkSide, blinkOn) {
    ctx.fillStyle = "#fff6c8";
    for (const s of [-1, 1]) { roundRect(ctx, l / 2 - 0.22, s * (w / 2 - 0.32) - 0.14, 0.2, 0.28, 0.05); ctx.fill(); }
    ctx.fillStyle = braking ? "#ff2a1a" : "#8a1c14";
    for (const s of [-1, 1]) { roundRect(ctx, -l / 2 + 0.02, s * (w / 2 - 0.3) - 0.14, 0.18, 0.28, 0.05); ctx.fill(); }
    if (blinkSide && blinkOn) {
      const y = blinkSide * (w / 2 - 0.08);
      for (const x of [l / 2 - 0.1, -l / 2 + 0.1]) {
        ctx.fillStyle = "rgba(255,170,0,0.35)"; circle(ctx, x, y, 0.35); ctx.fill();
        ctx.fillStyle = "#ffb300"; circle(ctx, x, y, 0.12); ctx.fill();
      }
    }
  }
  function glass(ctx, x, y, w, h, r) { ctx.fillStyle = "#26313d"; roundRect(ctx, x, y, w, h, r); ctx.fill(); }
  // Body type from length, with a stable choice per agent.
  function carType(a) {
    const L = a.length, h = hash(a.id);
    if (L < 4.1) return "compact";
    if (L >= 4.9) return h % 3 === 0 ? "pickup" : "suv";
    return h % 5 === 0 ? "wagon" : "sedan";
  }
  function drawCar(ctx, a, paint, braking, blinkSide, blinkOn) {
    const l = a.length, w = a.width, type = carType(a);
    shadow(ctx, w, l);
    ctx.fillStyle = paint;
    roundRect(ctx, -l / 2, -w / 2, l, w, Math.min(type === "suv" || type === "pickup" ? 0.35 : 0.55, w * 0.3));
    ctx.fill();
    const iw = w - 0.36;
    if (type === "pickup") {
      glass(ctx, l * 0.1, -iw / 2, l * 0.12, iw, 0.12);
      ctx.fillStyle = paint; roundRect(ctx, -l * 0.05, -iw / 2 + 0.03, l * 0.15, iw - 0.06, 0.15); ctx.fill();
      ctx.fillStyle = "rgba(0,0,0,0.12)"; ctx.fill();
      glass(ctx, -l * 0.09, -iw / 2 + 0.05, l * 0.04, iw - 0.1, 0.06);
      ctx.fillStyle = "#2a2b2e"; roundRect(ctx, -l / 2 + 0.15, -w / 2 + 0.15, l * 0.38, w - 0.3, 0.06); ctx.fill();
      ctx.strokeStyle = "rgba(255,255,255,0.08)"; ctx.lineWidth = 0.04;
      for (let x = -l / 2 + 0.4; x < -l / 2 + 0.15 + l * 0.38; x += 0.35) { ctx.beginPath(); ctx.moveTo(x, -w / 2 + 0.2); ctx.lineTo(x, w / 2 - 0.2); ctx.stroke(); }
    } else {
      const f = { compact: [0.12, 0.13, -0.26], sedan: [0.16, 0.13, -0.24], wagon: [0.16, 0.13, -0.38], suv: [0.2, 0.12, -0.36] }[type];
      const roofF = l * f[0], wsL = l * f[1], roofR = l * f[2];
      glass(ctx, roofF, -iw / 2, wsL, iw, 0.15);
      glass(ctx, roofR - l * 0.08, -iw / 2 + 0.05, l * 0.08, iw - 0.1, 0.12);
      ctx.fillStyle = paint; roundRect(ctx, roofR, -iw / 2 + 0.02, roofF - roofR, iw - 0.04, 0.2); ctx.fill();
      ctx.fillStyle = "rgba(0,0,0,0.12)"; ctx.fill();
      if (type === "suv") {
        ctx.strokeStyle = "rgba(0,0,0,0.35)"; ctx.lineWidth = 0.05;
        for (const s of [-1, 1]) { ctx.beginPath(); ctx.moveTo(roofR + 0.1, s * (iw / 2 - 0.08)); ctx.lineTo(roofF - 0.1, s * (iw / 2 - 0.08)); ctx.stroke(); }
      }
    }
    // Side mirrors: inside the footprint width plus 6 cm, decoration only.
    ctx.fillStyle = paint;
    for (const s of [-1, 1]) { roundRect(ctx, l * 0.14, s * (w / 2 + 0.06) - 0.06, 0.16, 0.12, 0.03); ctx.fill(); }
    lights(ctx, l, w, braking, blinkSide, blinkOn);
  }
  // Parked vehicles in the parts of the lanes that are for parking. They
  // stand for no agent: the lane id and the place give each one its look.
  const PARKED = [["car", 0.86, [4.2, 5.1], [1.75, 1.9]], ["van", 1, [5.6, 7.2], [2.0, 2.15]]];
  function parkedVehicles(lane) {
    const out = [];
    for (const [from, to] of lane.parking || []) {
      for (let s = from, k = 0; ; k++) {
        const id = lane.id * 4099 + Math.round(from) * 131 + k, h = hash(id);
        const [kind, , l, w] = PARKED.find((p) => (h % 1000) / 1000 < p[1]);
        const length = l[0] + ((h >>> 10) % 100) / 100 * (l[1] - l[0]);
        const width = w[0] + ((h >>> 17) % 100) / 100 * (w[1] - w[0]);
        if (s + length > to) break;
        // About one place in fourteen is free (also: hydrants, driveways).
        if ((h >>> 5) % 14 !== 0) {
          const at = pointAt(lane.points, s + length / 2);
          out.push({ id, kind, length, width, x: at.p[0], y: at.p[1], heading: Math.atan2(at.d[1], at.d[0]) });
        }
        s += length + 0.7 + ((h >>> 23) % 100) / 100;
      }
    }
    return out;
  }
  function drawParked(ctx, prep, o) {
    if (o.scale < 0.6) return; // about two pixels long
    const vb = viewBox(ctx, 5);
    for (const a of prep.parked) {
      if (!inBox(vb, [a.x, a.y])) continue;
      ctx.save();
      ctx.translate(a.x, a.y);
      ctx.rotate(a.heading);
      const paint = CAR_PAINT[hash(a.id) % CAR_PAINT.length];
      if (o.scale < 3) {
        ctx.fillStyle = a.kind === "van" ? "#e4e2dc" : paint;
        ctx.fillRect(-a.length / 2, -a.width / 2, a.length, a.width);
      } else if (a.kind === "van") drawTruck(ctx, a, false, 0, false);
      else drawCar(ctx, a, paint, false, 0, false);
      ctx.restore();
    }
  }
  function drawTruck(ctx, a, braking, blinkSide, blinkOn) {
    const l = a.length, w = a.width;
    const paint = ["#2a5d9f", "#b8332b", "#f0f0ec", "#2f6b45", "#e0b030"][hash(a.id) % 5];
    shadow(ctx, w, l);
    if (l >= 12) {
      // Tractor (cab and chassis) and semi-trailer. The trailer front
      // overhangs the tractor's fifth wheel.
      const cab = 2.4, trailerEnd = l / 2 - cab - 0.5;
      ctx.fillStyle = "#d9d7d0";
      roundRect(ctx, -l / 2, -w / 2, trailerEnd + l / 2, w, 0.12); ctx.fill();
      ctx.strokeStyle = "rgba(0,0,0,0.12)"; ctx.lineWidth = 0.06;
      for (let x = -l / 2 + 1.2; x < trailerEnd - 0.2; x += 1.2) { ctx.beginPath(); ctx.moveTo(x, -w / 2 + 0.1); ctx.lineTo(x, w / 2 - 0.1); ctx.stroke(); }
      ctx.fillStyle = "#222";
      ctx.fillRect(trailerEnd, -w / 2 + 0.35, 0.5, w - 0.7);
      ctx.fillStyle = paint;
      roundRect(ctx, l / 2 - cab, -w / 2 + 0.05, cab, w - 0.1, 0.35); ctx.fill();
    } else {
      const cab = Math.min(2.3, l * 0.3);
      ctx.fillStyle = "#e4e2dc";
      roundRect(ctx, -l / 2, -w / 2, l - cab - 0.2, w, 0.15); ctx.fill();
      ctx.strokeStyle = "rgba(0,0,0,0.15)"; ctx.lineWidth = 0.06;
      for (let x = -l / 2 + 1.2; x < l / 2 - cab - 0.4; x += 1.2) { ctx.beginPath(); ctx.moveTo(x, -w / 2 + 0.1); ctx.lineTo(x, w / 2 - 0.1); ctx.stroke(); }
      ctx.fillStyle = paint;
      roundRect(ctx, l / 2 - cab, -w / 2 + 0.05, cab, w - 0.1, 0.35); ctx.fill();
    }
    glass(ctx, l / 2 - 0.55, -w / 2 + 0.2, 0.4, w - 0.4, 0.1);
    lights(ctx, l, w, braking, blinkSide, blinkOn);
  }
  function drawBus(ctx, a, braking, doorsOpen, kerbSide, blinkSide, blinkOn) {
    const l = a.length, w = a.width;
    shadow(ctx, w, l);
    ctx.fillStyle = BUS_PAINT;
    roundRect(ctx, -l / 2, -w / 2, l, w, 0.45); ctx.fill();
    ctx.fillStyle = "#e9e6e0";
    roundRect(ctx, -l / 2 + 0.5, -w / 2 + 0.3, l - 1.4, w - 0.6, 0.25); ctx.fill();
    ctx.fillStyle = "#b9b6b0";
    roundRect(ctx, -l * 0.05, -w / 2 + 0.55, 2.2, w - 1.1, 0.2); ctx.fill();
    if (l > 15) { ctx.fillStyle = "#222"; ctx.fillRect(-l * 0.1 - 0.3, -w / 2, 0.6, w); }
    glass(ctx, l / 2 - 0.45, -w / 2 + 0.15, 0.35, w - 0.3, 0.1);
    if (doorsOpen) {
      ctx.fillStyle = "#ffd23a";
      for (const x of [l / 2 - 1.6, -0.5, -l / 2 + 2.2]) ctx.fillRect(x - 0.6, kerbSide * (w / 2) - 0.12, 1.2, 0.24);
    }
    lights(ctx, l, w, braking, blinkSide, blinkOn);
  }
  function drawRailVehicle(ctx, a, paint, carLen, doorsOpen, tram) {
    const l = a.length, w = a.width;
    const n = Math.max(1, Math.round(l / carLen));
    const seg = l / n, gap = 0.35;
    if (!((a.flags | 0) & 32)) shadow(ctx, w, l);
    for (let i = 0; i < n; i++) {
      const x0 = -l / 2 + i * seg + (i ? gap / 2 : 0);
      const x1 = -l / 2 + (i + 1) * seg - (i < n - 1 ? gap / 2 : 0);
      ctx.fillStyle = paint;
      roundRect(ctx, x0, -w / 2, x1 - x0, w, i === 0 || i === n - 1 ? 0.6 : 0.15); ctx.fill();
      ctx.fillStyle = "rgba(0,0,0,0.14)";
      roundRect(ctx, x0 + 0.4, -w / 2 + 0.35, x1 - x0 - 0.8, w - 0.7, 0.15); ctx.fill();
      if (doorsOpen) {
        ctx.fillStyle = "#ffd23a";
        const m = (x0 + x1) / 2;
        for (const dx of [-seg * 0.25, seg * 0.25]) for (const s of [-1, 1]) ctx.fillRect(m + dx - 0.6, s * (w / 2) - 0.12, 1.2, 0.24);
      }
    }
    if (tram) {
      ctx.strokeStyle = "#333"; ctx.lineWidth = 0.08;
      const x = l / 2 - seg / 2;
      ctx.beginPath(); ctx.moveTo(x - 0.8, -0.5); ctx.lineTo(x + 0.8, 0.5); ctx.moveTo(x - 0.8, 0.5); ctx.lineTo(x + 0.8, -0.5); ctx.stroke();
    }
    glass(ctx, l / 2 - 0.5, -w / 2 + 0.3, 0.35, w - 0.6, 0.1);
    glass(ctx, -l / 2 + 0.15, -w / 2 + 0.3, 0.35, w - 0.6, 0.1);
  }
  function drawCycle(ctx, a, scooter, paint, t) {
    const l = a.length, h = hash(a.id);
    const coat = paint || CLOTHES[h % CLOTHES.length];
    ctx.fillStyle = "rgba(0,0,0,0.25)";
    ctx.beginPath(); ctx.ellipse(0.15, -0.15, l / 2, 0.3, 0, 0, Math.PI * 2); ctx.fill();
    ctx.lineCap = "round";
    if (scooter) {
      ctx.fillStyle = "#2a2a2a"; roundRect(ctx, -l / 2 + 0.05, -0.08, l - 0.25, 0.16, 0.05); ctx.fill(); // deck
      ctx.fillStyle = "#111"; ctx.fillRect(-l / 2, -0.05, 0.14, 0.1); ctx.fillRect(l / 2 - 0.16, -0.05, 0.16, 0.1); // wheels
      ctx.strokeStyle = "#1a1a1a"; ctx.lineWidth = 0.05;
      ctx.beginPath(); ctx.moveTo(l / 2 - 0.12, -0.24); ctx.lineTo(l / 2 - 0.12, 0.24); ctx.stroke(); // bar
      const rx = -0.05;
      ctx.strokeStyle = coat; ctx.lineWidth = 0.08;
      ctx.beginPath(); ctx.moveTo(rx + 0.05, -0.17); ctx.lineTo(l / 2 - 0.14, -0.2); ctx.moveTo(rx + 0.05, 0.17); ctx.lineTo(l / 2 - 0.14, 0.2); ctx.stroke();
      ctx.fillStyle = coat; ctx.beginPath(); ctx.ellipse(rx, 0, 0.14, 0.22, 0, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = HAIR[(h >>> 3) % HAIR.length]; circle(ctx, rx + 0.02, 0, 0.1); ctx.fill();
      return;
    }
    ctx.fillStyle = "#151515";
    roundRect(ctx, l / 2 - 0.66, -0.03, 0.64, 0.06, 0.03); ctx.fill();   // front wheel
    roundRect(ctx, -l / 2 + 0.02, -0.03, 0.64, 0.06, 0.03); ctx.fill();  // rear wheel
    ctx.strokeStyle = ["#b22222", "#2a5d9f", "#222", "#c0c0c0", "#2f6b45"][h % 5]; ctx.lineWidth = 0.05;
    ctx.beginPath(); ctx.moveTo(-l / 2 + 0.34, 0); ctx.lineTo(l / 2 - 0.34, 0); ctx.stroke();
    ctx.strokeStyle = "#1a1a1a"; ctx.lineWidth = 0.04;
    ctx.beginPath(); ctx.moveTo(l / 2 - 0.4, -0.24); ctx.lineTo(l / 2 - 0.4, 0.24); ctx.stroke();
    const rx = -0.12;
    ctx.strokeStyle = coat; ctx.lineWidth = 0.08;
    ctx.beginPath(); ctx.moveTo(rx + 0.05, -0.16); ctx.lineTo(l / 2 - 0.42, -0.21); ctx.moveTo(rx + 0.05, 0.16); ctx.lineTo(l / 2 - 0.42, 0.21); ctx.stroke();
    ctx.fillStyle = coat; ctx.beginPath(); ctx.ellipse(rx, 0, 0.17, 0.22, 0, 0, Math.PI * 2); ctx.fill();
    const helmet = h & 4;
    ctx.fillStyle = helmet ? ["#f2f2f2", "#e2462f", "#2a5d9f", "#222"][(h >>> 5) % 4] : HAIR[(h >>> 3) % HAIR.length];
    ctx.beginPath(); ctx.ellipse(rx + 0.12, 0, helmet ? 0.15 : 0.11, helmet ? 0.12 : 0.1, 0, 0, Math.PI * 2); ctx.fill();
    if (a.speed > 0.3) {
      const k = Math.sin(t * 6 + (h % 7)) * 0.08;
      ctx.fillStyle = "#2a2a30";
      circle(ctx, rx + 0.2 + k, 0.13, 0.05); ctx.fill();
      circle(ctx, rx + 0.2 - k, -0.13, 0.05); ctx.fill();
    }
  }

  // Pedestrian variant (decoration only): about 1.5 % wheelchair users,
  // 3 % with a pram, 6 % children, 12 % with a bag, the rest adults.
  function personKind(a) {
    const h = hash(a.id) % 1000;
    if (h < 15) return "wheelchair";
    if (h < 45) return "pram";
    if (h < 105) return "child";
    if (h < 225) return "bag";
    return "adult";
  }
  function drawPerson(ctx, a, t, paint, decor) {
    const h = hash(a.id);
    const kind = decor ? personKind(a) : "adult";
    const coat = paint || CLOTHES[h % CLOTHES.length];
    const hair = HAIR[(h >>> 4) % HAIR.length];
    const skin = SKIN[(h >>> 8) % SKIN.length];
    // Shoulder width from the footprint (2 x radius), a child 0.75 of that.
    const s = (kind === "child" ? 0.75 : 1) * Math.max(0.36, Math.min(0.55, a.width));
    const walking = a.speed > 0.2;
    const phase = t * (kind === "child" ? 9 : 7) + (h % 10);
    const sw = walking ? Math.sin(phase) : 0;
    ctx.fillStyle = "rgba(0,0,0,0.22)";
    ctx.beginPath(); ctx.ellipse(0.08, -0.08, s * 0.55, s * 0.62, 0, 0, Math.PI * 2); ctx.fill();
    if (kind === "wheelchair") {
      ctx.fillStyle = "#1c1c1c";
      roundRect(ctx, -0.32, s * 0.6, 0.6, 0.07, 0.03); ctx.fill();
      roundRect(ctx, -0.32, -s * 0.6 - 0.07, 0.6, 0.07, 0.03); ctx.fill();
      ctx.fillStyle = "#555b63"; roundRect(ctx, -0.3, -s * 0.55, 0.5, s * 1.1, 0.06); ctx.fill();
      ctx.fillStyle = "#333"; ctx.fillRect(0.25, -0.12, 0.18, 0.24);
      ctx.fillStyle = coat; ctx.beginPath(); ctx.ellipse(-0.05, 0, 0.14, s * 0.48, 0, 0, Math.PI * 2); ctx.fill();
      ctx.fillStyle = skin; circle(ctx, -0.01, 0, s * 0.22); ctx.fill();
      ctx.fillStyle = hair; ctx.beginPath(); ctx.arc(-0.03, 0, s * 0.22, Math.PI * 0.55, Math.PI * 1.45); ctx.fill();
      return;
    }
    if (kind === "pram") {
      ctx.fillStyle = "#26282c"; roundRect(ctx, 0.38, -0.24, 0.72, 0.48, 0.12); ctx.fill();
      ctx.fillStyle = ["#7c8fa6", "#a65d6b", "#5d7c5a", "#3d3f52"][h % 4];
      roundRect(ctx, 0.5, -0.2, 0.42, 0.4, 0.14); ctx.fill();
      ctx.strokeStyle = "#111"; ctx.lineWidth = 0.04;
      ctx.beginPath(); ctx.moveTo(0.38, -0.2); ctx.lineTo(0.38, 0.2); ctx.stroke();
    }
    if (walking) {
      ctx.strokeStyle = "#2a2a30"; ctx.lineWidth = s * 0.22; ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(0, s * 0.15); ctx.lineTo(sw * s * 0.45, s * 0.17);
      ctx.moveTo(0, -s * 0.15); ctx.lineTo(-sw * s * 0.45, -s * 0.17);
      ctx.stroke();
    }
    ctx.strokeStyle = coat; ctx.lineWidth = s * 0.2; ctx.lineCap = "round";
    ctx.beginPath();
    if (kind === "pram") {
      ctx.moveTo(0, s * 0.42); ctx.lineTo(0.36, 0.18); ctx.moveTo(0, -s * 0.42); ctx.lineTo(0.36, -0.18);
    } else {
      // Arms swing opposite to the legs.
      ctx.moveTo(0, s * 0.45); ctx.lineTo(-sw * s * 0.4, s * 0.5);
      ctx.moveTo(0, -s * 0.45); ctx.lineTo(sw * s * 0.4, -s * 0.5);
    }
    ctx.stroke();
    if (kind === "bag") {
      ctx.fillStyle = ["#5a3d2b", "#1e1e1e", "#7b2d26", "#2d4b6b"][h % 4];
      roundRect(ctx, sw * s * 0.35 - 0.1, -s * 0.62 - 0.08, 0.22, 0.12, 0.03); ctx.fill();
    }
    ctx.fillStyle = coat;
    ctx.beginPath(); ctx.ellipse(0, 0, s * 0.27, s * 0.5, 0, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = skin;
    if (kind !== "pram") {
      circle(ctx, -sw * s * 0.4, s * 0.5, s * 0.07); ctx.fill();
      circle(ctx, sw * s * 0.4, -s * 0.5, s * 0.07); ctx.fill();
    }
    circle(ctx, s * 0.06, 0, s * 0.22); ctx.fill();
    ctx.fillStyle = hair;
    ctx.beginPath(); ctx.arc(s * 0.04, 0, s * 0.22, Math.PI * 0.55, Math.PI * 1.45); ctx.fill();
    ctx.beginPath(); ctx.ellipse(0, 0, s * 0.17, s * 0.2, 0, 0, Math.PI * 2); ctx.fill();
  }

  // Draw one agent. `paint` overrides the body colour (speed colour mode).
  // o: { leftHand, t, decor, now, turnOf(laneId) -> "left" | "right" | ... }
  function drawAgent(ctx, a, o, paint) {
    const fl = a.flags | 0;
    const braking = !!(fl & 1) || (a.accel != null && a.accel < -1.5);
    const doors = !!(fl & 8);
    const kerb = o.leftHand ? 1 : -1;
    // Turn signal: during a lane change (an offset > 0 is left of the new
    // lane's centre, so the move is to the right), or on a turning connector.
    let blinkSide = 0;
    if ((fl & 4) && a.offset) blinkSide = a.offset > 0 ? -1 : 1;
    else if (o.turnOf && a.lane != null) {
      const t = o.turnOf(a.lane);
      if (t === "left") blinkSide = 1;
      else if (t === "right") blinkSide = -1;
    }
    // About 1.3 flashes per second (within the 1-2 Hz of vehicle rules).
    const blinkOn = Math.floor(((o.now || 0) + (hash(a.id) % 400)) / 380) % 2 === 0;
    ctx.save();
    ctx.translate(a.x, a.y);
    ctx.rotate(a.heading);
    if (fl & 32) ctx.globalAlpha = 0.4;
    switch (a.kind) {
      case "car": {
        const taxi = (hash(a.id) >>> 8) % 1000 < (o.taxiShare || 0) * 1000;
        drawCar(ctx, a, paint || (taxi ? TAXI : CAR_PAINT[hash(a.id) % CAR_PAINT.length]), braking, blinkSide, blinkOn);
        if (taxi) { ctx.fillStyle = "#fff8dc"; ctx.fillRect(-a.length * 0.06, -0.35, 0.25, 0.7); } // roof light
        break;
      }
      case "truck": drawTruck(ctx, a, braking, blinkSide, blinkOn); break;
      case "bus": drawBus(ctx, a, braking, doors, kerb, blinkSide, blinkOn); break;
      case "tram": drawRailVehicle(ctx, a, paint || TRAM_PAINT, 9.5, doors, true); break;
      case "train": drawRailVehicle(ctx, a, paint || TRAIN_PAINT, 20, doors, false); break;
      case "bike": drawCycle(ctx, a, false, paint, o.t || 0); break;
      case "e_scooter": drawCycle(ctx, a, true, paint, o.t || 0); break;
      case "pedestrian": drawPerson(ctx, a, o.t || 0, paint, o.decor !== false); break;
      default:
        ctx.fillStyle = paint || "#ccc";
        ctx.fillRect(-a.length / 2, -a.width / 2, a.length, a.width);
    }
    if (paint && (a.kind === "bus" || a.kind === "truck")) {
      ctx.strokeStyle = paint; ctx.lineWidth = 0.25; ctx.globalAlpha = 1;
      ctx.strokeRect(-a.length / 2, -a.width / 2, a.length, a.width);
    }
    ctx.restore();
  }

  window.TrafficDetailed = { parkedVehicles,
    prepare, drawNetwork, drawUpper, hasUpper, levelOfZ, drawPlanCrossings, drawCrossingGates, drawBuildings, drawBuilding, drawPlatform, drawEntrance, drawRxr,
    splitLane, bandOf, makeBuilding, polysOverlap, convexHull, drawSignals, drawSignalHead, drawSigns, drawSignFace, signSize, drawAgent,
    drawArrow, drawYieldLine, drawBikeSymbol, personKind, carType, geometricTurn, hash, pointAt, PAL,
  };
})();
