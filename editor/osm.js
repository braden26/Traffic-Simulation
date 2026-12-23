// Import of streets from OpenStreetMap: from the text of an .osm file (XML, as
// openstreetmap.org > Export gives it) or of an Overpass JSON answer to nodes
// and roads of a scenario. No dependencies, no DOM: the tests run it in Node.
//
// Map data (c) OpenStreetMap contributors, Open Database License (ODbL).
//
// A map has much that the simulation cannot use as it is: junctions made of
// many nodes some metres apart, one road in many short ways, two lines for the
// two sides of an avenue. So the steps are: read, cut to the box, make a graph
// of the junctions, join short pieces, then set lanes, signs and signals.
(function (root) {
  "use strict";
  // Class -> lanes of a one-way road, lanes for each direction of a two-way
  // road, speed (km/h), priority, sidewalk (m).
  const CLASSES = {
    motorway: [2, 2, 100, 6, 0], trunk: [2, 2, 80, 5, 0], primary: [2, 1, 50, 4, 3], secondary: [2, 1, 50, 3, 3], tertiary: [1, 1, 50, 2, 2.5],
    motorway_link: [1, 1, 60, 5, 0], trunk_link: [1, 1, 60, 4, 0], primary_link: [1, 1, 50, 3, 0], secondary_link: [1, 1, 50, 2, 0], tertiary_link: [1, 1, 40, 1, 0],
    unclassified: [1, 1, 50, 1, 2.5], residential: [1, 1, 40, 0, 2.5], living_street: [1, 1, 15, 0, 2.5], service: [1, 1, 20, -1, 0], busway: [1, 1, 50, 1, 0],
  };
  const MAX_LANES = 5;
  const LANE_W = 3.25, BIKE_W = 1.8;
  const V = (x, y) => ({ x, y });
  const dist = (a, b) => Math.hypot(a.x - b.x, a.y - b.y);
  const length = (pts) => { let s = 0; for (let i = 1; i < pts.length; i++) s += dist(pts[i - 1], pts[i]); return s; };

  // ------------------------------------------------------------ read
  function unescape(s) {
    return s.replace(/&(#x?[0-9a-fA-F]+|\w+);/g, (m, c) => {
      if (c[0] === "#") return String.fromCodePoint(c[1] === "x" ? parseInt(c.slice(2), 16) : parseInt(c.slice(1), 10));
      return { amp: "&", lt: "<", gt: ">", quot: '"', apos: "'" }[c] || m;
    });
  }
  function readXml(text) {
    const nodes = new Map(), ways = [], relations = [];
    let bounds = null, on = null;
    // The files are made by programs: one tag after the other, no CDATA.
    const tag = /<(\/?)(\w+)((?:\s+[\w:]+\s*=\s*(?:"[^"]*"|'[^']*'))*)\s*(\/?)>/g;
    for (let m; (m = tag.exec(text)); ) {
      const [, end, name, list, closed] = m;
      if (end) { if (name === "node" || name === "way" || name === "relation") on = null; continue; }
      if (!["node", "way", "nd", "tag", "bounds", "relation", "member"].includes(name)) continue;
      const a = {};
      for (const q of list.matchAll(/([\w:]+)\s*=\s*(?:"([^"]*)"|'([^']*)')/g)) a[q[1]] = q[2] === undefined ? q[3] : q[2];
      if (name === "bounds") bounds = { s: +a.minlat, w: +a.minlon, n: +a.maxlat, e: +a.maxlon };
      else if (name === "node") { const o = { lat: +a.lat, lon: +a.lon, tags: {} }; nodes.set(a.id, o); on = closed ? null : o; }
      else if (name === "way") { const o = { id: a.id, nodes: [], tags: {} }; ways.push(o); on = closed ? null : o; }
      else if (name === "relation") { const o = { members: [], tags: {} }; relations.push(o); on = closed ? null : o; }
      else if (name === "member" && on && on.members) on.members.push({ type: a.type, ref: a.ref, role: a.role });
      else if (name === "nd" && on && on.nodes) on.nodes.push(a.ref);
      else if (name === "tag" && on) on.tags[unescape(a.k)] = unescape(a.v);
    }
    return { nodes, ways, relations, bounds };
  }
  function readJson(data) {
    const nodes = new Map(), ways = [];
    for (const e of data.elements) {
      if (e.type === "node") nodes.set(String(e.id), { lat: e.lat, lon: e.lon, tags: e.tags || {} });
      else if (e.type === "way" && e.nodes) {
        ways.push({ id: String(e.id), nodes: e.nodes.map(String), tags: e.tags || {} });
        // "out geom" gives the points with the way.
        (e.geometry || []).forEach((g, k) => { const id = String(e.nodes[k]); if (g && !nodes.has(id)) nodes.set(id, { lat: g.lat, lon: g.lon, tags: {} }); });
      }
    }
    const relations = data.elements.filter((e) => e.type === "relation" && e.members)
      .map((e) => ({ members: e.members.map((m) => ({ type: m.type, ref: String(m.ref), role: m.role })), tags: e.tags || {} }));
    return { nodes, ways, relations, bounds: null };
  }
  function isOsm(text) {
    const s = text.slice(0, 2000);
    return /<osm[\s>]/.test(s) || (/^\s*\{/.test(s) && /"elements"\s*:/.test(s) && !/"traffic-scenario"/.test(s));
  }

  // ------------------------------------------------------------ tags
  const number = (s) => { const v = parseFloat(s); return isFinite(v) ? v : null; };
  function speedOf(tags, usual) {
    const v = number(tags.maxspeed);
    if (v === null || v <= 0) return usual;
    return Math.min(130, Math.max(10, Math.round(/mph/.test(tags.maxspeed) ? v * 1.609344 : v)));
  }
  // What a way is as a road, or null.
  function wayRoad(tags, opt) {
    const c = CLASSES[tags.highway];
    if (!c || tags.area === "yes" || (tags.highway === "service" && !opt.service)) return null;
    if (["no", "private"].includes(tags.access) || ["no", "private"].includes(tags.motor_vehicle) || tags.highway === "busway") return null;
    if (tags.highway === "service" && ["parking_aisle", "driveway", "drive-through"].includes(tags.service)) return null;
    const ring = tags.junction === "roundabout" || tags.junction === "circular";
    const back = tags.oneway === "-1" || tags.oneway === "reverse";
    const oneway = back || ["yes", "true", "1"].includes(tags.oneway) || (tags.oneway !== "no" && (ring || tags.highway === "motorway" || tags.highway === "motorway_link"));
    const total = number(tags.lanes);
    const clamp = (n) => Math.min(MAX_LANES, Math.max(1, Math.floor(n)));
    let f, b;
    if (oneway) { f = clamp(total || c[0]); b = 0; } else {
      f = clamp(number(tags["lanes:forward"]) || (total ? (total - (number(tags["lanes:both_ways"]) || 0)) / 2 : c[1]));
      b = clamp(number(tags["lanes:backward"]) || (total ? (total - (number(tags["lanes:both_ways"]) || 0)) / 2 : c[1]));
    }
    const bikes = (side) => ["lane", "track", "opposite_lane", "opposite_track"].includes(tags["cycleway:" + side] || tags["cycleway:both"] || tags.cycleway);
    const speed = speedOf(tags, c[2]);
    const fast = c[2] >= 80;
    const lanes = (n, bike) => {
      const out = Array.from({ length: n }, (_, k) => ({ type: fast || k ? "motor" : "road", speed_kmh: speed }));
      if (bike && !fast) out.unshift({ type: "bike" });
      return out;
    };
    const walk = /^(no|none|separate)$/.test(tags.sidewalk || "") && tags.sidewalk !== "separate" ? 0 : c[4];
    const layer = Math.round(number(tags.layer) || 0) || (tags.bridge && tags.bridge !== "no" ? 1 : tags.tunnel && tags.tunnel !== "no" ? -1 : 0);
    const r = { forward: lanes(f, bikes("right")), backward: b ? lanes(b, bikes("left")) : [], priority: ring ? 9 : c[3], sidewalk: ring ? Math.min(2, walk) : walk, ring, layer };
    return { ...r, reversed: back };
  }
  const widthOf = (e) => [...e.forward, ...e.backward].reduce((s, l) => s + (l.type === "bike" ? BIKE_W : LANE_W), 0);

  // ------------------------------------------------------------ geometry
  // Keep the points that matter (Douglas-Peucker).
  function simplify(pts, tol) {
    if (pts.length < 3) return pts;
    const a = pts[0], b = pts[pts.length - 1], L = dist(a, b);
    let k = 0, far = 0;
    for (let i = 1; i < pts.length - 1; i++) {
      const p = pts[i];
      const d = L < 1e-9 ? dist(a, p) : Math.abs((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)) / L;
      if (d > far) { far = d; k = i; }
    }
    if (far <= tol) return [a, b];
    return [...simplify(pts.slice(0, k + 1), tol).slice(0, -1), ...simplify(pts.slice(k), tol)];
  }
  // The parts of a line inside a box. Each part: points, with `id` where it is a map node.
  function clip(line, box) {
    const inside = (p) => p.x >= box.x0 && p.x <= box.x1 && p.y >= box.y0 && p.y <= box.y1;
    const out = [];
    let cur = null;
    for (let i = 0; i < line.length; i++) {
      const p = line[i], q = line[i - 1];
      if (q) {
        // Where the piece q-p goes in and out (Liang-Barsky).
        let t0 = 0, t1 = 1;
        const dx = p.x - q.x, dy = p.y - q.y;
        for (const [d, r] of [[-dx, q.x - box.x0], [dx, box.x1 - q.x], [-dy, q.y - box.y0], [dy, box.y1 - q.y]]) {
          if (d === 0) { if (r < 0) t1 = -1; } else if (d < 0) t0 = Math.max(t0, r / d); else t1 = Math.min(t1, r / d);
        }
        if (t0 < t1) {
          if (!inside(q)) cur = [V(q.x + dx * t0, q.y + dy * t0)];
          if (!inside(p)) { cur.push(V(q.x + dx * t1, q.y + dy * t1)); out.push(cur); cur = null; }
        }
      }
      if (inside(p)) { if (!cur) cur = []; cur.push(p); }
    }
    if (cur) out.push(cur);
    return out.filter((l) => l.length > 1);
  }

  // ------------------------------------------------------------ the graph
  // Edges: { a, b (node objects), pts, forward, backward, priority, sidewalk, ring, layers: [[s0, s1, layer]] }.
  class Graph {
    constructor() { this.nodes = new Set(); this.edges = new Set(); }
    node(x, y, tags) { const n = { x, y, edges: new Set(), tags: tags || {}, signal: false, stops: 0, allStop: false, walk: false, weight: 1 }; this.nodes.add(n); return n; }
    add(e) { this.edges.add(e); e.a.edges.add(e); e.b.edges.add(e); return e; }
    remove(e) { this.edges.delete(e); e.a.edges.delete(e); e.b.edges.delete(e); }
    drop(n) { for (const e of [...n.edges]) this.remove(e); this.nodes.delete(n); }
  }
  // Number of roads that meet at a node (a road that comes back counts twice).
  const degree = (n) => { let d = 0; for (const e of n.edges) d += (e.a === n) + (e.b === n); return d; };
  function reversed(e) {
    const L = length(e.pts);
    return { ...e, a: e.b, b: e.a, pts: [...e.pts].reverse(), forward: e.backward, backward: e.forward, layers: e.layers.map(([s, t, l]) => [L - t, L - s, l]).reverse(), signs: e.signs.map((q) => ({ ...q, s: L - q.s, dir: -q.dir })) };
  }
  const lanesKey = (e) => JSON.stringify([e.forward, e.backward, e.priority, e.sidewalk, e.ring]);
  // Two roads in one line become one where nothing else meets them.
  function joinLines(g) {
    for (const n of [...g.nodes]) {
      if (degree(n) !== 2 || n.edges.size !== 2) continue;
      let [p, q] = [...n.edges];
      if (p.b !== n) p = reversed(p);
      if (q.a !== n) q = reversed(q);
      // Both directions must go on: a one-way road cannot join a two-way one.
      if (!p.forward.length !== !q.forward.length || !p.backward.length !== !q.backward.length) continue;
      const lp = length(p.pts), lq = length(q.pts);
      if (lanesKey(p) !== lanesKey(q) && Math.min(lp, lq) > 60) continue;
      if (p.a === q.b) continue;
      const main = lp >= lq ? p : q;
      for (const e of [...n.edges]) g.remove(e);
      g.nodes.delete(n);
      const signs = [...p.signs, ...q.signs.map((s) => ({ ...s, s: s.s + lp }))];
      if (n.signal) signs.push({ kind: "signal", s: lp, dir: 0 });
      if (n.walk) signs.push({ kind: "walk", s: lp, dir: 0 });
      let e = { ...main, a: p.a, b: q.b, pts: [...p.pts, ...q.pts.slice(1)], layers: [...p.layers, ...q.layers.map(([s, t, l]) => [s + lp, t + lp, l])], signs };
      if (!e.forward.length) e = reversed(e);
      g.add(e);
    }
  }
  // Room (m) that a junction takes from each of its roads.
  function reach(n) {
    if (degree(n) < 3) return 2;
    let w = 0;
    for (const e of n.edges) w = Math.max(w, widthOf(e) / 2 + e.sidewalk);
    return w + 5;
  }
  // Put node m into node n: their roads meet at one place between them.
  function merge(g, n, m) {
    const w = n.weight + m.weight;
    const at = V((n.x * n.weight + m.x * m.weight) / w, (n.y * n.weight + m.y * m.weight) / w);
    n.x = at.x; n.y = at.y; n.weight = w;
    n.signal = n.signal || m.signal; n.allStop = n.allStop || m.allStop; n.stops += m.stops; n.walk = n.walk || m.walk;
    for (const e of [...m.edges]) {
      g.remove(e);
      if (e.a === m) e.a = n;
      if (e.b === m) e.b = n;
      g.add(e);
    }
    g.nodes.delete(m);
    const clear = reach(n);
    for (const e of n.edges) {
      const old = length(e.pts);
      let pts = e.pts.slice(1, -1);
      if (e.a === n) while (pts.length && dist(pts[0], n) < clear) pts.shift();
      if (e.b === n) while (pts.length && dist(pts[pts.length - 1], n) < clear) pts.pop();
      e.pts = [V(e.a.x, e.a.y), ...pts, V(e.b.x, e.b.y)];
      const k = length(e.pts) / (old || 1);
      e.layers = e.layers.map(([s, t, l]) => [s * k, t * k, l]);
      e.signs = e.signs.map((q) => ({ ...q, s: q.s * k }));
    }
  }
  function shorten(g, opt) {
    let work = false;
    // Where the core found a road too short: join its two junctions.
    const tight = (e, L) => L < 150 && (opt.tight || []).some((q) => dist(q, pointAt(e.pts, L / 2)) < 12);
    for (;;) {
      let best = null, short = 0;
      for (const e of g.edges) {
        const L = length(e.pts), need = reach(e.a) + reach(e.b) + 8 + (tight(e, L) ? 1000 : 0);
        if (e.a === e.b) { if (L < 90) { g.remove(e); work = true; } continue; }
        if (L < need && need - L > short) { short = need - L; best = e; }
      }
      if (!best) return work;
      work = true;
      g.remove(best);
      const { a, b } = best;
      // A short dead end goes away; between two junctions they become one.
      if (!a.edges.size || !b.edges.size) { for (const n of [a, b]) if (!n.edges.size) g.nodes.delete(n); } else merge(g, a, b);
    }
  }
  // Largest distance of a line from the straight line between its ends.
  function bow(pts) {
    const a = pts[0], b = pts[pts.length - 1], L = dist(a, b) || 1;
    return Math.max(0, ...pts.map((p) => Math.abs((b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x)) / L));
  }
  // Two roads between the same two junctions: the two sides of an avenue
  // become one road; of two equal ones only the first stays.
  function joinSides(g) {
    let work = false;
    // At the edge of the map the two sides end apart: put the ends together.
    for (const n of [...g.nodes]) {
      if (degree(n) < 3) continue;
      const outer = [...n.edges].filter((e) => !e.backward.length && !e.ring && degree(e.a === n ? e.b : e.a) === 1);
      for (const e of outer) for (const f of outer) {
        if (e.a !== n || f.b !== n || dist(e.b, f.a) > 35 || !g.nodes.has(e.b) || !g.nodes.has(f.a) || e.b === f.a) continue;
        merge(g, e.b, f.a);
        work = true;
      }
    }
    for (const e of [...g.edges]) {
      if (!g.edges.has(e)) continue;
      for (const q of [...e.a.edges]) {
        if (q === e || !g.edges.has(e) || !((q.a === e.a && q.b === e.b) || (q.a === e.b && q.b === e.a))) continue;
        const f = q.a === e.a ? q : reversed(q);
        const mid = (pts) => { let s = length(pts) / 2; for (let i = 1; i < pts.length; i++) { const d = dist(pts[i - 1], pts[i]); if (s <= d) return V(pts[i - 1].x + ((pts[i].x - pts[i - 1].x) * s) / d, pts[i - 1].y + ((pts[i].y - pts[i - 1].y) * s) / d); s -= d; } return pts[0]; };
        if (dist(mid(e.pts), mid(f.pts)) > 35 || (Math.max(bow(e.pts), bow(f.pts)) > 40 && e.ring)) continue;
        g.remove(q);
        work = true;
        const lanes = (x, y) => (x.length >= y.length ? x : y);
        const pair = !e.backward.length && !f.forward.length; // opposite one-way roads
        Object.assign(e, { forward: lanes(e.forward, f.forward), backward: lanes(e.backward, f.backward), priority: Math.max(e.priority, f.priority), sidewalk: Math.max(e.sidewalk, f.sidewalk), ring: false });
        if (pair) e.pts = simplify([e.pts[0], ...e.pts.slice(1, -1), e.pts[e.pts.length - 1]], 3);
      }
    }
    return work;
  }

  // Point at distance s along a line.
  function pointAt(pts, s) {
    for (let i = 1; i < pts.length; i++) {
      const d = dist(pts[i - 1], pts[i]);
      if (s <= d && d > 0) return V(pts[i - 1].x + ((pts[i].x - pts[i - 1].x) * s) / d, pts[i - 1].y + ((pts[i].y - pts[i - 1].y) * s) / d);
      s -= d;
    }
    return pts[pts.length - 1];
  }
  // Nearest place on a line: distance to the left of it (lat), the direction
  // there, and `past`: beyond the last point.
  function beside(pts, p) {
    let best = null;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i], l = dist(a, b);
      if (!l) continue;
      const u = V((b.x - a.x) / l, (b.y - a.y) / l), k = (p.x - a.x) * u.x + (p.y - a.y) * u.y, t = Math.min(l, Math.max(0, k));
      const q = V(a.x + u.x * t, a.y + u.y * t), d = dist(p, q);
      if (!best || d < best.d) best = { d, q, u, lat: u.x * (p.y - a.y) - u.y * (p.x - a.x), past: i === pts.length - 1 && k > l };
    }
    return best;
  }
  // A map draws a ramp from the middle line of the motorway, so for a long way
  // the two roads lie on each other. Where two roads leave a junction at less
  // than SPREAD, the smaller one goes to the side of the larger one.
  function moveNode(n, p) {
    n.x = p.x; n.y = p.y;
    for (const e of n.edges) {
      e.pts = [...e.pts];
      if (e.a === n) e.pts[0] = V(p.x, p.y);
      if (e.b === n) e.pts[e.pts.length - 1] = V(p.x, p.y);
    }
  }
  const SPREAD = (25 * Math.PI) / 180;
  function spreadRoads(g) {
    for (const n of g.nodes) {
      if (degree(n) < 3) continue;
      const from = (e) => (e.a === n ? e.pts : [...e.pts].reverse());
      const size = (e) => e.priority * 100 + widthOf(e);
      const arms = [...n.edges].filter((e) => e.a !== e.b).sort((p, q) => size(q) - size(p));
      for (let i = 1; i < arms.length; i++) for (let j = 0; j < i; j++) {
        const e = arms[i], main = from(arms[j]), pts = from(e), L = length(pts);
        const way = (l) => { const q = pointAt(l, Math.min(25, length(l))); return Math.atan2(q.y - n.y, q.x - n.x); };
        const turn = Math.abs(Math.atan2(Math.sin(way(pts) - way(main)), Math.cos(way(pts) - way(main))));
        if (turn > SPREAD) continue;
        // Two-way roads have their line between the directions.
        const half = (r) => (r.backward.length ? Math.max(widthOf({ ...r, backward: [] }), widthOf({ ...r, forward: [] })) : widthOf(r) / 2) + r.sidewalk;
        const need = half(arms[j]) + half(e) + 1, start = need * 2.2;
        let side = 0;
        for (let s = 5; s < Math.min(L, 150) && !side; s += 5) { const q = beside(main, pointAt(pts, s)); if (Math.abs(q.lat) > 0.5) side = Math.sign(q.lat); }
        if (!side) continue;
        const moved = [];
        let end = -1;
        for (let s = start; s < L - start; s += 8) {
          const p = pointAt(pts, s), q = beside(main, p);
          if (q.past || q.lat * side >= need) { end = s; break; }
          moved.push(V(q.q.x - q.u.y * side * need, q.q.y + q.u.x * side * need));
        }
        const far = e.a === n ? e.b : e.a;
        if (end < 0 && L > start && degree(far) < 3) {
          // Not apart at the far end: that end goes to the side also.
          const q = beside(main, far);
          if (q.past || q.lat * side >= need) continue;
          moveNode(far, V(q.q.x - q.u.y * side * need, q.q.y + q.u.x * side * need));
          const line = [pts[0], ...moved, V(far.x, far.y)];
          e.pts = e.a === n ? line : line.reverse();
          continue;
        }
        if (end < 0) continue; // no place where they are apart
        let s = 0;
        const rest = pts.filter((p, k) => { if (k) s += dist(pts[k - 1], p); return s > end + 1; });
        const line = [pts[0], ...moved, pointAt(pts, end), ...rest];
        if (dist(line[line.length - 1], pts[pts.length - 1]) > 0.01) line.push(pts[pts.length - 1]);
        e.pts = e.a === n ? line : line.reverse();
      }
    }
  }
  // Round the sharp bends: at a corner the inner lane has no room to turn.
  const BEND_RADIUS = 12;
  function roundBends(pts) {
    // A bend very near to an end is a part of the junction.
    let line = pts.filter((p, k) => !k || k === pts.length - 1 || (dist(p, pts[0]) > 12 && dist(p, pts[pts.length - 1]) > 12));
    const out = [line[0]];
    for (let k = 1; k < line.length - 1; k++) {
      const a = line[k - 1], p = line[k], b = line[k + 1], la = dist(a, p), lb = dist(p, b);
      const u = V((p.x - a.x) / la, (p.y - a.y) / la), w = V((b.x - p.x) / lb, (b.y - p.y) / lb);
      const turn = Math.abs(Math.atan2(u.x * w.y - u.y * w.x, u.x * w.x + u.y * w.y));
      if (turn < 0.35) { out.push(p); continue; }
      const t = Math.min(BEND_RADIUS * Math.tan(Math.min(turn, 2.6) / 2), 0.45 * la, 0.45 * lb);
      const n = Math.max(2, Math.ceil(turn / 0.25));
      for (let i = 0; i <= n; i++) {
        const x = i / n, c0 = (1 - x) * (1 - x), c1 = 2 * x * (1 - x), c2 = x * x; // a parabola in the corner
        out.push(V(c0 * (p.x - u.x * t) + c1 * p.x + c2 * (p.x + w.x * t), c0 * (p.y - u.y * t) + c1 * p.y + c2 * (p.y + w.y * t)));
      }
    }
    out.push(line[line.length - 1]);
    return out;
  }

  // The turn bans of a map: { x, y, from, to } with the place and the two
  // directions (angles), because the import joins ways and junctions.
  function readBans(map, place) {
    const bans = [], wayOf = new Map(map.ways.filter((w) => w.tags.highway).map((w) => [w.id, w])), at = new Map();
    // Where a way goes from a node: the angles of its one or two sides.
    const sides = (w, id, into) => {
      const pts = w.nodes.filter((n) => map.nodes.has(n)), k = pts.indexOf(id), out = [];
      const road = wayRoad(w.tags, { service: true });
      if (k < 0 || !road) return out;
      for (const step of [-1, 1]) {
        // A one-way road goes one way only.
        if (!road.backward.length && (step === 1) !== (into === road.reversed)) continue;
        const o = place(map.nodes.get(id));
        let p = null;
        for (let i = k + step; i >= 0 && i < pts.length && !(p && dist(p, o) > 20); i += step) p = place(map.nodes.get(pts[i]));
        if (p) out.push(Math.atan2(p.y - o.y, p.x - o.x));
      }
      return out;
    };
    for (const r of map.relations) {
      const rule = /^(no|only)_(left_turn|right_turn|straight_on)$/.exec(r.tags.restriction || "");
      if (r.tags.type !== "restriction" || !rule) continue;
      const [from, via, to] = ["from", "via", "to"].map((role) => r.members.find((m) => m.role === role));
      if (!from || !via || !to || via.type !== "node" || !map.nodes.has(via.ref) || !wayOf.has(from.ref) || !wayOf.has(to.ref)) continue;
      const a = sides(wayOf.get(from.ref), via.ref, true), c = sides(wayOf.get(to.ref), via.ref, false);
      if (a.length !== 1 || c.length !== 1) continue; // the way goes on after the junction: not clear
      let gone = c;
      if (rule[1] === "only") {
        if (!at.size) for (const w of wayOf.values()) for (const id of new Set(w.nodes)) { if (!at.has(id)) at.set(id, []); at.get(id).push(w); }
        gone = at.get(via.ref).filter((w) => w.id !== from.ref && w.id !== to.ref).flatMap((w) => sides(w, via.ref, false));
      }
      for (const q of gone) bans.push({ ...place(map.nodes.get(via.ref)), from: a[0], to: q });
    }
    return bans;
  }

  // Convert. `opt`: service (also service roads), size (largest width and
  // height, m), tight and drop (places, see `shorten`). Returns { nodes, roads, crossings, info } or throws an Error.
  function convert(text, opt = {}) {
    let map;
    if (/^\s*\{/.test(text)) map = readJson(JSON.parse(text)); else map = readXml(text);
    const ways = [];
    for (const w of map.ways) {
      const road = wayRoad(w.tags, opt);
      const ids = w.nodes.filter((id, k) => map.nodes.has(id) && id !== w.nodes[k - 1]);
      if (road && ids.length > 1) ways.push({ road, ids: road.reversed ? ids.reverse() : ids });
    }
    if (!ways.length) throw new Error("there are no streets in this file");
    // Metres east and north of the middle.
    let b = map.bounds;
    if (!b) {
      b = { s: 90, n: -90, w: 180, e: -180 };
      for (const w of ways) for (const id of w.ids) { const n = map.nodes.get(id); b.s = Math.min(b.s, n.lat); b.n = Math.max(b.n, n.lat); b.w = Math.min(b.w, n.lon); b.e = Math.max(b.e, n.lon); }
    }
    const lat0 = (b.s + b.n) / 2, lon0 = (b.w + b.e) / 2;
    const ky = 111132.95 - 559.85 * Math.cos((2 * lat0 * Math.PI) / 180), kx = 111412.84 * Math.cos((lat0 * Math.PI) / 180) - 93.5 * Math.cos((3 * lat0 * Math.PI) / 180);
    const size = opt.size || 1500;
    const wide = (b.e - b.w) * kx, high = (b.n - b.s) * ky;
    const box = { x0: -Math.min(wide, size) / 2, x1: Math.min(wide, size) / 2, y0: -Math.min(high, size) / 2, y1: Math.min(high, size) / 2 };
    const g = new Graph(), at = new Map(), uses = new Map();
    const lines = [];
    for (const w of ways) {
      const line = w.ids.map((id) => { const n = map.nodes.get(id); return { id, x: (n.lon - lon0) * kx, y: (n.lat - lat0) * ky }; });
      for (const pts of clip(line, box)) {
        lines.push({ road: w.road, pts });
        pts.forEach((p, k) => { if (p.id) uses.set(p.id, (uses.get(p.id) || 0) + (k && k < pts.length - 1 ? 1 : 2)); });
      }
    }
    const nodeAt = (p) => {
      if (p.id && at.has(p.id)) return at.get(p.id);
      const tags = p.id ? map.nodes.get(p.id).tags : {};
      const n = g.node(p.x, p.y, tags);
      n.signal = tags.highway === "traffic_signals"; n.allStop = tags.highway === "stop" && tags.stop === "all"; n.walk = tags.highway === "crossing";
      if (p.id) at.set(p.id, n);
      return n;
    };
    for (const { road, pts } of lines) {
      let from = 0;
      for (let k = 1; k < pts.length; k++) {
        if (k < pts.length - 1 && !(pts[k].id && uses.get(pts[k].id) > 1)) continue;
        const part = pts.slice(from, k + 1);
        from = k;
        const a = nodeAt(part[0]), c = nodeAt(part[part.length - 1]);
        const line = part.map((p) => V(p.x, p.y)), signs = [];
        let s = 0;
        for (let i = 1; i < part.length - 1; i++) {
          s += dist(part[i - 1], part[i]);
          const t = part[i].id ? map.nodes.get(part[i].id).tags : {};
          const dir = { forward: 1, backward: -1 }[t.direction || t["traffic_signals:direction"]] || 0;
          if (t.highway === "traffic_signals" || (t.highway === "crossing" && t.crossing === "traffic_signals")) signs.push({ kind: "signal", s, dir });
          if (t.highway === "crossing") signs.push({ kind: "walk", s, dir: 0 });
          if (t.highway === "stop") signs.push({ kind: t.stop === "all" ? "all" : "stop", s, dir });
        }
        const { forward, backward, priority, sidewalk, ring, layer } = road;
        g.add({ a, b: c, pts: line, forward, backward, priority, sidewalk, ring, layers: [[0, length(line), layer]], signs });
      }
    }
    for (let k = 0; k < 20; k++) {
      joinLines(g);
      if (!(shorten(g, opt) | joinSides(g))) break;
    }
    spreadRoads(g);
    // A road that comes back to its junction: a node in its middle, because a
    // road of a scenario must join two nodes.
    for (const e of [...g.edges]) {
      if (e.a !== e.b) continue;
      const k = Math.floor(e.pts.length / 2), m = g.node(e.pts[k].x, e.pts[k].y), s = length(e.pts.slice(0, k + 1));
      g.remove(e);
      g.add({ ...e, b: m, pts: e.pts.slice(0, k + 1), signs: [] });
      g.add({ ...e, a: m, pts: e.pts.slice(k), layers: e.layers.map(([p, q, l]) => [p - s, q - s, l]), signs: [] });
    }
    // Roads that the core refuses also after that go away.
    for (const q of opt.drop || []) {
      let best = null, d = 12;
      for (const e of g.edges) { const k = dist(q, pointAt(e.pts, length(e.pts) / 2)); if (k < d) { d = k; best = e; } }
      if (best) g.remove(best);
    }
    // Signs and signals on a road count for the junction near them.
    const NEAR = 40;
    for (const e of g.edges) {
      const L = length(e.pts);
      e.stop = { a: false, b: false };
      for (const q of e.signs) {
        const end = q.s < L / 2 ? "a" : "b", n = e[end], d = Math.min(q.s, L - q.s);
        if (d > NEAR || degree(n) < 3) continue;
        // A sign for the traffic that goes away from the junction is not for it.
        if ((end === "a" && q.dir > 0) || (end === "b" && q.dir < 0)) continue;
        if (q.kind === "signal") n.signal = true;
        if (q.kind === "walk") n.walk = true;
        if (q.kind === "all") n.allStop = true;
        if (q.kind === "stop") { e.stop[end] = true; n.stops++; }
      }
    }
    const nodes = [], roads = [], ids = new Map();
    for (const n of g.nodes) {
      const d = degree(n);
      if (!d) continue;
      const id = "o" + (nodes.length + 1);
      ids.set(n, id);
      const ring = [...n.edges].filter((e) => e.ring).length >= 2;
      let into = 0, walks = false;
      for (const e of n.edges) { into += (e.a === n && e.backward.length > 0) + (e.b === n && e.forward.length > 0); walks = walks || e.sidewalk > 0; }
      const control = d < 3 ? "priority" : ring ? "roundabout" : n.signal && into > 1 ? "signal" : n.allStop || (n.stops >= into && into > 2) ? "all_way_stop" : "priority";
      const crossings = d < 3 || ring || !walks ? "none" : control === "signal" ? "signal" : n.walk || control === "all_way_stop" ? "zebra" : "none";
      n.control = control;
      nodes.push({ id, x: n.x, y: n.y, control, crossings });
    }
    for (const e of g.edges) {
      const shape = roundBends(simplify(e.pts, 0.5)).slice(1, -1).map((p) => [p.x, p.y]);
      const r = { id: "w" + (roads.length + 1), from: ids.get(e.a), to: ids.get(e.b), forward: e.forward, backward: e.backward, priority: e.priority, sidewalk: e.sidewalk };
      if (shape.length) r.shape = shape;
      if (e.stop.b && e.b.control === "priority") r.sign_forward = "stop";
      if (e.stop.a && e.a.control === "priority" && e.backward.length) r.sign_backward = "stop";
      r.layers = e.layers.filter((l) => l[2]);
      e.id = r.id;
      roads.push(r);
    }
    // Turn bans: to the nearest junction, and there to the two roads that go
    // in these directions.
    const bans = [], ALIKE = 0.7, turned = (a, c) => Math.abs(Math.atan2(Math.sin(a - c), Math.cos(a - c)));
    for (const q of readBans(map, (n) => V((n.lon - lon0) * kx, (n.lat - lat0) * ky))) {
      let n = null;
      for (const m of g.nodes) if (degree(m) > 2 && dist(m, q) < (n ? dist(n, q) : 35)) n = m;
      if (!n) continue;
      const arm = (angle, into, not) => {
        let best = null;
        for (const e of n.edges) {
          if (e === not || !((e.b === n) === into ? e.forward : e.backward).length) continue;
          const p = pointAt(e.a === n ? e.pts : [...e.pts].reverse(), 25), d = turned(Math.atan2(p.y - n.y, p.x - n.x), angle);
          if (d < (best ? best.d : ALIKE)) best = { e, d };
        }
        return best && best.e;
      };
      const from = arm(q.from, true), to = from && arm(q.to, false, from);
      if (!to || bans.some((t) => t.node === ids.get(n) && t.from === from.id && t.to === to.id)) continue;
      // Never the last way on.
      const on = [...n.edges].filter((e) => e !== from && e !== to && (e.a === n ? e.forward : e.backward).length && !bans.some((t) => t.node === ids.get(n) && t.from === from.id && t.to === e.id));
      if (on.length) bans.push({ node: ids.get(n), from: from.id, to: to.id });
    }
    return { nodes, roads, bans, info: { width: box.x1 - box.x0, height: box.y1 - box.y0, cut: wide > size + 1 || high > size + 1, lat: lat0, lon: lon0 } };
  }
  root.osmImport = { convert, isOsm, readXml, readJson, wayRoad };
})(typeof window !== "undefined" ? window : globalThis);
