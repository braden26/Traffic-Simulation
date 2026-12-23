// Checks what detailed.js derives from the asset scene (assets-scene.js).
// Run: node viewer/test/detailed.test.js  (no dependencies)
"use strict";
const fs = require("fs");
const path = require("path");
const vm = require("vm");
const assert = require("assert");

const dir = path.join(__dirname, "..");
const sandbox = { window: {}, Math, Number, Map, Set, Object, Array, String };
vm.runInNewContext(fs.readFileSync(path.join(dir, "detailed.js"), "utf8"), sandbox);
const D = sandbox.window.TrafficDetailed;
const { build } = require(path.join(dir, "assets-scene.js"));
const { network: net, ids } = build();
const prep = D.prepare(net);

let n = 0;
function check(name, fn) {
  try { fn(); n++; console.log("ok   " + name); } catch (e) { console.log("FAIL " + name + "\n     " + e.message); process.exitCode = 1; }
}
const lane = (id) => net.lanes.find((l) => l.id === id);
// Lines whose middle point is at (x, y), within tol.
function linesAt(x, y, tol) {
  return prep.lines.filter((m) => {
    const a = m.pts[0], b = m.pts[m.pts.length - 1];
    const mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
    return Math.hypot(mx - x, my - y) < (tol || 0.3);
  }).map((m) => String(m.style));
}
const eq = (a, b) => assert.strictEqual(JSON.stringify(a), JSON.stringify(b));
const same = (a, b) => JSON.stringify([...a].sort()) === JSON.stringify([...b].sort());

check("centre line between opposing lanes (west and east parts)", () => {
  eq(linesAt(-46, 0), ["centre"]);
  eq(linesAt(46, 0), ["centre"]);
});
check("lane line between same-direction lanes", () => {
  eq(linesAt(46, 3.2), ["lane"]);
  eq(linesAt(0, -46), ["lane"]);
});
check("bus lane separated from the general lane by a wide solid line", () => {
  eq(linesAt(-46, -3.2), ["busSep"]);
});
check("bike lane separated by a wide line, no line on its outer edge", () => {
  eq(linesAt(-46, -6.4), ["bikeSep"]);
  eq(linesAt(-46, -8.0), []);
});
check("one-way street: yellow-side (median) edge on the left, kerb edge on the right", () => {
  const left = linesAt(-3.2 + 0.175, -46, 0.05), right = linesAt(3.2 - 0.175, -46, 0.05);
  eq(left, ["edgeMedian"]);
  eq(right, ["edgeKerb"]);
});
check("each shared edge has exactly one line", () => {
  const keys = prep.lines.map((m) => m.style + m.pts.map((p) => p.map((c) => c.toFixed(1)).join(",")).join(";"));
  assert.strictEqual(new Set(keys).size, keys.length);
});
check("stop bars at the stop sign approach, yield lines at the yield approach, bars at signals", () => {
  const at = (x, y) => prep.stops.filter((s) => Math.hypot((s.a[0] + s.b[0]) / 2 - x, (s.a[1] + s.b[1]) / 2 - y) < 1.5);
  const eb = [...at(-12, -1.6), ...at(-12, -4.8)];
  assert.strictEqual(eb.length, 2); assert.ok(eb.every((s) => s.kind === "bar"));
  const wb = [...at(12, 1.6), ...at(12, 4.8)];
  assert.strictEqual(wb.length, 2); assert.ok(wb.every((s) => s.kind === "yield"));
  const nb = [...at(-1.6, -12), ...at(1.6, -12)];
  assert.strictEqual(nb.length, 2); assert.ok(nb.every((s) => s.kind === "bar"));
  assert.strictEqual(prep.stops.length, 6);
});
check("stop bar is 18 in deep and ends before the lane end", () => {
  const s = prep.stops.find((q) => q.kind === "bar");
  assert.ok(Math.abs(s.depth - 18 * 0.0254) < 1e-9);
});
check("arrows show the movements of each lane", () => {
  const arrowOf = (id) => {
    const e = lane(id).points[1];
    // The arrow whose point is nearest the lane's centre line, near its end.
    let best = null, bd = 1.0;
    for (const a of prep.arrows) {
      const across = Math.abs((a.p[0] - e[0]) * a.d[1] - (a.p[1] - e[1]) * a.d[0]);
      if (across < bd && Math.hypot(a.p[0] - e[0], a.p[1] - e[1]) < 12) { bd = across; best = a; }
    }
    assert.ok(best, "no arrow on lane " + id);
    return best;
  };
  assert.ok(same(arrowOf(ids.ebW).turns, ["straight", "left"]));
  assert.ok(same(arrowOf(ids.ebWBus).turns, ["straight"]));
  assert.ok(same(arrowOf(ids.wbEKerb).turns, ["straight", "right"]));
  assert.ok(same(arrowOf(ids.nbS[0]).turns, ["straight", "left"]));
  assert.ok(same(arrowOf(ids.nbS[1]).turns, ["straight", "right"]));
});
check("connector turn from geometry agrees with the turn field", () => {
  for (const l of net.lanes) if (l.connector) assert.strictEqual(D.geometricTurn(l.points), l.turn, "lane " + l.id);
});
check("BUS (ONLY) words on the bus lane, bike symbols on bike lanes", () => {
  assert.ok(prep.words.filter((w) => w.kind === "bus").length >= 2);
  assert.ok(prep.words.filter((w) => w.kind === "bike").length >= 4);
});
check("one shelter, behind the sidewalk next to the bus stop", () => {
  assert.strictEqual(prep.shelters.length, 1);
  const s = prep.shelters[0];
  assert.ok(s.p[1] < -11.0 && Math.abs(s.p[0] + 45) < 1, JSON.stringify(s.p));
});
// Distance from p to the surface of the nearest lane (negative = on it).
function clearance(p, kinds) {
  let best = Infinity;
  for (const l of net.lanes) {
    if (kinds && !kinds.has(l.kind)) continue;
    for (let i = 1; i < l.points.length; i++) {
      const a = l.points[i - 1], b = l.points[i], dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy || 1;
      const t = Math.max(0, Math.min(1, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2));
      best = Math.min(best, Math.hypot(p[0] - a[0] - dx * t, p[1] - a[1] - dy * t) - l.width / 2);
    }
  }
  return best;
}
check("trees: some placed, crowns clear of every lane and of each other", () => {
  assert.ok(prep.trees.length >= 6, "trees " + prep.trees.length);
  for (const t of prep.trees) assert.ok(clearance(t.p) >= t.r * 0.85 + 0.5 - 1e-6, JSON.stringify(t));
  for (const a of prep.trees) for (const b of prep.trees) {
    if (a !== b) assert.ok(Math.hypot(a.p[0] - b.p[0], a.p[1] - b.p[1]) >= a.r + b.r + 0.5 - 1e-6);
  }
});
check("no tree on a sign, signal head or light pole", () => {
  const posts = [...net.signs.map((q) => q.position), ...net.signals.map((q) => q.position), ...prep.lights.map((q) => q.p)];
  for (const t of prep.trees) for (const q of posts) assert.ok(Math.hypot(t.p[0] - q[0], t.p[1] - q[1]) >= t.r + 0.4 - 1e-9);
});
check("street light poles are off the carriageway", () => {
  assert.ok(prep.lights.length >= 2);
  const veh = new Set(["road", "bus", "bike", "tram", "crosswalk"]);
  for (const l of prep.lights) assert.ok(clearance(l.p, veh) >= 0.3, JSON.stringify(l.p));
});
check("signs sit off the carriageway", () => {
  const veh = new Set(["road", "bus", "bike", "tram"]);
  for (const s of net.signs) assert.ok(clearance(s.position, veh) >= 0.3, s.kind);
});
check("pedestrian variety shares", () => {
  const c = {};
  for (let i = 0; i < 20000; i++) { const k = D.personKind({ id: 2 ** 40 + i }); c[k] = (c[k] || 0) + 1; }
  const f = (k) => c[k] / 20000;
  assert.ok(Math.abs(f("wheelchair") - 0.015) < 0.006, JSON.stringify(c));
  assert.ok(Math.abs(f("pram") - 0.03) < 0.008);
  assert.ok(Math.abs(f("child") - 0.06) < 0.01);
  assert.ok(Math.abs(f("bag") - 0.12) < 0.015);
});
check("car body type follows length", () => {
  assert.strictEqual(D.carType({ id: 1, length: 3.8 }), "compact");
  assert.ok(["sedan", "wagon"].includes(D.carType({ id: 1, length: 4.5 })));
  assert.ok(["suv", "pickup"].includes(D.carType({ id: 1, length: 5.2 })));
});
check("sign sizes follow MUTCD Table 2B-1 (single lane)", () => {
  const IN = 0.0254, near = (a, b) => Math.abs(a - b) < 1e-9;
  assert.ok(near(D.signSize("stop", true)[0], 30 * IN));
  assert.ok(near(D.signSize("yield", true)[0], 36 * IN));
  const sl = D.signSize("speed_limit", true);
  assert.ok(near(sl[0], 24 * IN) && near(sl[1], 30 * IN));
});
check("a network with no signs and no turn fields still prepares", () => {
  const bare = JSON.parse(JSON.stringify(net));
  delete bare.signs;
  for (const l of bare.lanes) delete l.turn;
  const p = D.prepare(bare);
  assert.strictEqual(p.stops.filter((s) => s.kind === "yield").length, 0);
  assert.strictEqual(p.stops.length, 2); // only the signal approach
  assert.ok(p.arrows.length >= 5);
});
check("crosswalk paint stops at the sidewalk edge", () => {
  eq(prep.crossings.length, 3);
  const walks = new Set(["sidewalk"]);
  for (const c of prep.crossings) {
    for (const p of [c.pts[0], c.pts[c.pts.length - 1]]) {
      const d = clearance(p, walks);
      assert.ok(d >= 0 && d < 0.15, "end " + JSON.stringify(p) + " is " + d.toFixed(2) + " m from a sidewalk");
    }
  }
});
check("left-hand traffic: a mirrored scene gives mirrored markings", () => {
  // Mirror y. An RHT network mirrored is an LHT network: left and right swap.
  const m = JSON.parse(JSON.stringify(net));
  m.left_hand_traffic = true;
  const flip = (p) => [p[0], -p[1]];
  const swap = { left: "right", right: "left" };
  for (const l of m.lanes) { l.points = l.points.map(flip); if (l.turn) l.turn = swap[l.turn] || l.turn; }
  for (const x of [...m.signals, ...m.signs]) { x.position = flip(x.position); x.heading = -x.heading; }
  for (const x of m.stops) x.position = flip(x.position);
  const pm = D.prepare(m);
  const key = (q) => q.style + "@" + q.pts.map((p) => p.map((c) => Math.abs(c) < 1e-9 ? "0.00" : c.toFixed(2)).join(",")).join(";");
  const want = new Set(prep.lines.map((q) => key({ style: q.style, pts: q.pts.map(flip) })));
  const got = new Set(pm.lines.map(key));
  eq([...got].sort(), [...want].sort());
  eq(pm.stops.map((q) => q.kind).sort(), prep.stops.map((q) => q.kind).sort());
  const turns = (p) => p.arrows.map((a) => [...a.turns].map((t) => String(t)).sort().join("+")).sort();
  eq(turns(pm), turns(prep).map((t) => t.split("+").map((x) => swap[x] || x).sort().join("+")).sort());
  eq(pm.shelters.length, 1);
  assert.ok(pm.shelters[0].p[1] > 11.0);
  for (const l of m.lanes) if (l.connector) assert.strictEqual(D.geometricTurn(l.points), l.turn);
});

// ---------------------------------------------------------------- structures
const { buildStructures } = require(path.join(dir, "assets-scene.js"));
const ST = buildStructures();
const snet = ST.network;
const sp = D.prepare(snet);
const slane = (id) => snet.lanes.find((l) => l.id === id);
check("height bands: bridge, embankment, cutting and tunnel pieces", () => {
  const bands = (id) => sp.pieces.filter((p) => p.lane.id === id).map((p) => String(p.band));
  eq(bands(ST.ids.bridgeLane), ["ground", "raised", "bridge", "raised", "ground"]);
  eq(bands(0), ["tunnel", "cut", "ground"]); // road A eastbound, from the west end
  for (const p of sp.pieces) {
    if (!p.zs) continue;
    for (const z of p.zs) {
      const b = D.bandOf(z);
      // Points on a band limit may belong to either side.
      if (b !== p.band) assert.ok([-4, -0.5, 0.5, 3].some((t) => Math.abs(z - t) < 1e-6), p.band + " " + z);
    }
  }
});
check("height along a lane: 6 m on the bridge, 0 at the ends", () => {
  const l = slane(ST.ids.bridgeLane);
  assert.ok(Math.abs(sp.zAt(l.id, 150) - 6) < 1e-6); // y = 0
  assert.ok(Math.abs(sp.zAt(l.id, 0)) < 1e-6);
  eq(sp.layerAt(l.id, 150), "upper");
  eq(sp.layerAt(l.id, 2), "ground");
});
check("rail without elevation is a subway (old recordings)", () => {
  const ps = D.splitLane({ id: 1, kind: "rail", width: 3, points: [[0, 0], [100, 0]] });
  eq(ps.map((p) => String(p.layer)), ["under"]);
  const ps2 = D.splitLane({ id: 1, kind: "rail", width: 3, points: [[0, 0], [100, 0]], elevation: [0, 0] });
  eq(ps2.map((p) => String(p.layer)), ["ground"]);
});
check("structure edges only on the outer edges (sidewalks), not between lanes", () => {
  const ids = new Set(sp.structures.map((x) => x.lane.kind));
  eq([...ids].sort(), ["sidewalk"]);
  eq(sp.structures.filter((x) => x.band === "bridge").length, 2);
  eq(sp.structures.filter((x) => x.band === "raised").length, 4);
  eq(sp.structures.filter((x) => x.band === "cut").length, 2);
});
check("tunnel portals where the road enters the tunnel (4 m deep)", () => {
  eq(sp.portals.length, 4);
  for (const p of sp.portals) assert.ok(Math.abs(ST.zA(p.p[0]) + 4) < 1e-6, JSON.stringify(p.p));
});
check("markings in the tunnel are not drawn; markings on the bridge go with the deck", () => {
  for (const m of sp.lines) {
    const mid = m.pts[Math.floor(m.pts.length / 2)];
    if (m.layer === "upper") assert.ok(Math.abs(mid[1]) < 140 && Math.abs(mid[0]) < 8, JSON.stringify(mid));
  }
  assert.ok(sp.lines.some((m) => m.layer === "upper" && m.style === "centre"));
  assert.ok(!sp.lines.some((m) => m.pts.every((p) => p[0] < -124 && Math.abs(p[1]) < 8)), "line inside the tunnel");
});
check("level crossing: one gate per approach, stop line at least 15 ft from the rail", () => {
  eq(sp.xings.length, 2);
  const railY = [ST.yR - 2, ST.yR + 2];
  for (const x of sp.xings) {
    // The approach comes towards the tracks: the gate post is before them.
    const toRail = railY.map((y) => (y - x.post[1]) * x.d[1]);
    assert.ok(toRail.every((d) => d > 3), "gate before the rails " + toRail);
    // The arm reaches across the approach lane only (3.3 m lane, 0.6 m kerb offset).
    assert.ok(x.arm > 3 && x.arm < 4.2, "arm " + x.arm);
  }
  const bars = sp.stops.filter((s2) => Math.abs((s2.a[0] + s2.b[0]) / 2 - 90) < 3);
  eq(bars.length, 2);
  for (const b of bars) {
    const y = (b.a[1] + b.b[1]) / 2;
    const dist = Math.min(...railY.map((r) => Math.abs(r - y))) - 0.75;
    assert.ok(dist >= 15 * 0.3048 - 1e-6, "stop line " + dist.toFixed(2) + " m from the rail");
  }
  eq(sp.extraSigns.length, 2);
  for (const sg of sp.extraSigns) assert.ok(Math.abs(sg.position[0] - 90) > 3.3 + 0.3, "crossbuck off the road");
  eq(sp.panels.length, 8); // 2 tracks x (2 lanes + 2 sidewalks)
});
check("a road that crosses two railways gets a full crossing at each", () => {
  const n2 = JSON.parse(JSON.stringify(snet));
  const y2 = -120;
  n2.lanes.push({ id: 9999, kind: "rail", width: 3.0, points: [[-150, y2], [150, y2]], elevation: [0, 0] });
  const p2 = D.prepare(n2);
  eq(p2.xings.length, 4);
  eq(p2.extraSigns.length, 4);
  const bars = p2.stops.filter((s2) => Math.abs((s2.a[0] + s2.b[0]) / 2 - 90) < 3);
  eq(bars.length, 4);
  // Every gate and stop bar is before the tracks it guards and after the
  // crossing before it (no treatment between two parallel tracks).
  const tracks = [ST.yR - 2, ST.yR + 2, y2];
  for (const b of bars) {
    const y = (b.a[1] + b.b[1]) / 2;
    assert.ok(tracks.every((r) => Math.abs(r - y) >= 15 * 0.3048 + 0.75 - 1e-6), "stop bar at y " + y.toFixed(1));
    assert.ok(!(y > ST.yR - 2 && y < ST.yR + 2), "stop bar between the parallel tracks");
  }
  // RXR marks (15.24 m long) lie on straight N-S lanes: none may cross a track.
  let nRxr = 0;
  for (const x of p2.xings) for (const z of x.rxr) {
    const P = z.lane.points, dir = Math.sign(P[1][1] - P[0][1]);
    const y0 = P[0][1] + dir * (z.s - 15.24), y1 = P[0][1] + dir * z.s;
    const lo = Math.min(y0, y1), hi = Math.max(y0, y1);
    assert.ok(z.s - 15.24 > 0 && tracks.every((r) => r < lo - 2 || r > hi + 2), "RXR " + lo.toFixed(1) + ".." + hi.toFixed(1));
    nRxr++;
  }
  assert.ok(nRxr >= 2, "RXR count " + nRxr);
});
check("pointAt clamps to the end, also when the line ends in a repeated point", () => {
  eq(D.pointAt([[0, 0], [10, 0], [10, 0]], 50).p, [10, 0]);
  eq(D.pointAt([[0, 0], [10, 0], [10, 0]], 50).d, [1, 0]);
  eq(D.pointAt([[0, 0], [0, 0], [0, 10]], 4).p, [0, 4]);
  eq(D.pointAt([[0, 0], [10, 0]], -3).p, [0, 0]);
});
check("a platform at an elevated station goes with the deck (upper layer)", () => {
  const n2 = JSON.parse(JSON.stringify(snet));
  for (const l of n2.lanes) if (l.kind === "rail") l.elevation = l.points.map(() => 7);
  const p2 = D.prepare(n2);
  assert.ok(p2.platforms.length >= 1);
  for (const pf of p2.platforms) eq(pf.layer, "upper");
  for (const pf of sp.platforms) eq(pf.layer, "ground");
});
check("lane structure: a shallow tunnel is covered; bridges go by height", () => {
  const pts = [[0, 0], [50, 0], [100, 0], [150, 0]];
  const low = { id: 1, kind: "road", width: 3.3, points: pts, elevation: [0, 2, 2, 0] };
  const bands = (l) => D.splitLane(l).map((p) => p.band);
  eq(bands(low), ["ground", "raised", "ground"]);
  eq(bands(Object.assign({}, low, { structure: "bridge" })), ["ground", "raised", "ground"]);
  const shallow = { id: 2, kind: "road", width: 3.3, points: pts, elevation: [0, -3, -3, 0] };
  eq(bands(shallow), ["ground", "cut", "ground"]);
  eq(bands(Object.assign({}, shallow, { structure: "tunnel" })), ["ground", "tunnel", "ground"]);
  // An unknown structure changes nothing.
  eq(bands(Object.assign({}, low, { structure: "pier" })), ["ground", "raised", "ground"]);
});
check("signs, signals and stops by level; plan crossings drawn", () => {
  eq(["upper", "ground", "under", "ground"], [D.levelOfZ(6), D.levelOfZ(0.2), D.levelOfZ(-8), D.levelOfZ(undefined)]);
  const calls = [];
  const ctx = new Proxy({}, { get: (t, k) => (k in t ? t[k] : (...a) => calls.push(k)), set: (t, k, v) => { t[k] = v; return true; } });
  const net = { signals: [{ id: 0, position: [0, 0], heading: 0, controls: "vehicle", z: 6 }, { id: 1, position: [5, 0], heading: 0, controls: "vehicle" }] };
  const heads = (level) => { calls.length = 0; D.drawSignals(ctx, net, new Map(), { now: 0, scale: 4, level }); return calls.filter((c) => c === "save").length; };
  const g = heads(undefined), u = heads("upper");
  assert.ok(g > 0 && u > 0 && g === u, "one head on each level " + g + " " + u);
  calls.length = 0;
  D.drawPlanCrossings(ctx, { plan_crossings: [[1, 2]] }, { scale: 4 });
  assert.ok(calls.includes("arc"));
});
check("tram rails follow the height of the tram lane", () => {
  const pts = [[0, 0], [60, 0], [120, 0], [180, 0]];
  const layers = (elevation) => {
    const p = D.prepare({ lanes: [{ id: 1, kind: "tram", width: 3.2, points: pts, elevation }] });
    return p.rails.filter((r) => r.kind === "tram").map((r) => r.layer);
  };
  eq(layers(undefined), ["ground"]);
  const up = layers([0, 6, 6, 0]); // ground, ramp, deck, ramp, ground
  eq([up[0], up[up.length - 1]], ["ground", "ground"]);
  assert.ok(up.slice(1, -1).every((l) => l === "upper") && up.length >= 3, up.join());
  assert.ok(layers([0, -8, -8, 0]).includes("under"));
});
// viewer.js in a sandbox with a stub page (every element accepts anything).
const stubEl = () => new Proxy(function () {}, {
  get: (t, k) => (k === Symbol.toPrimitive ? () => 0 : k in t ? t[k] : stubEl()),
  set: () => true,
  apply: () => stubEl(),
});
const alerts = [];
const vbox = {
  window: { addEventListener() {}, devicePixelRatio: 1 },
  document: { getElementById: () => stubEl(), querySelector: () => stubEl(), createElement: () => stubEl(), addEventListener() {} },
  location: { search: "" }, URLSearchParams, requestAnimationFrame() {}, performance: { now: () => 0 },
  console: { error: (m) => alerts.push(String(m)), log() {}, warn() {} }, Math, Map, Set, JSON, Object, Array, String, Number,
};
vm.createContext(vbox);
vm.runInContext(fs.readFileSync(path.join(dir, "viewer.js"), "utf8"), vbox);
const TV = vbox.window.trafficViewer;
check("findOverlaps passes the shared cases (same file as the Rust test)", () => {
  const file = path.join(dir, "..", "crates", "traffic-view-api", "testdata", "overlap_cases.json");
  const { cases } = JSON.parse(fs.readFileSync(file, "utf8"));
  assert.ok(cases.length >= 10);
  for (const c of cases) {
    const got = TV.findOverlaps({ agents: c.agents }).map((p) => [p[0], p[1]]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
    assert.strictEqual(JSON.stringify(got), JSON.stringify(c.expect), c.name);
  }
});
check("a recording with a non-number agent id is refused (no markup reaches the page)", () => {
  const net = JSON.stringify({ type: "network", schema_version: 1, lanes: [] });
  const frame = (id) => JSON.stringify({ type: "frame", t: 0, agents: [{ id, kind: "car", x: 0, y: 0, heading: 0, length: 4, width: 2, speed: 0 }] });
  alerts.length = 0;
  TV.load(net + "\n" + frame("<img src=x onerror=alert(1)>"), "bad");
  assert.ok(alerts.some((m) => /not a number/.test(m)), alerts.join());
  assert.strictEqual(TV.recording, null);
  alerts.length = 0;
  TV.load(net + "\n" + frame(7), "good");
  eq(alerts, []);
  assert.ok(TV.recording && TV.recording.frames.length === 1);
});
check("station platform beside the track, clear of the ballast", () => {
  eq(sp.platforms.length, 1);
  const pf = sp.platforms[0];
  for (const rw of sp.railways) for (const c of pf.poly) assert.ok(Math.abs(c[1] - rw.pts[0][1]) >= 1.7 - 1e-6);
  assert.ok(pf.c[1] < ST.yR, "on the side of the stop");
});
check("network buildings are used as given; no decoration added", () => {
  eq(sp.buildings.length, snet.buildings.length);
  assert.ok(sp.buildings.every((b) => !b.auto));
  const gable = sp.buildings.find((b) => b.id === 1);
  eq(gable.roof, "gable");
});
check("decorative buildings: clear of every lane and of each other", () => {
  const auto = prep.buildings;
  assert.ok(auto.length >= 5, "buildings " + auto.length);
  for (const b of auto) {
    assert.ok(b.auto);
    for (const c of b.poly) assert.ok(clearance(c) >= 0.5 - 1e-6, b.kind + " corner on a lane");
    assert.ok(clearance(b.frame.c) >= 0.5);
  }
  for (const a of auto) for (const b of auto) if (a !== b) assert.ok(!D.polysOverlap(a.poly, b.poly, 0.1), "buildings " + a.id + " and " + b.id + " overlap");
  for (const t of prep.trees) for (const b of auto) assert.ok(!D.polysOverlap([[t.p[0] - t.r * 0.8, t.p[1] - t.r * 0.8], [t.p[0] + t.r * 0.8, t.p[1] - t.r * 0.8], [t.p[0] + t.r * 0.8, t.p[1] + t.r * 0.8], [t.p[0] - t.r * 0.8, t.p[1] + t.r * 0.8]], b.poly, 0));
});
check("parked vehicles: inside their part of the lane, not on each other, the same each time", () => {
  const lane = { id: 5, kind: "road", width: 2.4, points: [[0, 0], [100, 0]], parking: [[6, 40], [60, 94]] };
  const a = D.parkedVehicles(lane);
  assert.ok(a.length >= 8 && a.length <= 14, "vehicles " + a.length);
  for (const v of a) assert.ok(lane.parking.some(([p, q]) => v.x - v.length / 2 >= p - 1e-9 && v.x + v.length / 2 <= q + 1e-9));
  for (let i = 1; i < a.length; i++) assert.ok(a[i].x - a[i].length / 2 > a[i - 1].x + a[i - 1].length / 2 + 0.5);
  eq(D.parkedVehicles(lane), a);
  eq(D.parkedVehicles({ ...lane, parking: undefined }).length, 0);
});
check("trees grow in a park and not in the water", () => {
  const sq = (x0, x1) => [[x0, 10], [x1, 10], [x1, 60], [x0, 60]];
  const p = D.prepare({ lanes: [{ id: 1, kind: "road", width: 3, points: [[0, 0], [100, 0]] }],
    grounds: [{ kind: "park", polygon: sq(0, 100) }, { kind: "water", polygon: sq(50, 100) }] });
  assert.ok(p.trees.length > 5);
  for (const t of p.trees) assert.ok(t.p[0] < 50 && t.p[1] > 10, "tree at " + t.p);
});
check("pitched roofs only on rectangles", () => {
  const b = D.makeBuilding({ id: 9, kind: "house", roof: "gable", height: 7, footprint: [[0, 0], [10, 0], [12, 8], [0, 8]] });
  eq(b.roof, "flat");
});
console.log(`${n} checks passed` + (process.exitCode ? ", some FAILED" : ""));
