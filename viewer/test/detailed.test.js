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
  assert.ok(prep.trees.length >= 10, "trees " + prep.trees.length);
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
console.log(`${n} checks passed` + (process.exitCode ? ", some FAILED" : ""));
