// Checks the drawing short cuts of the detailed style: the fixed layers are
// drawn again only when they must be, signals become dots when zoomed out,
// and things off the screen are skipped.
// Run: node viewer/test/layers.test.js  (no dependencies)
"use strict";
const fs = require("fs");
const path = require("path");
const vm = require("vm");
const assert = require("assert");

// A minimal DOM. A canvas context keeps its transform and counts calls.
const VALUES = { styleMode: "detailed", markStyle: "us", colourMode: "kind", rate: "1" };
const CHECKED = { optInterp: true, optUnder: true, optIds: false, optConflicts: false, optDecor: true };
function context(canvas) {
  const calls = { fills: [] };
  let m = { a: 1, b: 0, c: 0, d: 1, e: 0, f: 0 };
  const own = {
    canvas, calls,
    setTransform(a, b, c, d, e, f) { m = { a, b, c, d, e, f }; },
    // Only scale and shift are used here, so the inverse is short.
    getTransform: () => ({ ...m, inverse: () => ({ a: 1 / m.a, b: 0, c: 0, d: 1 / m.d, e: -m.e / m.a, f: -m.f / m.d }) }),
    measureText: () => ({ width: 0 }),
  };
  return new Proxy(own, {
    get(t, k) {
      if (k in t) return t[k];
      return (...args) => {
        calls[k] = (calls[k] || 0) + 1;
        if (k === "drawImage") calls.last = args;
        if (k === "fillRect" || k === "fill") calls.fills.push(t.fillStyle);
        return { addColorStop() {} };
      };
    },
    set(t, k, v) { t[k] = v; return true; },
  });
}
function element(id) {
  const el = {
    id, value: VALUES[id] != null ? VALUES[id] : "", checked: !!CHECKED[id], max: 0, hidden: false,
    textContent: "", innerHTML: "", disabled: false, style: {}, width: 800, height: 600,
    classList: { add() {}, remove() {} },
    appendChild() {}, querySelector() { return null; }, addEventListener(type, fn) { (el.on = el.on || {})[type] = fn; },
    setPointerCapture() {}, getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 600 }; },
    getContext() { return el.ctx || (el.ctx = context(el)); },
  };
  return el;
}
const els = new Map(), made = [];
const document = {
  getElementById(id) { if (!els.has(id)) els.set(id, element(id)); return els.get(id); },
  createElement(tag) { const el = element(""); if (tag === "canvas") made.push(el); return el; },
};
const window = { devicePixelRatio: 1, addEventListener() {} };
const sandbox = {
  window, document, Math, Number, Map, Set, WeakMap, Object, Array, String, JSON, Error, Proxy, Infinity, isFinite,
  console, performance: { now: () => 0 }, requestAnimationFrame() {}, setTimeout,
  location: { search: "" }, URLSearchParams,
};
for (const f of ["detailed.js", "viewer.js"]) vm.runInNewContext(fs.readFileSync(path.join(__dirname, "..", f), "utf8"), sandbox);
const TV = window.trafficViewer, D = window.TrafficDetailed;
const $ = (id) => document.getElementById(id);

let n = 0;
function check(name, fn) {
  try { fn(); n++; console.log("ok   " + name); } catch (e) { console.log("FAIL " + name + "\n     " + e.stack); process.exitCode = 1; }
}

const network = (z) => ({
  type: "network", schema_version: 1,
  lanes: [{ id: 0, kind: "road", width: 3.5, points: [[0, 0], [100, 0], [200, 0]], ...(z ? { elevation: [0, z, z] } : {}) }],
  signals: [{ id: 0, position: [100, 5], kind: "vehicle" }, { id: 1, position: [900, 5], kind: "vehicle" }],
});
const frame = (t) => ({
  type: "frame", t, signals: [{ id: 0, state: "green" }, { id: 1, state: "red" }],
  agents: [{ id: 1, kind: "car", x: 10 + t, y: 0, heading: 0, speed: 1, length: 4.5, width: 1.8, lane: 0, s: 10 + t }],
});
const load = (z) => TV.load([network(z), frame(0), frame(1), frame(2)].map((q) => JSON.stringify(q)).join("\n") + "\n", "test");

// Count how often each fixed part is drawn.
const count = { ground: 0, upper: 0 };
const { drawNetwork, drawUpper } = D;
D.drawNetwork = (...a) => { count.ground++; return drawNetwork(...a); };
D.drawUpper = (...a) => { count.upper++; return drawUpper(...a); };
const redraws = (fn) => { const g = count.ground, u = count.upper; fn(); return [count.ground - g, count.upper - u]; };

load(0);
TV.lookAt(100, 0, 4);
TV.lookAt(100, 0, 4);

check("a new time uses the kept ground picture", () => {
  assert.deepStrictEqual(redraws(() => { TV.seek(1); TV.seek(2); }), [0, 0]);
});
check("the ground is drawn again when the zoom changes, then kept", () => {
  assert.deepStrictEqual(redraws(() => TV.lookAt(100, 0, 5)), [1, 0]);
  assert.deepStrictEqual(redraws(() => TV.lookAt(100, 0, 5)), [0, 0]);
});
check("a small pan moves the picture by whole pixels; a long pan draws it again", () => {
  TV.lookAt(101, 0, 5); // the picture made while zooming has no margin
  const main = $("view").getContext("2d").calls;
  const [, x0, y0] = main.last;
  assert.deepStrictEqual(redraws(() => TV.lookAt(103.1, 2, 5)), [0, 0]);
  const [, x1, y1] = main.last;
  assert.strictEqual(x1 - x0, Math.round(-2.1 * 5));
  assert.strictEqual(y1 - y0, 10);
  assert.deepStrictEqual(redraws(() => TV.lookAt(160, 0, 5)), [1, 0]);
});
check("the picture always covers the view", () => {
  const main = $("view").getContext("2d").calls, w = $("view").width, h = $("view").height;
  for (let k = 0; k < 200; k++) {
    TV.lookAt(100 + 40 * Math.sin(k * 0.7), 30 * Math.cos(k * 1.1), k % 9 === 0 ? 3 : 5);
    const [cv, x, y] = main.last;
    assert.ok(x <= 0 && y <= 0 && x + cv.width >= w && y + cv.height >= h, `step ${k}`);
  }
});
check("options and marking style draw the ground again", () => {
  TV.lookAt(100, 0, 5); TV.lookAt(100, 0, 5);
  for (const id of ["optDecor", "optUnder", "optConflicts"]) {
    $(id).checked = !$(id).checked;
    assert.deepStrictEqual(redraws(() => TV.seek(1)), [1, 0], id);
    $(id).checked = !$(id).checked;
    TV.seek(1);
  }
  $("markStyle").value = "intl";
  assert.deepStrictEqual(redraws(() => TV.seek(1)), [1, 0]);
  $("markStyle").value = "us";
  TV.seek(1);
});
check("a dropped canvas is drawn again", () => {
  assert.deepStrictEqual(redraws(() => made[0].on.contextrestored()), [1, 0]);
});
check("a new recording replaces the picture; a bridge has its own layer", () => {
  const [g, u] = redraws(() => { load(6); TV.lookAt(100, 0, 5); TV.lookAt(100, 0, 5); });
  assert.ok(g >= 1 && u >= 1);
  assert.strictEqual(D.hasUpper(TV.recording.network, D.prepare(TV.recording.network)), true);
  assert.deepStrictEqual(redraws(() => { TV.seek(1); TV.seek(2); }), [0, 0]);
});
check("no bridge: no upper layer", () => {
  const net = network(0);
  assert.strictEqual(D.hasUpper(net, D.prepare(net)), false);
});

const signals = (scale, list, x) => {
  const cv = { width: 800, height: 600 }, c = context(cv);
  c.setTransform(scale, 0, 0, -scale, 400 - (x || 0) * scale, 300);
  D.drawSignals(c, { signals: list.map((s, i) => ({ id: i, position: s.at || [0, 0], controls: s.controls })) },
    new Map(list.map((s, i) => [i, s.state])), { scale, px: 1 / scale, now: 0 });
  return c.calls.fills;
};
check("zoomed out, one dot shows each signal in its own colour", () => {
  const at = (x) => [x, 0];
  const f = signals(1.5, [{ state: "red", at: at(0) }, { state: "green", at: at(10) }, { state: "amber", at: at(20) }]);
  assert.strictEqual(f.length, 3);
  assert.strictEqual(new Set(f).size, 3);
  assert.ok(signals(4, [{ state: "red" }]).length > 1, "a full head when zoomed in");
});
check("pedestrian dots are left out in a city view", () => {
  assert.strictEqual(signals(1.5, [{ state: "walk", controls: "pedestrian" }]).length, 1);
  assert.strictEqual(signals(0.5, [{ state: "walk", controls: "pedestrian" }]).length, 0);
});
check("signals off the screen are skipped, at every zoom", () => {
  for (const s of [0.5, 1.5, 4, 16]) {
    assert.strictEqual(signals(s, [{ state: "red", at: [2000, 0] }]).length, 0, "x" + s);
    assert.ok(signals(s, [{ state: "red", at: [2000, 0] }], 2000).length > 0, "x" + s);
  }
});

console.log(`${n} checks passed` + (process.exitCode ? ", some FAILED" : ""));
