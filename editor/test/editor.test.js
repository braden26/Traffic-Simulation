// Checks of the scenario editor logic (editor.js) without a browser: the
// page runs in a Node vm with a small stand-in DOM. With editor/sim-wasm.js
// (made by editor/build.sh) the edited scenarios are also checked by the
// real core; without it those checks are skipped.
// Run: node editor/test/editor.test.js  (no dependencies)
"use strict";
const fs = require("fs");
const path = require("path");
const vm = require("vm");
const assert = require("assert");

const dir = path.join(__dirname, "..");
const root = path.join(dir, "..");

// ------------------------------------------------------------ stand-in DOM
function classList() {
  const s = new Set();
  return {
    add: (c) => s.add(c), remove: (c) => s.delete(c), contains: (c) => s.has(c),
    toggle: (c, on) => { if (on === undefined) on = !s.has(c); if (on) s.add(c); else s.delete(c); return on; },
  };
}
function element(tag) {
  const listeners = {};
  const e = {
    tagName: tag.toUpperCase(), children: [], style: {}, attrs: {}, classList: classList(), listeners,
    textContent: "", value: "", checked: false, disabled: false, files: [],
    clientWidth: 800, clientHeight: 600, width: 0, height: 0,
    _html: "",
    get innerHTML() { return this._html; },
    set innerHTML(v) { this._html = v; this.children = []; },
    append(...kids) { this.children.push(...kids); },
    appendChild(k) { this.children.push(k); return k; },
    addEventListener(type, fn) { (listeners[type] = listeners[type] || []).push(fn); },
    setAttribute(k, v) { this.attrs[k] = v; if (k === "value") this.value = v; },
    getBoundingClientRect: () => ({ left: 0, top: 0, width: 800, height: 600 }),
    getContext: () => ctx2d,
    setPointerCapture() {}, click() {}, remove() {}, blur() {},
  };
  return e;
}
// A 2D context that accepts every call.
const ctx2d = new Proxy({}, {
  get: (t, k) => (k in t ? t[k] : k === "measureText" ? () => ({ width: 10 }) : () => {}),
  set: (t, k, v) => { t[k] = v; return true; },
});
const byId = new Map();
const document = {
  getElementById(id) { if (!byId.has(id)) byId.set(id, element(id === "canvas" ? "canvas" : "div")); return byId.get(id); },
  createElement: element,
  body: element("body"),
  addEventListener() {},
};
const winListeners = {};
const store = new Map();
const toasts = [];
const window = {
  devicePixelRatio: 1,
  addEventListener(type, fn) { (winListeners[type] = winListeners[type] || []).push(fn); },
  dispatchEvent() {},
  TRAFFIC_WASM_MISSING: true,
};
const sandbox = {
  window, document, console, Math, Number, Map, Set, Object, Array, String, JSON, Promise, Error, isFinite,
  localStorage: { getItem: (k) => (store.has(k) ? store.get(k) : null), setItem: (k, v) => store.set(k, String(v)) },
  navigator: {},
  performance: { now: () => Date.now() },
  // Timers: only zero-delay calls run (the start-up message); the debounced
  // check and the toast timers are not needed here.
  setTimeout: (fn, ms) => { if (!ms) fn(); return 0; },
  clearTimeout() {},
  atob: (b) => Buffer.from(b, "base64").toString("binary"),
  Event: class { constructor(type) { this.type = type; } },
  WebAssembly,
};
sandbox.globalThis = sandbox;
vm.createContext(sandbox);
vm.runInContext(fs.readFileSync(path.join(dir, "examples.js"), "utf8"), sandbox);
vm.runInContext(fs.readFileSync(path.join(dir, "osm.js"), "utf8"), sandbox);
function start(saved) {
  // A fresh page: a new run of editor.js, with this saved scenario (or none).
  store.clear();
  if (saved !== undefined) store.set("traffic-scenario-editor-v1", saved);
  byId.clear();
  for (const k of Object.keys(winListeners)) delete winListeners[k];
  const toastEl = document.getElementById("toast");
  Object.defineProperty(toastEl, "textContent", { set(v) { toasts.push(v); }, get() { return toasts[toasts.length - 1] || ""; }, configurable: true });
  vm.runInContext(fs.readFileSync(path.join(dir, "editor.js"), "utf8"), sandbox);
  return window.scenarioEditor;
}
const key = (k) => { for (const f of winListeners.keydown || []) f({ key: k, target: { tagName: "BODY" }, preventDefault() {}, stopImmediatePropagation() {} }); };
function pointer(E, type, x, y) {
  const s = E.toScreen(x, y);
  for (const f of document.getElementById("canvas").listeners[type] || []) f({ pointerId: 1, clientX: s.x, clientY: s.y, button: 0, pointerType: "mouse", type });
}
function drag(E, pts) {
  pointer(E, "pointerdown", pts[0][0], pts[0][1]);
  for (const p of pts.slice(1)) pointer(E, "pointermove", p[0], p[1]);
  const l = pts[pts.length - 1];
  pointer(E, "pointerup", l[0], l[1]);
}
const example = (file) => JSON.parse(JSON.stringify(window.TRAFFIC_EXAMPLES.find((x) => x.file === file).scenario));

// ------------------------------------------------------------ the real core (optional)
let core = null;
const wasmJs = path.join(dir, "sim-wasm.js");
if (fs.existsSync(wasmJs)) {
  const b64 = fs.readFileSync(wasmJs, "utf8").match(/"([A-Za-z0-9+/=]+)"/)[1];
  const mod = new WebAssembly.Module(Buffer.from(b64, "base64"));
  let x = new WebAssembly.Instance(mod, {}).exports;
  const text = (p, n) => Buffer.from(new Uint8Array(x.memory.buffer, p, n)).toString();
  const call = (fn, input) => {
    const b = Buffer.from(input);
    const p = x.tw_alloc(b.length);
    new Uint8Array(x.memory.buffer, p, b.length).set(b);
    try {
      const code = x[fn](p, b.length);
      return { code, out: text(x.tw_out_ptr(), x.tw_out_len()) };
    } catch (e) {
      // A trap: the core panicked. Report its message; use a new instance next time.
      const msg = text(x.tw_panic_ptr(), x.tw_panic_len()) || e.message;
      x = new WebAssembly.Instance(mod, {}).exports;
      throw new Error("the core panicked: " + msg);
    }
  };
  core = {
    check: (s) => JSON.parse(call("tw_check", JSON.stringify(s)).out),
    network: (s) => { const r = call("tw_network", JSON.stringify(s)); return r.code === 0 ? JSON.parse(r.out) : null; },
  };
} else {
  console.log("note: editor/sim-wasm.js is missing (run editor/build.sh); checks with the core are skipped");
}
const errorsOf = (s) => core.check(s).problems.filter((p) => p.severity === "error");
function coreClean(s, what) {
  if (!core) return;
  const e = errorsOf(s);
  assert.strictEqual(e.length, 0, `${what}: the core finds errors: ${JSON.stringify(e)}`);
}

// ------------------------------------------------------------ harness
// Objects from the page come from another vm realm: compare them as JSON.
const eq = (a, b, msg) => assert.strictEqual(JSON.stringify(a), JSON.stringify(b), msg);
let n = 0;
function check(name, fn) {
  try { fn(); n++; console.log("ok   " + name); } catch (e) { console.log("FAIL " + name + "\n     " + (e.stack || e.message).split("\n").slice(0, 3).join("\n     ")); process.exitCode = 1; }
}
const twoRoads = () => ({
  nodes: [{ id: "a", x: 0, y: 0 }, { id: "b", x: 200, y: 0 }, { id: "c", x: 0, y: 100 }, { id: "d", x: 200, y: 100 }],
  roads: [
    { id: "r1", from: "a", to: "b", forward: [{ type: "road" }], backward: [{ type: "road" }], sidewalk: 2 },
    { id: "r2", from: "c", to: "d", forward: [{ type: "road" }], backward: [{ type: "road" }], sidewalk: 2 },
  ],
});

// ------------------------------------------------------------ tests
check("the page starts with the first example and draws without errors", () => {
  const E = start();
  assert.ok(E.scenario.nodes.length > 0);
});

check("open: a file without warm_up or name keeps the format defaults (0 and empty)", () => {
  const E = start();
  E.open(JSON.stringify({ nodes: [{ id: "a", x: 0, y: 0 }] }));
  assert.strictEqual(E.scenario.warm_up, 0);
  assert.strictEqual(E.scenario.name, "");
  assert.strictEqual(E.scenario.duration, 300);
});

check("open: nested lists get their defaults (line stops, rail stations, backward lanes)", () => {
  const E = start();
  E.open(JSON.stringify({
    ...twoRoads(),
    roads: [{ id: "r1", from: "a", to: "b", forward: [{}] }],
    lines: [{ class: "bus", route: [{ road: "r1" }], headway: 60 }],
    rail_lines: [{ points: [[0, -50], [600, -50]] }],
  }));
  eq(E.scenario.lines[0].stops, []);
  eq(E.scenario.rail_lines[0].stations, []);
  eq(E.scenario.roads[0].backward, []);
  E.select("line", 0); E.select("rail", 0); E.select("road", 0); // panels render
  E.setTool("select");
});

check("open: the class alias e_scooter becomes escooter", () => {
  const E = start();
  E.open(JSON.stringify({ ...twoRoads(), vehicles: [{ class: "e_scooter", at: { road: "r1" }, lane: 0, pos: 0.5 }] }));
  assert.strictEqual(E.scenario.vehicles[0].class, "escooter");
});

check("open: a file with a wrong structure is refused with the field name, and the old scenario stays", () => {
  const E = start();
  const before = JSON.stringify(E.scenario);
  toasts.length = 0;
  E.open(JSON.stringify({ nodes: [{ id: "a", x: 0, y: 0 }], roads: [{ id: "r", from: "a", to: "a", forward: 3 }] }), "bad.json");
  assert.strictEqual(JSON.stringify(E.scenario), before);
  assert.ok(toasts.some((t) => t.includes("roads[0].forward")), toasts.join(" | "));
  E.open("[1, 2]", "list.json");
  assert.strictEqual(JSON.stringify(E.scenario), before);
  E.open(JSON.stringify({ nodes: [{ id: "a", x: "0", y: 0 }] }), "text.json");
  assert.strictEqual(JSON.stringify(E.scenario), before);
});

check("start: a saved scenario that cannot be read is kept as a backup, and the page works", () => {
  toasts.length = 0;
  const bad = JSON.stringify({ roads: [{ id: "r", from: "a", to: "b" }], nodes: 5 });
  const E = start(bad);
  assert.ok(E.scenario.nodes.length > 0, "the first example opens");
  assert.ok(toasts.some((t) => t.includes("could not be read") && t.includes("backup") && t.includes("example")), toasts.join(" | "));
  // The example now is the saved scenario, but the old text is not lost.
  assert.strictEqual(E.backup, bad);
});

check("open: a seed above 2^53 - 1 gives a message", () => {
  const E = start();
  toasts.length = 0;
  E.open('{"seed": 18446744073709551615, "nodes": []}', "big.json");
  assert.ok(toasts.some((t) => t.includes("seed")), toasts.join(" | "));
});

check("split: the selection stays on the same road when a road before it is split (review E2)", () => {
  const E = start();
  E.scenario = twoRoads();
  E.select("road", 1);
  const I = E.internals;
  I.edit(() => I.splitRoad(0, { x: 100, y: 0 }));
  assert.strictEqual(E.scenario.roads.length, 3);
  assert.strictEqual(E.scenario.roads[E.selection.i].id, "r2");
});

check("split: a point near a road end gives that end node and no new node", () => {
  const E = start();
  E.scenario = twoRoads();
  const I = E.internals;
  let node;
  I.edit(() => { node = I.splitRoad(0, { x: 3, y: 0 }); });
  assert.strictEqual(node.id, "a");
  assert.strictEqual(E.scenario.nodes.length, 4);
  assert.strictEqual(E.scenario.roads.length, 2);
});

check("split: references move to the right half, and a vehicle with no destination keeps its old one", () => {
  const E = start();
  const s = example("small-town.json");
  E.scenario = s;
  const I = E.internals;
  const i = E.scenario.roads.findIndex((r) => r.id === "main2");
  const v = E.scenario.vehicles.find((x) => x.at.road === "main2" && !x.to);
  assert.ok(v, "the example has a vehicle on main2 with no destination");
  I.edit(() => I.splitRoad(i, { x: 225, y: 0 }));
  const S = E.scenario;
  const v2 = S.vehicles[S.vehicles.indexOf(v)];
  assert.ok(v2.to, "the vehicle gets the end of the old road as its destination");
  assert.strictEqual(v2.to.dir, "backward");
  // main2 backward runs j20 -> j10: its end is the first half (main2) now.
  assert.strictEqual(v2.to.road, "main2");
  coreClean(S, "small-town after a split");
});

for (const [name, ys] of [["down", [100, 80, 50, 20, 0]], ["up", [0, 20, 50, 80, 100]]]) {
  check(`free-form sketch between two roads joins both (${name}; review E1)`, () => {
    const E = start();
    E.scenario = twoRoads();
    E.setTool("road");
    E.setDrawMode("free");
    E.lookAt(100, 50, 3);
    drag(E, ys.map((y) => [60, y]));
    const S = E.scenario;
    assert.strictEqual(S.roads.length, 5, JSON.stringify(S.roads.map((r) => r.id)));
    const made = S.roads[E.selection.i];
    const at = (id) => S.nodes.find((x) => x.id === id);
    const a = at(made.from), b = at(made.to);
    assert.ok(Math.abs(a.y - ys[0]) < 0.5 && Math.abs(b.y - ys[ys.length - 1]) < 0.5, JSON.stringify([a, b]));
    // Each old road is split once, and its two halves meet at the new node.
    for (const node of [a, b]) {
      const halves = S.roads.filter((r) => r !== made && (r.from === node.id || r.to === node.id));
      assert.strictEqual(halves.length, 2, JSON.stringify(S.roads.map((r) => [r.id, r.from, r.to])));
    }
    E.setDrawMode("grid");
    coreClean(S, "sketch between two roads");
  });
}

check("free-form sketch from one road to another point on the same road", () => {
  const E = start();
  E.scenario = twoRoads();
  E.setTool("road");
  E.setDrawMode("free");
  E.lookAt(100, 50, 3);
  drag(E, [[40, 0], [60, 30], [100, 40], [140, 30], [160, 0]]);
  const S = E.scenario;
  assert.strictEqual(S.roads.length, 5, JSON.stringify(S.roads.map((r) => [r.id, r.from, r.to])));
  const made = S.roads[E.selection.i];
  const at = (id) => S.nodes.find((x) => x.id === id);
  const a = at(made.from), b = at(made.to);
  assert.ok(Math.abs(a.y) < 0.5 && Math.abs(b.y) < 0.5 && Math.abs(a.x - 40) < 2 && Math.abs(b.x - 160) < 2, JSON.stringify([a, b]));
  // The old road r1 is now three roads in a chain a -> n -> m -> b.
  const chain = S.roads.filter((r) => r !== made && [r.from, r.to].some((x) => x === a.id || x === b.id));
  assert.strictEqual(chain.length, 3, JSON.stringify(chain.map((r) => [r.id, r.from, r.to])));
  E.setDrawMode("grid");
});

check("road tool: Esc cancels a street, with the node or the split of its first click", () => {
  for (const mode of ["free", "grid"]) {
    const E = start();
    E.scenario = twoRoads();
    const before = JSON.stringify(E.scenario);
    E.setTool("road");
    E.setDrawMode(mode);
    E.lookAt(100, 50, 3);
    // First click on empty ground: a new node.
    E.click(300, 300);
    if (mode === "free") E.click(320, 330);
    assert.ok(E.draft);
    key("Escape");
    assert.strictEqual(E.draft, null);
    assert.strictEqual(JSON.stringify(E.scenario), before, mode + ": a lone node stays");
    // First click on a road: a split.
    E.click(100, 0);
    assert.strictEqual(E.scenario.roads.length, 3);
    key("Escape");
    assert.strictEqual(JSON.stringify(E.scenario), before, mode + ": the split stays");
    // First click on a node: nothing to take back.
    E.click(0, 0);
    key("Escape");
    assert.strictEqual(JSON.stringify(E.scenario), before, mode);
  }
  window.scenarioEditor.setDrawMode("grid");
});

check("road tool: a street that ends on its own start node gives a message", () => {
  const E = start();
  E.scenario = twoRoads();
  E.setTool("road");
  E.setDrawMode("free");
  E.lookAt(100, 50, 3);
  E.click(0, 0); // node a, the start of r1
  E.click(-10, 40); // curve points, so that the street is long enough
  E.click(20, 40);
  toasts.length = 0;
  E.click(4, 0.5); // on r1, 4 m from its end: that is node a
  assert.ok(toasts.some((t) => t.includes("different point")), toasts.join(" | "));
  assert.strictEqual(E.scenario.roads.length, 2);
  E.setDrawMode("grid");
});

check("rail tool: a double-click does not make a repeated point (review E5)", () => {
  const E = start();
  E.scenario = { nodes: [], roads: [] };
  E.setTool("rail");
  E.click(0, -50);
  E.click(300, -50);
  E.click(600, -50);
  E.click(600, -50); // the two clicks of a double-click
  E.finishDraft();
  eq(E.scenario.rail_lines[0].points, [[0, -50], [300, -50], [600, -50]]);
});

check("offsets drop repeated points (no spike in the drawing)", () => {
  const E = start();
  const o = E.internals.offsetPts([{ x: 0, y: 0 }, { x: 100, y: 0 }, { x: 100, y: 0 }], 2);
  assert.strictEqual(o.length, 2);
  assert.ok(o.every((p) => Math.abs(p.y - 2) < 1e-9), JSON.stringify(o));
});

check("stops on a loop route are listed for each pass, in order (review E6)", () => {
  const E = start();
  // A square loop a-b-c-d-a of two-way roads, with a short road out of
  // each corner; the route goes round twice.
  const sq = {
    nodes: [{ id: "a", x: 0, y: 0 }, { id: "b", x: 200, y: 0 }, { id: "c", x: 200, y: 200 }, { id: "d", x: 0, y: 200 },
      { id: "a2", x: -60, y: -60 }, { id: "b2", x: 260, y: -60 }, { id: "c2", x: 260, y: 260 }, { id: "d2", x: -60, y: 260 }],
    roads: [["ab", "a", "b"], ["bc", "b", "c"], ["cd", "c", "d"], ["da", "d", "a"], ["a2", "a2", "a"], ["b2", "b2", "b"], ["c2", "c2", "c"], ["d2", "d2", "d"]]
      .map(([id, from, to]) => ({ id, from, to, forward: [{ type: "road" }], backward: [{ type: "road" }] })),
    stops: [{ id: "s1", at: { road: "ab" }, lane: 0, pos: 0.5 }, { id: "s2", at: { road: "cd" }, lane: 0, pos: 0.5 }],
  };
  E.scenario = sq;
  const ref = (road) => ({ road, dir: "forward" });
  const route = ["ab", "bc", "cd", "da", "ab", "bc", "cd"].map(ref);
  eq(E.internals.stopsOnRoute(route, "bus"), ["s1", "s2", "s1", "s2"]);
  if (core) {
    const s = { ...E.scenario, lines: [{ class: "bus", route, stops: ["s1", "s2", "s1", "s2"], headway: 60 }] };
    const ps = core.check(s).problems;
    assert.ok(!ps.some((p) => p.message.includes("not in route order")), JSON.stringify(ps));
  }
});

check("route search: shortest chain, class lanes respected, none when cut off", () => {
  const E = start();
  E.scenario = example("crossroads.json");
  const I = E.internals;
  const r = I.routeBetween({ road: "west", dir: "forward" }, { road: "east", dir: "forward" }, "car");
  eq(r.map((x) => x.road), ["west", "east"]);
  assert.strictEqual(I.routeBetween({ road: "west", dir: "forward" }, { road: "west", dir: "backward" }, "car"), null);
});

check("flows between all road ends: fast on a 12 x 12 grid, and the core accepts them", () => {
  const E = start();
  const g = { nodes: [], roads: [] };
  const N = 12, step = 100;
  const id = (i, j) => `n${i}_${j}`;
  for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) g.nodes.push({ id: id(i, j), x: i * step, y: j * step, control: "all_way_stop" });
  // Boundary stubs so that the grid has entries and exits.
  for (let k = 0; k < N; k++) for (const [x, y, to] of [[-100, k * step, id(0, k)], [N * step, k * step, id(N - 1, k)], [k * step, -100, id(k, 0)], [k * step, N * step, id(k, N - 1)]]) {
    const b = `b${g.nodes.length}`;
    g.nodes.push({ id: b, x, y });
    g.roads.push({ id: `s${g.roads.length}`, from: b, to, forward: [{}], backward: [{}] });
  }
  for (let i = 0; i < N; i++) for (let j = 0; j < N; j++) {
    if (i + 1 < N) g.roads.push({ id: `h${i}_${j}`, from: id(i, j), to: id(i + 1, j), forward: [{}], backward: [{}] });
    if (j + 1 < N) g.roads.push({ id: `v${i}_${j}`, from: id(i, j), to: id(i, j + 1), forward: [{}], backward: [{}] });
  }
  E.scenario = g;
  const t0 = Date.now();
  E.internals.autoDemand("car", 300);
  const ms = Date.now() - t0;
  const entries = 4 * N;
  assert.strictEqual(E.scenario.flows.length, entries * (entries - 1));
  assert.ok(ms < 3000, `took ${ms} ms`);
});

check("reverse a two-way road: references flip with the lanes, and the core accepts the result", () => {
  const E = start();
  E.scenario = example("crossroads.json");
  const S = E.scenario;
  const before = JSON.stringify(S.flows.filter((f) => f.from.road === "west" || f.to.road === "west"));
  E.internals.edit(() => E.internals.reverseRoad(S.roads.find((r) => r.id === "west")));
  const flipped = E.scenario.flows.filter((f) => f.from.road === "west" || f.to.road === "west");
  assert.notStrictEqual(JSON.stringify(flipped), before);
  coreClean(E.scenario, "crossroads after reversing a road");
  E.undo();
  assert.strictEqual(JSON.stringify(E.scenario.flows.filter((f) => f.from.road === "west" || f.to.road === "west")), before);
});

check("delete a node: its roads and everything on them go, and the rest still loads", () => {
  const E = start();
  E.scenario = example("small-town.json");
  const i = E.scenario.nodes.findIndex((x) => x.id === "b_mw");
  E.select("node", i);
  key("Delete");
  const S = E.scenario;
  assert.ok(!S.nodes.some((x) => x.id === "b_mw"));
  assert.ok(!S.roads.some((r) => r.from === "b_mw" || r.to === "b_mw"));
  // Walking flows are not tied to roads: one whose sidewalk is gone is
  // reported by the check (and stays, so that the person can move it).
  if (core) {
    const e = errorsOf(S).filter((p) => !(p.path.startsWith("pedestrian_") && p.message.includes("no sidewalk")));
    assert.strictEqual(e.length, 0, JSON.stringify(e));
  }
});

check("lane types: the editor's class table matches the core", () => {
  if (!core) return;
  const E = start();
  const { LANE_TYPES, CLASSES } = E.internals;
  for (const [type, t] of Object.entries(LANE_TYPES)) {
    for (const cls of CLASSES) {
      const s = { nodes: [{ id: "a", x: 0, y: 0 }, { id: "b", x: 200, y: 0 }], roads: [{ id: "r", from: "a", to: "b", forward: [{ type }] }],
        vehicles: [{ class: cls, at: { road: "r" }, lane: 0, pos: 0.5 }] };
      const coreSays = !errorsOf(s).some((p) => p.path === "vehicles[0].lane");
      assert.strictEqual(t.classes.includes(cls), coreSays, `${cls} on a ${type} lane`);
    }
  }
});

check("lane types: the editor's default widths match the core", () => {
  if (!core) return;
  const E = start();
  for (const [type, t] of Object.entries(E.internals.LANE_TYPES)) {
    const net = core.network({ nodes: [{ id: "a", x: 0, y: 0 }, { id: "b", x: 200, y: 0 }], roads: [{ id: "r", from: "a", to: "b", forward: [{ type }] }] });
    const lane = net.lanes.find((l) => !l.connector && l.kind !== "sidewalk");
    assert.ok(Math.abs(lane.width - t.w) < 1e-6, `${type}: core ${lane.width}, editor ${t.w}`);
  }
});

const canvasOn = (type, ev) => { for (const f of document.getElementById("canvas").listeners[type] || []) f(ev); };

check("a class that does not exist is drawn as a car, and the class list shows it", () => {
  const E = start();
  E.open(JSON.stringify({ ...twoRoads(), vehicles: [{ class: "lorry", at: { road: "r1" }, lane: 0, pos: 0.5 }],
    flows: [{ class: "lorry", from: { road: "r1" }, to: { road: "r2" }, per_hour: 60 }] }));
  E.fit();
  E.setTool("select");
  // The hit test and the drawing of the vehicle (its centre is half a car behind its front).
  pointer(E, "pointerdown", 97.6, -1.6);
  pointer(E, "pointerup", 97.6, -1.6);
  eq(E.selection, { type: "vehicle", i: 0 });
  const opts = [];
  const walk = (el) => { if (el.tagName === "OPTION") opts.push(el.attrs.value); for (const k of el.children || []) walk(k); };
  walk(document.getElementById("props"));
  assert.ok(opts.includes("lorry"), "the class list keeps the unknown class: " + opts.join(","));
  if (core) assert.ok(errorsOf(E.scenario).length > 0, "the core reports the unknown class");
});

check("delete while a flow has its first click: the draft goes, the page still draws", () => {
  const E = start();
  E.scenario = twoRoads();
  E.fit();
  E.select("road", 0);
  E.setTool("flow");
  E.click(100, -1.5);
  assert.strictEqual(E.draft.tool, "flow");
  key("Delete");
  assert.strictEqual(E.scenario.roads.length, 1);
  assert.strictEqual(E.draft, null);
  pointer(E, "pointermove", 50, 50);
});

check("road tool: the right button does not finish a street (it pans)", () => {
  const E = start();
  E.scenario = twoRoads();
  E.fit();
  E.setTool("road");
  E.click(100, 50);
  assert.ok(E.draft, "the street has its first click");
  canvasOn("contextmenu", { preventDefault() {} });
  assert.ok(E.draft, "the menu event leaves the street as it is");
});

check("road tool: Enter or a tool change takes back a street that has only its first click", () => {
  for (const how of ["Enter", "tool"]) {
    for (const [x, y, what] of [[100, 50, "new node"], [100, 0, "split"]]) {
      const E = start();
      E.scenario = twoRoads();
      E.fit();
      const before = JSON.stringify(E.scenario);
      E.setTool("road");
      E.click(x, y);
      assert.notStrictEqual(JSON.stringify(E.scenario), before, `${what}: the first click changes the scenario`);
      if (how === "Enter") key("Enter"); else E.setTool("select");
      assert.strictEqual(JSON.stringify(E.scenario), before, `${how} after a ${what}: the scenario is as before`);
      assert.strictEqual(E.draft, null);
    }
  }
});

check("station tool: a rail line with no length gets no station (no null position in the saved file)", () => {
  const E = start();
  E.open(JSON.stringify({ ...twoRoads(), rail_lines: [{ points: [[0, -50], [0, -50]] }] }));
  E.fit();
  E.setTool("station");
  E.click(0, -50);
  eq(E.scenario.rail_lines[0].stations, []);
  const again = start(store.get("traffic-scenario-editor-v1"));
  assert.strictEqual(again.backup, null, "the saved work opens again");
});

check("road tool: a street across other streets gets a junction at each of them", () => {
  for (const mode of ["grid", "free"]) {
    const E = start();
    E.scenario = twoRoads();
    const before = JSON.stringify(E.scenario);
    E.setTool("road");
    E.setDrawMode(mode);
    E.lookAt(100, 50, 3);
    if (mode === "grid") { E.click(100, -60); E.click(100, 160); } else { E.click(100, -60); E.click(100, 160); key("Enter"); }
    const S = E.scenario;
    assert.strictEqual(S.nodes.length, 8, mode + JSON.stringify(S.nodes));
    assert.strictEqual(S.roads.length, 7, mode + JSON.stringify(S.roads.map((r) => [r.id, r.from, r.to])));
    for (const y of [0, 100]) {
      const n = S.nodes.find((q) => q.x === 100 && q.y === y);
      assert.ok(n, `${mode}: a node at (100, ${y})`);
      assert.strictEqual(S.roads.filter((r) => r.from === n.id || r.to === n.id).length, 4);
    }
    coreClean(S, "a street across two streets");
    if (core) assert.ok(!core.check(S).problems.some((q) => q.message.includes("without a junction")));
    while (JSON.stringify(E.scenario) !== before) { const now = JSON.stringify(E.scenario); E.undo(); assert.notStrictEqual(JSON.stringify(E.scenario), now, "undo brings the old scenario back"); }
  }
  window.scenarioEditor.setDrawMode("grid");
});

check("road tool: a street through an old junction uses its node; without room there is no junction", () => {
  const E = start();
  E.scenario = twoRoads();
  E.internals.edit(() => E.internals.splitRoad(0, { x: 100, y: 0 }));
  E.setTool("road");
  E.setDrawMode("grid");
  E.lookAt(100, 50, 3);
  E.click(100, -60); E.click(100, 60);
  assert.strictEqual(E.scenario.nodes.length, 7, "two new ends, no second node at the junction");
  assert.strictEqual(E.scenario.roads.length, 5);
  coreClean(E.scenario, "a street through an old junction");
  // 10 m before the end of r1: a junction there has no room.
  E.scenario = twoRoads();
  E.setTool("road");
  E.click(190, -60); E.click(190, 60);
  assert.strictEqual(E.scenario.roads.length, 3);
  if (core) assert.ok(core.check(E.scenario).problems.some((q) => q.path === "roads[2]" && q.message.includes("without a junction")));
});

check("road tool: a street that is refused leaves no split, and it goes on", () => {
  const E = start();
  E.scenario = twoRoads();
  const before = JSON.stringify(E.scenario);
  E.setTool("road");
  E.setDrawMode("grid");
  E.lookAt(100, 50, 3);
  E.click(60, 0);
  const first = JSON.stringify(E.scenario);
  toasts.length = 0;
  E.click(120, 0); // along r1 itself
  assert.ok(toasts.some((t) => t.includes("already have a road")), toasts.join(" | "));
  assert.strictEqual(JSON.stringify(E.scenario), first);
  assert.ok(E.draft, "the street still waits for its end");
  key("Escape");
  assert.strictEqual(JSON.stringify(E.scenario), before);
});

check("split: signs stay at the old road ends, and a bend at the split becomes the node", () => {
  const E = start();
  const s = twoRoads();
  Object.assign(s.roads[0], { sign_forward: "stop", sign_backward: "none", shape: [[100, 0], [150, 0]] });
  E.scenario = s;
  E.internals.edit(() => E.internals.splitRoad(0, { x: 100, y: 0 }));
  const [a, b] = E.scenario.roads;
  eq([a.sign_forward, a.sign_backward, b.sign_forward, b.sign_backward], [undefined, "none", "stop", undefined]);
  eq([a.shape, b.shape], [undefined, [[150, 0]]]);
});

check("remove a lane: vehicles and stops keep their lanes", () => {
  const E = start();
  const s = twoRoads();
  s.roads[0].forward = [{ type: "bike" }, { type: "road" }, { type: "motor" }];
  const at = { road: "r1", dir: "forward" };
  s.vehicles = [0, 1, 2].map((lane) => ({ class: "car", at, lane, pos: 0.3 + 0.2 * lane }));
  s.vehicles.push({ class: "car", at: { road: "r1", dir: "backward" }, lane: 0, pos: 0.5 });
  s.stops = [{ id: "s1", at, lane: 1, pos: 0.5 }];
  E.scenario = s;
  E.internals.edit(() => E.internals.removeLane(E.scenario.roads[0], "forward", 0));
  eq(E.scenario.vehicles.map((v) => v.lane), [0, 0, 1, 0]);
  assert.strictEqual(E.scenario.stops[0].lane, 0);
  E.internals.edit(() => E.internals.removeLane(E.scenario.roads[0], "forward", 1));
  eq(E.scenario.vehicles.map((v) => v.lane), [0, 0, 0, 0]);
});

check("select: a click on a car beside a tram takes the car", () => {
  const E = start();
  const s = twoRoads();
  s.roads[0].forward = [{ type: "road" }, { type: "tram" }];
  const at = { road: "r1", dir: "forward" };
  s.vehicles = [{ class: "car", at, lane: 0, pos: 0.5 }, { class: "tram", at, lane: 1, pos: 0.55 }];
  E.scenario = s;
  E.setTool("select");
  E.lookAt(100, 0, 8);
  // The car is on the kerb lane (y = -4.6), the tram beside it (y = -1.5).
  for (const [y, i] of [[-4.6, 0], [-1.5, 1]]) {
    pointer(E, "pointerdown", 97.6, y);
    pointer(E, "pointerup", 97.6, y);
    eq(E.selection, { type: "vehicle", i });
  }
});

check("roundabout tool: a junction becomes a roundabout; flows, stops and lines stay; one undo", () => {
  const E = start();
  const S0 = {
    nodes: [{ id: "m", x: 0, y: 0, control: "signal", crossings: "signal" }, { id: "e", x: 200, y: 0 }, { id: "n", x: 0, y: 200 }, { id: "w", x: -200, y: 0 }, { id: "s", x: 0, y: -200 }],
    roads: [["re", "m", "e"], ["rn", "n", "m"], ["rw", "w", "m"], ["rs", "m", "s"]].map(([id, from, to]) => ({ id, from, to, sidewalk: 2.5, forward: [{ type: "road" }], backward: [{ type: "road" }] })),
    flows: [{ from: { road: "rw" }, to: { road: "re" }, per_hour: 300 }, { from: { road: "re", dir: "backward" }, to: { road: "rn", dir: "backward" }, per_hour: 200 },
      { from: { road: "rs", dir: "backward" }, to: { road: "rw", dir: "backward" }, per_hour: 200 }, { from: { road: "rn" }, to: { road: "rs" }, per_hour: 200 }],
    vehicles: [{ at: { road: "rw" }, pos: 0.2 }, { at: { road: "rw" }, pos: 0.9 }],
    stops: [{ id: "s1", at: { road: "rw" }, pos: 0.3 }, { id: "s2", at: { road: "rn", dir: "backward" }, pos: 0.1 }, { id: "s3", at: { road: "rn", dir: "backward" }, pos: 0.8 }],
    lines: [{ name: "l", route: [{ road: "rw" }, { road: "rn", dir: "backward" }], class: "bus", stops: ["s1", "s2", "s3"], headway: 120 }],
  };
  E.scenario = S0;
  const before = JSON.stringify(E.scenario);
  E.setTool("roundabout");
  E.lookAt(0, 0, 2);
  E.click(0, 0);
  const S = E.scenario;
  assert.strictEqual(S.nodes.filter((q) => q.control === "roundabout").length, 8);
  assert.strictEqual(S.nodes.length, 4 + 4 + 8);
  assert.strictEqual(S.roads.length, 4 + 8 + 8);
  assert.strictEqual(S.vehicles.length, 1, "the vehicle in the area goes");
  assert.strictEqual(S.flows.length, 4);
  eq(S.lines[0].stops, ["s1", "s2", "s3"]);
  assert.strictEqual(S.lines[0].route.length, 1 + 1 + 5 + 1 + 1, JSON.stringify(S.lines[0].route));
  coreClean(S, "a roundabout at a junction");
  if (process.env.DUMP) fs.writeFileSync(process.env.DUMP + "/junction.json", JSON.stringify(S));
  E.click(S.nodes.find((q) => q.control === "roundabout").x, S.nodes.find((q) => q.control === "roundabout").y);
  assert.ok(toasts[toasts.length - 1].includes("part of a roundabout"));
  E.undo();
  assert.strictEqual(JSON.stringify(E.scenario), before);
});

check("roundabout tool: on empty ground and on a road it gets free ends that streets can join", () => {
  const E = start();
  E.scenario = { nodes: [], roads: [] };
  E.setTool("roundabout");
  E.setDrawMode("grid");
  E.lookAt(0, 0, 2);
  E.click(0, 0);
  assert.strictEqual(E.scenario.roads.length, 16);
  E.setTool("road");
  for (const [x, y] of [[70, 0], [0, 70], [-70, 0], [0, -70]]) { E.click(x, y); E.click(x * 3, y * 3); }
  assert.strictEqual(E.scenario.roads.length, 20);
  E.internals.autoDemand("car", 300);
  assert.strictEqual(E.scenario.flows.length, 12);
  coreClean(E.scenario, "a new roundabout with streets");
  if (process.env.DUMP) fs.writeFileSync(process.env.DUMP + "/empty.json", JSON.stringify(E.scenario));
  // In the middle of a street, with 3 legs: one free end.
  E.scenario = twoRoads();
  E.scenario.roads.splice(1, 1);
  E.setTool("roundabout");
  E.set("ringLegs", 3);
  E.click(100, 0);
  assert.strictEqual(E.scenario.nodes.filter((q) => q.control === "roundabout").length, 6);
  assert.strictEqual(E.scenario.roads.length, 2 + 12);
  coreClean(E.scenario, "a roundabout in a street");
  E.set("ringLegs", 4);
});

check("roundabout tool: without room it makes no change and says why", () => {
  const E = start();
  E.scenario = twoRoads();
  E.setTool("roundabout");
  E.lookAt(100, 50, 2);
  const before = JSON.stringify(E.scenario);
  E.click(0, 0); // the other street is 100 m away: enough room
  assert.notStrictEqual(JSON.stringify(E.scenario), before);
  E.undo();
  E.click(100, 50); // between the streets
  assert.ok(toasts[toasts.length - 1].includes("too near"), toasts[toasts.length - 1]);
  E.click(40, 0); // 40 m from the end of the street
  assert.ok(toasts[toasts.length - 1].includes("too short"), toasts[toasts.length - 1]);
  assert.strictEqual(JSON.stringify(E.scenario), before);
});

check("road tool: a bridge or a tunnel crosses streets without a junction, with ramps at 6 %", () => {
  for (const level of ["bridge", "tunnel"]) {
    const E = start();
    E.scenario = twoRoads();
    const before = JSON.stringify(E.scenario);
    E.setTool("road");
    E.setDrawMode("grid");
    E.lookAt(100, 50, 1.5);
    E.set("level", level);
    E.click(100, -150); E.click(100, 250);
    const S = E.scenario, z = level === "bridge" ? 5 : -5;
    assert.strictEqual(S.nodes.length, 4 + 4, level);
    assert.strictEqual(S.roads.length, 2 + 3, level);
    eq(S.nodes.slice(4).map((q) => q.z || 0).sort((a, b) => Math.abs(a) - Math.abs(b)), [0, 0, z, z]);
    if (core) eq(core.check(S).problems, [], level);
    // A street on the ground that crosses the deck gets no junction; one that crosses a low part is refused.
    E.set("level", "ground");
    E.click(40, 50); E.click(160, 50);
    assert.strictEqual(E.scenario.roads.length, 6);
    const now = JSON.stringify(E.scenario);
    toasts.length = 0;
    E.click(40, -110); E.click(160, -110);
    assert.ok(toasts.some((t) => t.includes("needs the same height")), toasts.join(" | "));
    key("Escape");
    assert.strictEqual(JSON.stringify(E.scenario), now);
    // A split in the ramp takes the height there.
    E.internals.edit(() => { const n = E.internals.splitRoad(2, { x: 100, y: -110 }); assert.ok(Math.abs(n.z - (z * 40) / 83.33) < 0.02, String(n.z)); });
    while (JSON.stringify(E.scenario) !== before) { const now = JSON.stringify(E.scenario); E.undo(); assert.notStrictEqual(JSON.stringify(E.scenario), now); }
  }
});

check("road tool: a bridge that is too short or too low is refused; an end in the air goes on", () => {
  const E = start();
  E.scenario = twoRoads();
  const before = JSON.stringify(E.scenario);
  E.setTool("road");
  E.setDrawMode("grid");
  E.lookAt(100, 50, 1.5);
  E.set("level", "bridge");
  for (const [y0, y1, msg] of [[-60, 60, "Too short"], [-50, 300, "It needs 4.5 m"]]) {
    toasts.length = 0;
    E.click(100, y0); E.click(100, y1);
    assert.ok(toasts.some((t) => t.includes(msg)), toasts.join(" | "));
    key("Escape");
    assert.strictEqual(JSON.stringify(E.scenario), before);
  }
  E.set("stayUp", true);
  E.click(100, -100); E.click(100, 50); // up, and it stays up
  E.click(100, 50); E.click(100, 90); // on the deck: no ramps
  E.set("stayUp", false);
  E.click(100, 90); E.click(100, 200); // down
  assert.strictEqual(E.scenario.roads.length, 2 + 2 + 1 + 2);
  if (core) eq(core.check(E.scenario).problems, []);
  E.set("level", "ground");
});

check("grid tool: blocks, avenues and outer ends; it joins the streets that are there", () => {
  const E = start();
  E.scenario = { nodes: [], roads: [] };
  E.setDrawMode("grid");
  E.lookAt(0, 0, 1);
  E.setTool("grid");
  E.click(0, 0); // 3 x 3 blocks of 120 m
  let S = E.scenario;
  assert.strictEqual(S.nodes.length, 16 + 16);
  assert.strictEqual(S.roads.length, 24 + 16);
  assert.strictEqual(S.nodes.filter((q) => q.control === "signal").length, 12, "avenues on both sides of the grid");
  if (core) eq(core.check(S).problems, []);
  // A second grid beside it: its outer ends lie on the outer ends of the first one.
  E.set("gridStub", 0);
  E.click(480, 0);
  S = E.scenario;
  coreClean(S, "two grids");
  // At an angle over the first one: junctions, no plain crossings.
  E.undo(); E.undo();
  E.set("gridX", 1); E.set("gridY", 1); E.set("gridAngle", 30);
  E.click(0, 0); E.set("gridAngle", 0); E.set("gridW", 300); E.set("gridD", 40);
  E.click(0, 0);
  if (core) assert.ok(!core.check(E.scenario).problems.some((q) => q.message.includes("without a junction")));
  for (const [k, v] of [["gridStub", 100], ["gridX", 3], ["gridY", 3], ["gridW", 120], ["gridD", 120]]) E.set(k, v);
});

check("area tool: move, copy, change all and delete; everything on the roads goes with them", () => {
  const E = start();
  E.scenario = example("crossroads.json");
  E.setDrawMode("grid");
  E.lookAt(0, 0, 0.7);
  E.setTool("area");
  const count = (S) => ["nodes", "roads", "flows", "vehicles", "stops", "lines", "pedestrian_flows", "rail_lines"].map((k) => S[k].length);
  const one = count(E.scenario), before = JSON.stringify(E.scenario);
  drag(E, [[-420, -300], [0, 0], [420, 300]]);
  assert.strictEqual(E.internals.area.nodes.size, one[0]);
  // Move all of it: the same results, at another place.
  drag(E, [[100, 100], [130, 100], [151, 99]]);
  assert.strictEqual(E.scenario.nodes[0].x, JSON.parse(before).nodes[0].x + 50);
  coreClean(E.scenario, "a moved scenario");
  E.undo();
  assert.strictEqual(JSON.stringify(E.scenario), before);
  assert.strictEqual(E.internals.area, null, "an undo ends the selection");
  // Copy.
  drag(E, [[-420, -300], [0, 0], [420, 300]]);
  key("Escape"); assert.strictEqual(E.internals.area, null);
  drag(E, [[-420, -300], [0, 0], [420, 300]]);
  E.internals.area.paste = true;
  E.click(0, 700);
  eq(count(E.scenario), one.map((k) => 2 * k));
  coreClean(E.scenario, "a copy");
  // The copy is selected: delete it.
  key("Delete");
  eq(count(E.scenario), one);
  assert.strictEqual(JSON.stringify(E.scenario), before);
});

check("area tool: a copy beside its original joins it", () => {
  const E = start();
  E.scenario = twoRoads();
  E.internals.edit(() => E.scenario.roads.push({ id: "r3", from: "b", to: "d", forward: [{ type: "road" }], backward: [{ type: "road" }] }));
  E.setTool("area");
  E.lookAt(100, 50, 1);
  drag(E, [[-20, -20], [100, 50], [220, 120]]);
  E.internals.area.paste = true;
  E.click(300, 50);
  assert.strictEqual(E.scenario.nodes.length, 4 + 2, "two nodes are shared");
  assert.strictEqual(E.scenario.roads.length, 3 + 3);
  coreClean(E.scenario, "a joined copy");
});

check("area tool: a new road type takes away only what cannot use it", () => {
  const E = start();
  E.scenario = { ...twoRoads(), vehicles: [{ class: "car", at: { road: "r1" }, pos: 0.5 }, { class: "bicycle", at: { road: "r1", dir: "backward" }, pos: 0.5 }],
    flows: [{ class: "car", from: { road: "r2" }, to: { road: "r2" }, per_hour: 100 }], stops: [{ id: "s", at: { road: "r1" }, pos: 0.3 }] };
  const I = E.internals;
  I.edit(() => assert.strictEqual(I.setRoadType(E.scenario.roads[0], "bikes"), 0));
  assert.strictEqual(E.scenario.vehicles[0].lane, 1, "the car leaves the cycle lane");
  assert.strictEqual(E.scenario.stops[0].lane, 1);
  coreClean(E.scenario, "a street with cycle lanes");
  I.edit(() => assert.strictEqual(I.setRoadType(E.scenario.roads[0], "oneway"), 1, "the bicycle on the other side goes"));
  I.edit(() => assert.strictEqual(I.setRoadType(E.scenario.roads[1], "track"), 1, "the car flow goes"));
  coreClean(E.scenario, "a tram track");
});

// A small made-up map (not from OpenStreetMap), x and y in metres.
function osmMap(points, ways, size = 800) {
  const lat = (y) => (52 + y / 111268).toFixed(7), lon = (x) => (5 + x / 68676).toFixed(7);
  const tags = (t) => Object.entries(t || {}).map(([k, v]) => `<tag k="${k}" v="${v}"/>`).join("");
  return `<?xml version="1.0"?>\n<osm version="0.6">\n<bounds minlat="${lat(-size / 2)}" minlon="${lon(-size / 2)}" maxlat="${lat(size / 2)}" maxlon="${lon(size / 2)}"/>\n` +
    Object.entries(points).map(([id, [x, y, t]]) => (t ? `<node id="${id}" lat="${lat(y)}" lon="${lon(x)}">${tags(t)}</node>` : `<node id="${id}" lat="${lat(y)}" lon="${lon(x)}"/>`)).join("\n") +
    ways.map(([ids, t], k) => `\n<way id="${k}">${ids.map((i) => `<nd ref="${i}"/>`).join("")}${tags(t)}</way>`).join("") + "\n</osm>";
}

check("map import: an avenue drawn as two one-way lines becomes one road with signals; the box cuts the streets", () => {
  const E = start();
  const map = osmMap({
    1: [-600, 8], 2: [-9, 8, { highway: "traffic_signals" }], 3: [9, 8], 4: [600, 8], 5: [600, -8], 6: [9, -8, { highway: "traffic_signals" }], 7: [-9, -8], 8: [-600, -8],
    9: [0, 300], 10: [0, 8], 11: [0, -8], 12: [0, -300], 13: [100, 100], 14: [200, 100], 15: [0, 150, { highway: "crossing" }], 16: [200, 150],
  }, [
    [[4, 3, 10, 2, 1], { highway: "primary", oneway: "yes", lanes: "2", maxspeed: "30 mph", name: "A &amp; B" }],
    [[8, 7, 11, 6, 5], { highway: "primary", oneway: "yes", lanes: "3", maxspeed: "30 mph" }],
    [[9, 15, 10, 11, 12], { highway: "residential", "cycleway:right": "lane" }],
    [[15, 13, 14, 16], { highway: "tertiary", oneway: "-1" }],
    [[13, 9], { highway: "service" }], [[13, 14], { highway: "footway" }], [[13, 9], { building: "yes" }],
  ]);
  E.open(map, "map.osm");
  const S = E.scenario;
  assert.ok(S.name.includes("© OpenStreetMap contributors"), toasts.slice(-1)[0]);
  assert.strictEqual(document.getElementById("credit").textContent, "© OpenStreetMap contributors");
  const signals = S.nodes.filter((q) => q.control === "signal");
  assert.strictEqual(signals.length, 1, JSON.stringify(S.nodes));
  const arms = S.roads.filter((r) => r.from === signals[0].id || r.to === signals[0].id);
  assert.strictEqual(arms.length, 4);
  const avenue = arms.filter((r) => r.priority === 4);
  assert.strictEqual(avenue.length, 2);
  for (const r of avenue) { eq([r.forward.length, r.backward.length].sort(), [2, 3]); assert.strictEqual(r.forward[0].speed_kmh, 48); }
  assert.ok(Math.abs(Math.max(...S.nodes.map((q) => Math.abs(q.x))) - 400) < 0.1);
  assert.ok(arms.some((r) => r.priority === 0 && r.forward[0].type === "bike"));
  const side = S.roads.find((r) => r.priority === 2);
  assert.strictEqual(side.backward.length, 0);
  assert.ok(S.nodes.find((q) => q.id === side.to).x < 5, "one-way against the line");
  assert.strictEqual(S.nodes.find((q) => q.id === side.to).crossings, "zebra");
  coreClean(S, "a map");
  E.undo();
  assert.ok(!E.scenario.name.includes("OpenStreetMap"));
});

check("map import: a bridge goes over the street below it, a ring stays a roundabout, a loop gets a node", () => {
  const E = start();
  const ring = Array.from({ length: 16 }, (_, k) => [200 + 45 * Math.cos((k * Math.PI) / 8), 45 * Math.sin((k * Math.PI) / 8)]);
  const points = { 1: [-390, 0], 2: [-200, 0], 3: [-160, 0], 4: [390, 0], 5: [-180, -390], 6: [-180, 390], 7: [200, 390], 8: [200, -390], 20: [-60, 0], 21: [-100, 60], 22: [-60, 120], 23: [-20, 60] };
  ring.forEach((q, k) => { points[100 + k] = q; });
  const map = osmMap(points, [
    [[1, 2], { highway: "secondary" }], [[2, 3], { highway: "secondary", bridge: "yes", layer: "1" }], [[3, 20, 108], { highway: "secondary" }], [[100, 4], { highway: "secondary" }],
    [[5, 6], { highway: "residential" }], [[7, 104], { highway: "residential" }], [[112, 8], { highway: "residential" }],
    [[...ring.map((_, k) => 100 + k), 100], { highway: "secondary", junction: "roundabout" }], [[20, 21, 22, 23, 20], { highway: "residential" }],
  ]);
  E.open(map, "map.osm");
  const S = E.scenario;
  assert.strictEqual(S.nodes.filter((q) => q.control === "roundabout").length, 4, JSON.stringify(S.nodes));
  assert.ok(S.nodes.some((q) => q.z === 6) && S.nodes.every((q) => !q.z || q.z > 0));
  assert.ok(S.roads.every((r) => r.from !== r.to));
  if (core) eq(core.check(S).problems, []);
  // The same map as an Overpass answer.
  const O = window.osmImport, m = O.readXml(map);
  const json = JSON.stringify({ elements: [...[...m.nodes].map(([id, q]) => ({ type: "node", id: +id, ...q })), ...m.ways.map((q, id) => ({ type: "way", id, nodes: q.nodes.map(Number), tags: q.tags }))] });
  assert.ok(O.isOsm(json) && O.isOsm(map) && !O.isOsm(JSON.stringify(S)));
  E.open(json, "map.json");
  assert.strictEqual(E.scenario.roads.length, S.roads.length);
  // No streets: a message, and no change.
  const now = JSON.stringify(E.scenario);
  E.open(osmMap({ 1: [0, 0], 2: [50, 0] }, [[[1, 2], { highway: "footway" }]]), "path.osm");
  assert.ok(toasts.slice(-1)[0].includes("there are no streets"), toasts.slice(-1)[0]);
  assert.strictEqual(JSON.stringify(E.scenario), now);
});

// Distance of two lines: the smallest from the points of `a` to the line `b`.
const lineGap = (a, b) => Math.min(...a.map((p) => Math.min(...b.slice(1).map((q, k) => {
  const [x0, y0] = b[k], dx = q[0] - x0, dy = q[1] - y0, t = Math.min(1, Math.max(0, ((p[0] - x0) * dx + (p[1] - y0) * dy) / (dx * dx + dy * dy)));
  return Math.hypot(p[0] - x0 - t * dx, p[1] - y0 - t * dy);
}))));
const lineOf = (S, r) => { const at = (id) => { const q = S.nodes.find((o) => o.id === id); return [q.x, q.y]; }; return [at(r.from), ...(r.shape || []), at(r.to)]; };

check("map import: a ramp goes beside the motorway, and a sharp bend gets a radius", () => {
  const E = start();
  E.open(osmMap({ 1: [-400, 0], 2: [0, 0], 3: [400, 0], 4: [150, -12], 5: [300, -90], 6: [-300, 100], 7: [-200, 100], 8: [-200, 200] }, [
    [[1, 2, 3], { highway: "motorway", lanes: "4" }], [[2, 4, 5], { highway: "motorway_link" }], [[6, 7, 8], { highway: "residential" }],
  ]), "map.osm");
  const S = E.scenario, ramp = S.roads.find((r) => r.priority === 5 && r.forward.length === 1), main = S.roads.find((r) => r.from === ramp.from && r !== ramp);
  // Four lanes and one lane: 7 + 1.75 m between the middle lines, and 1 m.
  const far = lineOf(S, ramp).filter((p) => p[0] > 20);
  assert.ok(far.length > 3 && lineGap(far, lineOf(S, main)) > 8.7, JSON.stringify(lineOf(S, ramp)));
  const bend = lineOf(S, S.roads.find((r) => r.priority === 0));
  assert.ok(bend.length > 5, JSON.stringify(bend));
  for (let k = 2; k < bend.length; k++) {
    const a = (i) => Math.atan2(bend[i][1] - bend[i - 1][1], bend[i][0] - bend[i - 1][0]);
    assert.ok(Math.abs(a(k) - a(k - 1)) < 0.5, JSON.stringify(bend));
  }
  if (core) eq(core.check(S).problems, []);
});

check("map import: the repair joins the junctions of a street that is too short, then removes it", () => {
  const E = start(), fix = { tight: [], drop: [] };
  const made = { scenario: { nodes: [{ id: "a", x: 0, y: 0 }, { id: "b", x: 40, y: 0 }], roads: [{ id: "w1", from: "a", to: "b", forward: [{}], backward: [] }] } };
  const bad = [{ severity: "error", path: "roads", message: 'road "w1" (forward): too short (40.0 m)' }];
  const again = () => E.internals.osmFaults(bad, made, fix);
  assert.ok(again()); eq([fix.tight.length, fix.drop.length], [1, 0]);
  assert.ok(again()); eq([fix.tight.length, fix.drop.length], [1, 1]);
  assert.ok(!again(), "no third try for the same street");
  assert.ok(!E.internals.osmFaults([{ severity: "error", path: "flows[0]", message: "no route" }], made, fix));
  const map = osmMap({ 1: [-300, 0], 2: [0, 0], 3: [60, 0], 4: [300, 0], 5: [0, 200], 6: [60, 200] }, [[[1, 2, 3, 4], { highway: "tertiary" }], [[2, 5], { highway: "residential" }], [[3, 6], { highway: "residential" }]]);
  const count = (f) => { const S = E.internals.fromOsm(map, f).scenario; return [S.nodes.length, S.roads.length]; };
  eq(count({}), [6, 5]);
  eq(count({ tight: [{ x: 30, y: 0 }] }), [5, 4]);
  eq(count({ drop: [{ x: 30, y: 0 }] }), [6, 4]);
});

check("turn bans: from a map, in the junction panel, and after a road is split, copied or deleted", () => {
  const E = start();
  const points = { 1: [-300, 0], 2: [0, 0], 3: [300, 0], 4: [0, 300], 5: [0, -300] };
  const ways = [[[1, 2], { highway: "secondary" }], [[2, 3], { highway: "secondary" }], [[4, 2], { highway: "residential" }], [[2, 5], { highway: "residential" }]];
  const rule = (kind, from, to) => `<relation id="9"><member type="way" ref="${from}" role="from"/><member type="node" ref="2" role="via"/><member type="way" ref="${to}" role="to"/><tag k="type" v="restriction"/><tag k="restriction" v="${kind}"/></relation>`;
  const map = (...rules) => osmMap(points, ways).replace("</osm>", rules.join("") + "</osm>");
  const road = (x, y) => E.scenario.roads.find((r) => lineOf(E.scenario, r).some((p) => Math.hypot(p[0] - x, p[1] - y) < 1)).id;
  const bans = () => E.scenario.turn_bans.map((t) => t.from + ">" + t.to).sort();
  E.open(map(rule("no_left_turn", 0, 2), rule("no_u_turn", 0, 0)), "map.osm");
  const [w, e, n, s] = [road(-300, 0), road(300, 0), road(0, 300), road(0, -300)];
  eq(bans(), [w + ">" + n]);
  if (core) eq(core.check(E.scenario).problems, []);
  E.open(map(rule("only_right_turn", 0, 3)), "map.osm");
  eq(bans(), [w + ">" + e, w + ">" + n].sort());
  // All three ways on: the last one stays.
  E.open(map(rule("no_left_turn", 0, 2), rule("no_straight_on", 0, 1), rule("no_right_turn", 0, 3)), "map.osm");
  assert.strictEqual(bans().length, 2);

  E.open(map(rule("no_left_turn", 0, 2)), "map.osm");
  const S = E.scenario, mid = S.nodes.find((q) => q.x === 0 && q.y === 0).id;
  const key = (r, dir) => ({ road: r, dir: (S.roads.find((q) => q.id === r).to === mid) === (dir === "in") ? "forward" : "backward" });
  assert.ok(E.internals.routeBetween(key(w, "in"), key(e, "out"), "car"));
  assert.ok(!E.internals.routeBetween(key(w, "in"), key(n, "out"), "car"));
  assert.ok(E.internals.routeBetween(key(w, "in"), key(n, "out"), "bicycle"));
  // The ban stays with the half that is at the junction.
  const i = S.roads.findIndex((r) => r.id === w);
  E.internals.edit(() => E.internals.splitRoad(i, { x: -150, y: 0 }));
  const near = S.roads.find((r) => (r.from === mid || r.to === mid) && lineOf(S, r).some((p) => p[0] < -100)).id;
  eq(bans(), [near + ">" + n]);
  if (core) eq(core.check(S).problems, []);
  E.internals.edit(() => E.internals.deleteRoad(n));
  eq(bans(), []);
  E.undo();
  eq(bans(), [near + ">" + n]);
});

check("keys do not change the scenario while a node is dragged", () => {
  const E = start();
  E.scenario = twoRoads();
  E.setTool("select");
  E.lookAt(100, 50, 3);
  pointer(E, "pointerdown", 0, 0);
  pointer(E, "pointermove", 0, -20);
  key("Delete");
  assert.strictEqual(E.scenario.nodes.length, 4);
  pointer(E, "pointerup", 0, -20);
  eq([E.scenario.nodes[0].x, E.scenario.nodes[0].y], [0, -20]);
  E.undo();
  eq([E.scenario.nodes[0].x, E.scenario.nodes[0].y], [0, 0]);
});

check("save: a scenario name that is a number does not stop the save", () => {
  const E = start();
  E.open(JSON.stringify({ ...twoRoads(), name: 42 }));
  const saved = [];
  sandbox.URL = { createObjectURL: () => "", revokeObjectURL() {} };
  sandbox.Blob = class {};
  const make = document.createElement;
  document.createElement = (t) => { const e = make(t); if (t === "a") saved.push(e); return e; };
  try { document.getElementById("saveBtn").onclick(); } finally { document.createElement = make; }
  assert.strictEqual(saved[0].download, "42.json");
});

check("back to the editor: the playback stops", () => {
  start();
  const btn = document.getElementById("playBtn");
  let clicks = 0;
  btn.textContent = "Pause";
  btn.click = () => { clicks++; btn.textContent = "Play"; };
  document.getElementById("backBtn").onclick();
  assert.strictEqual(clicks, 1);
  document.getElementById("backBtn").onclick();
  assert.strictEqual(clicks, 1, "no click when the viewer does not play");
});

check("the examples load clean in the core (as the editor opens them)", () => {
  if (!core) return;
  for (const ex of window.TRAFFIC_EXAMPLES) {
    const E = start();
    E.open(JSON.stringify(ex.scenario), ex.file);
    coreClean(E.scenario, ex.file);
  }
});

console.log(`${n} checks passed${process.exitCode ? ", some FAILED" : ""}`);
