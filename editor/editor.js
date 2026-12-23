// Traffic scenario editor. No build step, no dependencies.
//
// The scenario object `S` is the scenario file itself (format in
// crates/traffic-scenario/src/format.rs). Every tool edits `S` directly; the
// WebAssembly core (sim-wasm.js, made by build.sh) checks it after each change
// and runs it for the viewer (../viewer/viewer.js, loaded in the same page).
//
// Geometry follows the core: x east, y north, metres. Right-hand traffic:
// forward lanes of a two-way road are on the right of the from -> to line,
// backward lanes on the left; a one-way road is centred on the line. Lane 0
// is the kerb lane.
(function () {
  "use strict";

  // ------------------------------------------------------------ constants
  const LANE_TYPES = {
    road: { w: 3.25, v: 50, label: "General (cars, bikes)", classes: ["car", "truck", "bus", "bicycle", "escooter"], fill: "#41454d" },
    motor: { w: 3.25, v: 50, label: "Motor only", classes: ["car", "truck", "bus"], fill: "#3a3e45" },
    bike: { w: 1.8, v: 30, label: "Cycle lane", classes: ["bicycle", "escooter"], fill: "#2f5f3c" },
    bus: { w: 3.25, v: 50, label: "Bus lane", classes: ["bus", "bicycle", "escooter"], fill: "#6e3333" },
    tram: { w: 3.0, v: 50, label: "Tram track", classes: ["tram"], fill: "#4d4a3c" },
    road_tram: { w: 3.5, v: 50, label: "Road with tram track", classes: ["car", "truck", "bus", "tram"], fill: "#47453d" },
  };
  const CLASSES = ["car", "truck", "bus", "tram", "bicycle", "escooter"];
  const CLASS_SIZE = { car: [4.7, 1.8], truck: [10, 2.5], bus: [12, 2.55], tram: [30, 2.65], bicycle: [1.9, 0.6], escooter: [1.2, 0.5] };
  const CLASS_COLOUR = { car: "#5aa9ff", truck: "#c58cff", bus: "#ff9d4d", tram: "#ffd24d", bicycle: "#5ad17a", escooter: "#4de0d0" };
  // A file can name a class that does not exist (the check reports it): draw it as a grey car.
  const sizeOf = (c) => CLASS_SIZE[c || "car"] || CLASS_SIZE.car;
  const colourOf = (c) => CLASS_COLOUR[c || "car"] || "#9aa3ad";
  const TEMPLATES = {
    street: { label: "Street 1+1, 40 km/h", forward: [{ type: "road", speed_kmh: 40 }], backward: "same", sidewalk: 2.5 },
    avenue: { label: "Avenue 2+2, 50 km/h", forward: [{ type: "road" }, { type: "motor" }], backward: "same", sidewalk: 3, priority: 1 },
    bikes: { label: "Street with cycle lanes", forward: [{ type: "bike" }, { type: "road", speed_kmh: 40 }], backward: "same", sidewalk: 2.5 },
    buslane: { label: "Avenue with bus lanes", forward: [{ type: "bus" }, { type: "motor" }], backward: "same", sidewalk: 3, priority: 1 },
    tram: { label: "Street with tram track", forward: [{ type: "road", speed_kmh: 40 }, { type: "tram", speed_kmh: 40 }], backward: "same", sidewalk: 2.5 },
    oneway: { label: "One-way, 2 lanes", forward: [{ type: "road" }, { type: "motor" }], backward: [], sidewalk: 2.5 },
    track: { label: "Tram track only", forward: [{ type: "tram" }], backward: "same", sidewalk: 0 },
    rural: { label: "Rural road 1+1, 80 km/h", forward: [{ type: "road", speed_kmh: 80 }], backward: "same", sidewalk: 0 },
  };
  const TOOLS = [
    { id: "select", key: "v", icon: "↖", name: "Select", hint: "Click to select. Drag a node, a bend point or an agent to move it. Drag empty space to pan." },
    { id: "road", key: "r", icon: "═", name: "Road", hint: "Click a node to start a street, then click where it ends. Drag to move the camera. Esc cancels. G switches grid snap and free form." },
    { id: "roundabout", key: "o", icon: "⟳", name: "Roundabout", short: "Ring", hint: "Click a junction to change it into a roundabout. Or click a road or empty ground: the new roundabout has free ends for more streets." },
    { id: "grid", key: "b", icon: "▦", name: "Street grid", short: "Grid", hint: "Click to make a grid of streets with its middle there. Its nodes join streets that are already there." },
    { id: "area", key: "a", icon: "⬚", name: "Area", hint: "Drag a box around roads and nodes. Then drag inside the box to move them, or copy, delete or change them all. Two fingers or the right mouse button move the camera." },
    { id: "vehicle", key: "c", icon: "🚗", name: "Vehicle", hint: "Click a lane to place a vehicle (front at the click point, facing the lane direction)." },
    { id: "flow", key: "d", icon: "⇢", name: "Flow", hint: "Click the lane side where vehicles enter, then the lane side where they leave." },
    { id: "ped", key: "p", icon: "🚶", name: "Walk", hint: "Click a start point near a sidewalk, then an end point. Pedestrians walk between them." },
    { id: "stop", key: "s", icon: "🚏", name: "Stop", hint: "Click a lane to add a bus or tram stop there." },
    { id: "line", key: "l", icon: "〰", name: "Line", hint: "Click the lane sides of the route in order (gaps are filled with the shortest path). Then press Finish or Enter." },
    { id: "rail", key: "m", icon: "Ⓜ", name: "Rail", hint: "Click the points of a metro or rail line. Press Finish or Enter. Trains run out and back." },
    { id: "station", key: "t", icon: "◉", name: "Station", hint: "Click on a rail line to add a station." },
  ];
  const STORE_KEY = "traffic-scenario-editor-v1";
  const BACKUP_KEY = STORE_KEY + "-unreadable"; // saved text that could not be opened

  // ------------------------------------------------------------ state
  const $ = (id) => document.getElementById(id);
  const canvas = $("canvas");
  const ctx = canvas.getContext("2d");
  let S = emptyScenario();
  let tool = "select";
  let sel = null; // { type, i }
  let hover = null; // world point under the pointer
  let draft = null; // tool in progress
  const cam = { x: 0, y: 0, scale: 2 };
  let dpr = 1;
  const undoStack = [];
  const redoStack = [];
  let problems = [];
  let problemsText = null; // the scenario (JSON) that `problems` are for
  let built = null; // view network from the core (optional)
  const opt = {
    template: "street", speedOverride: "", vclass: "car", vspeed: 0, fclass: "car", frate: 300,
    prate: 120, ptrip: false, lclass: "bus", headway: 300, ldemand: 240,
    drawMode: "grid", snapCells: 4, ringRadius: 40, ringLegs: 4, ringTrucks: true, osmSize: 1500, osmService: false,
    gridX: 3, gridY: 3, gridW: 120, gridD: 120, gridStub: 100, gridAngle: 0, gridMain: 3, gridControl: "auto",
    level: "ground", height: 5, stayUp: false,
  };
  const CELL = 5; // grid cell (m)
  try { Object.assign(opt, JSON.parse(localStorage.getItem(STORE_KEY + "-draw") || "{}")); } catch (e) { /* no storage */ }
  function saveDrawOpt() {
    try { localStorage.setItem(STORE_KEY + "-draw", JSON.stringify({ drawMode: opt.drawMode, snapCells: opt.snapCells })); } catch (e) { /* no storage */ }
  }

  function emptyScenario() {
    return {
      format: "traffic-scenario", version: 1, name: "New scenario", seed: 1, duration: 300, warm_up: 60, frame_interval: 0.5,
      nodes: [], roads: [], flows: [], trips: [], vehicles: [], pedestrian_flows: [], pedestrian_trips: [],
      stops: [], lines: [], rail_lines: [], turn_bans: [],
    };
  }
  // Make a parsed file safe for the editor: fill the defaults of the format
  // (also in nested objects), map class aliases, and throw an Error that
  // names the field when the structure is wrong (the drawing code would
  // fail on it). The core checks the values later.
  const CLASS_ALIAS = { e_scooter: "escooter" };
  function normalise(s) {
    const isObj = (o) => o !== null && typeof o === "object" && !Array.isArray(o);
    const fail = (path, msg) => { throw new Error(`${path} ${msg}`); };
    const num = (v, path) => { if (typeof v !== "number" || !isFinite(v)) fail(path, "must be a number"); };
    const pt = (v, path) => { if (!Array.isArray(v) || v.length !== 2) fail(path, "must be a point [x, y]"); num(v[0], path + "[0]"); num(v[1], path + "[1]"); };
    const list = (o, k, path) => { if (o[k] === undefined || o[k] === null) o[k] = []; if (!Array.isArray(o[k])) fail(path + "." + k, "must be a list"); return o[k]; };
    const str = (v, path) => { if (typeof v !== "string") fail(path, "must be text"); };
    const ref = (r, path) => {
      if (!isObj(r)) fail(path, "must be a road reference {road, dir}");
      str(r.road, path + ".road");
      if (r.dir !== undefined && r.dir !== "forward" && r.dir !== "backward") fail(path + ".dir", 'must be "forward" or "backward"');
    };
    const cls = (o) => { if (o.class && CLASS_ALIAS[o.class]) o.class = CLASS_ALIAS[o.class]; };
    if (!isObj(s)) fail("the file", "must be a JSON object");
    // The defaults of the file format (format.rs), not those of a new scenario.
    const e = { ...emptyScenario(), name: "", warm_up: 0 };
    for (const k of Object.keys(e)) if (s[k] === undefined) s[k] = Array.isArray(e[k]) ? [] : e[k];
    const each = (k, fn) => list(s, k, "").forEach((o, i) => { const path = `${k}[${i}]`; if (!isObj(o)) fail(path, "must be an object"); fn(o, path); });
    each("nodes", (n, p) => { str(n.id, p + ".id"); num(n.x, p + ".x"); num(n.y, p + ".y"); if (n.z !== undefined) num(n.z, p + ".z"); });
    each("roads", (r, p) => {
      str(r.id, p + ".id"); str(r.from, p + ".from"); str(r.to, p + ".to");
      for (const side of ["forward", "backward"]) list(r, side, p).forEach((l, k) => { if (!isObj(l)) fail(`${p}.${side}[${k}]`, "must be a lane object"); });
      if (r.shape !== undefined) list(r, "shape", p).forEach((q, k) => pt(q, `${p}.shape[${k}]`));
    });
    each("turn_bans", (t, p) => { for (const k of ["node", "from", "to"]) str(t[k], `${p}.${k}`); });
    for (const k of ["flows", "trips"]) each(k, (f, p) => { cls(f); ref(f.from, p + ".from"); ref(f.to, p + ".to"); });
    each("vehicles", (v, p) => { cls(v); ref(v.at, p + ".at"); if (v.to !== undefined && v.to !== null) ref(v.to, p + ".to"); else delete v.to; num(v.pos, p + ".pos"); });
    for (const k of ["pedestrian_flows", "pedestrian_trips"]) each(k, (f, p) => { pt(f.from, p + ".from"); pt(f.to, p + ".to"); });
    each("stops", (st, p) => { str(st.id, p + ".id"); ref(st.at, p + ".at"); num(st.pos, p + ".pos"); });
    each("lines", (l, p) => { cls(l); list(l, "route", p).forEach((r, k) => ref(r, `${p}.route[${k}]`)); list(l, "stops", p).forEach((x, k) => str(x, `${p}.stops[${k}]`)); });
    each("rail_lines", (r, p) => {
      list(r, "points", p).forEach((q, k) => pt(q, `${p}.points[${k}]`));
      list(r, "stations", p).forEach((st, k) => { if (!isObj(st)) fail(`${p}.stations[${k}]`, "must be an object"); num(st.pos, `${p}.stations[${k}].pos`); });
    });
    return s;
  }

  // ------------------------------------------------------------ undo / store
  function snapshot() { return JSON.stringify(S); }
  function commit(before) {
    // The turn bans of roads that do not meet any more go away with them.
    if (S.turn_bans.length) {
      const ends = new Map(S.roads.map((r) => [r.id, r])), at = (id, n) => ends.has(id) && (ends.get(id).from === n || ends.get(id).to === n);
      S.turn_bans = S.turn_bans.filter((t) => at(t.from, t.node) && at(t.to, t.node));
    }
    if (before === snapshot()) return;
    undoStack.push(before);
    if (undoStack.length > 200) undoStack.shift();
    redoStack.length = 0;
    changed();
  }
  // Run `fn` as one undoable edit.
  function edit(fn) {
    const before = snapshot();
    fn();
    commit(before);
  }
  function undo() {
    if (!undoStack.length) return;
    redoStack.push(snapshot());
    S = JSON.parse(undoStack.pop());
    sel = null; draft = null;
    changed();
  }
  function redo() {
    if (!redoStack.length) return;
    undoStack.push(snapshot());
    S = JSON.parse(redoStack.pop());
    sel = null; draft = null;
    changed();
  }
  let checkTimer = null;
  function changed() {
    geoGen++;
    if (!keepArea) area = null;
    $("credit").textContent = /OpenStreetMap/.test(S.name) ? "© OpenStreetMap contributors" : "";
    const text = snapshot();
    try { localStorage.setItem(STORE_KEY, text); } catch (e) { /* private mode */ }
    // The problems shown are for an older scenario until the next check ends.
    $("problems").classList.toggle("stale", problems.length > 0 && text !== problemsText);
    $("undoBtn").disabled = !undoStack.length;
    $("redoBtn").disabled = !redoStack.length;
    if (sel && !objectOf(sel)) sel = null;
    clearTimeout(checkTimer);
    checkTimer = setTimeout(runCheck, 250);
    renderSide();
    draw();
  }

  function toast(msg, ms = 2600) {
    const t = $("toast");
    t.textContent = msg;
    t.style.display = "block";
    clearTimeout(toast.timer);
    toast.timer = setTimeout(() => (t.style.display = "none"), ms);
  }

  // ------------------------------------------------------------ ids and lookups
  function newId(prefix, list) {
    const used = new Set(list.map((o) => o.id));
    let n = list.length + 1;
    while (used.has(prefix + n)) n++;
    return prefix + n;
  }
  // Id -> index maps. An entry is used only if the list still holds that id
  // at that index; otherwise the map is made again (edits change lists in place).
  function indexer(list) {
    let arr = null, map = null;
    const make = () => { arr = list(); map = new Map(); arr.forEach((o, i) => { if (!map.has(o.id)) map.set(o.id, i); }); };
    return (id) => {
      if (!map || arr !== list()) make();
      let i = map.get(id);
      if (i !== undefined && arr[i] && arr[i].id === id) return i;
      make(); // a miss or a moved entry: the list changed
      i = map.get(id);
      return i === undefined ? -1 : i;
    };
  }
  const nodeIndex = indexer(() => S.nodes);
  const roadIndex = indexer(() => S.roads);
  const nodeById = (id) => S.nodes[nodeIndex(id)];
  const roadById = (id) => S.roads[roadIndex(id)];
  // Selection type -> scenario list.
  const LIST_OF = { node: "nodes", road: "roads", vehicle: "vehicles", flow: "flows", trip: "trips", pedflow: "pedestrian_flows",
    pedtrip: "pedestrian_trips", stop: "stops", line: "lines", rail: "rail_lines" };
  const listOf = (type) => (LIST_OF[type] ? S[LIST_OF[type]] : null);
  function objectOf(s) {
    const list = s && listOf(s.type);
    return list ? list[s.i] : null;
  }
  const refEq = (a, b) => a.road === b.road && (a.dir || "forward") === (b.dir || "forward");
  const dirOf = (ref) => ref.dir || "forward";
  function lanesOf(ref) {
    const r = roadById(ref.road);
    if (!r) return [];
    return dirOf(ref) === "forward" ? r.forward : r.backward || [];
  }
  const laneType = (l) => LANE_TYPES[l.type || "road"] || LANE_TYPES.road;
  const laneWidth = (l) => (l.width != null ? l.width : laneType(l).w);
  const allows = (l, cls) => laneType(l).classes.includes(cls);
  const refAllows = (ref, cls) => lanesOf(ref).some((l) => allows(l, cls));
  function refName(ref) {
    const r = roadById(ref.road);
    if (!r) return ref.road + " (missing)";
    const two = r.backward && r.backward.length;
    return two ? `${ref.road} ${dirOf(ref) === "forward" ? r.from + "→" + r.to : r.to + "→" + r.from}` : ref.road;
  }
  // The node where a road direction starts / ends.
  const refStart = (ref) => { const r = roadById(ref.road); return dirOf(ref) === "forward" ? r.from : r.to; };
  const refEnd = (ref) => { const r = roadById(ref.road); return dirOf(ref) === "forward" ? r.to : r.from; };

  // ------------------------------------------------------------ geometry
  const V = (x, y) => ({ x, y });
  const sub = (a, b) => V(a.x - b.x, a.y - b.y);
  const add = (a, b) => V(a.x + b.x, a.y + b.y);
  const mul = (a, k) => V(a.x * k, a.y * k);
  const len = (a) => Math.hypot(a.x, a.y);
  const norm = (a) => { const l = len(a) || 1; return V(a.x / l, a.y / l); };
  const perpL = (a) => V(-a.y, a.x);
  const dist = (a, b) => len(sub(a, b));
  const P = (arr) => V(arr[0], arr[1]);

  // Road geometry cache. An entry is used again only while the road's end
  // nodes, shape and the edit generation are the same (changed() and drags
  // start a new generation, so lane edits also clear it).
  let geoGen = 0;
  const geoCache = new WeakMap();
  function geo(r) {
    const a = nodeById(r.from), b = nodeById(r.to);
    if (!a || !b) return null;
    const key = `${geoGen}|${r.from}|${r.to}|${a.x},${a.y}|${b.x},${b.y}|${r.shape ? JSON.stringify(r.shape) : ""}`;
    let g = geoCache.get(r);
    if (g && g.key === key) return g;
    const pts = [V(a.x, a.y), ...(r.shape || []).map(P), V(b.x, b.y)];
    const bands = computeBands(r);
    let right = 0, left = 0;
    for (const x of bands) { right = Math.max(right, x.off + x.w / 2); left = Math.max(left, -(x.off - x.w / 2)); }
    const m = Math.max(right, left) + (r.sidewalk || 0);
    const box = { x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity };
    for (const p of pts) { box.x0 = Math.min(box.x0, p.x - m); box.y0 = Math.min(box.y0, p.y - m); box.x1 = Math.max(box.x1, p.x + m); box.y1 = Math.max(box.y1, p.y + m); }
    g = { key, pts, L: polyLen(pts), bands, ext: { right, left }, box, snaps: null, snapStep: 0, lanePts: null, walks: null, mid: null };
    geoCache.set(r, g);
    return g;
  }
  // Distance from p to a box (0 inside).
  const boxDist = (b, p) => Math.hypot(Math.max(b.x0 - p.x, 0, p.x - b.x1), Math.max(b.y0 - p.y, 0, p.y - b.y1));
  const boxesMeet = (a, b) => a.x0 <= b.x1 && b.x0 <= a.x1 && a.y0 <= b.y1 && b.y0 <= a.y1;
  // Callers must not change the returned arrays.
  function roadPts(r) { const g = geo(r); return g ? g.pts : []; }
  // Centre line of each lane band (same order as bands).
  function lanePts(g) { return g.lanePts || (g.lanePts = g.bands.map((b) => offsetPts(g.pts, -b.off))); }
  function polyLen(pts) { let s = 0; for (let i = 1; i < pts.length; i++) s += dist(pts[i - 1], pts[i]); return s; }
  function pointAt(pts, s) {
    for (let i = 1; i < pts.length; i++) {
      const d = dist(pts[i - 1], pts[i]);
      if (s <= d || i === pts.length - 1) {
        const t = d > 0 ? Math.max(0, Math.min(1, s / d)) : 0;
        return { p: add(pts[i - 1], mul(sub(pts[i], pts[i - 1]), t)), dir: norm(sub(pts[i], pts[i - 1])) };
      }
      s -= d;
    }
    return { p: pts[0], dir: V(1, 0) };
  }
  // Closest point: s (arc length), lat (signed, positive left), d (distance).
  function project(pts, p) {
    let best = { s: 0, lat: 0, d: Infinity, seg: 0 };
    let cum = 0;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], ab = sub(pts[i], a);
      const l2 = ab.x * ab.x + ab.y * ab.y;
      const t = l2 > 0 ? Math.max(0, Math.min(1, ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / l2)) : 0;
      const q = add(a, mul(ab, t));
      const d = dist(p, q);
      if (d < best.d) {
        const n = norm(ab);
        best = { s: cum + t * Math.sqrt(l2), lat: n.x * (p.y - a.y) - n.y * (p.x - a.x), d, seg: i - 1 };
      }
      cum += Math.sqrt(l2);
    }
    return best;
  }
  // Offset to the left by d (negative = right), mitred like the core. Repeated
  // points are dropped first, as the core does (a zero-length segment has no
  // normal).
  function offsetPts(pts, d) {
    if (!d) return pts.slice();
    pts = pts.filter((p, i) => i === 0 || dist(p, pts[i - 1]) > 1e-6);
    if (pts.length < 2) return pts.slice();
    const n = pts.length, out = [];
    const sn = (i) => perpL(norm(sub(pts[i + 1], pts[i])));
    for (let i = 0; i < n; i++) {
      if (i === 0) out.push(add(pts[0], mul(sn(0), d)));
      else if (i === n - 1) out.push(add(pts[n - 1], mul(sn(n - 2), d)));
      else {
        const n0 = sn(i - 1), n1 = sn(i), m = norm(add(n0, n1));
        const c = Math.max(0.25, m.x * n1.x + m.y * n1.y);
        out.push(add(pts[i], mul(m, d / c)));
      }
    }
    return out;
  }
  // Lane bands of a road, as offsets to the RIGHT of the from -> to line.
  function laneBands(r) { const g = geo(r); return g ? g.bands : computeBands(r); }
  function computeBands(r) {
    const out = [];
    const two = r.backward && r.backward.length > 0;
    const band = (lanes, sign, dir, shift) => {
      lanes.forEach((l, k) => {
        let inner = 0;
        for (let j = k + 1; j < lanes.length; j++) inner += laneWidth(lanes[j]);
        const w = laneWidth(l);
        out.push({ dir, k, lane: l, w, off: sign * (inner + w / 2) + shift });
      });
    };
    if (two) { band(r.forward, 1, "forward", 0); band(r.backward, -1, "backward", 0); }
    else { const tot = r.forward.reduce((a, l) => a + laneWidth(l), 0); band(r.forward, 1, "forward", -tot / 2); }
    return out;
  }
  function roadExtent(r) { const g = geo(r); return g ? g.ext : { right: 0, left: 0 }; }
  // Point and heading for a fraction `pos` of a road direction (in travel direction) on lane k.
  function refPose(ref, k, pos) {
    const r = roadById(ref.road);
    if (!r) return null;
    const g = geo(r);
    if (!g) return null;
    const pts = g.pts, L = g.L;
    const fwd = dirOf(ref) === "forward";
    const s = (fwd ? pos : 1 - pos) * L;
    const { p, dir } = pointAt(pts, s);
    const band = laneBands(r).find((b) => b.dir === dirOf(ref) && b.k === k) || { off: 0 };
    const right = V(dir.y, -dir.x);
    const heading = fwd ? dir : mul(dir, -1);
    return { p: add(p, mul(right, band.off)), dir: heading };
  }

  // ------------------------------------------------------------ camera
  function toScreen(p) { return V((p.x - cam.x) * cam.scale + canvas.clientWidth / 2, canvas.clientHeight / 2 - (p.y - cam.y) * cam.scale); }
  function toWorld(px, py) { return V((px - canvas.clientWidth / 2) / cam.scale + cam.x, (canvas.clientHeight / 2 - py) / cam.scale + cam.y); }
  function snapPt(p) {
    if (opt.drawMode === "free") return p;
    return V(Math.round(p.x / CELL) * CELL, Math.round(p.y / CELL) * CELL);
  }
  // Minimum distance from a snap point or a new junction to a road end (m):
  // junction areas need room.
  const END_CLEAR = 12;
  // Snap points along a road: every `snapCells` grid cells from its start.
  function roadSnapPoints(r) {
    const g = geo(r);
    if (!g) return [];
    const step = Math.max(1, opt.snapCells) * CELL;
    if (g.snaps && g.snapStep === step) return g.snaps;
    const out = [];
    for (let s = step; s <= g.L - END_CLEAR + 1e-6; s += step) if (s >= END_CLEAR - 1e-6) out.push(pointAt(g.pts, s).p);
    g.snaps = out; g.snapStep = step;
    return out;
  }
  // Nearest road snap point within tolPx: { i, p }.
  function nearestRoadSnap(w, tolPx = 12, only = -1) {
    let best = null, bd = PX(tolPx);
    S.roads.forEach((r, i) => {
      if (only >= 0 && i !== only) return;
      const g = geo(r);
      if (!g || boxDist(g.box, w) > bd) return;
      for (const p of roadSnapPoints(r)) { const d = dist(w, p); if (d < bd) { bd = d; best = { i, p }; } }
    });
    return best;
  }
  // What a road click at w joins, without changing anything:
  // { node } | { split: i, p } | { point }.
  function roadTarget(w) {
    const n = hitNode(w);
    if (n) return { node: n, p: V(n.x, n.y) };
    if (opt.drawMode === "grid") {
      const rs = nearestRoadSnap(w);
      if (rs) return { split: rs.i, p: rs.p };
    }
    const h = hitSide(w, 2);
    if (h) {
      if (opt.drawMode === "grid") {
        const rs = nearestRoadSnap(w, 1e6, h.i);
        if (rs) return { split: h.i, road: S.roads[h.i].id, p: rs.p };
      }
      return { split: h.i, road: h.road.id, p: w };
    }
    return { point: snapPt(w), p: snapPt(w) };
  }
  // Apply a road target: returns the node (existing, made by a split, or new).
  // A split target names its road by id too, so it still works after another
  // split moved the road in the list.
  function targetNode(t) {
    if (t.node) return t.node;
    if (t.split != null) {
      const i = t.road && (!S.roads[t.split] || S.roads[t.split].id !== t.road) ? roadIndex(t.road) : t.split;
      const n = i >= 0 ? splitRoad(i, t.p) : null;
      if (n) return n;
    }
    return addNode(t.p);
  }
  function fit() {
    const xs = [], ys = [];
    for (const n of S.nodes) { xs.push(n.x); ys.push(n.y); }
    for (const r of S.rail_lines) for (const p of r.points) { xs.push(p[0]); ys.push(p[1]); }
    for (const r of S.roads) for (const p of r.shape || []) { xs.push(p[0]); ys.push(p[1]); }
    if (!xs.length) { cam.x = 0; cam.y = 0; cam.scale = 2; draw(); return; }
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    cam.x = (x0 + x1) / 2; cam.y = (y0 + y1) / 2;
    cam.scale = Math.max(0.05, Math.min(30, Math.min(canvas.clientWidth / (x1 - x0 + 80), canvas.clientHeight / (y1 - y0 + 80))));
    draw();
  }
  function resize() {
    dpr = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, canvas.clientWidth * dpr);
    canvas.height = Math.max(1, canvas.clientHeight * dpr);
    draw();
  }

  // ------------------------------------------------------------ hit tests
  const PX = (px) => px / cam.scale; // pixels to metres
  function hitNode(p, tolPx = 10) {
    let best = null, bd = PX(tolPx);
    for (const n of S.nodes) { const d = dist(p, V(n.x, n.y)); if (d < bd) { bd = d; best = n; } }
    return best;
  }
  // The road side (direction and lane) under a point.
  function hitSide(p, tolPx = 6) {
    let best = null;
    const tol = PX(tolPx);
    S.roads.forEach((r, i) => {
      const g = geo(r);
      if (!g || boxDist(g.box, p) > tol) return;
      const pts = g.pts, ext = g.ext;
      const pr = project(pts, p);
      const right = -pr.lat;
      const out = Math.max(0, right - ext.right, -right - ext.left);
      if (out > tol) return;
      const score = out * 1000 + pr.d;
      if (best && best.score <= score) return;
      let band = null, bd = Infinity;
      for (const b of g.bands) {
        const d = Math.abs(right - b.off) - b.w / 2;
        if (d < bd) { bd = d; band = b; }
      }
      if (!band) return; // no lanes (the check reports it)
      const L = g.L;
      const f = L > 0 ? pr.s / L : 0;
      best = { score, i, road: r, ref: { road: r.id, dir: band.dir }, lane: band.k, pos: band.dir === "forward" ? f : 1 - f, s: pr.s, L };
    });
    return best;
  }
  function hitShapePoint(p) {
    if (!sel || sel.type !== "road") return null;
    const r = S.roads[sel.i];
    for (let k = 0; k < (r.shape || []).length; k++) if (dist(p, P(r.shape[k])) < PX(9)) return k;
    return null;
  }
  // The vehicle whose body is nearest to p (within 6 px). The body counts, not
  // a circle around it: a tram is 30 m long, and a car can stand beside it.
  function hitVehicle(p) {
    let best = -1, bd = Infinity;
    S.vehicles.forEach((v, i) => {
      const pose = refPose(v.at, v.lane || 0, v.pos);
      if (!pose) return;
      const [l, w] = sizeOf(v.class);
      const q = sub(p, sub(pose.p, mul(pose.dir, l / 2)));
      const along = Math.abs(q.x * pose.dir.x + q.y * pose.dir.y), across = Math.abs(q.x * pose.dir.y - q.y * pose.dir.x);
      const out = Math.hypot(Math.max(0, along - l / 2), Math.max(0, across - w / 2));
      const score = out * 1000 + len(q);
      if (out < PX(6) && score <= bd) { bd = score; best = i; }
    });
    return best;
  }
  function hitStop(p) {
    for (let i = 0; i < S.stops.length; i++) {
      const st = S.stops[i];
      const pose = refPose(st.at, st.lane || 0, st.pos);
      if (pose && dist(p, stopMarker(pose)) < PX(10)) return i;
    }
    return -1;
  }
  function stopMarker(pose) { return add(pose.p, mul(V(pose.dir.y, -pose.dir.x), 4)); }
  function hitPedEnd(p) {
    for (const [type, list] of [["pedflow", S.pedestrian_flows], ["pedtrip", S.pedestrian_trips]])
      for (let i = 0; i < list.length; i++)
        for (const end of ["from", "to"]) if (dist(p, P(list[i][end])) < PX(9)) return { type, i, end };
    return null;
  }
  function hitPedLine(p) {
    for (const [type, list] of [["pedflow", S.pedestrian_flows], ["pedtrip", S.pedestrian_trips]])
      for (let i = 0; i < list.length; i++) if (project([P(list[i].from), P(list[i].to)], p).d < PX(5)) return { type, i };
    return null;
  }
  function hitRail(p) {
    for (let i = 0; i < S.rail_lines.length; i++) {
      const pts = S.rail_lines[i].points.map(P);
      if (pts.length >= 2 && project(pts, p).d < Math.max(4, PX(7))) return i;
    }
    return -1;
  }
  function flowCurve(f) {
    const a = refPose(f.from, 0, 0.15), b = refPose(f.to, 0, 0.85);
    if (!a || !b) return null;
    const m = mul(add(a.p, b.p), 0.5);
    const d = sub(b.p, a.p);
    const c = add(m, mul(perpL(norm(d)), Math.min(60, len(d) * 0.25)));
    return { a: a.p, b: b.p, c };
  }
  function hitFlow(p) {
    for (const [type, list] of [["flow", S.flows], ["trip", S.trips]])
      for (let i = 0; i < list.length; i++) {
        const q = flowCurve(list[i]);
        if (!q) continue;
        const pts = [];
        for (let t = 0; t <= 1.0001; t += 0.1) pts.push(bez(q, t));
        if (project(pts, p).d < PX(5)) return { type, i };
      }
    return null;
  }
  function bez(q, t) { const u = 1 - t; return V(u * u * q.a.x + 2 * u * t * q.c.x + t * t * q.b.x, u * u * q.a.y + 2 * u * t * q.c.y + t * t * q.b.y); }

  // ------------------------------------------------------------ edits
  function addNode(p) {
    const n = { id: newId("n", S.nodes), x: round(p.x), y: round(p.y), control: "priority", crossings: "none" };
    S.nodes.push(n);
    return n;
  }
  const round = (v) => Math.round(v * 100) / 100;
  function templateLanes(t) {
    const T = TEMPLATES[t];
    const v = parseFloat(opt.speedOverride);
    const lanes = (ls) => ls.map((l) => { const c = { ...l }; if (v > 0) c.speed_kmh = v; return c; });
    const fwd = lanes(T.forward);
    return { forward: fwd, backward: T.backward === "same" ? lanes(T.forward) : lanes(T.backward), sidewalk: T.sidewalk, priority: T.priority || 0 };
  }
  function addRoad(a, b, curved = false) {
    if (a.id === b.id) return null;
    if (!curved && S.roads.some((r) => !(r.shape && r.shape.length) && ((r.from === a.id && r.to === b.id) || (r.from === b.id && r.to === a.id)))) {
      toast("These two nodes already have a road.");
      return null;
    }
    const t = templateLanes(opt.template);
    const r = { id: newId("r", S.roads), from: a.id, to: b.id, forward: t.forward, backward: t.backward, priority: t.priority, sidewalk: t.sidewalk };
    S.roads.push(r);
    return r;
  }
  // Split road i at point p with a new node (or with `node`, which is near p).
  // Fixes every reference, and the selection. A point within SPLIT_CLEAR of a
  // road end gives that end node (no split): a split there would make a road
  // too short for its junctions.
  const SPLIT_CLEAR = 6;
  function splitRoad(i, p, node = null) {
    const r = S.roads[i];
    const pts = roadPts(r);
    const pr = project(pts, p);
    const L = polyLen(pts);
    const t = pr.s / L;
    if (pr.s < SPLIT_CLEAR) return nodeById(r.from) || null;
    if (L - pr.s < SPLIT_CLEAR) return nodeById(r.to) || null;
    const at = pointAt(pts, pr.s).p;
    const h = heightAt(r, pr.s);
    const n = node || addNode(at);
    if (!node && h) n.z = round(h);
    // A bend point at the split becomes the node itself.
    const bends = (list) => list.filter((q) => dist(P(q), at) > 0.05);
    const shape = r.shape || [];
    const before = bends(shape.slice(0, pr.seg)), after = bends(shape.slice(pr.seg));
    const b = JSON.parse(JSON.stringify(r));
    b.id = newId("r", S.roads);
    for (const t of S.turn_bans) if (t.node === r.to) for (const k of ["from", "to"]) if (t[k] === r.id) t[k] = b.id;
    b.from = n.id; b.shape = after;
    r.to = n.id; r.shape = before;
    // The signs stay at the old ends: the new junction gets none of them.
    delete r.sign_forward;
    delete b.sign_backward;
    if (!r.shape.length) delete r.shape;
    if (!b.shape.length) delete b.shape;
    S.roads.splice(i + 1, 0, b);
    if (sel && sel.type === "road" && sel.i > i) sel = { type: "road", i: sel.i + 1 };
    const A = r.id, B = b.id;
    const startRef = (ref) => { if (ref.road !== A) return ref; return dirOf(ref) === "forward" ? { road: A, dir: "forward" } : { road: B, dir: "backward" }; };
    const endRef = (ref) => { if (ref.road !== A) return ref; return dirOf(ref) === "forward" ? { road: B, dir: "forward" } : { road: A, dir: "backward" }; };
    const posRef = (o) => {
      if (o.at.road !== A) return;
      if (dirOf(o.at) === "forward") {
        if (o.pos < t) { o.at = { road: A, dir: "forward" }; o.pos = round4(o.pos / t); }
        else { o.at = { road: B, dir: "forward" }; o.pos = round4((o.pos - t) / (1 - t)); }
      } else if (o.pos < 1 - t) { o.at = { road: B, dir: "backward" }; o.pos = round4(o.pos / (1 - t)); }
      else { o.at = { road: A, dir: "backward" }; o.pos = round4((o.pos - (1 - t)) / t); }
    };
    for (const f of [...S.flows, ...S.trips]) { f.from = startRef(f.from); f.to = endRef(f.to); }
    for (const v of S.vehicles) {
      // No destination means "the end of its own road": keep that end.
      if (v.to) v.to = endRef(v.to);
      else if (v.at.road === A) v.to = endRef(v.at);
      posRef(v);
      if (v.to && refEq(v.to, v.at)) delete v.to;
    }
    for (const st of S.stops) posRef(st);
    for (const l of S.lines) {
      const out = [];
      for (const ref of l.route) {
        if (ref.road !== A) out.push(ref);
        else if (dirOf(ref) === "forward") out.push({ road: A, dir: "forward" }, { road: B, dir: "forward" });
        else out.push({ road: B, dir: "backward" }, { road: A, dir: "backward" });
      }
      l.route = out;
    }
    return n;
  }
  const round4 = (v) => Math.round(v * 10000) / 10000;
  // Height of a road at distance s from its start (m): one grade from node to node.
  function heightAt(r, s) {
    const a = nodeById(r.from).z || 0, b = nodeById(r.to).z || 0;
    return a === b ? a : a + (b - a) * (s / geo(r).L);
  }
  // Room (m of height) that a road needs over the road below it (crossings.rs).
  const CLEARANCE = 4.5;
  // The point where segments a0-a1 and b0-b1 cross, or null.
  function segCross(a0, a1, b0, b1) {
    const r = sub(a1, a0), q = sub(b1, b0), w = sub(b0, a0);
    const den = r.x * q.y - r.y * q.x;
    if (Math.abs(den) < 1e-12) return null;
    const t = (w.x * q.y - w.y * q.x) / den, u = (w.x * r.y - w.y * r.x) / den;
    return t >= 0 && t <= 1 && u >= 0 && u <= 1 ? add(a0, mul(r, t)) : null;
  }
  // The first place along road r where it crosses another road on the same
  // level and there is room for a junction: { s, p, id, dz } or null. Without
  // room (an end of one of the roads is near) the roads stay as they are, and
  // the check reports it. `dz`: the difference in height there, less than
  // CLEARANCE; at more than that, one road is a bridge over the other.
  function firstCrossing(r) {
    const g = geo(r), a = g.pts;
    let best = null;
    for (const o of S.roads) {
      const h = o !== r && geo(o);
      if (!h || !boxesMeet(g.box, h.box)) continue;
      for (let i = 1; i < a.length; i++) for (let j = 1; j < h.pts.length; j++) {
        const p = segCross(a[i - 1], a[i], h.pts[j - 1], h.pts[j]);
        if (!p) continue;
        const s = polyLen(a.slice(0, i)) + dist(a[i - 1], p), so = polyLen(h.pts.slice(0, j)) + dist(h.pts[j - 1], p);
        if (s < END_CLEAR || g.L - s < END_CLEAR || (best && best.s <= s)) continue;
        const dz = Math.abs(heightAt(r, s) - heightAt(o, so));
        if (dz >= CLEARANCE) continue;
        // splitRoad uses the end node of the other road when it is this near.
        const end = so < SPLIT_CLEAR ? o.from : h.L - so < SPLIT_CLEAR ? o.to : null;
        if (end ? end === r.from || end === r.to : so < END_CLEAR || h.L - so < END_CLEAR) continue;
        best = { s, p, id: o.id, dz };
      }
    }
    return best;
  }
  // A new road that goes across other roads on its level gets a junction at
  // each of them: without a node the traffic of the two roads would drive
  // through each other. Returns the number of junctions, or the crossing where
  // the road is too low for a bridge and too high for a junction.
  function joinCrossings(r) {
    let made = 0;
    for (let x; (x = firstCrossing(r)); made++) {
      if (x.dz > 1) return x;
      const n = splitRoad(roadIndex(x.id), x.p);
      const i = S.roads.indexOf(r);
      splitRoad(i, x.p, n);
      r = S.roads[i + 1]; // the part after the junction
    }
    return made;
  }
  // ------------------------------------------------------------ roundabouts
  // The same shape as `scenarios::add_roundabout` in the core: a ring of
  // one-way roads with one lane and a higher priority. Each street (a leg)
  // ends LEG_REACH outside the ring, at a node where it divides into a
  // one-way entry and a one-way exit that meet the ring at LEG_ANGLE.
  const LEG_REACH = 30;
  const LEG_ANGLE = Math.PI / 4;
  const RING_WIDTH = 3.25;
  const MIN_RING = 20, MAX_RING = 80;
  // A vehicle goes to the next part of the ring only when that part has room
  // for it. So each part must have room for the longest vehicle, or for two
  // cars; if not, a truck waits there for good. These are the lengths of the
  // part from an exit to the entry of the same leg, and of the part from an
  // entry to the next exit (junction areas: network::acute_end_setback).
  const RING_NODE = RING_WIDTH / 2 + 1.5;
  const RING_END = Math.max((RING_WIDTH / 2) * (1 + Math.cos(LEG_ANGLE)) / Math.sin(LEG_ANGLE) + 0.5, RING_NODE);
  const ringLeg = () => 2 * RING_END + (opt.ringTrucks ? 22 : 14);
  const ringBetween = () => 2 * RING_NODE + (opt.ringTrucks ? 22 : 14);
  const unit = (a) => V(Math.cos(a), Math.sin(a));
  const turn = (a) => ((a % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
  // Angles (sorted) of the legs and the gap after each of them.
  const gapsOf = (angles) => {
    const s = [...angles].sort((a, b) => a - b);
    return s.map((a, i) => ({ a, gap: i + 1 < s.length ? s[i + 1] - a : s[0] + 2 * Math.PI - a }));
  };
  // Where a roundabout with centre `c` goes, without a change of the scenario:
  // { radius, legs } or { error }. `node` is the junction that it replaces (or
  // null), and `cut` a road that it cuts at `c` (or null). A leg without a
  // road is a free end for a later street.
  function planRoundabout(c, node, cut, radius, count) {
    const streets = [];
    for (const r of cut ? [cut] : S.roads.filter((q) => node && (q.from === node.id || q.to === node.id))) {
      if ([...r.forward, ...(r.backward || [])].some((l) => ["tram", "road_tram"].includes(l.type))) return { error: `Road ${r.id} has a tram track. Trams cannot use a roundabout.` };
      const pts = roadPts(r);
      // The ring has one lane, and it goes on in the kerb lane of the street.
      if ((cut ? [r.forward, r.backward || []] : [r.from === node.id ? r.forward : r.backward || []]).some((ls) => {
        const motor = ls.filter((l) => laneType(l).classes.includes("bus"));
        return motor.length > 1 && motor[0].type === "bus";
      })) return { error: `Road ${r.id} has a bus lane at the kerb: cars could not leave the roundabout. Change that lane first.` };
      if (cut) {
        const s = project(pts, c).s;
        streets.push({ road: r, pts: [c, ...along(pts, s, true)], out: true }, { road: r, pts: [c, ...along(pts, s, false)], out: false });
      } else {
        if (r.from === r.to) return { error: `Road ${r.id} starts and ends at this junction.` };
        streets.push(r.from === node.id ? { road: r, pts, out: true } : { road: r, pts: [...pts].reverse(), out: false });
      }
    }
    let R = Math.max(MIN_RING, radius), legs = null;
    for (let k = 0; ; k++) {
      if (k > 20 || R > MAX_RING) return { error: "The streets are too close together for a roundabout here." };
      legs = [];
      for (const s of streets) {
        const at = leaves(s.pts, c, R + LEG_REACH);
        if (!at || polyLen(s.pts) - at.s < END_CLEAR) return { error: `Road ${s.road.id} is too short: a roundabout of radius ${Math.round(R)} m needs streets of ${Math.ceil(R + LEG_REACH + END_CLEAR)} m.` };
        legs.push({ ...s, p: at.p, dir: at.dir, a: turn(Math.atan2(at.p.y - c.y, at.p.x - c.x)) });
      }
      // Free legs go in the middle of the largest gaps.
      while (legs.length < count) {
        const g = gapsOf(legs.map((l) => l.a)).reduce((m, x) => (x.gap > m.gap + 1e-6 ? x : m), { a: 0, gap: 0 });
        const a = turn(g.a + g.gap / 2);
        legs.push({ road: null, a, p: add(c, mul(unit(a), R + LEG_REACH)), dir: unit(a) });
      }
      const need = (ringBetween() + ringLeg()) / Math.min(...gapsOf(legs.map((l) => l.a)).map((g) => g.gap));
      if (need <= R + 1e-6) break;
      R = Math.ceil(need);
    }
    const mine = new Set(streets.map((s) => s.road.id));
    const z = cut ? heightAt(cut, project(roadPts(cut), c).s) : (node && node.z) || 0;
    for (const r of S.roads) {
      const pts = roadPts(r);
      if (mine.has(r.id) || pts.length < 2) continue;
      const q = project(pts, c);
      if (q.d < R + LEG_REACH && Math.abs(heightAt(r, q.s) - z) < CLEARANCE) return { error: `Road ${r.id} is too near: a roundabout of radius ${Math.round(R)} m needs ${Math.round(R + LEG_REACH)} m of free ground around it.` };
    }
    return { radius: R, legs };
  }
  // The points of a line after (or, in the other direction, before) distance s.
  function along(pts, s, after) {
    let d = 0;
    const out = [], back = [];
    pts.forEach((p, i) => {
      if (i) d += dist(pts[i - 1], p);
      if (d > s + 0.05) out.push(p); else if (d < s - 0.05) back.unshift(p);
    });
    return after ? out : back;
  }
  // Where a line that starts near `c` is first at distance `d` from it: { p, dir, s }.
  function leaves(pts, c, d) {
    let s = 0;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i], len = dist(a, b);
      if (len > 0 && dist(b, c) >= d) {
        let lo = 0, hi = 1;
        for (let k = 0; k < 40; k++) { const m = (lo + hi) / 2; if (dist(add(a, mul(sub(b, a), m)), c) < d) lo = m; else hi = m; }
        return { p: add(a, mul(sub(b, a), hi)), dir: mul(sub(b, a), 1 / len), s: s + len * hi };
      }
      s += len;
    }
    return null;
  }
  // The one lane of an entry or an exit for these lanes of a street.
  function legLane(lanes) {
    const motor = lanes.filter((l) => laneType(l).classes.includes("bus") && l.type !== "bus");
    const all = motor.length ? motor : lanes;
    const speed = Math.min(...all.map((l) => l.speed_kmh || laneType(l).v));
    return { type: motor.length ? "road" : lanes[0].type, speed_kmh: speed };
  }
  // Build a planned roundabout. Flows, stops and lines of the streets stay;
  // vehicles that stand where the ring goes are removed.
  function makeRoundabout(c, node, plan) {
    const R = plan.radius;
    const pt = (q) => [round(q.x), round(q.y)];
    const at = (a) => add(c, mul(unit(a), R));
    const tan = (a) => V(-Math.sin(a), Math.cos(a)); // the driving direction on the ring
    const newRoad = (from, to, lane, priority, sidewalk, shape) => {
      const r = { id: newId("r", S.roads), from: from.id, to: to.id, forward: [lane], backward: [], priority, sidewalk, shape: shape.map(pt) };
      S.roads.push(r);
      return r;
    };
    const half = ringLeg() / 2 / R;
    const ring = [];
    const inner = new Map(); // id of a road part inside -> its leg
    const z = (node && node.z) || 0; // the ring is level
    // People walk around the ring, and cross each street where it divides.
    const walk = plan.legs.some((l) => !l.road || l.road.sidewalk > 0) ? 2 : 0;
    const crossings = node && (node.crossings || "none") !== "none" ? "zebra" : "none";
    let removed = 0;
    for (const leg of plan.legs) {
      leg.split = addNode(leg.p);
      if (z) leg.split.z = z;
      leg.split.crossings = crossings;
      if (leg.road) {
        // Cut the street. A split keeps the id at the start of the road.
        const id = leg.out ? leg.near || leg.road.id : leg.road.id;
        const k = S.roads.length;
        const i = roadIndex(id);
        splitRoad(i, leg.p, leg.split);
        if (S.roads.length === k) throw new Error("no split of road " + id);
        const [first, second] = [S.roads[i], S.roads[i + 1]];
        [leg.inside, leg.outside] = leg.out ? [first, second] : [second, first];
        inner.set(leg.inside.id, leg);
      }
      const o = leg.outside;
      // Lanes towards the ring and away from it.
      leg.inLanes = !o ? [{ type: "road", speed_kmh: 40 }] : leg.out ? o.backward || [] : o.forward;
      leg.outLanes = !o ? leg.inLanes : leg.out ? o.forward : o.backward || [];
      if (leg.outLanes.length) ring.push({ a: turn(leg.a - half), leg, entry: false });
      if (leg.inLanes.length) ring.push({ a: turn(leg.a + half), leg, entry: true });
    }
    ring.sort((x, y) => x.a - y.a);
    for (const q of ring) { q.node = addNode(at(q.a)); q.node.control = "roundabout"; if (z) q.node.z = z; }
    const speed = Math.floor(Math.sqrt(2.0 * R) * 36) / 10; // 2 m/s² to the side (params.junction.turn_lateral_accel)
    ring.forEach((q, i) => {
      const next = ring[(i + 1) % ring.length];
      const d = turn(next.a - q.a) || 2 * Math.PI, steps = Math.max(2, Math.ceil((d * R) / 3));
      newRoad(q.node, next.node, { type: "road", speed_kmh: Math.min(50, speed) }, 1, walk,
        Array.from({ length: steps - 1 }, (_, k) => at(q.a + (d * (k + 1)) / steps)));
    });
    for (const { a, leg, entry, node: on } of ring) {
      const lane = legLane(entry ? leg.inLanes : leg.outLanes);
      const w = LANE_TYPES[lane.type].w;
      const both = leg.inLanes.length && leg.outLanes.length ? 1 : 0;
      // The entry is on the side of the ring's driving direction, the exit on
      // the other side. At the street they are side by side, like its lanes.
      const side = entry ? both : -both;
      const near = add(sub(leg.p, mul(leg.dir, 0.5)), mul(V(-leg.dir.y, leg.dir.x), (side * w) / 2));
      const mid = add(add(c, mul(unit(leg.a), R + 16)), mul(tan(leg.a), side * (w / 2 + 1)));
      const slope = add(mul(tan(a), Math.cos(LEG_ANGLE)), mul(unit(a), (entry ? -1 : 1) * Math.sin(LEG_ANGLE)));
      const meet = add(at(a), mul(slope, entry ? -7 : 7));
      const shape = entry ? [near, mid, meet] : [meet, mid, near];
      leg[entry ? "entry" : "exit"] = entry ? newRoad(leg.split, on, lane, 0, walk, shape) : newRoad(on, leg.split, lane, 0, walk, shape);
    }
    // References to the parts inside go to the street outside or to the ring.
    const towards = (ref) => dirOf(ref) === (inner.get(ref.road).out ? "backward" : "forward");
    const outside = (ref) => (ref && inner.has(ref.road) ? { road: inner.get(ref.road).outside.id, dir: dirOf(ref) } : ref);
    for (const f of [...S.flows, ...S.trips]) { f.from = outside(f.from); f.to = outside(f.to); }
    S.vehicles = S.vehicles.filter((v) => {
      if (v.to) v.to = outside(v.to);
      if (inner.has(v.at.road)) { removed++; return false; }
      if (v.to && refEq(v.to, v.at)) delete v.to;
      return true;
    });
    for (const st of S.stops) {
      if (!inner.has(st.at.road)) continue;
      const L = polyLen(roadPts(inner.get(st.at.road).outside));
      st.pos = round4(towards(st.at) ? 1 - Math.min(15, L / 2) / L : Math.min(25, L / 2) / L);
      st.at = outside(st.at);
    }
    for (const id of inner.keys()) S.roads.splice(roadIndex(id), 1);
    if (node) S.nodes.splice(S.nodes.indexOf(node), 1);
    for (const l of S.lines) {
      if (!l.route.some((ref) => inner.has(ref.road))) continue;
      const out = [];
      for (const ref of l.route) {
        const leg = inner.get(ref.road);
        if (!leg) { out.push(ref); continue; }
        const part = { road: (towards(ref) ? leg.entry : leg.exit).id, dir: "forward" };
        const last = out[out.length - 1];
        const way = !towards(ref) && last && routeBetween(last, part, l.class || "bus");
        out.push(...(way ? way.slice(1) : [part]));
      }
      l.route = out;
    }
    return removed;
  }
  let madeAt = null; // the last click that made a roundabout
  function clickRoundabout(w) {
    const { c, node, cut, plan } = roundaboutAt(w);
    if (plan.error) return toast(plan.error);
    const before = snapshot();
    let n = node;
    if (cut) {
      n = splitRoad(S.roads.indexOf(cut), c);
      // The second part of the road starts at the new node.
      for (const leg of plan.legs) if (leg.out) leg.near = S.roads.find((r) => r.from === n.id).id;
    }
    const removed = makeRoundabout(c, n, plan);
    madeAt = w;
    sel = null;
    commit(before);
    renderSide();
    const more = plan.radius > opt.ringRadius ? ` The streets need a radius of ${plan.radius} m.` : "";
    toast("Made a roundabout." + more + (removed ? ` Removed ${removed} vehicle${removed > 1 ? "s" : ""} from its area.` : ""));
  }
  // The roundabout that a click at w makes: on a junction, on a road or on empty ground.
  function roundaboutAt(w) {
    const t = roadTarget(w);
    const node = t.node || null;
    let c = t.p, cut = null, plan = null;
    if (t.split != null) { cut = S.roads[t.split]; c = pointAt(roadPts(cut), project(roadPts(cut), c).s).p; }
    if (node && node.control === "roundabout") plan = { error: "This node is part of a roundabout." };
    else plan = planRoundabout(c, node, cut, opt.ringRadius, opt.ringLegs);
    return { c, node, cut, plan };
  }
  function drawRoundaboutPlan() {
    if (madeAt && dist(hover, madeAt) < PX(20)) return null; // the one that was just made is here
    madeAt = null;
    const { c, plan } = roundaboutAt(hover);
    const s = toScreen(c), R = plan.radius || opt.ringRadius;
    ctx.strokeStyle = plan.error ? "#ff6b6b" : "#5aa9ff"; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
    ctx.beginPath(); ctx.arc(s.x, s.y, R * cam.scale, 0, Math.PI * 2); ctx.stroke();
    for (const leg of plan.legs || []) { path([add(c, mul(unit(leg.a), R)), leg.p]); ctx.stroke(); }
    ctx.setLineDash([]);
    return plan;
  }

  // ------------------------------------------------------------ insert many roads
  // Put nodes and roads into the scenario (a street grid, a copy). A new node
  // on an old node or on an old road of the same height joins it, and new
  // roads get junctions where they cross old ones. `nodes` are node objects
  // with the ids that `roads` use. Returns maps from these ids to the new ids
  // (null for a road: that street was there before) and the new roads.
  const JOIN_NEAR = 2; // m
  function insertRoads(nodes, roads) {
    const nodeOf = new Map(), roadOf = new Map();
    let joined = 0;
    const old = S.nodes.length;
    for (const q of nodes) {
      const p = V(q.x, q.y), near = (z) => Math.abs(z - (q.z || 0)) < 1;
      let n = S.nodes.find((o, i) => i < old && near(o.z || 0) && dist(p, V(o.x, o.y)) < JOIN_NEAR);
      if (!n) {
        const i = S.roads.findIndex((r) => {
          const g = geo(r);
          if (!g || boxDist(g.box, p) > JOIN_NEAR) return false;
          const at = project(g.pts, p);
          return at.d < JOIN_NEAR && near(heightAt(r, at.s));
        });
        if (i >= 0) n = splitRoad(i, p);
      }
      if (n) joined++;
      else {
        const { id, ...rest } = q;
        n = addNode(p);
        Object.assign(n, rest, { x: n.x, y: n.y });
      }
      nodeOf.set(q.id, n.id);
    }
    const straight = (r) => !(r.shape && r.shape.length);
    const pair = (a, b) => (a < b ? a + "|" + b : b + "|" + a);
    const pairs = new Set(S.roads.filter(straight).map((r) => pair(r.from, r.to)));
    const added = [];
    for (const q of roads) {
      const from = nodeOf.get(q.from), to = nodeOf.get(q.to);
      if (from === to || (straight(q) && pairs.has(pair(from, to)))) { roadOf.set(q.id, null); continue; }
      const r = { ...JSON.parse(JSON.stringify(q)), id: newId("r", S.roads), from, to };
      S.roads.push(r);
      added.push(r);
      roadOf.set(q.id, r.id);
    }
    return { nodeOf, roadOf, added, joined };
  }
  // Junctions where these new roads cross others (after everything that uses their ids is in).
  function joinAll(added) {
    let made = 0;
    for (const r of added) { const k = joinCrossings(r); if (typeof k === "number") made += k; }
    return made;
  }

  // ------------------------------------------------------------ street grid
  function gridAt(c) {
    const nx = opt.gridX, ny = opt.gridY, w = opt.gridW, d = opt.gridD, a = (opt.gridAngle * Math.PI) / 180;
    const ux = unit(a), uy = V(-ux.y, ux.x);
    const at = (x, y) => add(c, add(mul(ux, x - (nx * w) / 2), mul(uy, y - (ny * d) / 2)));
    const main = (k) => opt.gridMain > 0 && k % opt.gridMain === 0;
    const nodes = [], roads = [];
    const put = (id, p, control, crossings) => nodes.push({ id, x: p.x, y: p.y, control, crossings });
    const street = (from, to, big) => {
      const { forward, backward, sidewalk, priority } = templateLanes(big ? "avenue" : opt.template);
      roads.push({ id: "g" + roads.length, from, to, forward, backward, priority, sidewalk });
    };
    const walks = TEMPLATES[opt.template].sidewalk > 0;
    for (let i = 0; i <= nx; i++) for (let j = 0; j <= ny; j++) {
      const control = opt.gridControl !== "auto" ? opt.gridControl : main(i) || main(j) ? "signal" : "all_way_stop";
      put(`${i},${j}`, at(i * w, j * d), control, !walks ? "none" : control === "signal" ? "signal" : "zebra");
      if (i) street(`${i - 1},${j}`, `${i},${j}`, main(j));
      if (j) street(`${i},${j - 1}`, `${i},${j}`, main(i));
    }
    if (opt.gridStub > 0) {
      const e = opt.gridStub;
      const stub = (id, on, x, y, big) => { put(id, at(x, y), "priority", "none"); street(id, on, big); };
      for (let j = 0; j <= ny; j++) { stub("w" + j, `0,${j}`, -e, j * d, main(j)); stub("e" + j, `${nx},${j}`, nx * w + e, j * d, main(j)); }
      for (let i = 0; i <= nx; i++) { stub("s" + i, `${i},0`, i * w, -e, main(i)); stub("n" + i, `${i},${ny}`, i * w, ny * d + e, main(i)); }
    }
    return { nodes, roads };
  }
  function clickGrid(w) {
    const { nodes, roads } = gridAt(snapPt(w));
    edit(() => {
      const { added, joined } = insertRoads(nodes, roads);
      const made = joinAll(added);
      sel = null;
      toast(`Made ${added.length} streets.` + (joined + made ? ` ${joined + made} junction${joined + made > 1 ? "s" : ""} with the streets that were there.` : ""));
    });
  }

  // ------------------------------------------------------------ area selection
  // { rect, nodes: Set of ids, shapes: [road id, k], peds: [{type, i, end}], rail: [i, k], paste }.
  // It lasts until the next change that does not come from the Area tool.
  let area = null, keepArea = false;
  const inRect = (q, p) => p.x >= q.x0 && p.x <= q.x1 && p.y >= q.y0 && p.y <= q.y1;
  const rectOf = (a, b) => ({ x0: Math.min(a.x, b.x), y0: Math.min(a.y, b.y), x1: Math.max(a.x, b.x), y1: Math.max(a.y, b.y) });
  function selectArea(rect) {
    const nodes = new Set(S.nodes.filter((n) => inRect(rect, n)).map((n) => n.id));
    const shapes = [], peds = [], rail = [];
    for (const r of S.roads) {
      const whole = nodes.has(r.from) && nodes.has(r.to);
      (r.shape || []).forEach((q, k) => { if (whole || inRect(rect, P(q))) shapes.push([r.id, k]); });
    }
    for (const type of ["pedflow", "pedtrip"]) listOf(type).forEach((o, i) => { for (const end of ["from", "to"]) if (inRect(rect, P(o[end]))) peds.push({ type, i, end }); });
    S.rail_lines.forEach((l, i) => l.points.forEach((q, k) => { if (inRect(rect, P(q))) rail.push([i, k]); }));
    area = nodes.size + shapes.length + peds.length + rail.length ? { rect, nodes, shapes, peds, rail, paste: false } : null;
    if (!area) toast("There is nothing in this area.");
  }
  const areaRoads = () => S.roads.filter((r) => area.nodes.has(r.from) && area.nodes.has(r.to));
  function editArea(fn) {
    keepArea = true;
    try { edit(fn); } finally { keepArea = false; }
    renderSide(); draw();
  }
  // Everything of the area at its old place plus (dx, dy); `was` = areaPlaces() at the start.
  function areaPlaces() {
    return {
      rect: area.rect,
      nodes: [...area.nodes].map((id) => { const n = nodeById(id); return [n, n.x, n.y]; }),
      points: [
        ...area.shapes.map(([id, k]) => [roadById(id).shape, k]),
        ...area.rail.map(([i, k]) => [S.rail_lines[i].points, k]),
        ...area.peds.map((e) => [objectOf(e), e.end]),
      ].map(([list, k]) => [list, k, list[k]]),
    };
  }
  function moveArea(was, dx, dy) {
    for (const [n, x, y] of was.nodes) { n.x = round(x + dx); n.y = round(y + dy); }
    for (const [list, k, q] of was.points) list[k] = [round(q[0] + dx), round(q[1] + dy)];
    const r = was.rect;
    area.rect = { x0: r.x0 + dx, y0: r.y0 + dy, x1: r.x1 + dx, y1: r.y1 + dy };
  }
  function snapMove(d) {
    const s = (v) => (opt.drawMode === "free" ? v : Math.round(v / CELL) * CELL);
    return V(s(d.x), s(d.y));
  }
  // Put a copy of the area with its middle at c.
  function pasteArea(c) {
    const a = area, r = a.rect;
    const d = snapMove(sub(c, V((r.x0 + r.x1) / 2, (r.y0 + r.y1) / 2)));
    const shift = (q) => [round(q[0] + d.x), round(q[1] + d.y)];
    const clone = (o) => JSON.parse(JSON.stringify(o));
    const roads = areaRoads(), ids = new Set(roads.map((q) => q.id));
    const has = (ref) => !ref || ids.has(ref.road);
    // Take the copy first: the insert can split roads of the area.
    const take = {
      nodes: S.nodes.filter((n) => a.nodes.has(n.id)).map((n) => ({ ...clone(n), x: n.x + d.x, y: n.y + d.y })),
      roads: roads.map((q) => { const o = clone(q); if (o.shape) o.shape = o.shape.map(shift); return o; }),
      flows: clone(S.flows.filter((f) => has(f.from) && has(f.to))),
      trips: clone(S.trips.filter((f) => has(f.from) && has(f.to))),
      vehicles: clone(S.vehicles.filter((v) => has(v.at) && has(v.to))),
      stops: clone(S.stops.filter((st) => has(st.at))),
      lines: clone(S.lines.filter((l) => l.route.length && l.route.every(has))),
      bans: clone(S.turn_bans.filter((t) => ids.has(t.from) && ids.has(t.to))),
      peds: ["pedflow", "pedtrip"].map((type) => clone(listOf(type).filter((_, i) => a.peds.filter((e) => e.type === type && e.i === i).length === 2))),
      rail: clone(S.rail_lines.filter((l, i) => a.rail.filter((e) => e[0] === i).length === l.points.length)),
    };
    editArea(() => {
      const { nodeOf, roadOf, added, joined } = insertRoads(take.nodes, take.roads);
      // What stands on a street that was there before is not put there twice.
      const ok = (...refs) => refs.every((x) => !x || roadOf.get(x.road));
      const to = (x) => ({ ...x, road: roadOf.get(x.road) });
      for (const k of ["flows", "trips"]) for (const f of take[k]) if (ok(f.from, f.to)) S[k].push({ ...f, from: to(f.from), to: to(f.to) });
      for (const v of take.vehicles) if (ok(v.at, v.to)) { v.at = to(v.at); if (v.to) v.to = to(v.to); S.vehicles.push(v); }
      const stopOf = new Map();
      for (const st of take.stops) if (ok(st.at)) { const id = newId("s", S.stops); stopOf.set(st.id, id); S.stops.push({ ...st, id, at: to(st.at) }); }
      for (const l of take.lines) if (ok(...l.route)) S.lines.push({ ...l, route: l.route.map(to), stops: l.stops.filter((x) => stopOf.has(x)).map((x) => stopOf.get(x)) });
      take.peds.forEach((list, k) => { for (const o of list) S[k ? "pedestrian_trips" : "pedestrian_flows"].push({ ...o, from: shift(o.from), to: shift(o.to) }); });
      for (const l of take.rail) S.rail_lines.push({ ...l, points: l.points.map(shift) });
      for (const t of take.bans) if (roadOf.get(t.from) && roadOf.get(t.to)) S.turn_bans.push({ node: nodeOf.get(t.node), from: roadOf.get(t.from), to: roadOf.get(t.to) });
      const n = joined + joinAll(added);
      toast(`Copied ${added.length} roads.` + (n ? ` ${n} junction${n > 1 ? "s" : ""} with the streets that were there.` : ""));
      // The copy is the new area, so that it can be moved.
      selectArea({ x0: r.x0 + d.x, y0: r.y0 + d.y, x1: r.x1 + d.x, y1: r.y1 + d.y });
    });
  }
  function deleteArea() {
    const n = area.nodes.size, whole = (type, i) => area.peds.filter((e) => e.type === type && e.i === i).length;
    const before = area;
    edit(() => {
      let k = 0;
      for (const r of S.roads.filter((q) => before.nodes.has(q.from) || before.nodes.has(q.to))) { deleteRoad(r.id); k++; }
      S.nodes = S.nodes.filter((q) => !before.nodes.has(q.id));
      S.pedestrian_flows = S.pedestrian_flows.filter((_, i) => !whole("pedflow", i));
      S.pedestrian_trips = S.pedestrian_trips.filter((_, i) => !whole("pedtrip", i));
      const gone = new Set(before.rail.map((e) => e[0]));
      S.rail_lines = S.rail_lines.filter((_, i) => !gone.has(i));
      sel = null;
      toast(`Deleted ${n} nodes and ${k} roads. Undo brings them back.`);
    });
  }
  function areaPanel() {
    if (!area) return [];
    const roads = areaRoads(), many = (n, s) => `${n} ${s}${n === 1 ? "" : "s"}`;
    const choose = (label, options, fn) => row(label, selectEl("", [["", "Change all…"], ...options], (v) => { if (v) editArea(() => fn(v)); }));
    const ends = new Map();
    for (const r of S.roads) for (const id of [r.from, r.to]) ends.set(id, (ends.get(id) || 0) + 1);
    const junctions = [...area.nodes].map(nodeById).filter((n) => ends.get(n.id) > 2 && n.control !== "roundabout");
    return [
      h("div", {}, `${many(area.nodes.size, "node")} and ${many(roads.length, "road")} in the area, ${many(junctions.length, "junction")}.`),
      h("div", { class: "row" },
        h("button", { onclick: () => { area.paste = !area.paste; renderSide(); draw(); } }, area.paste ? "Cancel the copy" : "Copy (Ctrl+C)"),
        h("button", { class: "danger", onclick: deleteArea }, "Delete (Del)")),
      area.paste ? h("div", { class: "warn" }, "Click where the copy goes. Nodes that meet a street join it.") : null,
      choose("Road type", Object.entries(TEMPLATES).map(([k, v]) => [k, v.label]), (v) => {
        const lost = roads.reduce((n, r) => n + setRoadType(r, v), 0);
        if (lost) toast(`Removed ${lost} flows, vehicles, stops or lines that cannot use the new lanes.`, 5000);
      }),
      choose("Speed km/h", [20, 30, 40, 50, 60, 80, 100].map((v) => [String(v), String(v)]), (v) => { for (const r of roads) for (const l of [...r.forward, ...(r.backward || [])]) l.speed_kmh = +v; }),
      choose("Junctions", [["priority", "Priority (signs)"], ["signal", "Traffic signals"], ["all_way_stop", "All-way stop"]], (v) => {
        for (const n of junctions) { n.control = v; if (v !== "signal") { delete n.signal; if (n.crossings === "signal") n.crossings = "zebra"; } else if ((n.crossings || "none") !== "none") n.crossings = "signal"; }
      }),
      choose("Crossings", [["none", "None"], ["zebra", "Zebra, or with signals"]], (v) => { for (const n of junctions) n.crossings = v === "none" ? v : n.control === "signal" ? "signal" : "zebra"; }),
    ].filter(Boolean);
  }
  // Give a road the lanes of a template. Vehicles, stops and flows that have
  // no lane then go; returns their number.
  function setRoadType(r, template) {
    const t = templateLanes(template);
    Object.assign(r, { forward: t.forward, backward: t.backward, priority: t.priority, sidewalk: t.sidewalk });
    const fits = (ref, cls) => !ref || ref.road !== r.id || refAllows(ref, cls || "car");
    const count = () => S.flows.length + S.trips.length + S.vehicles.length + S.stops.length + S.lines.length;
    const n = count();
    for (const k of ["flows", "trips"]) S[k] = S[k].filter((f) => fits(f.from, f.class) && fits(f.to, f.class));
    const place = (o, cls) => {
      if (o.at.road !== r.id) return true;
      const lanes = lanesOf(o.at), k = Math.min(o.lane || 0, lanes.length - 1);
      const lane = lanes.length && allows(lanes[k], cls) ? k : lanes.findIndex((l) => allows(l, cls));
      if (lane >= 0) o.lane = lane;
      return lane >= 0;
    };
    S.vehicles = S.vehicles.filter((v) => fits(v.to, v.class) && place(v, v.class || "car"));
    S.lines = S.lines.filter((l) => l.route.every((ref) => fits(ref, l.class || "bus")));
    S.stops = S.stops.filter((st) => place(st, (S.lines.find((l) => l.stops.includes(st.id)) || {}).class || "bus"));
    const left = new Set(S.stops.map((st) => st.id));
    for (const l of S.lines) l.stops = l.stops.filter((x) => left.has(x));
    return n - count();
  }
  function drawArea() {
    ctx.lineWidth = 1.5; ctx.strokeStyle = "#5aa9ff";
    const box = (q, fill) => {
      const a = toScreen(V(q.x0, q.y1)), b = toScreen(V(q.x1, q.y0));
      ctx.fillStyle = fill;
      ctx.fillRect(a.x, a.y, b.x - a.x, b.y - a.y);
      ctx.strokeRect(a.x, a.y, b.x - a.x, b.y - a.y);
    };
    ctx.setLineDash([6, 4]);
    if (ptr && ptr.kind === "box" && hover) box(rectOf(ptr.world, hover), "rgba(90,169,255,.12)");
    if (tool === "grid" && hover && !ptr) {
      const { nodes, roads } = gridAt(snapPt(hover)), at = new Map(nodes.map((n) => [n.id, n]));
      for (const r of roads) { path([at.get(r.from), at.get(r.to)]); ctx.stroke(); }
    }
    if (area) {
      box(area.rect, area.paste ? "transparent" : "rgba(90,169,255,.1)");
      ctx.setLineDash([]);
      for (const id of area.nodes) { const n = nodeById(id), s = toScreen(n); ctx.beginPath(); ctx.arc(s.x, s.y, 7, 0, Math.PI * 2); ctx.stroke(); }
      if (area.paste && hover) {
        const r = area.rect, d = snapMove(sub(hover, V((r.x0 + r.x1) / 2, (r.y0 + r.y1) / 2)));
        ctx.globalAlpha = 0.7;
        for (const q of areaRoads()) { path(roadPts(q).map((p) => add(p, d))); ctx.stroke(); }
        ctx.globalAlpha = 1;
      }
    }
    ctx.setLineDash([]);
  }

  // ------------------------------------------------------------ OpenStreetMap
  const OSM_NAME = "Streets from OpenStreetMap (© OpenStreetMap contributors, ODbL)";
  // Make a scenario from an .osm file. The core tells which street is too
  // short for its junctions. The import then joins these junctions and tries
  // again; a street that has the same fault a second time goes away.
  const OSM_TRIES = 60;
  // Put the streets with errors on the lists for the next try. False: no error that this can correct.
  function osmFaults(problems, made, fix) {
    let found = false;
    for (const p of problems) {
      if (p.severity !== "error") continue;
      const m = /road "([^"]+)"/.exec(p.message), k = /^roads\[(\d+)\]/.exec(p.path);
      const r = k ? made.scenario.roads[+k[1]] : m && made.scenario.roads.find((q) => q.id === m[1]);
      if (!r) continue;
      const on = new Map(made.scenario.nodes.map((n) => [n.id, V(n.x, n.y)]));
      const pts = [on.get(r.from), ...(r.shape || []).map(P), on.get(r.to)];
      const at = pointAt(pts, polyLen(pts) / 2).p;
      const again = (list) => list.some((q) => dist(q, at) < 12);
      if (again(fix.drop)) continue;
      (again(fix.tight) ? fix.drop : fix.tight).push(at);
      found = true;
    }
    return found;
  }
  function openOsm(text, name) {
    const fix = { tight: [], drop: [] };
    const now = snapshot();
    toast("Reading the map…", 60000);
    const attempt = (k) => {
      let made;
      try { made = fromOsm(text, fix); } catch (e) { toast(`Cannot read ${name}: ${e.message}.`, 6000); return; }
      probeCheck(made.scenario, (problems) => {
        if (snapshot() !== now) { toast("The scenario changed while the editor read the map. Open the file again."); return; }
        if (k < OSM_TRIES && osmFaults(problems, made, fix)) { attempt(k + 1); return; }
        const before = snapshot();
        S = made.scenario;
        sel = null; draft = null;
        commit(before);
        setTool("select");
        fit();
        const { roads, info } = made;
        toast(`${roads} streets, ${Math.round(info.width)} × ${Math.round(info.height)} m.` + (info.cut ? ` The map is larger: only its middle is used (${opt.osmSize} m).` : "") +
          " For traffic: Flow tool, \"Add flows between all road ends\".", 9000);
      });
    };
    // Let the page show the message first.
    setTimeout(() => attempt(0), 0);
  }
  function fromOsm(text, fix = {}) {
    const { nodes, roads, bans, info } = window.osmImport.convert(text, { ...fix, size: opt.osmSize, service: opt.osmService });
    const old = S;
    S = normalise({ name: OSM_NAME, duration: 300, warm_up: 60 });
    geoGen++;
    try {
      const layers = new Map(roads.map((r) => [r.id, r.layers]));
      const plain = roads.map(({ layers: _, ...r }) => ({ ...r, ...(r.shape ? { shape: r.shape.map((q) => q.map(round)) } : {}) }));
      S.nodes = nodes.map((n) => ({ ...n, x: round(n.x), y: round(n.y) }));
      S.roads = plain;
      S.turn_bans = bans;
      liftLevels(layers);
      joinAll([...S.roads]);
      return { scenario: S, info, roads: S.roads.length };
    } finally { S = old; geoGen++; }
  }
  // Bridges and tunnels of a map: the file has layers (0 is the ground), not
  // heights. Where two streets cross on two layers, the upper one goes up (or
  // the lower one goes down), and the streets around it make the ramps.
  const LAYER_HEIGHT = 6;
  // A bridge does not cut a road nearer than this to a junction (m): the piece
  // would be too short. The junction then gets the height.
  const LIFT_CLEAR = 30;
  function liftLevels(layers) {
    const layerAt = (r, s) => { const l = (layers.get(r.id) || []).find((q) => s >= q[0] - 5 && s <= q[1] + 5); return l ? l[2] : 0; };
    const lifts = [];
    const box = S.roads.map(geo);
    for (let i = 0; i < S.roads.length; i++) for (let j = 0; j < i; j++) {
      const a = S.roads[i], b = S.roads[j];
      if (!(layers.get(a.id) || []).length && !(layers.get(b.id) || []).length) continue;
      if (!boxesMeet(box[i].box, box[j].box)) continue;
      const p = box[i].pts, q = box[j].pts;
      for (let k = 1; k < p.length; k++) for (let m = 1; m < q.length; m++) {
        const at = segCross(p[k - 1], p[k], q[m - 1], q[m]);
        if (!at || [a.from, a.to].some((id) => (id === b.from || id === b.to) && dist(at, nodeById(id)) < 15)) continue;
        const sa = project(p, at).s, sb = project(q, at).s, la = layerAt(a, sa), lb = layerAt(b, sb);
        if (la === lb) continue;
        const [up, su, lu, low, sl, ll] = la > lb ? [a, sa, la, b, sb, lb] : [b, sb, lb, a, sa, la];
        const [r, s, l, other] = lu > 0 ? [up, su, lu, low] : [low, sl, ll, up];
        const g = geo(r), wide = geo(other).ext.right + geo(other).ext.left + 10;
        for (const d of [-wide, wide]) lifts.push({ id: r.id, end: s + d < LIFT_CLEAR ? r.from : s + d > g.L - LIFT_CLEAR ? r.to : null, p: pointAt(g.pts, Math.min(g.L, Math.max(0, s + d))).p, z: l * LAYER_HEIGHT });
      }
    }
    if (!lifts.length) return;
    // The splits change the roads, so the points are found again by place.
    const pieces = new Map(), fixed = new Map();
    for (const t of lifts) {
      let id = t.end;
      if (!id) {
        const list = pieces.get(t.id) || [t.id];
        const best = list.map((x) => [x, project(roadPts(roadById(x)), t.p).d]).reduce((m, x) => (x[1] < m[1] ? x : m))[0];
        const n0 = S.roads.length, i = roadIndex(best);
        const s = project(roadPts(S.roads[i]), t.p).s, L = geo(S.roads[i]).L;
        if (s < LIFT_CLEAR) id = S.roads[i].from; else if (L - s < LIFT_CLEAR) id = S.roads[i].to; else id = splitRoad(i, t.p).id;
        if (S.roads.length > n0) list.push(S.roads[i + 1].id);
        pieces.set(t.id, list);
      }
      const old = fixed.get(id);
      if (old === undefined || Math.abs(t.z) > Math.abs(old)) fixed.set(id, t.z);
    }
    // Ramps: the height gets smaller by RAMP_GRADE along the streets.
    const near = new Map();
    for (const r of S.roads) for (const [x, y] of [[r.from, r.to], [r.to, r.from]]) { if (!near.has(x)) near.set(x, []); near.get(x).push([y, geo(r).L]); }
    const z = new Map(fixed), open = [...fixed.keys()];
    while (open.length) {
      const id = open.pop(), h0 = z.get(id);
      for (const [to, L] of near.get(id) || []) {
        const h1 = Math.sign(h0) * Math.max(0, Math.abs(h0) - L * RAMP_GRADE);
        if (fixed.has(to) || Math.abs(h1) <= Math.abs(z.get(to) || 0)) continue;
        z.set(to, h1);
        open.push(to);
      }
    }
    for (const [id, h1] of z) if (Math.abs(h1) >= 0.05) nodeById(id).z = round(h1);
    geoGen++;
  }
  function osmPanel() {
    return [
      h("h2", {}, "Real streets"),
      h("div", { class: "muted" }, "1. Open ", h("a", { href: "https://www.openstreetmap.org/export", target: "_blank", rel: "noopener" }, "openstreetmap.org/export"),
        ", show the place (about 1 km wide) and push Export. 2. Open that .osm file here. An Overpass JSON file also works."),
      row("Largest size m", h("input", { type: "number", min: 200, max: 4000, step: 100, value: opt.osmSize, onchange: (e) => { opt.osmSize = Math.min(4000, Math.max(200, +e.target.value || 1500)); renderSide(); } })),
      h("label", {}, h("input", { type: "checkbox", checked: opt.osmService, onchange: (e) => { opt.osmService = e.target.checked; } }), "Also service roads"),
      h("div", { class: "row" }, h("button", { onclick: () => $("edFile").click() }, "Open a map file…")),
    ];
  }

  // Remove lane k of a road direction. Vehicles and stops stay on their lanes,
  // whose numbers change; those on the removed lane go to the next lane.
  function removeLane(r, side, k) {
    const lanes = r[side];
    lanes.splice(k, 1);
    for (const o of [...S.vehicles, ...S.stops]) {
      if (o.at.road !== r.id || dirOf(o.at) !== side) continue;
      const at = o.lane || 0;
      if (at > k || at >= lanes.length) o.lane = Math.max(0, at - 1);
    }
  }
  function deleteRoad(id) {
    const msgs = [];
    const uses = (ref) => ref && ref.road === id;
    const n0 = S.flows.length + S.trips.length;
    S.flows = S.flows.filter((f) => !uses(f.from) && !uses(f.to));
    S.trips = S.trips.filter((f) => !uses(f.from) && !uses(f.to));
    if (S.flows.length + S.trips.length < n0) msgs.push(`${n0 - S.flows.length - S.trips.length} flow(s)`);
    const v0 = S.vehicles.length;
    S.vehicles = S.vehicles.filter((v) => !uses(v.at) && !uses(v.to));
    if (S.vehicles.length < v0) msgs.push(`${v0 - S.vehicles.length} vehicle(s)`);
    const goneStops = new Set(S.stops.filter((s) => uses(s.at)).map((s) => s.id));
    if (goneStops.size) msgs.push(`${goneStops.size} stop(s)`);
    S.stops = S.stops.filter((s) => !goneStops.has(s.id));
    const l0 = S.lines.length;
    S.lines = S.lines.filter((l) => !l.route.some(uses));
    if (S.lines.length < l0) msgs.push(`${l0 - S.lines.length} line(s)`);
    for (const l of S.lines) l.stops = l.stops.filter((s) => !goneStops.has(s));
    S.roads = S.roads.filter((r) => r.id !== id);
    return msgs;
  }
  function deleteSelection() {
    if (!sel) return;
    const o = objectOf(sel);
    if (!o) return;
    draft = null; // a draft can refer to what goes (the start road of a flow, a road of a line)
    let msgs = [];
    edit(() => {
      switch (sel.type) {
        case "node": {
          for (const r of S.roads.filter((r) => r.from === o.id || r.to === o.id)) { msgs.push("road " + r.id); msgs = msgs.concat(deleteRoad(r.id)); }
          S.nodes.splice(sel.i, 1);
          break;
        }
        case "road": msgs = deleteRoad(o.id); break;
        case "stop":
          S.stops.splice(sel.i, 1);
          for (const l of S.lines) l.stops = l.stops.filter((s) => s !== o.id);
          break;
        default: listOf(sel.type).splice(sel.i, 1);
      }
      sel = null;
    });
    if (msgs.length) toast("Also deleted: " + msgs.join(", "));
  }

  // Road directions that a class can use, by the node where they start.
  function refGraph(cls) {
    const out = new Map();
    for (const r of S.roads) {
      const L = polyLen(roadPts(r));
      for (const dir of ["forward", "backward"]) {
        const ref = { road: r.id, dir };
        if (!lanesOf(ref).length || !refAllows(ref, cls)) continue;
        const start = dir === "forward" ? r.from : r.to;
        if (!out.has(start)) out.set(start, []);
        out.get(start).push({ ref, len: L });
      }
    }
    return out;
  }
  const turnBan = (node, from, to) => S.turn_bans.find((t) => t.node === node && t.from === from && t.to === to);
  // The ways on from the roads of a node: { from, to, turn } with the angle
  // of the turn (left is positive), for a list of the turns.
  function turnsAt(n) {
    const roads = S.roads.filter((r) => r.from === n.id || r.to === n.id);
    const lanes = (r, into) => (r.to === n.id) === into ? r.forward : r.backward || [];
    const away = (r) => { const pts = roadPts(r); if (r.to === n.id) pts.reverse(); const p = pointAt(pts, Math.min(20, polyLen(pts))).p; return Math.atan2(p.y - n.y, p.x - n.x); };
    const out = [];
    for (const from of roads) for (const to of roads) {
      if (from === to || !lanes(from, true).length || !lanes(to, false).length) continue;
      const a = away(to) - away(from) + Math.PI;
      out.push({ from: from.id, to: to.id, turn: Math.atan2(Math.sin(a), Math.cos(a)) });
    }
    return out.sort((p, q) => (p.from === q.from ? q.turn - p.turn : 0));
  }
  const refKey = (r) => r.road + "|" + dirOf(r);
  // Shortest chains of road directions (by length) from the end of `a` to
  // every road direction a class can reach: Dijkstra with a binary heap.
  function routesFrom(a, cls, graph = refGraph(cls)) {
    const distTo = new Map([[refKey(a), 0]]), prev = new Map(), done = new Set();
    const heap = [[0, a]];
    const up = (i) => { while (i > 0) { const p = (i - 1) >> 1; if (heap[p][0] <= heap[i][0]) break; [heap[p], heap[i]] = [heap[i], heap[p]]; i = p; } };
    const down = (i) => {
      for (;;) {
        const l = 2 * i + 1, r = l + 1;
        let m = i;
        if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
        if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
        if (m === i) return;
        [heap[m], heap[i]] = [heap[i], heap[m]]; i = m;
      }
    };
    while (heap.length) {
      const [d, cur] = heap[0];
      const last = heap.pop();
      if (heap.length) { heap[0] = last; down(0); }
      const k = refKey(cur);
      if (done.has(k) || !roadById(cur.road)) continue;
      done.add(k);
      for (const { ref: nx, len } of graph.get(refEnd(cur)) || []) {
        if (nx.road === cur.road) continue; // no U-turn onto the same road
        if (turnBan(refEnd(cur), cur.road, nx.road) && (S.turn_bans.length && !["bicycle", "escooter", "tram"].includes(cls))) continue;
        const nk = refKey(nx), nd = d + len;
        if (nd < (distTo.has(nk) ? distTo.get(nk) : Infinity)) { distTo.set(nk, nd); prev.set(nk, cur); heap.push([nd, nx]); up(heap.length - 1); }
      }
    }
    return { distTo, prev };
  }
  // Shortest chain of road directions from the end of `a` to the start of `b` for a class.
  function routeBetween(a, b, cls) {
    const { distTo, prev } = routesFrom(a, cls);
    if (!distTo.has(refKey(b))) return null;
    const path = [b];
    let c = b;
    while (!refEq(c, a)) { c = prev.get(refKey(c)); path.push(c); }
    return path.reverse();
  }
  // Stops on a route, in the order a vehicle reaches them. A route that uses
  // a road direction more than once (a loop) serves its stops each time.
  function stopsOnRoute(route, cls) {
    const out = [];
    route.forEach((ref) => {
      const here = S.stops.filter((st) => { const lane = lanesOf(st.at)[st.lane || 0]; return refEq(ref, st.at) && lane && allows(lane, cls); });
      here.sort((x, y) => x.pos - y.pos);
      for (const st of here) if (out[out.length - 1] !== st.id) out.push(st.id);
    });
    return out;
  }
  // Road ends at boundary nodes (nodes with one road): entries and exits.
  function boundaryRefs() {
    const ends = new Map();
    for (const r of S.roads) for (const n of [r.from, r.to]) ends.set(n, (ends.get(n) || 0) + 1);
    const entries = [], exits = [];
    for (const r of S.roads) {
      const two = r.backward && r.backward.length;
      if (ends.get(r.from) === 1) { entries.push({ road: r.id, dir: "forward" }); if (two) exits.push({ road: r.id, dir: "backward" }); }
      if (ends.get(r.to) === 1) { exits.push({ road: r.id, dir: "forward" }); if (two) entries.push({ road: r.id, dir: "backward" }); }
    }
    return { entries, exits };
  }
  // Flows from every entry to every exit that has a route. The search here
  // knows the roads, but not the lanes at the junctions (a bicycle on the kerb
  // lane of an avenue cannot turn left), so the core checks the routes first.
  function autoDemand(cls, perEntry) {
    const { entries, exits } = boundaryRefs();
    const graph = refGraph(cls);
    const pairs = [];
    for (const from of entries) {
      if (!refAllows(from, cls)) continue;
      const { distTo } = routesFrom(from, cls, graph); // one search per entry
      for (const to of exits) if (to.road !== from.road && refAllows(to, cls) && distTo.has(refKey(to))) pairs.push({ class: cls, from: { ...from }, to: { ...to }, per_hour: 0 });
    }
    if (!wasm || !pairs.length) { addDemand(pairs, cls, perEntry); return; }
    const now = snapshot();
    toast("Looking for the routes…", 60000);
    // Only the roads and the new flows: other parts can have their own errors.
    const probe = { ...emptyScenario(), nodes: S.nodes, roads: S.roads, flows: pairs };
    probeCheck(probe, (problems) => {
      if (snapshot() !== now) { toast("The scenario changed while the editor looked for routes. Press the button again."); return; }
      const none = new Set();
      for (const p of problems) { const m = /^flows\[(\d+)\]$/.exec(p.path); if (m && p.severity === "error") none.add(+m[1]); }
      addDemand(pairs.filter((_, i) => !none.has(i)), cls, perEntry, none.size);
    });
  }
  // Check a scenario that is not the one in the editor: `done` gets its problems.
  function probeCheck(scenario, done) {
    if (!wasm) { done([]); return; }
    const w = makeWorker(checkWorkerSource());
    const end = (problems) => { w.terminate(); done(problems); };
    w.onmessage = (ev) => end(ev.data.report ? ev.data.report.problems : []);
    w.onerror = (e) => { e.preventDefault(); end([]); };
    w.postMessage({ seq: 0, module: wasm.module, text: JSON.stringify(scenario), network: false });
  }
  function addDemand(flows, cls, perEntry, left = 0) {
    const n = new Map(); // flows of each entry
    for (const f of flows) n.set(refKey(f.from), (n.get(refKey(f.from)) || 0) + 1);
    for (const f of flows) f.per_hour = Math.round((perEntry / n.get(refKey(f.from))) * 10) / 10;
    if (flows.length) edit(() => S.flows.push(...flows));
    toast(flows.length ? `Added ${flows.length} ${cls} flows (${perEntry}/h from each entry).` + (left ? ` ${left} pairs have no route for a ${cls}.` : "")
      : "No entry and exit pair found. Entries are road ends at nodes with one road.");
  }

  // ------------------------------------------------------------ tools: pointer
  let ptr = null; // active pointer gesture
  const DRAGS = ["dragArea", "dragNode", "dragShape", "dragPed", "dragVehicle"];
  const pointers = new Map();
  let pinch = null;
  function localXY(e) { const r = canvas.getBoundingClientRect(); return V(e.clientX - r.left, e.clientY - r.top); }

  // The right button pans (as the middle one does). It does not finish a draft:
  // on some systems the menu event comes at the press, before the drag.
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
  canvas.addEventListener("pointerdown", (e) => {
    canvas.setPointerCapture(e.pointerId);
    pointers.set(e.pointerId, localXY(e));
    if (pointers.size === 2) {
      const [a, b] = [...pointers.values()];
      const mid = V((a.x + b.x) / 2, (a.y + b.y) / 2);
      pinch = { dist: Math.max(1, dist(a, b)), scale: cam.scale, world: toWorld(mid.x, mid.y) };
      // A second finger ends a drag: keep what the first finger moved (undoable).
      if (ptr && ptr.moved && DRAGS.includes(ptr.kind)) commit(ptr.before);
      ptr = null;
      return;
    }
    if (e.button === 1 || e.button === 2) { ptr = { kind: "pan", start: localXY(e), cx: cam.x, cy: cam.y, moved: false }; return; }
    const sp = localXY(e);
    const w = toWorld(sp.x, sp.y);
    ptr = { kind: "click", start: sp, world: w, cx: cam.x, cy: cam.y, moved: false, before: snapshot() };
    if (tool === "area" && !(area && area.paste)) {
      if (area && inRect(area.rect, w)) { ptr.kind = "dragArea"; ptr.was = areaPlaces(); } else ptr.kind = "box";
      return;
    }
    if (tool === "select") {
      const k = hitShapePoint(w);
      if (k != null) { ptr.kind = "dragShape"; ptr.k = k; return; }
      const pe = hitPedEnd(w);
      if (pe) { sel = { type: pe.type, i: pe.i }; ptr.kind = "dragPed"; ptr.pe = pe; renderSide(); draw(); return; }
      const vi = hitVehicle(w);
      if (vi >= 0) { sel = { type: "vehicle", i: vi }; ptr.kind = "dragVehicle"; renderSide(); draw(); return; }
      const n = hitNode(w);
      if (n) { sel = { type: "node", i: S.nodes.indexOf(n) }; ptr.kind = "dragNode"; ptr.node = n; renderSide(); draw(); return; }
    }
  });
  canvas.addEventListener("pointermove", (e) => {
    if (pointers.has(e.pointerId)) pointers.set(e.pointerId, localXY(e));
    if (pinch && pointers.size >= 2) {
      const [a, b] = [...pointers.values()];
      const mid = V((a.x + b.x) / 2, (a.y + b.y) / 2);
      cam.scale = clampScale(pinch.scale * (Math.max(1, dist(a, b)) / pinch.dist));
      const w = toWorld(mid.x, mid.y);
      cam.x += pinch.world.x - w.x; cam.y += pinch.world.y - w.y;
      draw();
      return;
    }
    const sp = localXY(e);
    hover = toWorld(sp.x, sp.y);
    $("coords").textContent = `x ${hover.x.toFixed(1)}  y ${hover.y.toFixed(1)} m`;
    if (ptr) {
      if (dist(sp, ptr.start) > 4) ptr.moved = true;
      if (!ptr.moved) return;
      // Free form: a drag that starts on a node or a road draws a curved road.
      if (ptr.kind === "click" && tool === "road" && opt.drawMode === "free" && !(draft && draft.shape && draft.shape.length) && !roadTarget(ptr.world).point) {
        ptr.kind = "sketch"; ptr.pts = [ptr.world];
      }
      // Any other drag moves the camera, in every tool.
      if (ptr.kind === "click") ptr.kind = "pan";
      switch (ptr.kind) {
        case "sketch": if (dist(hover, ptr.pts[ptr.pts.length - 1]) >= Math.max(1, PX(6))) ptr.pts.push(hover); break;
        case "pan": cam.x = ptr.cx - (sp.x - ptr.start.x) / cam.scale; cam.y = ptr.cy + (sp.y - ptr.start.y) / cam.scale; break;
        case "dragArea": { const d = snapMove(sub(hover, ptr.world)); moveArea(ptr.was, d.x, d.y); break; }
        case "dragNode": { const q = snapPt(hover); ptr.node.x = round(q.x); ptr.node.y = round(q.y); break; }
        case "dragShape": { const q = snapPt(hover); S.roads[sel.i].shape[ptr.k] = [round(q.x), round(q.y)]; break; }
        case "dragPed": { const o = objectOf(ptr.pe); o[ptr.pe.end] = [round(hover.x), round(hover.y)]; break; }
        case "dragVehicle": {
          const h = hitSide(hover, 20);
          const v = S.vehicles[sel.i];
          if (h && allows(lanesOf(h.ref)[h.lane], v.class || "car")) { v.at = h.ref; v.lane = h.lane; v.pos = round4(h.pos); }
          break;
        }
      }
    }
    draw();
  });
  function endPointer(e) {
    pointers.delete(e.pointerId);
    if (pinch) { if (pointers.size < 2) pinch = null; ptr = null; return; }
    if (!ptr) return;
    const g = ptr;
    ptr = null;
    if (g.kind === "dragArea") { if (g.moved) { keepArea = true; commit(g.before); keepArea = false; } draw(); return; }
    if (DRAGS.includes(g.kind)) { if (g.moved) commit(g.before); else draw(); return; }
    if (g.kind === "box") {
      if (e.type !== "pointercancel") { area = null; if (g.moved) selectArea(rectOf(g.world, hover)); }
      renderSide(); draw();
      return;
    }
    if (g.kind === "sketch") { if (e.type !== "pointercancel") { g.pts.push(hover || g.pts[g.pts.length - 1]); sketchRoad(g.pts); } return; }
    if (g.kind === "pan" || g.moved) return;
    if (e.type === "pointercancel") return;
    click(g.world, e);
  }
  canvas.addEventListener("pointerup", endPointer);
  canvas.addEventListener("pointercancel", endPointer);
  canvas.addEventListener("dblclick", () => { if (tool === "road" || tool === "line" || tool === "rail") finishDraft(); });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const sp = localXY(e);
    const before = toWorld(sp.x, sp.y);
    cam.scale = clampScale(cam.scale * Math.exp(-e.deltaY * 0.0015));
    const after = toWorld(sp.x, sp.y);
    cam.x += before.x - after.x; cam.y += before.y - after.y;
    draw();
  }, { passive: false });
  const clampScale = (s) => Math.max(0.03, Math.min(60, s));

  function click(w, e) {
    switch (tool) {
      case "select": return clickSelect(w);
      case "road": return clickRoad(w);
      case "roundabout": return clickRoundabout(w);
      case "grid": return clickGrid(w);
      case "area": if (area && area.paste) pasteArea(w); return;
      case "vehicle": return clickVehicle(w);
      case "flow": return clickFlow(w);
      case "ped": return clickPed(w);
      case "stop": return clickStop(w);
      case "line": return clickLine(w);
      case "rail": return clickRail(w);
      case "station": return clickStation(w);
    }
  }
  function clickSelect(w) {
    let s = null;
    const st = hitStop(w);
    if (st >= 0) s = { type: "stop", i: st };
    if (!s) { const n = hitNode(w); if (n) s = { type: "node", i: S.nodes.indexOf(n) }; }
    if (!s) { const p = hitPedLine(w); if (p) s = p; }
    if (!s) { const f = hitFlow(w); if (f) s = f; }
    if (!s) { const h = hitSide(w, 2); if (h) s = { type: "road", i: h.i }; }
    if (!s) { const r = hitRail(w); if (r >= 0) s = { type: "rail", i: r }; }
    sel = s;
    renderSide();
    draw();
  }
  function clickRoad(w) {
    const before = snapshot();
    const t = roadTarget(w);
    const roading = draft && draft.tool === "road";
    // Free form: a click on empty ground adds a curve point to the road being drawn.
    if (roading && opt.drawMode === "free" && t.point) {
      const last = draft.shape.length ? P(draft.shape[draft.shape.length - 1]) : V(nodeById(draft.from).x, nodeById(draft.from).y);
      if (dist(last, t.p) >= 1) draft.shape.push([round(t.p.x), round(t.p.y)]);
      renderSide(); draw();
      return;
    }
    if (roading) {
      const a = nodeById(draft.from);
      if (!a || (t.node && t.node.id === a.id)) { finishDraft(); return; }
      const shape = draft.shape || [];
      if (polyLen([V(a.x, a.y), ...shape.map(P), t.p]) < END_CLEAR) { toast("Too short: a road must be at least 12 m long. Junction areas need room."); return; }
      const n = targetNode(t);
      // A click near a road end gives that end node: it can be the start.
      if (n.id === a.id) { toast("A road must end at a different point from where it starts."); return; }
      const r = makeRoad(a, n, shape);
      // Refused: take back what this click did (a split); the street goes on.
      if (!r) { S = JSON.parse(before); renderSide(); draw(); return; }
      sel = { type: "road", i: S.roads.indexOf(r) };
      // The street is done: drag to move the camera, then click a node for the next one.
      draft = null;
    } else {
      // `before`: the scenario before the first click (a split or a new
      // node), so that Esc can take the whole street back.
      draft = { tool: "road", from: targetNode(t).id, shape: [], before };
    }
    commit(before);
    renderSide();
  }
  // Esc on a street: take back what its first click did (a split or a new
  // node), unless other edits came after it (then those stay, and Undo can
  // take back the click).
  function cancelRoad() {
    const d = draft;
    draft = null;
    if (d && d.before && undoStack[undoStack.length - 1] === d.before) {
      undoStack.pop();
      S = JSON.parse(d.before);
      if (sel && !objectOf(sel)) sel = null;
      changed();
    } else {
      renderSide();
      draw();
    }
  }
  // Returns the new road (its first part), or null when it cannot be there;
  // then the caller takes the change back.
  function makeRoad(a, n, shape) {
    const r = addRoad(a, n, shape.length > 0);
    if (!r) return null;
    if (shape.length) r.shape = shape.map((q) => [round(q[0]), round(q[1])]);
    const parts = liftRoad(r, a, n);
    if (!parts) return null;
    let made = 0;
    for (const q of parts) {
      const k = joinCrossings(q);
      if (typeof k === "number") { made += k; continue; }
      toast(opt.level === "ground" || k.dz < 1
        ? `The street is ${k.dz.toFixed(1)} m above or below road ${k.id} where they cross. A junction needs the same height.`
        : `The street is only ${k.dz.toFixed(1)} m above or below road ${k.id} where they cross. It needs ${CLEARANCE} m: start or end it farther away.`, 6000);
      return null;
    }
    if (made) toast(`Made ${made} junction${made > 1 ? "s" : ""} where the street crosses other streets.`);
    return r;
  }
  // Bridges and tunnels: a new road goes up (or down) from its start node to
  // the height of the tool, and back to its end node. The ends of the ramps
  // are nodes. Returns the parts of the road, or null (too short).
  const RAMP_GRADE = 0.06;
  const deckHeight = () => (opt.level === "bridge" ? 1 : opt.level === "tunnel" ? -1 : 0) * Math.abs(opt.height);
  const ramp = (z) => { const d = Math.abs(deckHeight() - (z || 0)) / RAMP_GRADE; return d && Math.max(d, END_CLEAR); };
  // Shortest street with ramps from height z0 and to height z1 (m).
  function liftLength(z0, z1) { const up = ramp(z0), down = ramp(z1); return up + down + (up && down ? END_CLEAR : 0); }
  function liftRoad(r, a, n) {
    const deck = deckHeight();
    if (!deck) return [r];
    // A new end in the air: the next street goes on from there.
    if (opt.stayUp && S.roads.every((q) => q === r || (q.from !== n.id && q.to !== n.id))) n.z = deck;
    const L = geo(r).L;
    const up = ramp(a.z), down = ramp(n.z);
    const need = liftLength(a.z, n.z);
    if (L < need) {
      toast(`Too short: this ${opt.level} needs ${Math.ceil(need)} m (ramps of ${Math.round(Math.max(up, down))} m at 6 %). The street is ${Math.round(L)} m long.`, 6000);
      return null;
    }
    const pts = geo(r).pts;
    const top = up && L - up > 1 ? pointAt(pts, up).p : null, end = down && L - down > 1 ? pointAt(pts, L - down).p : null;
    const parts = [r];
    for (const p of [top, end]) {
      if (!p) continue;
      const q = parts[parts.length - 1], i = S.roads.indexOf(q);
      const k = splitRoad(i, p);
      k.z = deck;
      if (S.roads[i + 1] && S.roads[i + 1].from === k.id) parts.push(S.roads[i + 1]);
    }
    return parts;
  }
  // Ramer-Douglas-Peucker simplification (tolerance in m).
  function simplify(pts, tol) {
    if (pts.length < 3) return pts.slice();
    let k = 0, dmax = 0;
    for (let i = 1; i < pts.length - 1; i++) { const d = project([pts[0], pts[pts.length - 1]], pts[i]).d; if (d > dmax) { dmax = d; k = i; } }
    if (dmax <= tol) return [pts[0], pts[pts.length - 1]];
    return [...simplify(pts.slice(0, k + 1), tol).slice(0, -1), ...simplify(pts.slice(k), tol)];
  }
  // Free form: a road drawn by dragging. Ends join nodes or roads under them.
  function sketchRoad(raw) {
    const pts = simplify(raw, Math.max(0.3, PX(1.5)));
    if (polyLen(pts) < END_CLEAR) { toast("Too short: a road must be at least 12 m long."); draw(); return; }
    const t0 = roadTarget(pts[0]), t1 = roadTarget(pts[pts.length - 1]);
    if (t0.node && t1.node && t0.node.id === t1.node.id) { toast("A road must end at a different point from where it starts."); draw(); return; }
    const before = snapshot();
    const oldIds = new Set(S.roads.map((r) => r.id));
    const a = targetNode(t0);
    // The split for the start can cut the road of the end in two: the end
    // then joins the half that holds its point.
    if (t1.split != null && t0.split != null && t0.road === t1.road) {
      const halves = S.roads.filter((r) => r.id === t1.road || !oldIds.has(r.id));
      let best = null, bd = Infinity;
      for (const r of halves) { const d = project(roadPts(r), t1.p).d; if (d < bd) { bd = d; best = r; } }
      if (best) t1.road = best.id;
    }
    const b = targetNode(t1);
    if (a.id === b.id) {
      S = JSON.parse(before);
      toast("A road must end at a different point from where it starts.");
      draw();
      return;
    }
    const mid = pts.slice(1, -1).filter((q) => dist(q, V(a.x, a.y)) > 2 && dist(q, V(b.x, b.y)) > 2);
    const r = makeRoad(a, b, mid.map((q) => [q.x, q.y]));
    if (!r) { S = JSON.parse(before); draw(); return; }
    sel = { type: "road", i: S.roads.indexOf(r) };
    draft = null;
    commit(before);
  }
  function clickVehicle(w) {
    const h = hitSide(w, 3);
    if (!h) return toast("Click on a lane.");
    const lane = lanesOf(h.ref)[h.lane];
    if (!allows(lane, opt.vclass)) return toast(`A ${opt.vclass} cannot use a ${laneType(lane).label.toLowerCase()}.`);
    edit(() => {
      const v = { class: opt.vclass, at: h.ref, lane: h.lane, pos: round4(h.pos), speed_kmh: +opt.vspeed || 0 };
      S.vehicles.push(v);
      sel = { type: "vehicle", i: S.vehicles.length - 1 };
    });
  }
  function clickFlow(w) {
    const h = hitSide(w, 3);
    if (!h) return toast("Click on the lanes of a road.");
    if (!refAllows(h.ref, opt.fclass)) return toast(`No lane of ${refName(h.ref)} allows a ${opt.fclass}.`);
    if (!draft || draft.tool !== "flow") { draft = { tool: "flow", from: h.ref }; draw(); return; }
    const from = draft.from;
    draft = null;
    if (!routeBetween(from, h.ref, opt.fclass) && !refEq(from, h.ref)) toast("Warning: no route found between these roads. The check will report it.");
    edit(() => {
      S.flows.push({ class: opt.fclass, from, to: h.ref, per_hour: +opt.frate || 0 });
      sel = { type: "flow", i: S.flows.length - 1 };
    });
  }
  function clickPed(w) {
    const p = [round(w.x), round(w.y)];
    if (!draft || draft.tool !== "ped") { draft = { tool: "ped", from: p }; draw(); return; }
    const from = draft.from;
    draft = null;
    edit(() => {
      if (opt.ptrip) { S.pedestrian_trips.push({ from, to: p, depart: 0 }); sel = { type: "pedtrip", i: S.pedestrian_trips.length - 1 }; }
      else { S.pedestrian_flows.push({ from, to: p, per_hour: +opt.prate || 0 }); sel = { type: "pedflow", i: S.pedestrian_flows.length - 1 }; }
    });
  }
  function clickStop(w) {
    const h = hitSide(w, 3);
    if (!h) return toast("Click on a lane.");
    const lane = lanesOf(h.ref)[h.lane];
    if (!allows(lane, "bus") && !allows(lane, "tram")) return toast("Stops need a lane that buses or trams can use.");
    edit(() => {
      const id = newId("s", S.stops);
      S.stops.push({ id, name: "Stop " + id.slice(1), at: h.ref, lane: h.lane, pos: round4(h.pos) });
      for (const l of S.lines) if (l.route.some((r) => refEq(r, h.ref))) l.stops = stopsOnRoute(l.route, l.class);
      sel = { type: "stop", i: S.stops.length - 1 };
    });
  }
  function clickLine(w) {
    const h = hitSide(w, 3);
    if (!h) return toast("Click on the lanes of a road.");
    if (!refAllows(h.ref, opt.lclass)) return toast(`No lane of ${refName(h.ref)} allows a ${opt.lclass}.`);
    if (!draft || draft.tool !== "line") draft = { tool: "line", route: [] };
    const last = draft.route[draft.route.length - 1];
    if (!last) draft.route.push(h.ref);
    else if (!refEq(last, h.ref)) {
      const path = routeBetween(last, h.ref, opt.lclass);
      if (!path) return toast("No connected route to that road for a " + opt.lclass + ".");
      draft.route.push(...path.slice(1));
    }
    renderSide();
    draw();
  }
  function clickRail(w) {
    const p = snapPt(w);
    if (!draft || draft.tool !== "rail") draft = { tool: "rail", points: [] };
    const q = [round(p.x), round(p.y)], last = draft.points[draft.points.length - 1];
    // A double-click gives two clicks on one point: keep one.
    if (!last || dist(P(last), P(q)) > 0.5) draft.points.push(q);
    renderSide();
    draw();
  }
  function clickStation(w) {
    const i = hitRail(w);
    if (i < 0) return toast("Click on a rail line.");
    const r = S.rail_lines[i];
    const pts = r.points.map(P);
    const L = polyLen(pts);
    // A position of 0/0 would be saved as null, and the saved work could not be opened again.
    if (!(L > 0)) return toast("This rail line has no length: move its points apart first.");
    const pos = round4(project(pts, w).s / L);
    edit(() => {
      r.stations = r.stations || [];
      r.stations.push({ name: "Station " + (r.stations.length + 1), pos });
      r.stations.sort((a, b) => a.pos - b.pos);
      sel = { type: "rail", i };
    });
  }
  function finishDraft() {
    if (!draft) return;
    // A street with only its first click has nothing to finish: take the click back
    // (as Esc does), so that Enter, a double-click or a tool change leave no lone node.
    if (draft.tool === "road" && !(draft.shape && draft.shape.length)) { cancelRoad(); return; }
    const d = draft;
    draft = null;
    if (d.tool === "road" && d.shape && d.shape.length) {
      // Free form: the last curve point becomes the road end.
      const a = nodeById(d.from);
      const shape = d.shape.slice();
      const end = P(shape.pop());
      if (a && polyLen([V(a.x, a.y), ...shape.map(P), end]) >= END_CLEAR) {
        const before = snapshot();
        const r = makeRoad(a, addNode(end), shape);
        if (r) { sel = { type: "road", i: S.roads.indexOf(r) }; commit(before); } else S = JSON.parse(before);
      } else toast("Too short: a road must be at least 12 m long.");
    }
    if (d.tool === "line" && d.route.length) {
      edit(() => {
        const cls = opt.lclass;
        S.lines.push({ name: (cls === "tram" ? "T" : "") + (S.lines.length + 1), class: cls, route: d.route, stops: stopsOnRoute(d.route, cls),
          headway: +opt.headway || 300, first_departure: 0, demand_per_hour: +opt.ldemand || 0 });
        sel = { type: "line", i: S.lines.length - 1 };
      });
      const l = S.lines[S.lines.length - 1];
      if (!l.stops.length) toast("The line has no stops yet. Add stops on its route with the Stop tool.");
    } else if (d.tool === "rail" && d.points.length >= 2) {
      edit(() => {
        S.rail_lines.push({ name: "M" + (S.rail_lines.length + 1), points: d.points, speed_kmh: 60, stations: [], trains: 2, train_length: 75 });
        sel = { type: "rail", i: S.rail_lines.length - 1 };
      });
      toast("Add stations with the Station tool.");
    }
    renderSide();
    draw();
  }

  // ------------------------------------------------------------ drawing
  function path(pts) {
    ctx.beginPath();
    pts.forEach((p, i) => { const s = toScreen(p); if (i) ctx.lineTo(s.x, s.y); else ctx.moveTo(s.x, s.y); });
  }
  function draw() {
    const W = canvas.clientWidth, H = canvas.clientHeight;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = "#1e2024";
    ctx.fillRect(0, 0, W, H);
    drawGrid(W, H);
    const bad = badObjects();
    if (built && $("optBuilt").checked) drawBuilt();
    const a = toWorld(0, H), b = toWorld(W, 0);
    const view = { x0: a.x, y0: a.y, x1: b.x, y1: b.y };
    byHeight().forEach((i) => {
      const r = S.roads[i], g = geo(r);
      if (g && boxesMeet(g.box, view)) drawRoad(r, g, sel && sel.type === "road" && sel.i === i, bad.has("roads:" + i));
    });
    S.lines.forEach((l, i) => drawLine(l, i, sel && sel.type === "line" && sel.i === i, bad.has("lines:" + i)));
    S.rail_lines.forEach((r, i) => drawRail(r, sel && sel.type === "rail" && sel.i === i, bad.has("rail_lines:" + i)));
    S.nodes.forEach((n, i) => drawNode(n, sel && sel.type === "node" && sel.i === i, bad.has("nodes:" + i)));
    S.stops.forEach((st, i) => drawStop(st, sel && sel.type === "stop" && sel.i === i, bad.has("stops:" + i)));
    S.flows.forEach((f, i) => drawFlow(f, sel && sel.type === "flow" && sel.i === i, bad.has("flows:" + i), `${f.per_hour}/h`));
    S.trips.forEach((f, i) => drawFlow(f, sel && sel.type === "trip" && sel.i === i, bad.has("trips:" + i), `t=${f.depart || 0}s`));
    S.pedestrian_flows.forEach((f, i) => drawPed(f, sel && sel.type === "pedflow" && sel.i === i, bad.has("pedestrian_flows:" + i), `${f.per_hour}/h`));
    S.pedestrian_trips.forEach((f, i) => drawPed(f, sel && sel.type === "pedtrip" && sel.i === i, bad.has("pedestrian_trips:" + i), `t=${f.depart || 0}s`));
    S.vehicles.forEach((v, i) => drawVehicle(v, sel && sel.type === "vehicle" && sel.i === i, bad.has("vehicles:" + i)));
    if (tool === "road" || tool === "roundabout") drawSnapPoints(view);
    drawArea();
    drawDraft();
    drawHover();
  }
  function drawGrid(W, H) {
    let step = 10;
    while (step * cam.scale < 24) step *= step % 3 === 0 ? 10 / 3 : step === 10 ? 5 : 2;
    const a = toWorld(0, H), b = toWorld(W, 0);
    ctx.strokeStyle = "#26292e";
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let x = Math.floor(a.x / step) * step; x <= b.x; x += step) { const s = toScreen(V(x, 0)); ctx.moveTo(s.x, 0); ctx.lineTo(s.x, H); }
    for (let y = Math.floor(a.y / step) * step; y <= b.y; y += step) { const s = toScreen(V(0, y)); ctx.moveTo(0, s.y); ctx.lineTo(W, s.y); }
    ctx.stroke();
    // Scale bar.
    let m = 1;
    while (m * cam.scale < 60) m *= m.toString()[0] === "2" ? 2.5 : 2;
    ctx.strokeStyle = "#9aa0a8"; ctx.fillStyle = "#9aa0a8"; ctx.font = "11px system-ui";
    ctx.beginPath(); ctx.moveTo(10, H - 12); ctx.lineTo(10 + m * cam.scale, H - 12); ctx.stroke();
    ctx.fillText(m + " m", 10, H - 16);
  }
  function drawBuilt() {
    ctx.save();
    ctx.globalAlpha = 0.55;
    for (const l of built.lanes || []) {
      if (!l.points || l.points.length < 2) continue;
      path(l.points.map(P));
      ctx.lineWidth = Math.max(1, (l.width || 1) * cam.scale);
      ctx.strokeStyle = l.connector ? "#7e8a9a" : l.kind === "sidewalk" ? "#6b6f76" : l.kind === "crosswalk" ? "#d8d8d8" : "#8aa4c8";
      ctx.lineCap = "butt";
      ctx.stroke();
    }
    for (const j of built.junctions || []) {
      if (!j.polygon || j.polygon.length < 3) continue;
      path(j.polygon.map(P));
      ctx.closePath();
      ctx.fillStyle = "rgba(120,140,170,.35)";
      ctx.fill();
    }
    ctx.restore();
  }
  // Indices of the roads, the low ones first.
  function byHeight() {
    const order = S.roads.map((_, i) => i);
    if (!S.nodes.some((n) => n.z)) return order;
    const z = S.roads.map((r) => { const a = nodeById(r.from), b = nodeById(r.to); return ((a && a.z) || 0) + ((b && b.z) || 0); });
    return order.sort((i, j) => z[i] - z[j]);
  }
  function drawRoad(r, g, selected, bad) {
    const pts = g.pts, ext = g.ext;
    const sw = r.sidewalk || 0;
    const z = (nodeById(r.from).z || 0) + (nodeById(r.to).z || 0);
    if (z > 0) {
      // A bridge or its ramp: light edges, over the roads below.
      path(offsetPts(pts, (ext.left - ext.right) / 2));
      ctx.lineCap = "butt";
      const w = (ext.right + ext.left + 2 * sw) * cam.scale;
      ctx.lineWidth = w + 5; ctx.strokeStyle = "#c9ced6"; ctx.stroke();
      ctx.lineWidth = w + 2; ctx.strokeStyle = "#1e2024"; ctx.stroke();
    }
    ctx.globalAlpha = z < 0 ? 0.45 : 1; // a tunnel
    ctx.lineCap = "butt"; ctx.lineJoin = "round";
    if (cam.scale < 0.5) {
      // Far away: lanes are under 2 px, so draw the road as one band.
      const c = (ext.right - ext.left) / 2;
      path(Math.abs(c) < 0.5 ? pts : (g.mid || (g.mid = offsetPts(pts, -c))));
      if (sw > 0) { ctx.lineWidth = Math.max(1, (ext.right + ext.left + 2 * sw) * cam.scale); ctx.strokeStyle = "#5c6068"; ctx.stroke(); }
      ctx.lineWidth = Math.max(1.5, (ext.right + ext.left) * cam.scale - 0.5);
      ctx.strokeStyle = LANE_TYPES.road.fill;
      ctx.stroke();
    } else drawLanes(r, g, sw);
    ctx.globalAlpha = 1;
    if (selected || bad) {
      for (const off of [ext.right + sw, -(ext.left + sw)]) {
        path(offsetPts(pts, -off));
        ctx.lineWidth = 2;
        ctx.strokeStyle = bad ? "#ff5a5a" : "#5aa9ff";
        ctx.stroke();
      }
    }
    if (selected) {
      for (const q of r.shape || []) { const s = toScreen(P(q)); ctx.fillStyle = "#5aa9ff"; ctx.fillRect(s.x - 4, s.y - 4, 8, 8); }
    }
    if (cam.scale > 0.8) {
      const { p } = pointAt(pts, g.L / 2);
      const s = toScreen(p);
      ctx.fillStyle = "rgba(20,22,26,.8)";
      ctx.font = "11px system-ui";
      const tw = ctx.measureText(r.id).width;
      ctx.fillRect(s.x - tw / 2 - 3, s.y - 7, tw + 6, 14);
      ctx.fillStyle = "#c9ced6";
      ctx.fillText(r.id, s.x - tw / 2, s.y + 4);
    }
  }
  function drawLanes(r, g, sw) {
    const pts = g.pts, ext = g.ext;
    if (sw > 0) {
      g.walks = g.walks || [ext.right + sw / 2, -(ext.left + sw / 2)].map((off) => offsetPts(pts, -off));
      for (const wp of g.walks) {
        path(wp);
        ctx.lineWidth = Math.max(1, sw * cam.scale);
        ctx.strokeStyle = "#5c6068";
        ctx.stroke();
      }
    }
    const lanes = lanePts(g);
    g.bands.forEach((b, bi) => {
      const lp = lanes[bi];
      path(lp);
      ctx.lineWidth = Math.max(1.5, b.w * cam.scale - 0.5);
      ctx.strokeStyle = laneType(b.lane).fill;
      ctx.stroke();
      if (b.lane.type === "tram" || b.lane.type === "road_tram") {
        for (const g of [-0.72, 0.72]) {
          path(offsetPts(lp, g));
          ctx.lineWidth = Math.max(0.6, 0.12 * cam.scale);
          ctx.strokeStyle = "#a79e7e";
          ctx.stroke();
        }
      }
      if (cam.scale > 1.2) drawArrows(b.dir === "forward" ? lp : lp.slice().reverse());
    });
    // Centre line of two-way roads.
    if (r.backward && r.backward.length && cam.scale > 0.6) {
      path(pts);
      ctx.setLineDash([6, 6]);
      ctx.lineWidth = 1;
      ctx.strokeStyle = "#d9d9d9";
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }
  function drawArrows(pts) {
    const L = polyLen(pts);
    const step = Math.max(25, 80 / cam.scale);
    ctx.fillStyle = "rgba(230,230,230,.55)";
    for (let s = step / 2; s < L; s += step) {
      const { p, dir } = pointAt(pts, s);
      const sp = toScreen(p);
      const a = Math.atan2(-dir.y, dir.x);
      const k = Math.min(6, 1.2 * cam.scale);
      ctx.save(); ctx.translate(sp.x, sp.y); ctx.rotate(a);
      ctx.beginPath(); ctx.moveTo(k, 0); ctx.lineTo(-k, -k * 0.7); ctx.lineTo(-k, k * 0.7); ctx.closePath(); ctx.fill();
      ctx.restore();
    }
  }
  const CONTROL_STYLE = {
    priority: ["#8b929c", ""], signal: ["#5ad17a", "S"], all_way_stop: ["#ff5a5a", "4"], uncontrolled: ["#c9ced6", "U"], roundabout: ["#5aa9ff", "R"],
  };
  function drawNode(n, selected, bad) {
    const s = toScreen(V(n.x, n.y));
    const [col, ch] = CONTROL_STYLE[n.control || "priority"] || CONTROL_STYLE.priority;
    const r = ch ? 8 : 5;
    ctx.beginPath(); ctx.arc(s.x, s.y, r, 0, Math.PI * 2);
    ctx.fillStyle = "#1e2024"; ctx.fill();
    ctx.lineWidth = selected ? 3 : 2; ctx.strokeStyle = bad ? "#ff5a5a" : selected ? "#5aa9ff" : col; ctx.stroke();
    if (ch) { ctx.fillStyle = col; ctx.font = "bold 10px system-ui"; ctx.fillText(ch, s.x - ctx.measureText(ch).width / 2, s.y + 3.5); }
    if (n.crossings && n.crossings !== "none") {
      ctx.fillStyle = "#e4e6ea";
      for (let k = -1; k <= 1; k++) ctx.fillRect(s.x + k * 4 - 1, s.y + r + 3, 2, 5);
    }
    if (cam.scale > 1.5) { ctx.fillStyle = "#9aa0a8"; ctx.font = "10px system-ui"; ctx.fillText(n.id + (n.z ? ` ${n.z > 0 ? "+" : ""}${n.z} m` : ""), s.x + r + 2, s.y - r); }
  }
  function drawStop(st, selected, bad) {
    const pose = refPose(st.at, st.lane || 0, st.pos);
    if (!pose) return;
    const m = toScreen(stopMarker(pose));
    const tram = lanesOf(st.at)[st.lane || 0] && lanesOf(st.at)[st.lane || 0].type === "tram";
    ctx.fillStyle = tram ? "#ffd24d" : "#ff9d4d";
    ctx.fillRect(m.x - 7, m.y - 7, 14, 14);
    ctx.lineWidth = 2; ctx.strokeStyle = bad ? "#ff5a5a" : selected ? "#5aa9ff" : "#1e2024";
    ctx.strokeRect(m.x - 7, m.y - 7, 14, 14);
    ctx.fillStyle = "#1e2024"; ctx.font = "bold 10px system-ui"; ctx.fillText(tram ? "T" : "B", m.x - 3.5, m.y + 3.5);
    if (cam.scale > 1.5) { ctx.fillStyle = "#c9ced6"; ctx.font = "11px system-ui"; ctx.fillText(st.name || st.id, m.x + 10, m.y + 4); }
  }
  const LINE_COLOURS = ["#ff9d4d", "#ffd24d", "#e06bd6", "#4de0d0", "#a0e05a", "#ff6b6b"];
  function drawLine(l, i, selected, bad) {
    const col = bad ? "#ff5a5a" : LINE_COLOURS[i % LINE_COLOURS.length];
    ctx.save();
    ctx.globalAlpha = selected || bad ? 1 : 0.6;
    for (const ref of l.route) {
      const r = roadById(ref.road), g = r && geo(r);
      if (!g) continue;
      const lanes = lanesOf(ref);
      const k = Math.max(0, lanes.findIndex((x) => allows(x, l.class)));
      const band = g.bands.findIndex((b) => b.dir === dirOf(ref) && b.k === k);
      if (band < 0) continue;
      path(lanePts(g)[band]);
      ctx.lineWidth = selected ? 4 : 2.5;
      ctx.strokeStyle = col;
      ctx.setLineDash([10, 5]);
      ctx.stroke();
    }
    ctx.setLineDash([]);
    ctx.restore();
  }
  function drawRail(r, selected, bad) {
    const pts = r.points.map(P);
    if (pts.length < 2) return;
    for (const off of [-2, 2]) {
      path(offsetPts(pts, off));
      ctx.lineWidth = Math.max(1, 1.4 * cam.scale);
      ctx.strokeStyle = bad ? "#ff5a5a" : selected ? "#5aa9ff" : "#6f7d93";
      ctx.setLineDash([8, 4]);
      ctx.stroke();
    }
    ctx.setLineDash([]);
    const L = polyLen(pts);
    for (const st of r.stations || []) {
      const s = toScreen(pointAt(pts, st.pos * L).p);
      ctx.beginPath(); ctx.arc(s.x, s.y, 7, 0, Math.PI * 2);
      ctx.fillStyle = "#e4e6ea"; ctx.fill(); ctx.lineWidth = 3; ctx.strokeStyle = "#3a6ad1"; ctx.stroke();
      if (cam.scale > 0.6) { ctx.fillStyle = "#c9ced6"; ctx.font = "11px system-ui"; ctx.fillText(st.name || "", s.x + 9, s.y - 8); }
    }
    const s0 = toScreen(pts[0]);
    ctx.fillStyle = "#9fb4d8"; ctx.font = "bold 12px system-ui"; ctx.fillText(r.name || "rail", s0.x + 6, s0.y + 16);
  }
  function drawFlow(f, selected, bad, label) {
    const q = flowCurve(f);
    if (!q) return;
    ctx.beginPath();
    let s = toScreen(q.a); ctx.moveTo(s.x, s.y);
    for (let t = 0.05; t <= 1.0001; t += 0.05) { s = toScreen(bez(q, t)); ctx.lineTo(s.x, s.y); }
    ctx.lineWidth = selected ? 3 : 1.5;
    ctx.strokeStyle = bad ? "#ff5a5a" : selected ? "#5aa9ff" : colourOf(f.class);
    const focus = selected || bad || tool === "flow";
    ctx.globalAlpha = focus ? 1 : 0.3;
    ctx.setLineDash([5, 4]); ctx.stroke(); ctx.setLineDash([]);
    const e = toScreen(q.b), p = toScreen(bez(q, 0.95));
    const a = Math.atan2(e.y - p.y, e.x - p.x);
    ctx.fillStyle = ctx.strokeStyle;
    ctx.beginPath(); ctx.moveTo(e.x, e.y); ctx.lineTo(e.x - 9 * Math.cos(a - 0.4), e.y - 9 * Math.sin(a - 0.4)); ctx.lineTo(e.x - 9 * Math.cos(a + 0.4), e.y - 9 * Math.sin(a + 0.4)); ctx.fill();
    const m = toScreen(bez(q, 0.5));
    if (focus) { ctx.font = "11px system-ui"; ctx.fillText(`${f.class || "car"} ${label}`, m.x + 4, m.y - 4); }
    ctx.globalAlpha = 1;
  }
  function drawPed(f, selected, bad, label) {
    const a = toScreen(P(f.from)), b = toScreen(P(f.to));
    const focus = selected || bad || tool === "ped";
    ctx.globalAlpha = focus ? 1 : 0.45;
    ctx.strokeStyle = bad ? "#ff5a5a" : selected ? "#5aa9ff" : "#e06bd6";
    ctx.lineWidth = selected ? 3 : 1.5;
    ctx.setLineDash([2, 4]);
    ctx.beginPath(); ctx.moveTo(a.x, a.y); ctx.lineTo(b.x, b.y); ctx.stroke();
    ctx.setLineDash([]);
    ctx.fillStyle = ctx.strokeStyle;
    for (const p of [a, b]) { ctx.beginPath(); ctx.arc(p.x, p.y, 5, 0, Math.PI * 2); ctx.fill(); }
    ctx.beginPath(); ctx.arc(b.x, b.y, 9, 0, Math.PI * 2); ctx.stroke();
    if (focus) { ctx.font = "11px system-ui"; ctx.fillText(`🚶 ${label}`, (a.x + b.x) / 2 + 4, (a.y + b.y) / 2 - 4); }
    ctx.globalAlpha = 1;
  }
  function drawVehicle(v, selected, bad) {
    const pose = refPose(v.at, v.lane || 0, v.pos);
    if (!pose) return;
    const [l, w] = sizeOf(v.class);
    const c = toScreen(sub(pose.p, mul(pose.dir, l / 2)));
    const a = Math.atan2(-pose.dir.y, pose.dir.x);
    const L = Math.max(6, l * cam.scale), Wd = Math.max(3, w * cam.scale);
    ctx.save(); ctx.translate(c.x, c.y); ctx.rotate(a);
    ctx.fillStyle = colourOf(v.class);
    ctx.fillRect(-L / 2, -Wd / 2, L, Wd);
    ctx.fillStyle = "#fff"; ctx.fillRect(L / 2 - Math.max(1.5, L * 0.12), -Wd / 2, Math.max(1.5, L * 0.12), Wd);
    if (selected || bad) { ctx.lineWidth = 2; ctx.strokeStyle = bad ? "#ff5a5a" : "#ffffff"; ctx.strokeRect(-L / 2 - 2, -Wd / 2 - 2, L + 4, Wd + 4); }
    ctx.restore();
    if (v.to && selected) {
      const t = refPose(v.to, 0, 0.9);
      if (t) { const s = toScreen(t.p); ctx.strokeStyle = "#ffffff"; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.moveTo(c.x, c.y); ctx.lineTo(s.x, s.y); ctx.stroke(); ctx.setLineDash([]); }
    }
  }
  function drawSnapPoints(view) {
    if (opt.drawMode !== "grid" || cam.scale < 0.4) return;
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = "rgba(255,255,255,.75)";
    ctx.fillStyle = "rgba(30,32,36,.85)";
    for (const r of S.roads) {
      const g = geo(r);
      if (!g || !boxesMeet(g.box, view)) continue;
      for (const p of roadSnapPoints(r)) {
        const s = toScreen(p);
        ctx.beginPath(); ctx.arc(s.x, s.y, 3.5, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
      }
    }
    if (hover && !(ptr && ptr.moved)) {
      const t = roadTarget(hover);
      const s = toScreen(t.p);
      ctx.beginPath(); ctx.arc(s.x, s.y, 7, 0, Math.PI * 2);
      ctx.strokeStyle = "#5aa9ff"; ctx.lineWidth = 2; ctx.stroke();
    }
  }
  function drawDraft() {
    ctx.strokeStyle = "#5aa9ff"; ctx.lineWidth = 2; ctx.setLineDash([6, 4]);
    if (ptr && ptr.kind === "sketch") { path(ptr.pts); ctx.setLineDash([]); ctx.lineWidth = 3; ctx.stroke(); }
    if (!draft || !hover) { ctx.setLineDash([]); return; }
    if (draft.tool === "road") {
      const a = nodeById(draft.from);
      if (a) {
        const end = roadTarget(hover).p;
        const line = [V(a.x, a.y), ...(draft.shape || []).map(P), end];
        path(line); ctx.stroke();
        const e = toScreen(end);
        ctx.fillStyle = "#5aa9ff"; ctx.font = "11px system-ui"; const L = polyLen(line), t = roadTarget(hover);
        const need = opt.level === "ground" ? 0 : liftLength(a.z, t.node ? t.node.z : t.point && opt.stayUp ? deckHeight() : 0);
        ctx.fillText(L.toFixed(0) + " m" + (L < need ? ` (this ${opt.level} needs ${Math.ceil(need)} m)` : ""), e.x + 8, e.y - 8);
        for (const q of draft.shape || []) { const s = toScreen(P(q)); ctx.fillRect(s.x - 3, s.y - 3, 6, 6); }
      }
    } else if (draft.tool === "flow" || draft.tool === "ped") {
      const q = draft.tool === "flow" ? refPose(draft.from, 0, 0.15) : { p: P(draft.from) };
      if (q) {
        const s = toScreen(q.p), e = toScreen(hover);
        ctx.beginPath(); ctx.moveTo(s.x, s.y); ctx.lineTo(e.x, e.y); ctx.stroke();
      }
    } else if (draft.tool === "rail") {
      path([...draft.points.map(P), snapPt(hover)]); ctx.stroke();
    } else if (draft.tool === "line") {
      ctx.setLineDash([]);
      ctx.lineWidth = 4;
      for (const ref of draft.route) { const r = roadById(ref.road); if (!r) continue; const b = laneBands(r).find((x) => x.dir === dirOf(ref)); path(offsetPts(roadPts(r), -(b ? b.off : 0))); ctx.stroke(); }
    }
    ctx.setLineDash([]);
  }
  function drawHover() {
    if (!hover || ptr) return;
    let txt = "";
    if (["vehicle", "flow", "stop", "line"].includes(tool) || (tool === "select" && !hitNode(hover))) {
      const h = hitSide(hover, 3);
      if (h) {
        const lane = lanesOf(h.ref)[h.lane];
        if (tool !== "select") {
          const pose = refPose(h.ref, h.lane, h.pos);
          const s = toScreen(pose.p);
          ctx.beginPath(); ctx.arc(s.x, s.y, 5, 0, Math.PI * 2); ctx.strokeStyle = "#5aa9ff"; ctx.lineWidth = 2; ctx.stroke();
        }
        txt = `${refName(h.ref)} · lane ${h.lane} (${laneType(lane).label.toLowerCase()}, ${lane.speed_kmh || laneType(lane).v} km/h) · ${(h.pos * 100).toFixed(0)} %`;
      }
    }
    if (tool === "roundabout") {
      const plan = drawRoundaboutPlan();
      txt = !plan ? "" : plan.error || `Click to make a roundabout: radius ${plan.radius} m, ${plan.legs.length} streets` + (plan.legs.some((l) => !l.road) ? ` (${plan.legs.filter((l) => !l.road).length} free ends).` : ".");
    }
    if (tool === "road") { const n = hitNode(hover); if (n) txt = `node ${n.id} (${n.control || "priority"})`; }
    if (!txt && tool === "road") {
      const building = draft && draft.tool === "road";
      txt = !building
        ? (opt.drawMode === "free"
          ? "Click a node to start a street, or drag from a node or road to draw a curved one. Drag empty ground to move the camera."
          : "Click a node to start a street (or click empty ground or a road dot for a new node). Drag to move the camera.")
        : opt.drawMode === "free"
          ? "Click empty ground to add curve points. Click a node or a road, or press Enter, to end the street. Esc cancels."
          : "Click where the street ends: a grid point, a node or a dot on a road (a dot makes a junction). Drag to move the camera. Esc cancels.";
    }
    $("hint").textContent = txt || (TOOLS.find((t) => t.id === tool) || {}).hint || "";
  }

  // ------------------------------------------------------------ check (wasm)
  // The core runs in Web Workers made from a Blob (so they work from file://).
  // Checks use one long-lived worker, so a slow check does not stop drawing.
  let wasm = null; // { module } compiled once, shared with the workers
  let wasmError = null;
  function wasmBytes() {
    const b64 = window.TRAFFIC_WASM_BASE64;
    if (typeof b64 !== "string") return null;
    const bin = atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  async function initWasm() {
    const bytes = wasmBytes();
    if (!bytes) return;
    try {
      wasm = { module: await WebAssembly.compile(bytes) };
    } catch (e) {
      console.error(e);
      wasm = null;
      wasmError = String((e && e.message) || e);
    }
  }
  // Shared by both workers: call an exported function on a UTF-8 string.
  const WORKER_LIB = `
    const enc = new TextEncoder(), dec = new TextDecoder();
    const out = (x) => dec.decode(new Uint8Array(x.memory.buffer, x.tw_out_ptr(), x.tw_out_len()));
    // After a trap: the core's panic message (file, line and text), if any.
    function fault(x, e) {
      let m = "";
      try { if (x && x.tw_panic_len) m = dec.decode(new Uint8Array(x.memory.buffer, x.tw_panic_ptr(), x.tw_panic_len())); } catch (_) { /* no message */ }
      return m || String(e && e.message || e);
    }
    function call(x, fn, text) {
      const b = enc.encode(text);
      const p = x.tw_alloc(b.length);
      new Uint8Array(x.memory.buffer, p, b.length).set(b);
      const code = x[fn](p, b.length);
      return { code, out: out(x) };
    }`;
  function makeWorker(body) {
    const url = URL.createObjectURL(new Blob([WORKER_LIB + body], { type: "text/javascript" }));
    const w = new Worker(url);
    // Not at once: some browsers (older Safari) load the script after the constructor returns.
    setTimeout(() => URL.revokeObjectURL(url), 10000);
    return w;
  }
  function checkWorkerSource() {
    return `
    let x = null;
    onmessage = async (ev) => {
      const { seq, module, text, network } = ev.data;
      try {
        // A trap leaves an instance unusable, so make a new one after an error.
        if (!x) x = (await WebAssembly.instantiate(module, {})).exports;
        const report = JSON.parse(call(x, "tw_check", text).out);
        let net = null;
        if (network && report.ok) { const n = call(x, "tw_network", text); if (n.code === 0) net = JSON.parse(n.out); }
        postMessage({ seq, report, network: net });
      } catch (e) { postMessage({ seq, error: fault(x, e) }); x = null; }
    };`;
  }
  // One check at a time; while one runs, only the newest request waits.
  const chk = { worker: null, busy: false, seq: 0, waiting: null, lastKey: null, resolvers: [] };
  function runCheck() {
    const st = $("checkState");
    if (!wasm) {
      $("runBtn").disabled = $("liveBtn").disabled = true;
      if (window.TRAFFIC_WASM_MISSING) st.innerHTML = 'The core is not built, so the editor cannot check or run. Run <code>editor/build.sh</code>, or use <code>cargo run -p traffic-scenario --bin scenario -- check file.json</code>.';
      // The browser's error text is not HTML.
      else st.textContent = wasmError ? "This browser or page does not allow WebAssembly (" + wasmError + "), so the editor cannot check or run. You can still draw and save." : "Loading the core…";
      return Promise.resolve();
    }
    const network = $("optBuilt").checked;
    const req = { text: snapshot(), network };
    req.key = (network ? "n" : "c") + req.text;
    // Same scenario as the last finished check: no new check, but draw, because
    // the result can be shown again (built lanes turned off and on).
    if (req.key === chk.lastKey && !chk.busy) { draw(); return Promise.resolve(); }
    const done = new Promise((res) => chk.resolvers.push(res));
    // The check that runs now is for this scenario: wait for it.
    if (chk.busy && req.key === chk.current.key) { chk.waiting = null; return done; }
    chk.waiting = req;
    if (!chk.busy) sendCheck();
    else st.innerHTML = '<span class="muted">Checking…</span>';
    return done;
  }
  function sendCheck() {
    const req = chk.waiting;
    chk.waiting = null;
    if (!chk.worker) {
      chk.worker = makeWorker(checkWorkerSource());
      chk.worker.onmessage = (ev) => checkDone(ev.data);
      chk.worker.onerror = (e) => { e.preventDefault(); chk.worker.terminate(); chk.worker = null; checkDone({ seq: chk.seq, error: e.message || "worker error" }); };
    }
    chk.busy = true;
    chk.seq++;
    chk.current = req;
    chk.worker.postMessage({ seq: chk.seq, module: wasm.module, text: req.text, network: req.network });
  }
  function checkDone(m) {
    if (m.seq !== chk.seq) return;
    chk.busy = false;
    const req = chk.current;
    if (chk.waiting) { sendCheck(); return; } // the scenario changed: this result is old
    if (m.error) {
      problems = [{ severity: "error", path: "", message: "The core stopped with an internal error: " + m.error + ". This is a core fault; please report the scenario file." }];
      problemsText = req.text;
      built = null; // the lanes of an older version
      chk.lastKey = null;
    } else {
      problems = m.report.problems;
      problemsText = req.text;
      built = m.network;
      chk.lastKey = req.key;
    }
    renderProblems();
    draw();
    const rs = chk.resolvers.splice(0);
    for (const r of rs) r();
  }
  function renderProblems() {
    const st = $("checkState");
    const errs = problems.filter((p) => p.severity === "error").length;
    const warns = problems.length - errs;
    st.innerHTML = errs ? `<span class="bad">${errs} error(s)</span>${warns ? `, <span class="warn">${warns} warning(s)</span>` : ""}`
      : warns ? `<span class="ok">Runs.</span> <span class="warn">${warns} warning(s)</span>` : '<span class="ok">No problems found. The scenario runs.</span>';
    const box = $("problems");
    box.innerHTML = "";
    box.classList.toggle("stale", problems.length > 0 && problemsText !== snapshot());
    for (const p of problems) {
      const b = document.createElement("button");
      b.className = p.severity === "error" ? "bad" : "warn";
      b.textContent = (p.path ? p.path + ": " : "") + p.message;
      b.onclick = () => { const s = selOfPath(p.path); if (s) { sel = s; focusSel(); renderSide(); draw(); } };
      box.appendChild(b);
    }
    $("runBtn").disabled = $("liveBtn").disabled = !!errs || !wasm;
  }
  const PATH_TYPES = { nodes: "node", roads: "road", vehicles: "vehicle", flows: "flow", trips: "trip", pedestrian_flows: "pedflow",
    pedestrian_trips: "pedtrip", stops: "stop", lines: "line", rail_lines: "rail" };
  function selOfPath(path) {
    const m = /^(\w+)\[(\d+)\]/.exec(path || "");
    if (!m || !PATH_TYPES[m[1]]) return null;
    return { type: PATH_TYPES[m[1]], i: +m[2] };
  }
  function badObjects() {
    const s = new Set();
    for (const p of problems) {
      if (p.severity !== "error") continue;
      const m = /^(\w+)\[(\d+)\]/.exec(p.path || "");
      if (m) s.add(m[1] + ":" + m[2]);
      // Core build errors name roads in the message.
      const q = /road "([^"]+)"/.exec(p.message);
      if (q) { const i = roadIndex(q[1]); if (i >= 0) s.add("roads:" + i); }
    }
    return s;
  }
  function selCentre(s) {
    const o = objectOf(s);
    if (!o) return null;
    switch (s.type) {
      case "node": return V(o.x, o.y);
      case "road": { const p = roadPts(o); return p.length ? pointAt(p, polyLen(p) / 2).p : null; }
      case "vehicle": case "stop": { const q = refPose(o.at, o.lane || 0, o.pos); return q && q.p; }
      case "flow": case "trip": { const q = flowCurve(o); return q && bez(q, 0.5); }
      case "pedflow": case "pedtrip": return mul(add(P(o.from), P(o.to)), 0.5);
      case "line": { const r = roadById(o.route[0] && o.route[0].road); const n = r && nodeById(r.from); return n ? V(n.x, n.y) : null; }
      case "rail": return o.points.length ? P(o.points[0]) : null;
    }
    return null;
  }
  function focusSel() {
    const c = selCentre(sel);
    if (!c) return;
    const s = toScreen(c);
    if (s.x < 40 || s.y < 40 || s.x > canvas.clientWidth - 40 || s.y > canvas.clientHeight - 40) { cam.x = c.x; cam.y = c.y; }
  }

  // ------------------------------------------------------------ side panel
  function h(tag, attrs, ...kids) {
    const e = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs || {})) {
      if (k.startsWith("on")) e.addEventListener(k.slice(2), v);
      else if (k === "class") e.className = v;
      else if (v === true) e.setAttribute(k, "");
      else if (v !== false && v != null) e.setAttribute(k, v);
    }
    for (const c of kids) if (c != null) e.append(c);
    return e;
  }
  function row(label, ...inputs) { return h("div", { class: "row" }, h("label", {}, label), ...inputs); }
  function selectEl(value, options, onchange) {
    const s = h("select", { onchange: (e) => onchange(e.target.value) });
    for (const [v, t] of options) { const o = h("option", { value: v }, t); if (v === value) o.selected = true; s.append(o); }
    return s;
  }
  // Numeric field. `set(v)` gets a number or null (empty field).
  function num(value, set, attrs = {}) {
    return h("input", { type: "number", value: value == null ? "" : value, step: "any", ...attrs,
      onchange: (e) => { const t = e.target.value.trim(); edit(() => set(t === "" ? null : +t)); } });
  }
  function text(value, set) { return h("input", { type: "text", value: value || "", onchange: (e) => edit(() => set(e.target.value)) }); }
  function check(value, set, label) { return h("label", {}, h("input", { type: "checkbox", checked: !!value, onchange: (e) => edit(() => set(e.target.checked)) }), label); }
  const refOptions = (cls) => {
    const out = [["", "(end of its own road)"]];
    for (const r of S.roads) for (const d of ["forward", "backward"]) {
      const ref = { road: r.id, dir: d };
      if (lanesOf(ref).length && (!cls || refAllows(ref, cls))) out.push([r.id + "|" + d, refName(ref)]);
    }
    return out;
  };
  const parseRef = (v) => { if (!v) return null; const [road, dir] = v.split("|"); return { road, dir }; };
  // Options plus the current reference when the list lacks it (a class that
  // cannot use it, or a road that is gone), so that the field shows the truth.
  const withRef = (opts, ref) => {
    const v = ref.road + "|" + dirOf(ref);
    return opts.some((o) => o[0] === v) ? opts : [...opts, [v, refName(ref) + " (not usable)"]];
  };
  const classOptions = (list = CLASSES) => list.map((c) => [c, c]);
  // The class list for an object, with its class added when the class does not exist.
  const classesFor = (c) => (CLASS_SIZE[c] ? classOptions() : [...classOptions(), [c, c + " (not a class)"]]);

  function renderSide() {
    const box = $("props");
    box.innerHTML = "";
    box.append(...toolPanel());
    const o = objectOf(sel);
    if (o) box.append(...selPanel(sel, o));
    else if (tool === "select") box.append(...scenarioPanel());
    renderLists();
  }
  function toolPanel() {
    const t = TOOLS.find((x) => x.id === tool);
    const out = [h("h2", {}, t.name + " tool"), h("div", { class: "muted" }, t.hint)];
    const o = (k, v) => { opt[k] = v; };
    switch (tool) {
      case "road":
        out.push(row("Road type", selectEl(opt.template, Object.entries(TEMPLATES).map(([k, v]) => [k, v.label]), (v) => o("template", v))));
        out.push(row("Speed km/h", h("input", { type: "number", value: opt.speedOverride, placeholder: "preset", onchange: (e) => o("speedOverride", e.target.value) })));
        out.push(row("Level", selectEl(opt.level, [["ground", "On the ground"], ["bridge", "Bridge"], ["tunnel", "Tunnel"]], (v) => { o("level", v); renderSide(); draw(); })));
        if (opt.level !== "ground") {
          out.push(row(opt.level === "bridge" ? "Height m" : "Depth m", h("input", { type: "number", min: 5, max: 30, step: 1, value: opt.height,
            onchange: (e) => { opt.height = Math.min(30, Math.max(5, Math.abs(+e.target.value) || 5)); renderSide(); draw(); } })));
          out.push(h("label", {}, h("input", { type: "checkbox", checked: opt.stayUp, onchange: (e) => { opt.stayUp = e.target.checked; draw(); } }), "A new end stays at this height"));
          out.push(h("div", { class: "muted" }, `The street gets a ramp of ${Math.round(Math.abs(opt.height) / RAMP_GRADE)} m at each end that is on the ground. It gets no junction with the streets ${opt.level === "bridge" ? "below" : "above"} it.`));
        }
        out.push(row("Drawing", selectEl(opt.drawMode, [["grid", "Grid snap"], ["free", "Free form"]], (v) => { setDrawMode(v); })));
        if (opt.drawMode === "grid") {
          out.push(row("Road snap every", h("input", { type: "number", min: 1, step: 1, value: opt.snapCells,
            onchange: (e) => { opt.snapCells = Math.max(1, Math.round(+e.target.value || 4)); saveDrawOpt(); renderSide(); draw(); } }),
            h("span", { class: "muted" }, `cells (${opt.snapCells * CELL} m)`)));
          out.push(h("div", { class: "muted" }, `Clicks snap to the ${CELL} m grid, to nodes, and to the dots along roads. A click on a dot makes a junction there.`));
        } else {
          out.push(h("div", { class: "muted" }, "Drag to draw a curved road. Or click to start, click empty ground to add curve points, and click a node or a road (or press Enter) to end it. No grid snap."));
        }
        if (draft && draft.tool === "road") out.push(h("div", { class: "row" },
          draft.shape && draft.shape.length ? h("button", { onclick: () => { finishDraft(); renderSide(); } }, "Finish road (Enter)") : null,
          h("button", { onclick: cancelRoad }, "Cancel (Esc)")));
        break;
      case "roundabout":
        out.push(row("Radius m", h("input", { type: "number", min: MIN_RING, max: MAX_RING, step: 5, value: opt.ringRadius,
          onchange: (e) => { opt.ringRadius = Math.min(MAX_RING, Math.max(MIN_RING, +e.target.value || 40)); renderSide(); draw(); } })));
        out.push(row("Streets", selectEl(String(opt.ringLegs), [3, 4, 5, 6].map((k) => [String(k), String(k)]), (v) => { opt.ringLegs = +v; draw(); })));
        out.push(h("label", {}, h("input", { type: "checkbox", checked: opt.ringTrucks, onchange: (e) => { opt.ringTrucks = e.target.checked; draw(); } }), "Room for trucks and buses (a larger ring)"));
        out.push(h("div", { class: "muted" }, "Where the junction has fewer streets, the roundabout gets free ends: join a street to them with the Road tool. The ring has one lane. Vehicles on the ring go first. The radius grows when the streets need more room."));
        break;
      case "grid": {
        const n = (k, min, max) => h("input", { type: "number", min, max, value: opt[k],
          onchange: (e) => { opt[k] = Math.round(Math.min(max, Math.max(min, +e.target.value || 0))); renderSide(); draw(); } });
        out.push(row("Blocks", n("gridX", 1, 20), h("span", {}, "×"), n("gridY", 1, 20)));
        out.push(row("Block size m", n("gridW", 40, 1000), h("span", {}, "×"), n("gridD", 40, 1000)));
        out.push(row("Angle °", n("gridAngle", -90, 90)));
        out.push(row("Outer ends m", n("gridStub", 0, 500)));
        out.push(row("Street type", selectEl(opt.template, Object.entries(TEMPLATES).map(([k, v]) => [k, v.label]), (v) => { o("template", v); draw(); })));
        out.push(row("Avenue every", n("gridMain", 0, 20), h("span", { class: "muted" }, "streets (0: none)")));
        out.push(row("Junctions", selectEl(opt.gridControl, [["auto", "Signals on avenues, else stop signs"], ["signal", "Traffic signals"], ["all_way_stop", "All-way stop"], ["priority", "Priority (signs)"]], (v) => o("gridControl", v))));
        out.push(h("div", { class: "muted" }, "The outer ends are where vehicles come in and go out. For traffic, use the Flow tool: \"Add flows between all road ends\"."));
        break;
      }
      case "area": out.push(...areaPanel()); break;
      case "vehicle":
        out.push(row("Class", selectEl(opt.vclass, classOptions(), (v) => o("vclass", v))));
        out.push(row("Speed km/h", h("input", { type: "number", value: opt.vspeed, onchange: (e) => o("vspeed", e.target.value) })));
        break;
      case "flow":
        out.push(row("Class", selectEl(opt.fclass, classOptions(), (v) => o("fclass", v))));
        out.push(row("Vehicles/h", h("input", { type: "number", value: opt.frate, onchange: (e) => o("frate", e.target.value) })));
        out.push(h("div", { class: "row" }, h("button", { onclick: () => autoDemand(opt.fclass, +opt.frate || 0) }, "Add flows between all road ends"),
          h("span", { class: "muted" }, "Each entry sends the rate above, shared over all exits.")));
        if (draft) out.push(h("div", { class: "warn" }, "Now click where they leave."), h("button", { onclick: () => { draft = null; renderSide(); draw(); } }, "Cancel"));
        break;
      case "ped":
        out.push(row("People/h", h("input", { type: "number", value: opt.prate, onchange: (e) => o("prate", e.target.value) })));
        out.push(h("label", {}, h("input", { type: "checkbox", checked: opt.ptrip, onchange: (e) => o("ptrip", e.target.checked) }), "One person at time 0 instead of a flow"));
        out.push(h("div", { class: "muted" }, "Points snap to the nearest sidewalk end within 40 m. Roads need sidewalks; junctions need crossings to cross."));
        break;
      case "line":
        out.push(row("Class", selectEl(opt.lclass, [["bus", "bus"], ["tram", "tram"]], (v) => o("lclass", v))));
        out.push(row("Headway s", h("input", { type: "number", value: opt.headway, onchange: (e) => o("headway", e.target.value) })));
        out.push(row("Passengers/h", h("input", { type: "number", value: opt.ldemand, onchange: (e) => o("ldemand", e.target.value), title: "at each stop" })));
        if (draft && draft.route.length) {
          out.push(h("div", {}, `${draft.route.length} road(s): ` + draft.route.map(refName).join(" → ")));
          out.push(h("div", { class: "row" }, h("button", { onclick: finishDraft }, "Finish line (Enter)"), h("button", { onclick: () => { draft = null; renderSide(); draw(); } }, "Cancel")));
        }
        break;
      case "rail":
        if (draft && draft.points.length) out.push(h("div", { class: "row" }, h("button", { onclick: finishDraft, disabled: draft.points.length < 2 }, "Finish rail line (Enter)"), h("button", { onclick: () => { draft = null; renderSide(); draw(); } }, "Cancel")));
        break;
    }
    return out;
  }
  function scenarioPanel() {
    return [
      h("h2", {}, "Scenario"),
      row("Name", text(S.name, (v) => (S.name = v))),
      row("Seed", num(S.seed, (v) => (S.seed = Math.min(Number.MAX_SAFE_INTEGER, Math.max(0, Math.round(v || 0)))), { step: 1, min: 0, max: Number.MAX_SAFE_INTEGER })),
      row("Record (s)", num(S.duration, (v) => (S.duration = v || 0), { min: 1 })),
      row("Warm-up (s)", num(S.warm_up, (v) => (S.warm_up = v || 0), { min: 0 })),
      row("Frame step (s)", num(S.frame_interval, (v) => (S.frame_interval = v || 0.5), { min: 0.25 })),
      h("div", { class: "muted" }, `${S.nodes.length} nodes, ${S.roads.length} roads, ${S.flows.length} flows, ${S.vehicles.length} vehicles, ${S.pedestrian_flows.length} walking flows, ${S.stops.length} stops, ${S.lines.length} lines, ${S.rail_lines.length} rail lines.`),
      ...osmPanel(),
    ];
  }
  function laneEditor(r, side) {
    const lanes = r[side];
    const out = [];
    lanes.forEach((l, k) => {
      out.push(h("div", { class: "lane" },
        h("span", { class: "muted", title: k === 0 ? "kerb lane" : "" }, k + (k === 0 ? "·kerb" : "")),
        selectEl(l.type || "road", Object.entries(LANE_TYPES).map(([t, v]) => [t, v.label]), (v) => edit(() => { l.type = v; })),
        h("input", { type: "number", value: l.speed_kmh || "", placeholder: laneType(l).v, title: "speed km/h", onchange: (e) => edit(() => { const v = +e.target.value; if (v > 0) l.speed_kmh = v; else delete l.speed_kmh; }) }),
        h("input", { type: "number", value: l.width || "", placeholder: laneType(l).w, title: "width m", step: "0.05", onchange: (e) => edit(() => { const v = +e.target.value; if (v > 0) l.width = v; else delete l.width; }) }),
        h("button", { title: "Remove lane", onclick: () => edit(() => removeLane(r, side, k)), disabled: side === "forward" && lanes.length === 1 }, "×")));
    });
    out.push(h("button", { onclick: () => edit(() => lanes.push({ type: "road" })) }, "+ lane"));
    return out;
  }
  function selPanel(s, o) {
    const del = h("button", { class: "danger", onclick: deleteSelection }, "Delete (Del)");
    switch (s.type) {
      case "node": {
        const ends = S.roads.filter((r) => r.from === o.id || r.to === o.id).length;
        const out = [h("h2", {}, `Node ${o.id}`), h("div", { class: "muted" }, ends <= 1 ? "Road end: vehicles enter and leave here." : `Junction of ${ends} roads.`),
          row("Control", selectEl(o.control || "priority", [["priority", "Priority (signs)"], ["signal", "Traffic signals"], ["all_way_stop", "All-way stop"], ["uncontrolled", "Uncontrolled (kerb side first)"], ["roundabout", "Roundabout node"]],
            (v) => edit(() => { o.control = v; if (v !== "signal") { delete o.signal; if (o.crossings === "signal") o.crossings = "zebra"; } }))),
        ];
        if (o.control === "signal") {
          const sg = o.signal || { mode: "actuated", passage_time: 3 };
          out.push(row("Signal mode", selectEl(sg.mode, [["actuated", "Actuated"], ["fixed_time", "Fixed time"], ["max_pressure", "Max-pressure"]],
            (v) => edit(() => { o.signal = v === "actuated" ? { mode: v, passage_time: 3 } : v === "max_pressure" ? { mode: v, decision_interval: 5, threshold: 0 } : { mode: v }; }))));
          if (sg.mode === "actuated") out.push(row("Passage time s", num(sg.passage_time, (v) => (o.signal = { mode: "actuated", passage_time: v || 3 }))));
        }
        out.push(row("Crossings", selectEl(o.crossings || "none", [["none", "None"], ["zebra", "Zebra"], ["signal", "Signalised"], ["uncontrolled", "Unmarked"]], (v) => edit(() => (o.crossings = v)))));
        const turns = ends > 2 ? turnsAt(o) : [];
        if (turns.length) out.push(h("div", { class: "muted" }, "Turns of motor vehicles. Push one to ban it, or to permit it again:"));
        for (const from of new Set(turns.map((t) => t.from))) out.push(row("From " + from, ...turns.filter((t) => t.from === from).map((t) => {
          const ban = turnBan(o.id, from, t.to), way = t.turn > 0.6 ? "↰" : t.turn < -0.6 ? "↱" : "↑";
          return h("button", { class: ban ? "ban" : "", title: `${ban ? "Banned" : "Permitted"}: from ${from} into ${t.to}`,
            onclick: () => edit(() => { if (ban) S.turn_bans = S.turn_bans.filter((q) => q !== turnBan(o.id, from, t.to)); else S.turn_bans.push({ node: o.id, from, to: t.to }); }) }, `${way} ${t.to}`);
        })));
        out.push(row("x, y", num(o.x, (v) => (o.x = v || 0)), num(o.y, (v) => (o.y = v || 0))));
        out.push(row("Height m", num(o.z || 0, (v) => { if (v) o.z = v; else delete o.z; }), h("span", { class: "muted" }, "over the ground; a tunnel is below 0")));
        out.push(del);
        return out;
      }
      case "road": {
        const two = o.backward && o.backward.length > 0;
        return [h("h2", {}, `Road ${o.id}`), h("div", { class: "muted" }, `${o.from} → ${o.to}, ${polyLen(roadPts(o)).toFixed(0)} m. ${two ? "Two-way." : "One-way."}`),
          row("Apply type", selectEl("", [["", "choose…"], ...Object.entries(TEMPLATES).map(([k, v]) => [k, v.label])], (v) => { if (!v) return; edit(() => { const t = templateLanes(v); o.forward = t.forward; o.backward = t.backward; o.sidewalk = t.sidewalk; o.priority = t.priority; }); })),
          h("div", { class: "muted" }, `Forward lanes (${o.from} → ${o.to}): type, km/h, width`), ...laneEditor(o, "forward"),
          h("div", { class: "muted" }, `Backward lanes (${o.to} → ${o.from})${two ? "" : ": none, so the road is one-way"}`), ...laneEditor(o, "backward"),
          row("Sidewalk m", num(o.sidewalk || 0, (v) => (o.sidewalk = Math.max(0, v || 0)), { min: 0, step: 0.5 })),
          row("Priority", num(o.priority || 0, (v) => (o.priority = Math.round(v || 0)), { step: 1 }), h("span", { class: "muted" }, "higher = major road")),
          row("Sign at " + o.to, selectEl(o.sign_forward || "yield", [["yield", "Yield"], ["stop", "Stop"], ["none", "None"]], (v) => edit(() => (o.sign_forward = v)))),
          two ? row("Sign at " + o.from, selectEl(o.sign_backward || "yield", [["yield", "Yield"], ["stop", "Stop"], ["none", "None"]], (v) => edit(() => (o.sign_backward = v)))) : null,
          h("div", { class: "row" },
            h("button", { onclick: () => edit(() => { o.shape = o.shape || []; const pts = roadPts(o); let best = 0, bl = 0; for (let k = 1; k < pts.length; k++) { const d = dist(pts[k - 1], pts[k]); if (d > bl) { bl = d; best = k; } } const m = mul(add(pts[best - 1], pts[best]), 0.5); o.shape.splice(best - 1, 0, [round(m.x), round(m.y)]); }) }, "Add bend point"),
            (o.shape || []).length ? h("button", { onclick: () => edit(() => delete o.shape) }, "Straighten") : null,
            h("button", { title: "Swap from and to (lanes swap too)", onclick: () => edit(() => reverseRoad(o)) }, "Reverse")),
          del];
      }
      case "vehicle":
        return [h("h2", {}, `Vehicle ${s.i + 1}`),
          row("Class", selectEl(o.class || "car", classesFor(o.class || "car"), (v) => edit(() => (o.class = v)))),
          row("On", h("span", {}, `${refName(o.at)}, lane ${o.lane || 0}`)),
          row("Position", num(o.pos, (v) => (o.pos = Math.min(1, Math.max(0, v || 0))), { min: 0, max: 1, step: 0.01 })),
          row("Speed km/h", num(o.speed_kmh || 0, (v) => (o.speed_kmh = Math.max(0, v || 0)), { min: 0 })),
          row("Goes to", selectEl(o.to ? o.to.road + "|" + dirOf(o.to) : "", o.to ? withRef(refOptions(o.class || "car"), o.to) : refOptions(o.class || "car"), (v) => edit(() => { const r = parseRef(v); if (r) o.to = r; else delete o.to; }))),
          h("div", { class: "muted" }, "Drag the vehicle to move it."), del];
      case "flow": case "trip":
        return [h("h2", {}, s.type === "flow" ? `Flow ${s.i + 1}` : `Trip ${s.i + 1}`),
          row("Class", selectEl(o.class || "car", classesFor(o.class || "car"), (v) => edit(() => (o.class = v)))),
          row("From", selectEl(o.from.road + "|" + dirOf(o.from), withRef(refOptions(o.class || "car").slice(1), o.from), (v) => edit(() => (o.from = parseRef(v))))),
          row("To", selectEl(o.to.road + "|" + dirOf(o.to), withRef(refOptions(o.class || "car").slice(1), o.to), (v) => edit(() => (o.to = parseRef(v))))),
          s.type === "flow" ? row("Vehicles/h", num(o.per_hour, (v) => (o.per_hour = Math.max(0, v || 0)), { min: 0 })) : row("Depart s", num(o.depart || 0, (v) => (o.depart = Math.max(0, v || 0)))),
          s.type === "flow" ? row("Start, end s", num(o.start || 0, (v) => (o.start = Math.max(0, v || 0))), num(o.end, (v) => { if (v == null) delete o.end; else o.end = v; }, { placeholder: "run end" })) : null,
          del];
      case "pedflow": case "pedtrip":
        return [h("h2", {}, s.type === "pedflow" ? `Walking flow ${s.i + 1}` : `Walking trip ${s.i + 1}`),
          s.type === "pedflow" ? row("People/h", num(o.per_hour, (v) => (o.per_hour = Math.max(0, v || 0)), { min: 0 })) : row("Depart s", num(o.depart || 0, (v) => (o.depart = Math.max(0, v || 0)))),
          s.type === "pedflow" ? row("Start, end s", num(o.start || 0, (v) => (o.start = Math.max(0, v || 0))), num(o.end, (v) => { if (v == null) delete o.end; else o.end = v; }, { placeholder: "run end" })) : null,
          h("div", { class: "muted" }, "Drag the end points to move them."), del];
      case "stop": {
        const lanes = lanesOf(o.at);
        return [h("h2", {}, `Stop ${o.id}`), row("Name", text(o.name, (v) => (o.name = v))),
          row("On", h("span", {}, refName(o.at))),
          row("Lane", selectEl(String(o.lane || 0), lanes.map((l, k) => [String(k), `${k}: ${laneType(l).label}`]), (v) => edit(() => (o.lane = +v)))),
          row("Position", num(o.pos, (v) => (o.pos = Math.min(1, Math.max(0, v || 0))), { min: 0, max: 1, step: 0.01 })),
          check(o.bay, (v) => (o.bay = v), "Bus bay (off the lane)"),
          h("div", { class: "muted" }, "Used by: " + (S.lines.filter((l) => l.stops.includes(o.id)).map((l) => l.name).join(", ") || "no line")), del];
      }
      case "line":
        return [h("h2", {}, `Line ${o.name}`), row("Name", text(o.name, (v) => (o.name = v))),
          row("Class", h("span", {}, o.class)),
          row("Headway s", num(o.headway, (v) => (o.headway = v || 0), { min: 10 })),
          row("First at s", num(o.first_departure || 0, (v) => (o.first_departure = Math.max(0, v || 0)))),
          row("Passengers/h", num(o.demand_per_hour || 0, (v) => (o.demand_per_hour = Math.max(0, v || 0))), h("span", { class: "muted" }, "per stop")),
          row("Capacity", num(o.capacity, (v) => { if (v == null) delete o.capacity; else o.capacity = Math.round(v); }, { placeholder: o.class === "tram" ? 200 : 80 })),
          check(o.signal_priority !== false, (v) => (o.signal_priority = v), "Signal priority"),
          h("div", {}, `Route: ${o.route.map(refName).join(" → ")}`),
          h("div", {}, `Stops: ${o.stops.map((id) => (S.stops.find((x) => x.id === id) || {}).name || id).join(", ") || "none"}`),
          h("div", { class: "muted" }, "The last stop is the terminus: passengers only get off there."),
          h("button", { onclick: () => edit(() => (o.stops = stopsOnRoute(o.route, o.class))) }, "Collect stops on the route"), del];
      case "rail":
        return [h("h2", {}, `Rail line ${o.name}`), row("Name", text(o.name, (v) => (o.name = v))),
          row("Speed km/h", num(o.speed_kmh || 60, (v) => (o.speed_kmh = v || 60))),
          row("Trains", num(o.trains == null ? 2 : o.trains, (v) => (o.trains = Math.max(0, Math.round(v || 0))), { step: 1, min: 0 })),
          row("Train length m", num(o.train_length || 75, (v) => (o.train_length = v || 75))),
          row("Signalling", selectEl((o.signalling && o.signalling.type) || "moving_block", [["moving_block", "Moving block (CBTC)"], ["fixed_block", "Fixed block"]],
            (v) => edit(() => (o.signalling = v === "fixed_block" ? { type: v, block_length: 400 } : { type: v })))),
          h("div", { class: "muted" }, `Length ${polyLen(o.points.map(P)).toFixed(0)} m. Trains run out to the last point and back.`),
          ...(o.stations || []).map((st, k) => h("div", { class: "lane" }, text(st.name, (v) => (st.name = v)),
            h("input", { type: "number", value: st.pos, step: 0.01, min: 0, max: 1, title: "position 0–1", onchange: (e) => edit(() => (st.pos = Math.min(1, Math.max(0, +e.target.value)))) }),
            h("button", { onclick: () => edit(() => o.stations.splice(k, 1)) }, "×"))),
          h("div", { class: "muted" }, "Add stations with the Station tool."), del];
    }
    return [];
  }
  function reverseRoad(r) {
    const id = r.id;
    [r.from, r.to] = [r.to, r.from];
    if (r.shape) r.shape.reverse();
    if (r.backward && r.backward.length) {
      [r.forward, r.backward] = [r.backward, r.forward];
      [r.sign_forward, r.sign_backward] = [r.sign_backward, r.sign_forward];
      const flip = (ref) => (ref && ref.road === id ? { road: id, dir: dirOf(ref) === "forward" ? "backward" : "forward" } : ref);
      for (const f of [...S.flows, ...S.trips]) { f.from = flip(f.from); f.to = flip(f.to); }
      for (const v of S.vehicles) { v.at = flip(v.at); if (v.to) v.to = flip(v.to); }
      for (const st of S.stops) st.at = flip(st.at);
      for (const l of S.lines) l.route = l.route.map(flip);
    } else {
      // One-way: traffic now runs the other way; positions mirror.
      for (const o of [...S.vehicles, ...S.stops]) if (o.at.road === id) o.pos = round4(1 - o.pos);
    }
  }
  function renderLists() {
    const box = $("lists");
    box.innerHTML = "";
    const group = (title, type, list, label) => {
      if (!list.length) return;
      box.append(h("div", { class: "muted" }, title));
      list.forEach((o, i) => box.append(h("button", { class: "item" + (sel && sel.type === type && sel.i === i ? " sel" : ""),
        onclick: () => { sel = { type, i }; focusSel(); renderSide(); draw(); } }, label(o, i))));
    };
    group("Vehicle flows", "flow", S.flows, (f) => `${f.class || "car"} ${f.per_hour}/h: ${refName(f.from)} → ${refName(f.to)}`);
    group("Vehicle trips", "trip", S.trips, (f) => `${f.class || "car"} at ${f.depart || 0} s: ${refName(f.from)} → ${refName(f.to)}`);
    group("Walking flows", "pedflow", S.pedestrian_flows, (f) => `${f.per_hour}/h`);
    group("Walking trips", "pedtrip", S.pedestrian_trips, (f) => `at ${f.depart || 0} s`);
    group("Placed vehicles", "vehicle", S.vehicles, (v) => `${v.class || "car"} on ${refName(v.at)}`);
    group("Lines", "line", S.lines, (l) => `${l.name} (${l.class}, every ${l.headway} s, ${l.stops.length} stops)`);
    group("Rail lines", "rail", S.rail_lines, (r) => `${r.name} (${(r.stations || []).length} stations, ${r.trains == null ? 2 : r.trains} trains)`);
    if (!box.children.length) box.append(h("div", { class: "muted" }, "No demand yet. Use the Flow, Walk, Vehicle, Line and Rail tools."));
  }
  function buildTools() {
    const box = $("tools");
    for (const t of TOOLS) {
      const b = h("button", { id: "tool-" + t.id, title: `${t.name} (${t.key.toUpperCase()})`, onclick: () => setTool(t.id) }, h("b", {}, t.icon), t.short || t.name);
      box.append(b);
    }
  }
  function setTool(id) {
    if (draft && tool !== id) finishDraft();
    if (tool !== id) area = null;
    tool = id;
    for (const t of TOOLS) $("tool-" + t.id).classList.toggle("on", t.id === id);
    canvas.style.cursor = id === "select" ? "default" : "crosshair";
    renderSide();
    draw();
  }

  // ------------------------------------------------------------ files
  function download(name, text, type) {
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([text], { type }));
    a.download = name;
    document.body.append(a);
    a.click();
    setTimeout(() => { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
  }
  const fileName = () => String(S.name || "scenario").toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-|-$/g, "") || "scenario";
  function openText(t, name) {
    let s;
    if (window.osmImport && window.osmImport.isOsm(t)) { openOsm(t, name); return; }
    try { s = JSON.parse(t); } catch (e) { toast(`Cannot read ${name}: ${e.message}`, 5000); return; }
    if (s && s.format && s.format !== "traffic-scenario") { toast(`${name} is not a scenario file.`, 5000); return; }
    try { s = normalise(s); } catch (e) { toast(`Cannot open ${name}: ${e.message}.`, 8000); return; }
    const before = snapshot();
    S = s;
    sel = null; draft = null;
    commit(before);
    fit();
    // JavaScript numbers keep integers exactly only up to 2^53 - 1.
    if (!Number.isSafeInteger(S.seed)) toast(`The seed of ${name} is larger than the editor can keep exactly (2^53 - 1); it changes when you save.`, 8000);
  }

  // ------------------------------------------------------------ run and play
  let worker = null;
  let lastRecording = null;
  function runWorkerSource() {
    return `
    onmessage = async (ev) => {
      const { module, text } = ev.data;
      let x = null;
      try {
        x = (await WebAssembly.instantiate(module, {})).exports;
        const start = call(x, "tw_start", text);
        if (start.code !== 0) { postMessage({ kind: "problems", report: JSON.parse(start.out) }); return; }
        const end = x.tw_end_time();
        let t = 0;
        while (t < end - 1e-9) {
          t = x.tw_advance(5);
          if (!(t >= 0)) throw new Error("the run stopped (tw_advance returned " + t + ")");
          postMessage({ kind: "progress", t, end });
        }
        if (x.tw_finish() !== 0) throw new Error(out(x));
        const rec = out(x);
        if (x.tw_summary() !== 0) throw new Error(out(x));
        postMessage({ kind: "done", recording: rec, summary: JSON.parse(out(x)) });
      } catch (e) { postMessage({ kind: "error", message: fault(x, e) }); }
    };`;
  }
  function run() {
    if (!wasm) return toast("The core is not built: run editor/build.sh.", 5000);
    if (worker) worker.terminate();
    worker = makeWorker(runWorkerSource());
    $("runBox").style.display = "flex";
    $("runText").textContent = "Starting…";
    $("runProg").value = 0;
    const t0 = performance.now();
    worker.onmessage = (ev) => {
      const m = ev.data;
      if (m.kind === "progress") { $("runProg").value = m.t / m.end; $("runText").textContent = `Simulating ${m.t.toFixed(0)} of ${m.end.toFixed(0)} s…`; return; }
      stopWorker();
      if (m.kind === "problems") { problems = m.report.problems; problemsText = text; renderProblems(); draw(); toast("The scenario has errors. See Check."); return; }
      if (m.kind === "error") { toast("The core stopped with an internal error: " + m.message, 8000); return; }
      lastRecording = m.recording;
      const s = m.summary;
      $("runSummary").textContent = `${s.vehicles_spawned} vehicles, ${s.pedestrians_spawned} pedestrians, ${s.boardings} boardings, ` +
        `mean trip ${s.mean_travel_time.toFixed(0)} s, ${s.overlap_faults} overlap faults · simulated in ${((performance.now() - t0) / 1000).toFixed(1)} s`;
      showPlay(true);
      window.trafficViewer.load(lastRecording, fileName() + ".jsonl");
      table.open = null;
      showJunctions(s.junctions, S.duration);
    };
    worker.onerror = (e) => { stopWorker(); toast("Run failed: " + e.message, 8000); };
    const text = snapshot();
    worker.postMessage({ module: wasm.module, text });
  }
  function stopWorker() {
    if (worker) worker.terminate();
    worker = null;
    $("runBox").style.display = "none";
  }

  // ------------------------------------------------------------ live run
  // The worker simulates a little ahead of the screen; this page keeps the
  // time and moves the viewer to it (the viewer's own playback stops at the
  // last frame). Playback controls that the viewer owns pause the run.
  const LIVE_DT = 0.5; // s of simulation between frames up to 4x
  const live = { worker: null, on: false, playing: false, shown: 0, last: 0, waiting: 0, ts: null, okAt: 0, behind: false };
  function liveWorkerSource() {
    return `
    let x = null, next = 0; // next: time of the next junction table
    const need = (code) => { if (code !== 0) throw new Error("no live run (" + code + ")"); return out(x); };
    const state = () => ({ frame: need(x.tw_live_frame()), stats: need(x.tw_live_stats()) });
    // Messages that arrive while the module starts wait for it.
    let last = Promise.resolve();
    onmessage = (ev) => { last = last.then(() => handle(ev.data)); };
    async function handle(m) {
      try {
        if (m.cmd === "start") {
          x = (await WebAssembly.instantiate(m.module, {})).exports;
          const start = call(x, "tw_live_start", m.text);
          if (start.code !== 0) { postMessage({ kind: "problems", report: JSON.parse(start.out) }); return; }
          x.tw_live_demand(m.scale);
          const end = x.tw_live_warm_up();
          for (let t = 0; t < end - 1e-9;) { t = x.tw_live_advance(Math.min(5, end - t)); postMessage({ kind: "progress", t, end }); }
          postMessage({ kind: "started", network: need(x.tw_live_network()), ...state() });
        } else if (m.cmd === "demand") {
          x.tw_live_demand(m.scale);
        } else if (m.cmd === "step") {
          const t = x.tw_live_advance(m.seconds);
          postMessage({ kind: "frame", ...state(), junctions: t >= next ? need(x.tw_live_junctions()) : null });
          if (t >= next) next = t + 5;
        }
      } catch (e) { postMessage({ kind: "error", message: fault(x, e) }); }
    }`;
  }
  function runLive() {
    if (!wasm) return toast("The core is not built: run editor/build.sh.", 5000);
    stopLive();
    stopWorker();
    const text = snapshot();
    const w = live.worker = worker = makeWorker(liveWorkerSource());
    $("runBox").style.display = "flex";
    $("runText").textContent = "Starting…";
    $("runProg").value = 0;
    const fail = (msg) => {
      leaveLive();
      toast(msg, 8000);
    };
    w.onmessage = (ev) => {
      if (live.worker !== w) return;
      const m = ev.data;
      if (m.kind === "progress") { $("runProg").value = m.t / m.end; $("runText").textContent = `Warm-up: ${m.t.toFixed(0)} of ${m.end.toFixed(0)} s…`; return; }
      if (m.kind === "problems") { fail("The scenario has errors. See Check."); problems = m.report.problems; problemsText = text; renderProblems(); draw(); return; }
      if (m.kind === "error") { fail("The core stopped with an internal error: " + m.message); return; }
      const f = JSON.parse(m.frame);
      if (m.kind === "started") {
        // From here the Run dialog does not own the worker any more.
        worker = null;
        $("runBox").style.display = "none";
        showPlay(true, true);
        window.trafficViewer.liveStart(JSON.parse(m.network), f, S.name || "Scenario", { keep: 600 });
        table.open = null;
        showJunctions([], 0);
        Object.assign(live, { on: true, playing: true, shown: f.t, waiting: 0, ts: null, okAt: performance.now(), behind: false });
        requestAnimationFrame(liveTick);
      } else {
        live.waiting--;
        window.trafficViewer.livePush(f);
        if (m.junctions) { const j = JSON.parse(m.junctions); showJunctions(j.junctions, j.time); }
      }
      live.last = f.t;
      showLiveStats(JSON.parse(m.stats));
    };
    w.onerror = (e) => { if (live.worker === w) fail("Live run failed: " + e.message); };
    w.postMessage({ cmd: "start", module: wasm.module, text, scale: +$("liveScale").value });
  }
  function stopLive() {
    if (live.worker) live.worker.terminate();
    if (worker === live.worker) worker = null;
    Object.assign(live, { worker: null, on: false, playing: false });
  }
  // Stop a live run or its start; back to the editor when its view is open.
  function leaveLive() {
    stopLive();
    stopWorker();
    if ($("play").classList.contains("live")) showPlay(false);
  }
  function liveTick(ts) {
    if (!live.on) return;
    requestAnimationFrame(liveTick);
    const TV = window.trafficViewer, speed = +$("rate").value || 1;
    if (live.playing) {
      // After a hidden tab or a slow frame, go on from here without a jump.
      if (live.ts != null) live.shown += Math.min(0.25, (ts - live.ts) / 1000) * speed;
      // The start and a single slow step do not count.
      if (live.shown <= live.last + 0.05) live.okAt = ts;
      live.behind = ts - live.okAt > 1000;
      live.shown = Math.min(live.shown, live.last);
      TV.seek(live.shown);
    } else live.shown = TV.time; // the step buttons and the scrub bar move the time
    live.ts = ts;
    const dt = LIVE_DT * Math.max(1, speed / 4), lead = Math.max(1, speed / 2);
    if (live.waiting < 2 && live.last + live.waiting * dt < live.shown + lead) {
      live.waiting++;
      live.worker.postMessage({ cmd: "step", seconds: dt });
    }
    $("playBtn").textContent = live.playing ? "Pause" : "Play";
    $("goLive").disabled = live.playing && live.last - live.shown < lead + dt + 0.5;
  }
  function showLiveStats(s) {
    const kmh = (s.car_mean_speed * 3.6).toFixed(0);
    $("runSummary").textContent = `${s.vehicles} vehicles, ${s.pedestrians} pedestrians` + (live.behind && live.playing ? " · this computer cannot simulate faster" : "");
    const rows = [["Vehicles now", s.vehicles], ["Pedestrians now", s.pedestrians], ["Mean car speed", kmh + " km/h"],
      ["Cars that stand", (s.cars_stopped_share * 100).toFixed(0) + " %"], ["Vehicles entered", s.vehicles_spawned], ["Vehicles arrived", s.vehicles_arrived],
      ["Mean trip time", s.mean_travel_time.toFixed(0) + " s"], ["Pedestrians arrived", s.pedestrians_arrived], ["Boardings", s.boardings], ["Safety faults", s.faults]];
    $("liveStats").innerHTML = "";
    for (const [k, v] of rows) $("liveStats").append(h("tr", {}, h("td", {}, k), h("td", { class: k === "Safety faults" && v ? "bad" : "" }, String(v))));
  }
  // ------------------------------------------------------------ junction table
  const LEVEL_COLOUR = { A: "#5ad17a", B: "#a0e05a", C: "#f2e14e", D: "#f2c14e", E: "#ff9d4d", F: "#ff5a5a" };
  // The junctions of the core, worst delay first. (The scenario cannot change
  // while it plays, so `node` is an index in S.nodes.)
  const table = { list: [], open: null };
  function showJunctions(list, seconds) {
    table.list = list.slice().sort((a, b) => (b.delay || 0) - (a.delay || 0) || a.node - b.node);
    $("junctionInfo").textContent = !list.length && seconds ? "This scenario has no junctions."
      : !seconds ? "The first results come after some seconds."
      : `${seconds >= 120 ? Math.round(seconds / 60) + " minutes" : Math.round(seconds) + " s"} measured. Delay: seconds lost for each vehicle. Queue: the longest one. Level: A (good) to F (HCM).`;
    drawJunctions();
  }
  function junctionCells(m, full) {
    const lv = h("span", { class: "los" }, m.level || "–");
    if (m.level) lv.style.background = LEVEL_COLOUR[m.level];
    else lv.style.color = "inherit";
    return [h("td", {}, String(Math.round(m.vehicles_per_hour))), h("td", {}, m.delay == null ? "–" : m.delay.toFixed(0)), h("td", {}, lv),
      h("td", full ? { class: "bad", title: "The queue filled the road, so the true queue is longer." } : {}, m.queue_max.toFixed(0) + (full ? "+" : ""))];
  }
  function lookAtJunction(n) {
    if (n.control !== "roundabout") return window.trafficViewer.lookAt(n.x, n.y, 6);
    // A roundabout is one row, for all the nodes of its ring: go to its middle.
    const ring = new Set([n]);
    for (const q of ring) for (const r of S.roads) {
      if (r.from !== q.id) continue;
      const to = nodeById(r.to);
      if (to && to.control === "roundabout") ring.add(to);
    }
    const x = [...ring].map((q) => q.x), y = [...ring].map((q) => q.y);
    window.trafficViewer.lookAt((Math.min(...x) + Math.max(...x)) / 2, (Math.min(...y) + Math.max(...y)) / 2, 3);
  }
  function drawJunctions() {
    const box = $("junctionTable");
    // The table is drawn again while the focus can be on one of its buttons.
    const focus = document.activeElement && document.activeElement.dataset ? document.activeElement.dataset.node : undefined;
    box.innerHTML = "";
    $("junctionCopy").disabled = !table.list.length;
    if (!table.list.length) return;
    box.append(h("tr", {}, h("th", {}, "Node"), h("th", {}, "Veh/h"), h("th", {}, "Delay s"), h("th", {}, "Level"), h("th", {}, "Queue m")));
    for (const j of table.list) {
      const n = S.nodes[j.node], open = table.open === j.node;
      const b = h("button", { "data-node": j.node, "aria-expanded": String(open), title: "Show this junction and its roads", onclick: () => {
        table.open = open ? null : j.node;
        if (!open) lookAtJunction(n);
        drawJunctions();
      } }, (open ? "▾ " : "▸ ") + n.id + (n.control === "roundabout" ? " ring" : ""));
      box.append(h("tr", {}, h("td", {}, b), ...junctionCells(j, j.approaches.some((a) => a.full))));
      if (open) for (const a of j.approaches) box.append(h("tr", { class: "road" }, h("td", {}, "from " + refName(a.road)), ...junctionCells(a, a.full)));
      if (focus === String(j.node)) b.focus();
    }
  }
  function junctionText() {
    const line = (node, road, m) => [node, road, m.vehicles, m.vehicles_per_hour, m.delay == null ? "" : m.delay, m.level || "", m.queue_mean, m.queue_max].join("\t");
    const out = [["Node", "Road", "Vehicles", "Vehicles/h", "Mean delay (s)", "Level", "Mean queue (vehicles)", "Longest queue (m)"].join("\t")];
    for (const j of table.list) {
      const id = S.nodes[j.node].id;
      out.push(line(id, "all", j));
      for (const a of j.approaches) out.push(line(id, refName(a.road), a));
    }
    return out.join("\n") + "\n";
  }

  function setLiveDemand() {
    const v = +$("liveScale").value;
    $("liveScaleOut").textContent = v.toFixed(2) + " ×";
    if (live.on) live.worker.postMessage({ cmd: "demand", scale: v });
  }

  function showPlay(on, isLive = false) {
    $("play").classList.toggle("live", on && isLive);
    // Back in the editor, stop the playback: the hidden viewer would draw each frame.
    if (!on && live.on) stopLive();
    else if (!on && $("playBtn").textContent === "Pause") $("playBtn").click();
    $("edit").style.display = on ? "none" : "grid";
    $("play").style.display = on ? "grid" : "none";
    window.dispatchEvent(new Event("resize"));
    if (!on) resize();
  }
  const playing = () => $("play").style.display === "grid";

  // ------------------------------------------------------------ wiring
  function copyText(t, done, other = "") {
    Promise.resolve().then(() => navigator.clipboard.writeText(t)).then(() => toast(done), () => toast(("Copy was refused by the browser. " + other).trim()));
  }
  // No confirm dialog (sandboxed pages refuse it): Undo brings the old scenario back.
  $("newBtn").onclick = () => { edit(() => { S = emptyScenario(); sel = null; draft = null; }); fit(); toast("New scenario. Undo brings back the previous one."); };
  $("copyBtn").onclick = () => {
    copyText(JSON.stringify(S, null, 2) + "\n", "Scenario JSON copied.", "Use Save.");
  };
  $("edOpen").onclick = () => $("edFile").click();
  $("edFile").onchange = () => { const f = $("edFile").files[0]; if (f) f.text().then((t) => openText(t, f.name)); $("edFile").value = ""; };
  $("saveBtn").onclick = () => download(fileName() + ".json", JSON.stringify(S, null, 2) + "\n", "application/json");
  $("undoBtn").onclick = undo;
  $("redoBtn").onclick = redo;
  $("edFit").onclick = fit;
  function setDrawMode(v) {
    opt.drawMode = v === "free" ? "free" : "grid";
    $("drawMode").value = opt.drawMode;
    saveDrawOpt();
    renderSide();
    draw();
  }
  $("drawMode").value = opt.drawMode;
  $("drawMode").onchange = (e) => setDrawMode(e.target.value);
  $("runBtn").onclick = run;
  $("liveBtn").onclick = runLive;
  $("liveRestart").onclick = runLive;
  $("junctionCopy").onclick = () => copyText(junctionText(), "Junction table copied.");
  $("resultsBtn").onclick = () => {
    const on = $("play").classList.toggle("results");
    $("resultsBtn").setAttribute("aria-pressed", String(on));
    window.dispatchEvent(new Event("resize")); // the map gets another size
  };
  $("liveScale").oninput = setLiveDemand;
  $("goLive").onclick = () => { live.shown = live.last; live.playing = true; };
  // The viewer owns these controls; in a live run they work on the live time.
  const viewerPlay = $("playBtn").onclick;
  $("playBtn").onclick = (e) => { if (live.on) live.playing = !live.playing; else if (viewerPlay) viewerPlay(e); };
  for (const id of ["stepBack", "stepFwd"]) $(id).addEventListener("click", () => { live.playing = false; });
  $("scrub").addEventListener("input", () => { live.playing = false; });
  window.addEventListener("keydown", (e) => { if (live.on && (e.key === "," || e.key === ".")) live.playing = false; });
  $("runCancel").onclick = leaveLive;
  $("backBtn").onclick = () => showPlay(false);
  $("dlRec").onclick = () => lastRecording && download(fileName() + ".jsonl", lastRecording, "application/x-ndjson");
  // The lanes come with a check; to hide them, a new check is not necessary.
  $("optBuilt").onchange = () => { if ($("optBuilt").checked) runCheck(); else draw(); };
  for (const ex of window.TRAFFIC_EXAMPLES || []) $("exampleSel").append(h("option", { value: ex.file }, ex.name));
  $("exampleSel").onchange = (e) => {
    const ex = (window.TRAFFIC_EXAMPLES || []).find((x) => x.file === e.target.value);
    e.target.value = "";
    if (ex) openText(JSON.stringify(ex.scenario), ex.file);
  };
  document.addEventListener("dragover", (e) => e.preventDefault());
  document.addEventListener("drop", (e) => {
    if (playing()) return;
    e.preventDefault();
    const f = e.dataTransfer.files[0];
    if (f) f.text().then((t) => openText(t, f.name));
  });
  // Capture phase: in edit mode, keys do not reach the viewer.
  window.addEventListener("keydown", (e) => {
    if (playing()) return;
    e.stopImmediatePropagation();
    const k = e.key.toLowerCase();
    // Save also from a field (else the browser saves the page); the field's
    // change event comes first.
    if ((e.ctrlKey || e.metaKey) && k === "s") { e.preventDefault(); if (e.target.blur) e.target.blur(); $("saveBtn").click(); return; }
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    // An object is in the hand: Undo or Delete now would take it away.
    if (ptr && ptr.kind !== "pan" && ptr.kind !== "click") { e.preventDefault(); return; }
    if ((e.ctrlKey || e.metaKey) && k === "z") { e.preventDefault(); if (e.shiftKey) redo(); else undo(); return; }
    if ((e.ctrlKey || e.metaKey) && k === "y") { e.preventDefault(); redo(); return; }
    if ((e.ctrlKey || e.metaKey) && (k === "c" || k === "v") && area) { e.preventDefault(); area.paste = true; renderSide(); draw(); return; }
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    if (area && k === "escape") { if (area.paste) area.paste = false; else area = null; renderSide(); draw(); return; }
    if (area && (k === "delete" || k === "backspace")) { e.preventDefault(); deleteArea(); return; }
    // Esc cancels a street; it finishes a line or a rail line (as Enter does).
    if (k === "escape") { if (draft && draft.tool === "road") cancelRoad(); else if (draft) finishDraft(); else { sel = null; renderSide(); draw(); } return; }
    if (k === "enter") { finishDraft(); return; }
    if (k === "delete" || k === "backspace") { e.preventDefault(); deleteSelection(); return; }
    if (k === "f") { fit(); return; }
    if (k === "g") { setDrawMode(opt.drawMode === "grid" ? "free" : "grid"); toast(opt.drawMode === "grid" ? "Grid snap" : "Free form"); return; }
    const t = TOOLS.find((x) => x.key === k);
    if (t) setTool(t.id);
  }, true);
  window.addEventListener("resize", () => { if (!playing()) resize(); });

  // ------------------------------------------------------------ start
  buildTools();
  try {
    const saved = localStorage.getItem(STORE_KEY);
    if (saved) S = normalise(JSON.parse(saved));
  } catch (e) {
    // Keep the unreadable text (the next change overwrites STORE_KEY), so
    // that no work is lost: scenarioEditor.backup gives it back.
    try { localStorage.setItem(BACKUP_KEY, localStorage.getItem(STORE_KEY)); } catch (e2) { /* no storage */ }
    S = emptyScenario();
    setTimeout(() => toast("The scenario saved in this browser could not be read (" + e.message + "). It is kept as a backup " +
      "(in the browser console: copy(scenarioEditor.backup)). " +
      (window.TRAFFIC_EXAMPLES && window.TRAFFIC_EXAMPLES.length ? "The editor opens an example." : "The editor starts empty."), 12000), 0);
  }
  if (!S.nodes.length && !S.rail_lines.length && window.TRAFFIC_EXAMPLES && window.TRAFFIC_EXAMPLES.length) {
    S = normalise(JSON.parse(JSON.stringify(window.TRAFFIC_EXAMPLES[0].scenario)));
  }
  setTool("select");
  resize();
  fit();
  changed();
  initWasm().then(runCheck);

  // For tests and the browser console.
  window.scenarioEditor = {
    get scenario() { return S; },
    set scenario(s) { S = normalise(s); sel = null; draft = null; changed(); },
    open: (text, name = "test.json") => openText(text, name),
    get problems() { return problems; },
    get ready() { return !!wasm; },
    // A saved scenario that could not be read at start (text), or null.
    get backup() { try { return localStorage.getItem(BACKUP_KEY); } catch (e) { return null; } },
    setTool, click: (x, y) => click(V(x, y)), finishDraft, undo, redo, run, fit, runCheck, toScreen: (x, y) => toScreen(V(x, y)),
    lookAt(x, y, scale) { cam.x = x; cam.y = y; if (scale) cam.scale = scale; draw(); },
    select(type, i) { sel = { type, i }; renderSide(); draw(); },
    get selection() { return sel; },
    set: (k, v) => { opt[k] = v; renderSide(); },
    setDrawMode: (v) => setDrawMode(v),
    get draft() { return draft; },
    runLive,
    junctionText,
    get live() { return { on: live.on, playing: live.playing, shown: live.shown, last: live.last }; },
    // Internals for editor/test/editor.test.js.
    internals: { fromOsm, osmFaults, setRoadType, get area() { return area; }, pasteArea, deleteArea, LANE_TYPES, CLASSES, normalise, splitRoad, removeLane, reverseRoad, deleteRoad, routeBetween, stopsOnRoute, autoDemand, boundaryRefs, edit, offsetPts },
  };
})();
