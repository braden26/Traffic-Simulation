// Traffic debug viewer.
// Reads the JSON Lines recording defined by crates/traffic-view-api and draws
// it on a 2D canvas. It does not depend on the simulation core.
// World: metres, x east, y north (y up). Canvas: y down, so y is flipped.
"use strict";

(function () {
  const SUPPORTED_SCHEMA = 1;

  // ---------------------------------------------------------------- colours
  const LANE_STYLE = {
    road:      { fill: "#4a4d53" },
    bus:       { fill: "#6b3b3b" },
    bike:      { fill: "#2e5e47" },
    sidewalk:  { fill: "#77756c" },
    crosswalk: { fill: "#4a4d53", stripes: "#d8d8d0" },
    tram:      { fill: "#3d3848", rails: "#a99ad0" },
    rail:      { fill: "#333438", rails: "#8c8f96" },
    shared:    { fill: "#6f6a58" },
  };
  const AGENT_COLOUR = {
    car: "#5aa9ff", truck: "#f0a040", bus: "#e85d5d", bike: "#5fd38d", e_scooter: "#3fd0d0",
    pedestrian: "#f2f2f2", tram: "#b48cff", train: "#ffd24a",
  };
  const SIGNAL_COLOUR = {
    red: "#ff3b30", amber: "#ffb000", green: "#34c759", red_amber: "#ff7a00",
    walk: "#f2f2f2", flashing: "#ffb000", dont_walk: "#ff3b30", off: "#555",
  };
  const STOP_LETTER = { bus: "B", tram: "T", rail: "R", subway: "U" };
  const FLAG = { BRAKING: 1, WAITING: 2, LANE_CHANGE: 4, DOORS_OPEN: 8, IN_JUNCTION: 16, UNDERGROUND: 32, DWELLING: 64 };
  const FLAG_NAMES = ["braking", "waiting", "lane change", "doors open", "in junction", "underground", "dwelling"];

  // ---------------------------------------------------------------- state
  // Pages that embed viewer.js may leave out some controls (for example a
  // demo page without the style menu). A missing control is replaced by a
  // hidden, detached stand-in that holds its default value, so the viewer
  // never fails on a missing element.
  const CONTROL_DEFAULTS = {
    styleMode: "detailed", markStyle: "us", colourMode: "kind", rate: "1",
    optInterp: true, optUnder: true, optIds: false, optConflicts: false, optDecor: true,
  };
  const standIns = new Map();
  function $(id) {
    const e = document.getElementById(id);
    if (e) return e;
    let d = standIns.get(id);
    if (!d) {
      d = document.createElement("input");
      d.hidden = true;
      const v = CONTROL_DEFAULTS[id];
      if (typeof v === "boolean") { d.type = "checkbox"; d.checked = v; } else if (v != null) d.value = v;
      standIns.set(id, d);
    }
    return d;
  }
  const canvas = $("view");
  const ctx = canvas.getContext("2d");
  let rec = null;           // { network, frames, maxSpeed, overlapCache, live? }
  let cur = 0;              // current time (s)
  let playing = false;
  let lastTs = null;
  let follow = null;        // agent id to follow
  let hover = null;         // agent under pointer
  let pin = null;           // { t, idx }: frame chosen by step or scrub (frames can share a time)
  const cam = { x: 0, y: 0, scale: 4 }; // world centre + pixels per metre
  let dpr = 1;

  // ---------------------------------------------------------------- loading
  function parseRecording(text) {
    const lines = text.split(/\r?\n/);
    let network = null;
    const frames = [];
    for (let i = 0; i < lines.length; i++) {
      const line = lines[i].trim();
      if (!line) continue;
      let obj;
      try { obj = JSON.parse(line); } catch (e) { throw new Error(`line ${i + 1}: ${e.message}`); }
      if (obj.type === "network") {
        network = obj;
      } else if (obj.type === "frame") {
        frames.push(obj);
      }
    }
    if (!network) throw new Error("recording has no network line");
    if (!frames.length) throw new Error("recording has no frames");
    prepareNetwork(network);
    for (let i = 1; i < frames.length; i++)
      if (!(frames[i].t >= frames[i - 1].t)) throw new Error(`frame ${i} time goes backwards`);
    // Signals carry their last state forward when a frame leaves them out.
    const state = new Map();
    let maxSpeed = 1;
    frames.forEach((f, i) => checkAgents(f, `frame ${i}`));
    for (const f of frames) maxSpeed = Math.max(maxSpeed, prepareFrame(f, state));
    // Overlaps per frame object (frames can be dropped in live mode).
    return { network, frames, maxSpeed, overlapCache: new WeakMap() };
  }

  function prepareNetwork(network) {
    if ((network.schema_version | 0) > SUPPORTED_SCHEMA)
      throw new Error(`schema version ${network.schema_version} is newer than this viewer (${SUPPORTED_SCHEMA})`);
    for (const k of ["lanes", "junctions", "stops", "signals", "conflicts", "signs", "buildings"]) network[k] = network[k] || [];
  }

  // Index one frame: signal states (carried forward in `state`) and agents by
  // id. Returns the highest agent speed.
  function prepareFrame(f, state) {
    f.agents = f.agents || [];
    let maxSpeed = 0;
    for (const s of f.signals || []) state.set(s.id, s.state);
    f.signalState = new Map(state);
    f.byId = new Map();
    for (const a of f.agents) { f.byId.set(a.id, a); if (a.speed > maxSpeed) maxSpeed = a.speed; }
    return maxSpeed;
  }

  function load(text, name) {
    try {
      rec = parseRecording(text);
    } catch (e) {
      alertBox(`Cannot read ${name || "recording"}: ${e.message}`);
      return;
    }
    resetView();
    const n = rec.network, f = rec.frames;
    const dur = f[f.length - 1].t - f[0].t;
    const dt = f.length > 1 ? dur / (f.length - 1) : 0;
    $("recInfo").innerHTML =
      `${escapeHtml(name || "recording")}<br>${f.length} frames, ${dur.toFixed(1)} s` +
      (dt ? `, every ${dt.toFixed(2)} s` : "") +
      `<br>${n.lanes.length} lanes, ${n.junctions.length} junctions, ${n.stops.length} stops, ${n.signals.length} signals`;
    fit();
    buildLegend();
    draw();
  }

  function resetView() {
    $("drop").classList.add("hidden");
    cur = rec.frames[0].t;
    follow = null;
    hover = null;
    pin = null;
    lastPanelFrame = null;
    $("tip").style.display = "none";
    playing = false; syncPlay();
    $("scrub").max = rec.frames.length - 1;
    $("scanResult").textContent = "";
    $("overlapList").innerHTML = "";
  }

  // ---------------------------------------------------------------- live
  // Live mode: a page that runs the simulation itself (for example the core
  // as WebAssembly) starts with the network and a first frame, then pushes
  // each new frame. The viewer keeps the last `keep` frames (default 600),
  // so the scrub bar can go back over them. The page moves the time with
  // seek(t); the viewer's own playback is not used. Throws on bad input.
  function liveStart(network, firstFrame, name, opts) {
    if (!network || typeof network !== "object") throw new Error("live: no network");
    prepareNetwork(network);
    const keep = Math.max(2, ((opts && opts.keep) | 0) || 600);
    // Build the new run apart and switch to it only when its first frame is
    // good, so that a bad frame leaves the current view as it was.
    const next = { network, frames: [], maxSpeed: 1, overlapCache: new WeakMap(), live: { keep, state: new Map(), name: name || "live" } };
    pushInto(next, firstFrame);
    rec = next;
    resetView();
    $("recInfo").innerHTML = `${escapeHtml(rec.live.name)} (live)<br>${network.lanes.length} lanes, ${network.junctions.length} junctions, ` +
      `${network.stops.length} stops, ${network.signals.length} signals`;
    fit();
    buildLegend();
    draw();
  }

  function livePush(frame) {
    if (!rec || !rec.live) throw new Error("live: call liveStart first");
    const before = rec.maxSpeed;
    const drop = pushInto(rec, frame);
    if (drop > 0 && pin) { pin.idx -= drop; if (pin.idx < 0) pin = null; }
    $("scrub").max = rec.frames.length - 1;
    if (!playing) $("scrub").value = frameIndexAt(cur);
    if (rec.maxSpeed > before && $("colourMode").value === "speed") buildLegend();
  }

  // Check and add one frame to a live run; returns how many old frames were
  // dropped. Throws (and changes nothing) on a bad frame.
  function pushInto(r, frame) {
    const f = r.frames;
    if (!frame || typeof frame.t !== "number" || !Number.isFinite(frame.t)) throw new Error("live: frame time is not a number");
    if (f.length && !(frame.t >= f[f.length - 1].t)) throw new Error(`live: frame time ${frame.t} goes backwards`);
    checkAgents(frame, `t ${frame.t}`);
    r.maxSpeed = Math.max(r.maxSpeed, prepareFrame(frame, r.live.state));
    f.push(frame);
    const drop = Math.max(0, f.length - r.live.keep);
    if (drop > 0) f.splice(0, drop);
    return drop;
  }

  // Agent fields that go into page text or geometry must be numbers.
  function checkAgents(frame, where) {
    if (frame.agents == null) return;
    if (!Array.isArray(frame.agents)) throw new Error(`${where}: agents is not a list`);
    const num = (v) => typeof v === "number" && Number.isFinite(v);
    for (const a of frame.agents) {
      if (!a || !num(a.id) || !num(a.x) || !num(a.y) || !num(a.heading))
        throw new Error(`${where}: agent ${String(a && a.id).slice(0, 40)} has an id, x, y or heading that is not a number`);
    }
  }

  function alertBox(msg) {
    const d = $("drop");
    d.classList.remove("hidden");
    let e = d.querySelector(".bad");
    if (!e) { e = document.createElement("div"); e.className = "bad"; d.appendChild(e); }
    e.textContent = msg;
    console.error(msg);
  }

  function escapeHtml(s) {
    return String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));
  }

  function readFile(file) {
    const r = new FileReader();
    r.onload = () => load(r.result, file.name);
    r.onerror = () => alertBox(`Cannot read ${file.name}`);
    r.readAsText(file);
  }

  // ---------------------------------------------------------------- geometry
  function footprint(a) {
    const c = Math.cos(a.heading), s = Math.sin(a.heading);
    const hl = a.length / 2, hw = a.width / 2;
    const fx = c * hl, fy = s * hl, sx = -s * hw, sy = c * hw;
    return [
      [a.x + fx + sx, a.y + fy + sy], [a.x + fx - sx, a.y + fy - sy],
      [a.x - fx - sx, a.y - fy - sy], [a.x - fx + sx, a.y - fy + sy],
    ];
  }

  // Same rules as traffic_view_api::footprints_overlap / find_overlaps.
  function overlap(a, b) {
    const pa = footprint(a), pb = footprint(b);
    for (const poly of [pa, pb]) {
      for (let i = 0; i < 2; i++) {
        const ex = poly[i + 1][0] - poly[i][0], ey = poly[i + 1][1] - poly[i][1];
        const ax = -ey, ay = ex;
        let amin = Infinity, amax = -Infinity, bmin = Infinity, bmax = -Infinity;
        for (const p of pa) { const v = p[0] * ax + p[1] * ay; amin = Math.min(amin, v); amax = Math.max(amax, v); }
        for (const p of pb) { const v = p[0] * ax + p[1] * ay; bmin = Math.min(bmin, v); bmax = Math.max(bmax, v); }
        if (amax <= bmin || bmax <= amin) return false;
      }
    }
    return true;
  }

  function findOverlaps(frame) {
    const CELL = 8;
    const grid = new Map();
    const ag = frame.agents;
    for (let i = 0; i < ag.length; i++) {
      const a = ag[i];
      const r = 0.5 * Math.hypot(a.length, a.width);
      const x0 = Math.floor((a.x - r) / CELL), x1 = Math.floor((a.x + r) / CELL);
      const y0 = Math.floor((a.y - r) / CELL), y1 = Math.floor((a.y + r) / CELL);
      for (let cx = x0; cx <= x1; cx++) for (let cy = y0; cy <= y1; cy++) {
        const k = cx + "," + cy;
        let c = grid.get(k); if (!c) grid.set(k, (c = [])); c.push(i);
      }
    }
    const seen = new Set(), out = [];
    for (const cell of grid.values()) {
      for (let p = 0; p < cell.length; p++) for (let q = p + 1; q < cell.length; q++) {
        const a = ag[cell[p]], b = ag[cell[q]];
        if (a.kind === "pedestrian" && b.kind === "pedestrian") continue;
        if (((a.flags | 0) ^ (b.flags | 0)) & FLAG.UNDERGROUND) continue;
        // A bridge and the road below it: different levels (traffic_view_api::LEVEL_SEPARATION).
        if (Math.abs((a.z || 0) - (b.z || 0)) >= 2.5) continue;
        const key = a.id < b.id ? a.id + ":" + b.id : b.id + ":" + a.id;
        if (seen.has(key)) continue;
        if (overlap(a, b)) { seen.add(key); out.push(a.id < b.id ? [a.id, b.id] : [b.id, a.id]); }
      }
    }
    return out;
  }

  function overlapsOf(index) {
    return overlapsOfFrame(rec.frames[index]);
  }
  function overlapsOfFrame(frame) {
    let o = rec.overlapCache.get(frame);
    if (!o) { o = findOverlaps(frame); rec.overlapCache.set(frame, o); }
    return o;
  }

  // ---------------------------------------------------------------- time
  function frameIndexAt(t) {
    if (pin && pin.t === t && pin.idx < rec.frames.length) return pin.idx;
    const f = rec.frames;
    let lo = 0, hi = f.length - 1;
    if (t <= f[0].t) return 0;
    if (t >= f[hi].t) return hi;
    while (hi - lo > 1) { const m = (lo + hi) >> 1; if (f[m].t <= t) lo = m; else hi = m; }
    return lo;
  }

  function lerpAngle(a, b, u) {
    let d = b - a;
    while (d > Math.PI) d -= 2 * Math.PI;
    while (d < -Math.PI) d += 2 * Math.PI;
    return a + d * u;
  }

  // Agents at time t. Interpolates by id between the two frames around t.
  function agentsAt(t) {
    const i = frameIndexAt(t);
    const f0 = rec.frames[i];
    const f1 = rec.frames[Math.min(i + 1, rec.frames.length - 1)];
    if (!$("optInterp").checked || f1 === f0 || f1.t === f0.t) return f0.agents;
    const u = Math.min(1, Math.max(0, (t - f0.t) / (f1.t - f0.t)));
    return f0.agents.map((a) => {
      const b = f1.byId.get(a.id);
      if (!b) return a;
      const patch = {
        x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u,
        heading: lerpAngle(a.heading, b.heading, u), speed: a.speed + (b.speed - a.speed) * u,
      };
      // Height and distance along the lane move with the agent (ramps).
      if (a.z != null && b.z != null) patch.z = a.z + (b.z - a.z) * u;
      if (a.lane != null && a.lane === b.lane && a.s != null && b.s != null) patch.s = a.s + (b.s - a.s) * u;
      return Object.assign({}, a, patch);
    });
  }

  // ---------------------------------------------------------------- camera
  function toScreen(x, y) {
    const w = canvas.width / dpr, h = canvas.height / dpr;
    return [(x - cam.x) * cam.scale + w / 2, (cam.y - y) * cam.scale + h / 2];
  }
  function toWorld(px, py) {
    const w = canvas.width / dpr, h = canvas.height / dpr;
    return [(px - w / 2) / cam.scale + cam.x, cam.y - (py - h / 2) / cam.scale];
  }
  function setWorldTransform() {
    const w = canvas.width / dpr, h = canvas.height / dpr;
    // screen = (x - cx) * s + w/2, (cy - y) * s + h/2
    ctx.setTransform(dpr * cam.scale, 0, 0, -dpr * cam.scale,
      dpr * (w / 2 - cam.x * cam.scale), dpr * (h / 2 + cam.y * cam.scale));
  }
  function fit() {
    if (!rec) return;
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    const add = (p) => { x0 = Math.min(x0, p[0]); y0 = Math.min(y0, p[1]); x1 = Math.max(x1, p[0]); y1 = Math.max(y1, p[1]); };
    for (const l of rec.network.lanes) l.points.forEach(add);
    for (const j of rec.network.junctions) j.polygon.forEach(add);
    for (const s of rec.network.stops) add(s.position);
    if (!isFinite(x0) && rec.frames.length) for (const a of rec.frames[0].agents) add([a.x, a.y]);
    if (!isFinite(x0)) { x0 = y0 = -50; x1 = y1 = 50; }
    const w = canvas.width / dpr, h = canvas.height / dpr;
    cam.x = (x0 + x1) / 2; cam.y = (y0 + y1) / 2;
    cam.scale = Math.max(0.05, Math.min(w / Math.max(1, x1 - x0), h / Math.max(1, y1 - y0)) * 0.92);
  }

  function resize() {
    dpr = window.devicePixelRatio || 1;
    const r = canvas.getBoundingClientRect();
    canvas.width = Math.max(1, Math.round(r.width * dpr));
    canvas.height = Math.max(1, Math.round(r.height * dpr));
    draw();
  }

  // ---------------------------------------------------------------- drawing
  function polyline(pts) {
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]);
  }

  function drawNetwork() {
    const n = rec.network;
    const px = 1 / cam.scale; // one screen pixel in metres
    const showUnder = $("optUnder").checked;
    ctx.lineJoin = "round";
    // Order: rail (often underground) at the bottom, then sidewalks and
    // shared space, then roads, then crossings on top.
    const order = ["rail", "sidewalk", "shared", "tram", "road", "bus", "bike", "crosswalk"];
    const lanes = n.lanes.slice().sort((a, b) => order.indexOf(a.kind) - order.indexOf(b.kind));
    // Junction connectors overlap each other, so they are drawn last as thin
    // guide lines (see below), not as full-width lanes.
    for (const l of lanes) {
      if (l.points.length < 2 || l.connector) continue;
      const under = Array.isArray(l.elevation) && l.elevation.length === l.points.length
        ? l.elevation.every((z) => z < -4) : l.kind === "rail";
      if (under && !showUnder) continue;
      const st = LANE_STYLE[l.kind] || LANE_STYLE.road;
      ctx.lineCap = "butt";
      ctx.strokeStyle = st.fill;
      ctx.lineWidth = l.width;
      polyline(l.points); ctx.stroke();
      if (st.stripes) {
        ctx.strokeStyle = st.stripes;
        ctx.lineWidth = l.width * 0.8;
        ctx.setLineDash([0.5, 0.5]);
        polyline(l.points); ctx.stroke();
        ctx.setLineDash([]);
      }
      if (st.rails) {
        // Two rails at standard gauge (1.435 m), drawn as offsets.
        ctx.strokeStyle = st.rails;
        ctx.lineWidth = Math.max(0.12, px);
        if (l.kind === "rail") ctx.setLineDash([2, 1.5]);
        for (const off of [-0.7175, 0.7175]) { polyline(offsetPolyline(l.points, off)); ctx.stroke(); }
        ctx.setLineDash([]);
      } else if (cam.scale > 2 && l.kind !== "crosswalk" && l.kind !== "sidewalk") {
        // Direction arrow at the middle of the lane.
        drawLaneArrow(l, px);
      }
    }
    // Junction area: mostly opaque road surface, so that lanes which pass
    // through it stay visible but do not dominate.
    ctx.fillStyle = "rgba(74,77,83,0.75)";
    ctx.strokeStyle = "rgba(255,255,255,0.25)";
    ctx.lineWidth = px;
    for (const j of n.junctions) {
      if (j.polygon.length < 3) continue;
      polyline(j.polygon); ctx.closePath(); ctx.fill(); ctx.stroke();
    }
    ctx.lineCap = "round";
    ctx.strokeStyle = "rgba(255,255,255,0.14)";
    ctx.lineWidth = Math.max(0.12, px);
    for (const l of n.lanes) {
      if (!l.connector || l.points.length < 2) continue;
      polyline(l.points); ctx.stroke();
    }
    if ($("optConflicts").checked) {
      ctx.fillStyle = "#ff00aa";
      for (const c of n.conflicts) { ctx.beginPath(); ctx.arc(c.position[0], c.position[1], 3 * px, 0, 7); ctx.fill(); }
    }
  }

  function offsetPolyline(pts, off) {
    const out = [];
    for (let i = 0; i < pts.length; i++) {
      const a = pts[Math.max(0, i - 1)], b = pts[Math.min(pts.length - 1, i + 1)];
      const dx = b[0] - a[0], dy = b[1] - a[1], len = Math.hypot(dx, dy) || 1;
      out.push([pts[i][0] - (dy / len) * off, pts[i][1] + (dx / len) * off]);
    }
    return out;
  }

  function drawLaneArrow(l, px) {
    // Find the point at half length.
    let total = 0;
    for (let i = 1; i < l.points.length; i++) total += Math.hypot(l.points[i][0] - l.points[i - 1][0], l.points[i][1] - l.points[i - 1][1]);
    let want = total / 2;
    for (let i = 1; i < l.points.length; i++) {
      const a = l.points[i - 1], b = l.points[i];
      const seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (want <= seg && seg > 0) {
        const ux = (b[0] - a[0]) / seg, uy = (b[1] - a[1]) / seg;
        const x = a[0] + ux * want, y = a[1] + uy * want;
        const s = Math.min(l.width * 0.35, 1.2);
        ctx.fillStyle = "rgba(255,255,255,0.25)";
        ctx.beginPath();
        ctx.moveTo(x + ux * s, y + uy * s);
        ctx.lineTo(x - ux * s - uy * s * 0.7, y - uy * s + ux * s * 0.7);
        ctx.lineTo(x - ux * s + uy * s * 0.7, y - uy * s - ux * s * 0.7);
        ctx.closePath(); ctx.fill();
        return;
      }
      want -= seg;
    }
  }

  function drawSignals(frame) {
    const px = 1 / cam.scale;
    const r = Math.max(0.6, 4 * px);
    for (const s of rec.network.signals) {
      const st = frame.signalState.get(s.id) || "off";
      ctx.fillStyle = SIGNAL_COLOUR[st] || "#555";
      ctx.strokeStyle = "#000";
      ctx.lineWidth = px;
      ctx.beginPath();
      if (s.controls === "pedestrian") {
        ctx.rect(s.position[0] - r * 0.8, s.position[1] - r * 0.8, r * 1.6, r * 1.6);
      } else {
        ctx.arc(s.position[0], s.position[1], r, 0, 7);
      }
      ctx.fill(); ctx.stroke();
      if (st === "flashing" && Math.floor(performance.now() / 400) % 2) {
        ctx.fillStyle = "rgba(0,0,0,0.6)"; ctx.fill();
      }
    }
  }

  function speedColour(v) {
    // 0 = red, half of max = yellow, max = green.
    const u = Math.max(0, Math.min(1, v / Math.max(1, rec.maxSpeed)));
    const hue = 120 * u;
    return `hsl(${hue},80%,55%)`;
  }

  function drawAgents(agents, bad) {
    const px = 1 / cam.scale;
    // Only what is on the screen (with room for rings and lights).
    const hw = canvas.width / dpr / 2 / cam.scale + 12 * px, hh = canvas.height / dpr / 2 / cam.scale + 12 * px;
    agents = agents.filter((a) => {
      const r = Math.max(a.length, a.width) + 3;
      return !(Math.abs(a.x - cam.x) > hw + r || Math.abs(a.y - cam.y) > hh + r);
    });
    const byKind = $("colourMode").value === "kind";
    const showUnder = $("optUnder").checked;
    // Draw order: underground first, then people, cycles, cars, large vehicles.
    const sorted = agents.sort((a, b) => drawRank(a) - drawRank(b));
    const detailed = useDetailed() && cam.scale >= 1.2;
    const dopt = {
      leftHand: !!(rec.network.left_hand_traffic), t: cur, now: performance.now(), decor: $("optDecor").checked,
      taxiShare: rec.network.taxi_share || 0,
      turnOf: rec.detail ? (id) => rec.detail.connTurn.get(id) : null,
    };
    for (const a of sorted) {
      const fl = a.flags | 0;
      const under = fl & FLAG.UNDERGROUND;
      if (under && !showUnder) continue;
      if (detailed) {
        window.TrafficDetailed.drawAgent(ctx, a, dopt, byKind ? null : speedColour(a.speed));
        drawRings(a, bad, px);
        continue;
      }
      ctx.globalAlpha = under ? 0.35 : 1;
      const col = byKind ? (AGENT_COLOUR[a.kind] || "#ccc") : speedColour(a.speed);
      ctx.fillStyle = col;
      if (a.kind === "pedestrian") {
        ctx.beginPath();
        ctx.arc(a.x, a.y, Math.max(a.width / 2, 1.5 * px), 0, 7);
        ctx.fill();
      } else {
        const p = footprint(a);
        polyline(p); ctx.closePath(); ctx.fill();
        // Front marker (windscreen) so heading is visible.
        const c = Math.cos(a.heading), s = Math.sin(a.heading);
        const fx = a.x + c * (a.length / 2 - Math.min(1, a.length * 0.2));
        const fy = a.y + s * (a.length / 2 - Math.min(1, a.length * 0.2));
        ctx.strokeStyle = "rgba(0,0,0,0.55)";
        ctx.lineWidth = Math.min(0.35, a.length * 0.08);
        ctx.beginPath();
        ctx.moveTo(fx - s * a.width * 0.4, fy + c * a.width * 0.4);
        ctx.lineTo(fx + s * a.width * 0.4, fy - c * a.width * 0.4);
        ctx.stroke();
        if (fl & FLAG.BRAKING) {
          // Brake lights at the rear corners.
          ctx.fillStyle = "#ff2020";
          const r = Math.max(0.25, 1.5 * px);
          for (const q of [p[2], p[3]]) { ctx.beginPath(); ctx.arc(q[0], q[1], r, 0, 7); ctx.fill(); }
        }
        if (fl & FLAG.DOORS_OPEN) {
          ctx.strokeStyle = "#ffffff";
          ctx.lineWidth = Math.max(0.2, 1.5 * px);
          ctx.setLineDash([0.8, 0.6]);
          polyline(p); ctx.closePath(); ctx.stroke();
          ctx.setLineDash([]);
        }
      }
      ctx.globalAlpha = 1;
      drawRings(a, bad, px);
    }
  }

  const RANK = { pedestrian: 1, bike: 2, e_scooter: 2, car: 3, truck: 4, bus: 4, tram: 5, train: 5 };
  function drawRank(a) {
    return ((a.flags | 0) & FLAG.UNDERGROUND ? 0 : 10) + (RANK[a.kind] || 3);
  }
  function useDetailed() {
    return $("styleMode").value === "detailed" && !!window.TrafficDetailed;
  }

  // Overlap ring (fault) and follow / hover ring.
  function drawRings(a, bad, px) {
    if (bad.has(a.id)) {
      ctx.strokeStyle = "#ff3030";
      ctx.lineWidth = Math.max(0.3, 2 * px);
      ctx.beginPath();
      ctx.arc(a.x, a.y, Math.max(a.length, a.width) * 0.7 + 4 * px, 0, 7);
      ctx.stroke();
    }
    if (a.id === follow || (hover && a.id === hover.id)) {
      ctx.strokeStyle = a.id === follow ? "#5aa9ff" : "#ffffff";
      ctx.lineWidth = Math.max(0.2, 1.5 * px);
      ctx.beginPath();
      ctx.arc(a.x, a.y, Math.max(a.length, a.width) * 0.6 + 3 * px, 0, 7);
      ctx.stroke();
    }
  }

  function drawScreenOverlays(frame, agents) {
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const vw = canvas.width / dpr, vh = canvas.height / dpr;
    // Stops.
    ctx.font = "bold 10px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    for (const s of rec.network.stops) {
      const [x, y] = toScreen(s.position[0], s.position[1]);
      if (x < -400 || x > vw + 10 || y < -10 || y > vh + 10) continue; // a name is right of its stop
      ctx.fillStyle = "#0b3d91";
      ctx.strokeStyle = "#fff";
      ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.arc(x, y, 7, 0, 7); ctx.fill(); ctx.stroke();
      ctx.fillStyle = "#fff";
      ctx.fillText(STOP_LETTER[s.kind] || "?", x, y + 0.5);
      if (s.name && cam.scale > 1.5) {
        ctx.font = "11px system-ui, sans-serif";
        ctx.textAlign = "left";
        ctx.fillStyle = "#cfd3da";
        ctx.fillText(s.name, x + 10, y);
        ctx.font = "bold 10px system-ui, sans-serif";
        ctx.textAlign = "center";
      }
    }
    if ($("optIds").checked) {
      ctx.font = "10px system-ui, sans-serif";
      ctx.fillStyle = "#fff";
      const showUnder = $("optUnder").checked;
      for (const a of agents) {
        if (((a.flags | 0) & FLAG.UNDERGROUND) && !showUnder) continue;
        const [x, y] = toScreen(a.x, a.y);
        if (x < -60 || x > vw + 60 || y < -10 || y > vh + 20) continue;
        ctx.fillText(String(a.id), x, y - 8);
      }
    }
    // Scale bar.
    const w = canvas.width / dpr, h = canvas.height / dpr;
    const target = 120 / cam.scale;
    const pow = Math.pow(10, Math.floor(Math.log10(target)));
    const nice = [1, 2, 5, 10].map((k) => k * pow).filter((v) => v <= target).pop() || pow;
    const len = nice * cam.scale;
    ctx.strokeStyle = "#cfd3da"; ctx.lineWidth = 2;
    ctx.beginPath(); ctx.moveTo(14, h - 16); ctx.lineTo(14 + len, h - 16); ctx.stroke();
    ctx.fillStyle = "#cfd3da"; ctx.textAlign = "left"; ctx.font = "11px system-ui, sans-serif";
    ctx.fillText(`${nice >= 1000 ? nice / 1000 + " km" : nice + " m"}`, 14, h - 28);
    // North arrow.
    ctx.textAlign = "center";
    ctx.fillText("N ↑", w - 24, 18);
  }

  // ---------------------------------------------------------- fixed layers
  // The parts of the detailed scene that do not move, kept as pictures: 0 =
  // ground level (opaque), 1 = bridges and ramps (over the ground agents).
  // A picture has a margin around the view, so a small pan only moves it (by
  // whole pixels). While the zoom changes, each view is used only once, so
  // that picture has no margin.
  const LAYER_MARGIN = 0.15;      // of the view size, on each side
  const LAYER_MAX_PIXELS = 16e6;  // phones limit the canvas size
  const layers = [];
  function fixedLayer(n, options, paint) {
    const w = canvas.width, h = canvas.height, s = dpr * cam.scale;
    let L = layers[n];
    if (!L) {
      L = layers[n] = { cv: document.createElement("canvas"), scale: 0 };
      // The browser can drop a canvas that is in the background.
      L.cv.addEventListener("contextrestored", () => { L.rec = null; draw(); });
    }
    const same = L.rec === rec && L.options === options && L.w === w && L.h === h && L.dpr === dpr && L.scale === cam.scale;
    let dx = Math.round((L.x - cam.x) * s), dy = Math.round((cam.y - L.y) * s);
    if (!same || !(Math.abs(dx) <= L.mx && Math.abs(dy) <= L.my)) {
      let mx = Math.ceil(w * LAYER_MARGIN), my = Math.ceil(h * LAYER_MARGIN);
      if (L.scale !== cam.scale || (w + 2 * mx) * (h + 2 * my) > LAYER_MAX_PIXELS) mx = my = 0;
      const W = w + 2 * mx, H = h + 2 * my;
      if (L.cv.width !== W || L.cv.height !== H) { L.cv.width = W; L.cv.height = H; }
      const c = L.cv.getContext("2d");
      c.setTransform(1, 0, 0, 1, 0, 0);
      if (n === 0) { c.fillStyle = window.TrafficDetailed.PAL.ground; c.fillRect(0, 0, W, H); }
      else c.clearRect(0, 0, W, H);
      c.setTransform(s, 0, 0, -s, W / 2 - cam.x * s, H / 2 + cam.y * s);
      L.rec = null; // not valid until it is complete
      paint(c);
      Object.assign(L, { rec, options, w, h, dpr, scale: cam.scale, x: cam.x, y: cam.y, mx, my });
      dx = dy = 0;
    }
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(L.cv, dx - L.mx, dy - L.my);
    setWorldTransform();
  }

  function draw() {
    const w = canvas.width, h = canvas.height;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = rec && useDetailed() ? window.TrafficDetailed.PAL.ground : "#1b1d21";
    ctx.fillRect(0, 0, w, h);
    if (!rec) return;
    const idx = frameIndexAt(cur);
    const frame = rec.frames[idx];
    const agents = agentsAt(cur);
    if (follow != null) {
      const a = agents.find((q) => q.id === follow);
      if (a) { cam.x = a.x; cam.y = a.y; } else follow = null;
    }
    // The tooltip shows the agent as drawn now, and goes when it leaves.
    if (hover) {
      hover = agents.find((q) => q.id === hover.id) || null;
      if (!hover) $("tip").style.display = "none";
    }
    const ov = overlapsOf(idx);
    const bad = new Set();
    for (const [a, b] of ov) { bad.add(a); bad.add(b); }
    setWorldTransform();
    if (useDetailed()) {
      if (!rec.detail) rec.detail = window.TrafficDetailed.prepare(rec.network);
      const o = {
        px: 1 / cam.scale, scale: cam.scale, showUnder: $("optUnder").checked,
        showGuides: $("optConflicts").checked, now: performance.now(), decor: $("optDecor").checked,
        // "na" is the old name of the US option; anything but "intl" is US.
        region: $("markStyle").value === "intl" ? "intl" : "us",
      };
      // Levels: the fixed scene at ground level, signals, agents at ground
      // level, crossing gates, then bridges and the agents on them. The two
      // fixed parts come from layers that are drawn again only when the
      // view or an option changes.
      const D = window.TrafficDetailed, prep = rec.detail;
      const up = Object.assign({}, o, { level: "upper" });
      const key = [o.showUnder, o.showGuides, o.decor, o.region].join();
      fixedLayer(0, key, (c) => {
        D.drawNetwork(c, rec.network, prep, o);
        if (o.showGuides) {
          c.fillStyle = "#ff00aa";
          for (const q of rec.network.conflicts) { c.beginPath(); c.arc(q.position[0], q.position[1], 3 / cam.scale, 0, 7); c.fill(); }
        }
        D.drawSigns(c, rec.network, o, prep);
      });
      D.drawSignals(ctx, rec.network, frame.signalState, o);
      const lower = [], upper = [];
      for (const a of agents) {
        const z = a.z != null ? a.z : prep.zAt && a.lane != null ? prep.zAt(a.lane, a.s) : 0;
        if (z >= 0.5) upper.push(a);
        else lower.push(z < -4 && !((a.flags | 0) & FLAG.UNDERGROUND) ? Object.assign({}, a, { flags: (a.flags | 0) | FLAG.UNDERGROUND }) : a);
      }
      drawAgents(lower, bad);
      if (D.drawCrossingGates) D.drawCrossingGates(ctx, prep, agents, o);
      // Signals and signs on a bridge or ramp go with the deck.
      if (prep.hasUpper == null) prep.hasUpper = D.hasUpper(rec.network, prep);
      if (prep.hasUpper) {
        fixedLayer(1, key, (c) => {
          D.drawUpper(c, rec.network, prep, o);
          D.drawSigns(c, rec.network, up, prep);
        });
      }
      D.drawSignals(ctx, rec.network, frame.signalState, up);
      if (upper.length) drawAgents(upper, bad);
      if (D.drawPlanCrossings) D.drawPlanCrossings(ctx, rec.network, o);
    } else {
      drawNetwork();
      drawSignals(frame);
      drawAgents(agents, bad);
      if (window.TrafficDetailed && window.TrafficDetailed.drawPlanCrossings) {
        window.TrafficDetailed.drawPlanCrossings(ctx, rec.network, { scale: cam.scale });
      }
    }
    drawScreenOverlays(frame, agents);
    updatePanel(idx, frame, ov);
  }

  // ---------------------------------------------------------------- panel
  function buildLegend() {
    const el = $("legend");
    if ($("colourMode").value === "kind") {
      el.innerHTML = Object.entries(AGENT_COLOUR)
        .map(([k, c]) => `<div><span class="sw" style="background:${c}"></span>${k}</div>`).join("");
    } else {
      const max = rec ? rec.maxSpeed : 0;
      el.innerHTML = `<div style="height:10px;border-radius:2px;background:linear-gradient(90deg,hsl(0,80%,55%),hsl(60,80%,55%),hsl(120,80%,55%))"></div>
        <div style="display:flex;justify-content:space-between" class="muted"><span>0</span><span>${(max * 3.6).toFixed(0)} km/h</span></div>`;
    }
  }

  let lastPanelFrame = null;
  function updatePanel(idx, frame, ov) {
    $("time").textContent = `t = ${cur.toFixed(1)} s`;
    $("scrub").value = idx;
    if (frame !== lastPanelFrame) {
      lastPanelFrame = frame;
      const counts = {};
      let sum = 0, nveh = 0, waiting = 0;
      for (const a of frame.agents) {
        counts[a.kind] = (counts[a.kind] || 0) + 1;
        if (a.kind !== "pedestrian") { sum += a.speed; nveh++; }
        if ((a.flags | 0) & FLAG.WAITING) waiting++;
      }
      let rows = Object.keys(AGENT_COLOUR).filter((k) => counts[k])
        .map((k) => `<tr><td><span class="sw" style="background:${AGENT_COLOUR[k]}"></span>${k}</td><td>${counts[k]}</td></tr>`).join("");
      rows += `<tr><td>all agents</td><td>${frame.agents.length}</td></tr>`;
      rows += `<tr><td>mean vehicle speed</td><td>${nveh ? ((sum / nveh) * 3.6).toFixed(1) : "–"} km/h</td></tr>`;
      rows += `<tr><td>waiting</td><td>${waiting}</td></tr>`;
      $("stats").innerHTML = rows;
      $("overlapNow").innerHTML = ov.length
        ? `<span class="bad">${ov.length} overlap${ov.length > 1 ? "s" : ""} in this frame:</span> ` +
          escapeHtml(ov.slice(0, 6).map(([a, b]) => `${a}↔${b}`).join(", ")) + (ov.length > 6 ? " …" : "")
        : "No overlaps in this frame.";
    }
    if (hover) showTip(hover);
  }

  function showTip(a) {
    const tip = $("tip");
    const fl = a.flags | 0;
    const flags = FLAG_NAMES.filter((_, i) => fl & (1 << i)).join(", ");
    let s = `#${a.id} ${a.kind}\nspeed ${(a.speed * 3.6).toFixed(1)} km/h (${a.speed.toFixed(2)} m/s)\n` +
      `pos ${a.x.toFixed(1)}, ${a.y.toFixed(1)}  heading ${(a.heading * 180 / Math.PI).toFixed(0)}°\n` +
      `size ${a.length} × ${a.width} m`;
    if (a.lane != null) s += `\nlane ${a.lane}` + (a.s != null ? `  s ${a.s.toFixed(1)} m` : "");
    if (a.offset != null) s += `  offset ${a.offset.toFixed(2)} m`;
    if (a.load != null) s += `\nload ${a.load}` + (a.capacity ? ` / ${a.capacity} (${Math.round(100 * a.load / a.capacity)}%)` : "");
    if (flags) s += `\n${flags}`;
    tip.textContent = s;
    tip.style.display = "block";
    const [x, y] = toScreen(a.x, a.y);
    const sw = canvas.clientWidth;
    tip.style.left = Math.min(x + 14, sw - tip.offsetWidth - 4) + "px";
    tip.style.top = Math.max(4, y - tip.offsetHeight - 10) + "px";
  }

  function pick(px, py, tolPx = 6) {
    if (!rec) return null;
    const [wx, wy] = toWorld(px, py);
    const tol = tolPx / cam.scale;
    let best = null, bestD = Infinity;
    for (const a of agentsAt(cur)) {
      if (((a.flags | 0) & FLAG.UNDERGROUND) && !$("optUnder").checked) continue;
      // Distance from point to the agent's rectangle, in its own frame.
      const c = Math.cos(a.heading), s = Math.sin(a.heading);
      const dx = wx - a.x, dy = wy - a.y;
      const lx = Math.abs(dx * c + dy * s) - a.length / 2;
      const ly = Math.abs(-dx * s + dy * c) - a.width / 2;
      const d = Math.hypot(Math.max(lx, 0), Math.max(ly, 0));
      if (d <= tol && d < bestD) { best = a; bestD = d; }
    }
    return best;
  }

  // ---------------------------------------------------------------- scan
  function scanAll() {
    if (!rec) return;
    const r = rec; // stop if another recording is loaded during the scan
    const btn = $("scanBtn");
    btn.disabled = true;
    const hits = [];
    let i = 0;
    const f = rec.frames.slice(); // live frames can be dropped during the scan
    function chunk() {
      if (rec !== r) { btn.disabled = false; return; }
      const end = Math.min(f.length, i + 200);
      for (; i < end; i++) { const o = overlapsOfFrame(f[i]); if (o.length) hits.push([i, o]); }
      $("scanResult").textContent = `Scanning… ${Math.round((100 * i) / f.length)}%`;
      if (i < f.length) { setTimeout(chunk, 0); return; }
      btn.disabled = false;
      $("scanResult").innerHTML = hits.length
        ? `<span class="bad">${hits.length} of ${f.length} frames have overlaps.</span>`
        : `No overlaps in ${f.length} frames.`;
      $("overlapList").innerHTML = "";
      for (const [k, o] of hits.slice(0, 500)) {
        const b = document.createElement("button");
        b.textContent = `t = ${f[k].t.toFixed(2)} s — ${o.map(([a, c]) => a + "↔" + c).slice(0, 3).join(", ")}${o.length > 3 ? " …" : ""}`;
        b.onclick = () => {
          if (rec !== r) return;
          const j = rec.frames.indexOf(f[k]);
          if (j < 0) { $("scanResult").textContent = `The frame at t = ${f[k].t.toFixed(2)} s is no longer kept.`; return; }
          playing = false; syncPlay(); setFrame(j);
        };
        $("overlapList").appendChild(b);
      }
    }
    chunk();
  }

  // ---------------------------------------------------------------- playback
  function syncPlay() { $("playBtn").textContent = playing ? "Pause" : "Play"; }
  function tick(ts) {
    if (playing && rec) {
      if (lastTs != null) {
        cur += ((ts - lastTs) / 1000) * parseFloat($("rate").value);
        const end = rec.frames[rec.frames.length - 1].t;
        if (cur >= end) { cur = end; playing = false; syncPlay(); }
      }
      lastTs = ts;
      draw();
    } else {
      lastTs = null;
    }
    requestAnimationFrame(tick);
  }
  function step(d) {
    if (!rec) return;
    playing = false; syncPlay();
    const base = pin && pin.t === cur ? pin.idx : frameIndexAt(cur + 1e-9);
    setFrame(Math.max(0, Math.min(rec.frames.length - 1, base + d)));
  }
  // Go to one frame by index. The pin keeps the index when frames share a time.
  function setFrame(i) {
    pin = { t: rec.frames[i].t, idx: i };
    cur = pin.t;
    draw();
  }

  // ---------------------------------------------------------------- input
  $("openBtn").onclick = $("open2").onclick = () => $("file").click();
  $("file").onchange = (e) => { if (e.target.files[0]) readFile(e.target.files[0]); e.target.value = ""; };
  $("playBtn").onclick = () => {
    if (!rec) return;
    // A recording plays again from the start; a live run stays at its newest frame.
    if (!playing && !rec.live && cur >= rec.frames[rec.frames.length - 1].t) cur = rec.frames[0].t;
    playing = !playing; syncPlay();
  };
  $("stepBack").onclick = () => step(-1);
  $("stepFwd").onclick = () => step(1);
  $("scrub").oninput = (e) => { if (rec) setFrame(+e.target.value); };
  $("fitBtn").onclick = () => { follow = null; fit(); draw(); };
  $("scanBtn").onclick = scanAll;
  $("colourMode").onchange = () => { buildLegend(); draw(); };
  for (const id of ["optInterp", "optIds", "optUnder", "optConflicts", "optDecor", "styleMode", "markStyle"]) $(id).onchange = draw;

  const stage = $("stage");
  stage.addEventListener("dragover", (e) => { e.preventDefault(); $("drop").classList.add("over"); });
  stage.addEventListener("dragleave", () => $("drop").classList.remove("over"));
  stage.addEventListener("drop", (e) => {
    e.preventDefault();
    $("drop").classList.remove("over");
    const f = e.dataTransfer.files[0];
    if (f) readFile(f);
  });

  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const r = canvas.getBoundingClientRect();
    const px = e.clientX - r.left, py = e.clientY - r.top;
    const before = toWorld(px, py);
    cam.scale = Math.max(0.02, Math.min(400, cam.scale * Math.exp(-e.deltaY * 0.0015)));
    if (follow == null) {
      const after = toWorld(px, py);
      cam.x += before[0] - after[0];
      cam.y += before[1] - after[1];
    }
    draw();
  }, { passive: false });

  // Pointer input. One pointer: drag to pan, tap/click to follow an agent.
  // Two pointers (touch): pinch to zoom about the midpoint, and pan.
  let drag = null;
  const pointers = new Map(); // pointerId -> {x, y} in canvas pixels
  let pinch = null;
  function localXY(e) {
    const r = canvas.getBoundingClientRect();
    return { x: e.clientX - r.left, y: e.clientY - r.top };
  }
  function startPinch() {
    const [a, b] = [...pointers.values()];
    const mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
    pinch = { dist: Math.max(1, Math.hypot(a.x - b.x, a.y - b.y)), scale: cam.scale, world: toWorld(mid.x, mid.y) };
    follow = null;
  }
  canvas.addEventListener("pointerdown", (e) => {
    pointers.set(e.pointerId, localXY(e));
    try { canvas.setPointerCapture(e.pointerId); } catch (_) { /* synthetic pointer */ }
    if (pointers.size === 2) { drag = null; startPinch(); return; }
    if (pointers.size > 2) return;
    drag = { x: e.clientX, y: e.clientY, cx: cam.x, cy: cam.y, moved: false };
  });
  canvas.addEventListener("pointermove", (e) => {
    if (pointers.has(e.pointerId)) pointers.set(e.pointerId, localXY(e));
    if (pinch && pointers.size >= 2) {
      const [a, b] = [...pointers.values()];
      const mid = { x: (a.x + b.x) / 2, y: (a.y + b.y) / 2 };
      const d = Math.max(1, Math.hypot(a.x - b.x, a.y - b.y));
      cam.scale = Math.max(0.02, Math.min(400, pinch.scale * (d / pinch.dist)));
      // Keep the world point that was under the start midpoint under the
      // current midpoint (zoom and pan together).
      const w = toWorld(mid.x, mid.y);
      cam.x += pinch.world[0] - w[0];
      cam.y += pinch.world[1] - w[1];
      draw();
      return;
    }
    if (drag) {
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      if (Math.abs(dx) + Math.abs(dy) > 3) { drag.moved = true; canvas.classList.add("dragging"); follow = null; }
      if (drag.moved) { cam.x = drag.cx - dx / cam.scale; cam.y = drag.cy + dy / cam.scale; draw(); }
      return;
    }
    if (e.pointerType === "touch") return;
    const p = localXY(e);
    hover = pick(p.x, p.y);
    if (!hover) $("tip").style.display = "none";
    if (!playing) draw();
  });
  function endPointer(e) {
    pointers.delete(e.pointerId);
    if (pinch) {
      // After a pinch, do not treat the last finger as a tap or drag.
      if (pointers.size < 2) pinch = null;
      drag = null;
      canvas.classList.remove("dragging");
      return;
    }
    if (e.type === "pointerup" && drag && !drag.moved) {
      const p = localXY(e);
      const a = pick(p.x, p.y, e.pointerType === "touch" ? 16 : 6);
      follow = a ? a.id : null;
      draw();
    }
    drag = null;
    canvas.classList.remove("dragging");
  }
  canvas.addEventListener("pointerup", endPointer);
  canvas.addEventListener("pointercancel", endPointer);
  canvas.addEventListener("pointerleave", () => { hover = null; $("tip").style.display = "none"; });

  window.addEventListener("keydown", (e) => {
    const tag = e.target.tagName;
    // Leave keys to text fields, and Space/Enter to focused buttons and lists.
    if ((tag === "INPUT" && e.target.type !== "range") || tag === "TEXTAREA" || tag === "SELECT") return;
    if (e.key === " " && tag === "BUTTON") return;
    if (e.key === " ") { e.preventDefault(); $("playBtn").click(); }
    else if (e.key === ",") step(-1);
    else if (e.key === ".") step(1);
    else if (e.key === "f" || e.key === "F") $("fitBtn").click();
    else if (e.key === "c" || e.key === "C") {
      const m = $("colourMode"); m.value = m.value === "kind" ? "speed" : "kind"; m.onchange();
    } else if (e.key === "Escape") { follow = null; draw(); }
  });
  window.addEventListener("resize", resize);

  // ---------------------------------------------------------------- start
  resize();
  syncPlay();
  requestAnimationFrame(tick);
  // A page may embed a recording as window.TRAFFIC_RECORDING (a string).
  if (typeof window.TRAFFIC_RECORDING === "string") {
    load(window.TRAFFIC_RECORDING, window.TRAFFIC_RECORDING_NAME || "embedded recording");
  } else {
    // ?src=path loads a recording over HTTP (when the page is served).
    const src = new URLSearchParams(location.search).get("src");
    if (src) {
      fetch(src).then((r) => { if (!r.ok) throw new Error(r.status + " " + r.statusText); return r.text(); })
        .then((t) => load(t, src.split("/").pop()))
        .catch((e) => alertBox(`Cannot load ${src}: ${e.message}`));
    }
  }

  // For tests and the browser console.
  window.trafficViewer = {
    load, findOverlaps, overlap, footprint, liveStart, livePush,
    get recording() { return rec; },
    seek(t) { cur = t; draw(); },
    lookAt(x, y, scale) { follow = null; cam.x = x; cam.y = y; if (scale) cam.scale = scale; draw(); },
    get time() { return cur; },
    debugCam() { return { x: cam.x, y: cam.y, scale: cam.scale, follow }; },
  };
})();
