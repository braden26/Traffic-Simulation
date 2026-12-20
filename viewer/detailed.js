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
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i], seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if ((want <= seg || i === pts.length - 1) && seg > 0) {
        const u = Math.min(1, want / seg);
        return { p: [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u], d: [(b[0] - a[0]) / seg, (b[1] - a[1]) / seg] };
      }
      want -= seg;
    }
    return { p: pts[0], d: [1, 0] };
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
    // side = +1 is the left edge in the travel direction, -1 the right edge.
    const kerbSide = lht ? 1 : -1;
    const lines = [];     // { pts, style }
    const kerbEdges = []; // edges on the kerb side, for street lights
    for (const l of veh) {
      for (const side of [1, -1]) {
        const edge = offsetPolyline(l.points, (side * l.width) / 2);
        const m = pointAt(edge, polyLength(edge) / 2);
        let nb = null;
        for (const o of veh) {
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
            lines.push({ pts: offsetPolyline(l.points, inset), style: "edgeKerb" });
            kerbEdges.push({ lane: l, pts: edge });
          } else {
            // Edge on the centre side with no lane beyond: one-way street
            // or divided road. US: yellow; elsewhere white.
            lines.push({ pts: offsetPolyline(l.points, inset), style: "edgeMedian" });
          }
          continue;
        }
        const o = nb.lane;
        const aBike = l.kind === "bike", bBike = o.kind === "bike";
        if (aBike !== bBike) {
          if (!aBike) {
            lines.push({ pts: edge, style: "bikeSep" });
            if (side === kerbSide) kerbEdges.push({ lane: l, pts: edge, bike: true });
          }
          continue;
        }
        if (l.id > o.id) continue; // each shared edge once
        // A bus lane next to a general lane in the same direction: wide solid
        // white line (MUTCD preferential lane marking).
        if (nb.same && (l.kind === "bus") !== (o.kind === "bus")) lines.push({ pts: edge, style: "busSep" });
        else if (nb.same) lines.push({ pts: edge, style: aBike ? "bikeLane" : "lane" });
        else lines.push({ pts: edge, style: aBike ? "bikeLane" : "centre" });
      }
    }

    // Movements out of each lane end, from connectors that start there.
    const outTurns = new Map();
    const connTurn = new Map();
    for (const c of conns) {
      const turn = c.turn || geometricTurn(c.points);
      connTurn.set(c.id, turn);
      const s = c.points[0];
      for (const l of veh) {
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
    const stops = [];
    const arrows = [];
    for (const l of veh) {
      if (l.kind === "tram" || !outTurns.has(l.id)) continue;
      const e = endInfo(l.points);
      const signal = heads.some((h) => Math.hypot(h.position[0] - e.p[0], h.position[1] - e.p[1]) < 2.0);
      let control = signal ? "signal" : null;
      if (!control) {
        for (const sg of signs) {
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
        stops.push({ a: [c[0] + nx * hw, c[1] + ny * hw], b: [c[0] - nx * hw, c[1] - ny * hw], d: e.d, kind: control === "yield" ? "yield" : "bar", depth });
      }
      // Turn arrow, its head 6 m before the lane end, on general and bus lanes.
      const len = polyLength(l.points);
      // A lane that allows left, straight and right gets no arrow: the
      // arrow would tell the driver nothing.
      const tt = outTurns.get(l.id);
      const all = tt.has("left") && tt.has("straight") && tt.has("right");
      if ((l.kind === "road" || l.kind === "bus") && len >= 25 && !all) {
        const at = pointAt(l.points, len - 6 - 2.5);
        arrows.push({ p: at.p, d: at.d, turns: [...tt], lht });
      }
    }

    // Word and symbol markings along lanes.
    const words = [];
    for (const l of veh) {
      const len = polyLength(l.points);
      if (l.kind === "bus" && len >= 40) {
        for (let s = 12; s < len - 20; s += 80) words.push({ lane: l, at: pointAt(l.points, s), kind: "bus", s });
      }
      if (l.kind === "bike" && len >= 20) {
        for (let s = 8; s < len - 6; s += 50) words.push({ lane: l, at: pointAt(l.points, s), kind: "bike", s });
      }
    }

    // Tram and rail track, offset by half the standard gauge (1.435 m).
    const rails = [];
    for (const l of lanes) {
      if (l.kind !== "tram" && l.kind !== "rail") continue;
      rails.push({ kind: l.kind, a: offsetPolyline(l.points, -0.7175), b: offsetPolyline(l.points, 0.7175), centre: l.points, width: l.width });
    }

    // Decoration: street trees on the outer side of sidewalks, street lights
    // at the kerb, bus shelters at bus and tram stops.
    const surface = lanes.filter((l) => l.kind !== "rail");
    const grid = segmentGrid(surface, 10);
    const walks = lanes.filter((l) => l.kind === "sidewalk");
    const lights = [];
    for (const k of kerbEdges) {
      if (k.bike) continue;
      const len = polyLength(k.pts);
      if (len < 30) continue;
      for (let s = 15; s <= len - 10; s += 30) {
        const at = pointAt(k.pts, s);
        const out = lht ? [-at.d[1], at.d[0]] : [at.d[1], -at.d[0]];
        const p = [at.p[0] + out[0] * 0.5, at.p[1] + out[1] * 0.5];
        // Never on a carriageway or crossing: on grass, or on a sidewalk.
        if (grid.clearance(p) < 0 && !onAny(walks, p)) continue;
        lights.push({ p, toward: [-out[0], -out[1]] });
      }
    }
    const posts = [...(net.signs || []).map((q) => q.position), ...(net.signals || []).map((q) => q.position), ...lights.map((q) => q.p)];
    const trees = [];
    const treeGrid = new Map();
    const tooCloseToTree = (p, r) => {
      const cx = Math.floor(p[0] / 8), cy = Math.floor(p[1] / 8);
      for (let x = cx - 1; x <= cx + 1; x++) for (let y = cy - 1; y <= cy + 1; y++) {
        for (const t of treeGrid.get(x + "," + y) || []) if (Math.hypot(t.p[0] - p[0], t.p[1] - p[1]) < t.r + r + 0.5) return true;
      }
      return false;
    };
    for (const w of walks) {
      const len = polyLength(w.points);
      if (len < 20) continue;
      for (let s = 8; s <= len - 8; s += 11) {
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
          if (posts.some((q) => Math.hypot(q[0] - p[0], q[1] - p[1]) < r + 0.4)) continue;
          const t = { p, r, shade: hash(w.id * 31 + Math.round(s) * 7 + side + 2) % 3 };
          trees.push(t);
          const k = Math.floor(p[0] / 8) + "," + Math.floor(p[1] / 8);
          let c = treeGrid.get(k); if (!c) treeGrid.set(k, (c = [])); c.push(t);
        }
      }
    }
    const shelters = [];
    for (const st of net.stops || []) {
      if (st.kind !== "bus" && st.kind !== "tram") continue;
      let best = null;
      for (const w of walks) {
        const q = nearest(w.points, st.position);
        if (q.d < 12 && (!best || q.d < best.q.d)) best = { w, q };
      }
      if (!best) continue;
      const { w, q } = best;
      // Outer side of the sidewalk: away from the stop.
      let n = [-q.dir[1], q.dir[0]];
      if ((st.position[0] - q.at[0]) * n[0] + (st.position[1] - q.at[1]) * n[1] > 0) n = [-n[0], -n[1]];
      const p = [q.at[0] + n[0] * (w.width / 2 + 0.9), q.at[1] + n[1] * (w.width / 2 + 0.9)];
      if (grid.clearance(p) < 0.8) continue;
      shelters.push({ p, d: q.dir, n, kind: st.kind });
    }
    // Crosswalk paint only on the carriageway: cut off the ends that lie on
    // a sidewalk (the recording often runs a crossing from sidewalk centre
    // to sidewalk centre).
    const crossings = [];
    for (const l of lanes) {
      if (l.kind !== "crosswalk") continue;
      const len = polyLength(l.points);
      let s0 = 0, s1 = len;
      while (s0 < len && onAny(walks, pointAt(l.points, s0).p)) s0 += 0.1;
      while (s1 > s0 && onAny(walks, pointAt(l.points, s1).p)) s1 -= 0.1;
      if (s1 - s0 < 0.5) continue;
      crossings.push({ lane: l, pts: subPolyline(l.points, s0, s1) });
    }
    const keptTrees = trees.filter((t) => !shelters.some((s) => Math.hypot(s.p[0] - t.p[0], s.p[1] - t.p[1]) < t.r + 2.3));
    return { lines, stops, arrows, words, rails, crossings, trees: keptTrees, lights, shelters, lht, connTurn };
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
  function drawNetwork(ctx, net, prep, o) {
    const px = o.px;
    const us = o.region !== "intl";
    ctx.save();
    ctx.lineJoin = "round";
    if (o.showUnder) {
      for (const r of prep.rails) {
        if (r.kind !== "rail") continue;
        for (const s of [-1, 1]) stroke(ctx, offsetPolyline(r.centre, (s * (r.width + 1)) / 2), PAL.tunnel, 0.25, [2, 2]);
      }
    }
    for (const l of net.lanes) {
      if ((l.kind !== "sidewalk" && l.kind !== "shared") || l.points.length < 2) continue;
      stroke(ctx, l.points, PAL.kerb, l.width + 0.3, [], "round");
    }
    for (const l of net.lanes) {
      if ((l.kind !== "sidewalk" && l.kind !== "shared") || l.points.length < 2) continue;
      stroke(ctx, l.points, l.kind === "shared" ? "#b0a58c" : PAL.sidewalk, l.width, [], "round");
    }
    for (const l of net.lanes) {
      if (!l.connector || l.points.length < 2) continue;
      stroke(ctx, l.points, PAL.asphaltJunction, l.width + 0.6, [], "round");
    }
    for (const j of net.junctions || []) {
      if (j.polygon.length < 3) continue;
      ctx.fillStyle = PAL.asphaltJunction;
      path(ctx, j.polygon); ctx.closePath(); ctx.fill();
    }
    for (const l of net.lanes) {
      if (l.connector || l.points.length < 2) continue;
      const c = { road: PAL.asphalt, bus: PAL.busLane, bike: PAL.bikeLane, tram: PAL.tramBed }[l.kind];
      if (c) stroke(ctx, l.points, c, l.width + 0.02, [], "butt");
    }
    for (const c of prep.crossings || []) {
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
    if (o.scale > 1.2) {
      for (const m of prep.lines) {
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
        if (s.kind === "bar") stroke(ctx, [s.a, s.b], PAL.white, s.depth);
        else drawYieldLine(ctx, s);
      }
    }
    if (o.scale > 2.5) {
      for (const a of prep.arrows) drawArrow(ctx, a, PAL.white);
      for (const w of prep.words) {
        if (w.kind === "bus") drawBusWords(ctx, w, us);
        else drawBikeSymbol(ctx, w);
      }
    }
    for (const r of prep.rails) {
      if (r.kind === "rail" && !o.showUnder) continue;
      ctx.globalAlpha = r.kind === "rail" ? 0.45 : 1;
      if (r.kind === "tram") {
        stroke(ctx, r.a, "rgba(0,0,0,0.35)", 0.25);
        stroke(ctx, r.b, "rgba(0,0,0,0.35)", 0.25);
      }
      const w = Math.max(0.1, 0.8 * px);
      stroke(ctx, r.a, PAL.rail, w);
      stroke(ctx, r.b, PAL.rail, w);
      ctx.globalAlpha = 1;
    }
    if (o.showGuides) {
      for (const l of net.lanes) {
        if (!l.connector || l.points.length < 2) continue;
        stroke(ctx, l.points, "rgba(255,255,255,0.18)", Math.max(0.08, px), [], "round");
      }
    }
    ctx.setLineDash([]);
    if (o.decor) drawDecor(ctx, prep, o);
    ctx.restore();
  }

  function drawYieldLine(ctx, s) {
    // Triangles: base 18 in, height 1.5 x base, 6 in apart, apex pointing at
    // the approaching driver (MUTCD 3B.19).
    const base = 18 * IN, h = 1.5 * base, gap = 6 * IN;
    const L = Math.hypot(s.b[0] - s.a[0], s.b[1] - s.a[1]);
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
    for (const s of prep.shelters) {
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
  function drawSignals(ctx, net, states, o) {
    const blink = Math.floor(o.now / 500) % 2 === 1;
    // True size when zoomed in; up to 3x larger when zoomed out so the
    // state stays visible (a head is at least about 12 px long).
    const k = o.scale ? Math.min(3, Math.max(1, 12 / (1.1 * o.scale))) : 1;
    for (const s of net.signals || []) drawSignalHead(ctx, s, states.get(s.id) || "off", blink, k);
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
      default:
        ctx.fillStyle = "#ddd"; ctx.fillRect(-w / 2, -h / 2, w, h);
        text(ctx, "?", 0, 0, h * 0.6, "#333");
    }
  }
  function drawSigns(ctx, net, o) {
    const us = o.region !== "intl";
    const minPx = o.signPx || 18;
    for (const s of net.signs || []) {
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
      case "car": drawCar(ctx, a, paint || CAR_PAINT[hash(a.id) % CAR_PAINT.length], braking, blinkSide, blinkOn); break;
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

  window.TrafficDetailed = {
    prepare, drawNetwork, drawSignals, drawSignalHead, drawSigns, drawSignFace, signSize, drawAgent,
    drawArrow, drawYieldLine, drawBikeSymbol, personKind, carType, geometricTurn, hash, PAL,
  };
})();
