// Detailed top-down style for the traffic viewer.
//
// viewer.js calls these functions with the canvas already in world
// coordinates (metres, y up). Nothing here changes the recording. The debug
// style in viewer.js stays available; this file only adds a second look.
//
// What is derived (the recording does not carry it):
// - Lane markings come from lane geometry. Two lanes whose edges touch get a
//   line between them: dashed if they run the same way, solid if they run
//   opposite ways. A lane edge with no neighbour gets an edge line.
// - A stop line is drawn where a lane ends at a junction. It is solid if a
//   signal head is at the lane end, otherwise dashed (give way). This is an
//   approximation: the recording has no sign data.
"use strict";

(function () {
  const PAL = {
    ground: "#5f7a52",
    asphalt: "#3b3d42",
    asphaltJunction: "#3f4146",
    busLane: "#6e3a34",
    bikeLane: "#3d6650",
    tramBed: "#4a4650",
    sidewalk: "#b8b3a6",
    kerb: "#8e897d",
    crossingBase: "#3b3d42",
    marking: "rgba(240,240,232,0.92)",
    yellow: "rgba(236,196,64,0.95)",
    rail: "#9aa0a8",
    tunnel: "rgba(20,20,24,0.35)",
  };
  // A realistic spread of car paint colours.
  const CAR_PAINT = ["#e9e9e6", "#e9e9e6", "#1d1e20", "#1d1e20", "#8d9196", "#b9bcc0", "#b9bcc0",
    "#2f4f7f", "#8c1f1f", "#5a6b58", "#c9b48a", "#3a3f6b", "#d26a1e"];
  const CLOTHES = ["#2d3e63", "#7a2e2e", "#3f5f3f", "#d9d0c0", "#202020", "#6b4f8a", "#c07a2a", "#4f7f9f"];
  const BUS_PAINT = "#c8372d";
  const TRAM_PAINT = "#e7e3ef";
  const TRAIN_PAINT = "#d8c24a";

  function hash(id) {
    // Small integer hash so colours stay the same for an agent's whole life.
    let x = Number(id % 2147483647) | 0;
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
      // Mitre correction, limited so sharp corners do not spike.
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
  function midPoint(pts) {
    let want = polyLength(pts) / 2;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i], seg = Math.hypot(b[0] - a[0], b[1] - a[1]);
      if (want <= seg && seg > 0) {
        const u = want / seg;
        return { p: [a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u], d: [(b[0] - a[0]) / seg, (b[1] - a[1]) / seg] };
      }
      want -= seg;
    }
    const a = pts[0], b = pts[pts.length - 1], l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return { p: a, d: [(b[0] - a[0]) / l, (b[1] - a[1]) / l] };
  }
  // Distance from p to polyline, and the segment direction there.
  function nearest(pts, p) {
    let best = Infinity, dir = [1, 0], inside = false;
    for (let i = 1; i < pts.length; i++) {
      const a = pts[i - 1], b = pts[i];
      const dx = b[0] - a[0], dy = b[1] - a[1], l2 = dx * dx + dy * dy || 1;
      const t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / l2;
      const tc = Math.max(0, Math.min(1, t));
      const d = Math.hypot(p[0] - (a[0] + dx * tc), p[1] - (a[1] + dy * tc));
      if (d < best) { best = d; const l = Math.sqrt(l2); dir = [dx / l, dy / l]; inside = t >= -0.01 && t <= 1.01; }
    }
    return { d: best, dir, inside };
  }
  function endInfo(pts) {
    const n = pts.length, a = pts[n - 2], b = pts[n - 1];
    const l = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1;
    return { p: b, d: [(b[0] - a[0]) / l, (b[1] - a[1]) / l] };
  }

  const VEHICLE_LANES = new Set(["road", "bus", "bike", "tram", "shared"]);

  // ------------------------------------------------------------ prepare
  // Work out markings once per recording.
  function prepare(net) {
    const lanes = net.lanes.filter((l) => l.points.length >= 2);
    const veh = lanes.filter((l) => !l.connector && VEHICLE_LANES.has(l.kind));
    const lines = []; // { pts, style: "dash"|"solid"|"edge"|"bikeSep"|"centre", width }
    for (const l of veh) {
      for (const side of [1, -1]) {
        const edge = offsetPolyline(l.points, (side * l.width) / 2);
        const m = midPoint(edge);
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
        if (!nb) {
          if (l.kind === "road" || l.kind === "bus" || l.kind === "shared")
            lines.push({ pts: offsetPolyline(l.points, side * (l.width / 2 - 0.25)), style: "edge" });
          continue;
        }
        const o = nb.lane;
        const aBike = l.kind === "bike", bBike = o.kind === "bike";
        if (aBike !== bBike) {
          // Separation line between a bike lane and a traffic lane, drawn
          // from the traffic lane only.
          if (!aBike) lines.push({ pts: edge, style: "bikeSep" });
          continue;
        }
        if (l.id > o.id) continue; // each shared edge once
        if (nb.same) lines.push({ pts: edge, style: aBike ? "dashThin" : "dash" });
        else lines.push({ pts: edge, style: "centre" });
      }
    }
    // Stop lines at lane ends that lead into a junction.
    const connStarts = lanes.filter((l) => l.connector).map((l) => l.points[0]);
    const heads = (net.signals || []).filter((s) => s.controls !== "pedestrian");
    const stops = [];
    for (const l of veh) {
      if (l.kind === "tram") continue;
      const e = endInfo(l.points);
      const feeds = connStarts.some((p) => Math.hypot(p[0] - e.p[0], p[1] - e.p[1]) < 1.0);
      if (!feeds) continue;
      const signal = heads.some((h) => Math.hypot(h.position[0] - e.p[0], h.position[1] - e.p[1]) < 2.0);
      const back = 0.3;
      const c = [e.p[0] - e.d[0] * back, e.p[1] - e.d[1] * back];
      const nx = -e.d[1], ny = e.d[0], hw = l.width / 2 - 0.1;
      stops.push({ a: [c[0] + nx * hw, c[1] + ny * hw], b: [c[0] - nx * hw, c[1] - ny * hw], solid: signal });
    }
    // Tram rails, also on shared road + tram lanes when the lane name says so
    // (kind "tram"), offset by half the standard gauge (1.435 m).
    const rails = [];
    for (const l of lanes) {
      if (l.kind !== "tram" && l.kind !== "rail") continue;
      rails.push({ kind: l.kind, a: offsetPolyline(l.points, -0.7175), b: offsetPolyline(l.points, 0.7175), centre: l.points, width: l.width });
    }
    return { lines, stops, rails };
  }

  // ------------------------------------------------------------ drawing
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
    r = Math.min(r, w / 2, h / 2);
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

  function drawNetwork(ctx, net, prep, o) {
    const px = o.px;
    ctx.save();
    ctx.lineJoin = "round";
    // Underground rail first: a faint tunnel band.
    if (o.showUnder) {
      // Tunnel walls as faint dashed lines (the tunnel is below ground).
      for (const r of prep.rails) {
        if (r.kind !== "rail") continue;
        for (const s of [-1, 1]) stroke(ctx, offsetPolyline(r.centre, (s * (r.width + 1)) / 2), PAL.tunnel, 0.25, [2, 2]);
      }
    }
    // Sidewalks with a kerb edge.
    for (const l of net.lanes) {
      if (l.kind !== "sidewalk" && l.kind !== "shared") continue;
      if (l.points.length < 2) continue;
      stroke(ctx, l.points, PAL.kerb, l.width + 0.3, [], "round");
    }
    for (const l of net.lanes) {
      if (l.kind !== "sidewalk" && l.kind !== "shared") continue;
      if (l.points.length < 2) continue;
      stroke(ctx, l.points, l.kind === "shared" ? "#b0a58c" : PAL.sidewalk, l.width, [], "round");
    }
    // Junction surface: connectors at full width fill the junction area.
    for (const l of net.lanes) {
      if (!l.connector || l.points.length < 2) continue;
      stroke(ctx, l.points, PAL.asphaltJunction, l.width + 0.6, [], "round");
    }
    for (const j of net.junctions || []) {
      if (j.polygon.length < 3) continue;
      ctx.fillStyle = PAL.asphaltJunction;
      path(ctx, j.polygon); ctx.closePath(); ctx.fill();
    }
    // Lane surfaces.
    for (const l of net.lanes) {
      if (l.connector || l.points.length < 2) continue;
      let c = null;
      if (l.kind === "road") c = PAL.asphalt;
      else if (l.kind === "bus") c = PAL.busLane;
      else if (l.kind === "bike") c = PAL.bikeLane;
      else if (l.kind === "tram") c = PAL.tramBed;
      if (c) stroke(ctx, l.points, c, l.width + 0.02, [], "butt");
    }
    // Crossings.
    for (const l of net.lanes) {
      if (l.kind !== "crosswalk" || l.points.length < 2) continue;
      stroke(ctx, l.points, PAL.crossingBase, l.width, [], "butt");
      if (l.crossing === "zebra" || l.crossing == null) {
        // Zebra bars, 0.5 m wide with 0.5 m gaps, parallel to traffic.
        stroke(ctx, l.points, PAL.marking, l.width * 0.9, [0.5, 0.5]);
      } else if (l.crossing === "signalised") {
        for (const s of [1, -1]) stroke(ctx, offsetPolyline(l.points, (s * l.width) / 2 - s * 0.15), PAL.marking, 0.2, [0.6, 0.4]);
      } else {
        for (const s of [1, -1]) stroke(ctx, offsetPolyline(l.points, (s * l.width) / 2 - s * 0.1), "rgba(240,240,232,0.35)", 0.1, [0.3, 0.6]);
      }
    }
    if (o.scale > 1.2) {
      // Lane markings.
      for (const m of prep.lines) {
        switch (m.style) {
          case "dash": stroke(ctx, m.pts, PAL.marking, 0.15, [3, 6]); break;
          case "dashThin": stroke(ctx, m.pts, PAL.marking, 0.1, [1, 1]); break;
          case "edge": stroke(ctx, m.pts, PAL.marking, 0.12); break;
          case "bikeSep": stroke(ctx, m.pts, PAL.marking, 0.25); break;
          case "centre":
            if (o.yellowCentre) {
              for (const s of [-0.12, 0.12]) stroke(ctx, offsetPolyline(m.pts, s), PAL.yellow, 0.12);
            } else {
              stroke(ctx, m.pts, PAL.marking, 0.15);
            }
            break;
        }
      }
      for (const s of prep.stops) {
        stroke(ctx, [s.a, s.b], PAL.marking, s.solid ? 0.4 : 0.3, s.solid ? [] : [0.5, 0.3]);
      }
    }
    // Rails.
    for (const r of prep.rails) {
      if (r.kind === "rail" && !o.showUnder) continue;
      ctx.globalAlpha = r.kind === "rail" ? 0.45 : 1;
      if (r.kind === "tram") {
        // Street track: darker grooves under each rail.
        stroke(ctx, r.a, "rgba(0,0,0,0.35)", 0.25);
        stroke(ctx, r.b, "rgba(0,0,0,0.35)", 0.25);
      }
      const w = Math.max(0.1, 0.8 * px);
      stroke(ctx, r.a, PAL.rail, w);
      stroke(ctx, r.b, PAL.rail, w);
      ctx.globalAlpha = 1;
    }
    // Movement guides in junctions, only when asked for.
    if (o.showGuides) {
      for (const l of net.lanes) {
        if (!l.connector || l.points.length < 2) continue;
        stroke(ctx, l.points, "rgba(255,255,255,0.18)", Math.max(0.08, px), [], "round");
      }
    }
    ctx.setLineDash([]);
    ctx.restore();
  }

  const LAMP = {
    red: "#ff3b30", amber: "#ffb000", green: "#2fdc62", red_amber: "#ff7a00",
    walk: "#f4f4f4", flashing: "#ffb000", dont_walk: "#ff5a3a", off: "#444",
  };
  function drawSignals(ctx, net, states, o) {
    const blink = Math.floor(o.now / 400) % 2 === 1;
    for (const s of net.signals || []) {
      const st = states.get(s.id) || "off";
      const ped = s.controls === "pedestrian";
      ctx.save();
      ctx.translate(s.position[0], s.position[1]);
      ctx.rotate(s.heading);
      // Housing seen from above: a dark box across the approach.
      ctx.fillStyle = "#16181b";
      const hw = ped ? 0.35 : 0.45, hl = ped ? 0.35 : 0.3;
      roundRect(ctx, -hl, -hw, 2 * hl, 2 * hw, 0.12);
      ctx.fill();
      let c = LAMP[st] || LAMP.off;
      if (st === "flashing" && blink) c = LAMP.off;
      // Glow.
      if (c !== LAMP.off) {
        ctx.fillStyle = c;
        ctx.globalAlpha = 0.25;
        ctx.beginPath(); ctx.arc(0, 0, ped ? 0.6 : 0.75, 0, 7); ctx.fill();
        ctx.globalAlpha = 1;
      }
      ctx.fillStyle = c;
      ctx.beginPath(); ctx.arc(0, 0, ped ? 0.22 : 0.26, 0, 7); ctx.fill();
      ctx.restore();
    }
  }

  // ------------------------------------------------------------ agents
  function shadow(ctx, a, w, l) {
    ctx.fillStyle = "rgba(0,0,0,0.28)";
    roundRect(ctx, -l / 2 + 0.25, -w / 2 - 0.25, l, w, Math.min(0.6, w / 3));
    ctx.fill();
  }
  function lights(ctx, l, w, braking) {
    // Headlights and tail lights.
    ctx.fillStyle = "#fff6c8";
    for (const s of [-1, 1]) { roundRect(ctx, l / 2 - 0.22, s * (w / 2 - 0.32) - 0.14, 0.2, 0.28, 0.05); ctx.fill(); }
    ctx.fillStyle = braking ? "#ff2a1a" : "#8a1c14";
    for (const s of [-1, 1]) { roundRect(ctx, -l / 2 + 0.02, s * (w / 2 - 0.3) - 0.14, 0.18, 0.28, 0.05); ctx.fill(); }
  }
  function drawCar(ctx, a, paint, braking) {
    const l = a.length, w = a.width;
    shadow(ctx, a, w, l);
    ctx.fillStyle = paint;
    roundRect(ctx, -l / 2, -w / 2, l, w, Math.min(0.55, w * 0.3));
    ctx.fill();
    // Glass: windscreen, roof, rear window.
    const roofF = l * 0.18, roofR = -l * 0.22;
    ctx.fillStyle = "#26313d";
    roundRect(ctx, roofF, -w / 2 + 0.18, l * 0.14, w - 0.36, 0.15); ctx.fill();          // windscreen
    roundRect(ctx, roofR - l * 0.1, -w / 2 + 0.22, l * 0.1, w - 0.44, 0.12); ctx.fill(); // rear window
    ctx.fillStyle = paint;
    roundRect(ctx, roofR, -w / 2 + 0.2, roofF - roofR, w - 0.4, 0.2); ctx.fill();         // roof
    ctx.fillStyle = "rgba(0,0,0,0.12)"; ctx.fill();
    lights(ctx, l, w, braking);
  }
  function drawTruck(ctx, a, braking) {
    const l = a.length, w = a.width, cab = Math.min(2.3, l * 0.3);
    shadow(ctx, a, w, l);
    // Box body.
    ctx.fillStyle = "#e4e2dc";
    roundRect(ctx, -l / 2, -w / 2, l - cab - 0.2, w, 0.15); ctx.fill();
    ctx.strokeStyle = "rgba(0,0,0,0.15)"; ctx.lineWidth = 0.06;
    for (let x = -l / 2 + 1.2; x < l / 2 - cab - 0.4; x += 1.2) { ctx.beginPath(); ctx.moveTo(x, -w / 2 + 0.1); ctx.lineTo(x, w / 2 - 0.1); ctx.stroke(); }
    // Cab.
    const paint = ["#2a5d9f", "#b8332b", "#f0f0ec", "#2f6b45"][hash(a.id) % 4];
    ctx.fillStyle = paint;
    roundRect(ctx, l / 2 - cab, -w / 2 + 0.05, cab, w - 0.1, 0.35); ctx.fill();
    ctx.fillStyle = "#26313d";
    roundRect(ctx, l / 2 - 0.55, -w / 2 + 0.2, 0.4, w - 0.4, 0.1); ctx.fill();
    lights(ctx, l, w, braking);
  }
  function drawBus(ctx, a, braking, doorsOpen, kerbSide) {
    const l = a.length, w = a.width;
    shadow(ctx, a, w, l);
    ctx.fillStyle = BUS_PAINT;
    roundRect(ctx, -l / 2, -w / 2, l, w, 0.45); ctx.fill();
    // Roof: light panel and AC units.
    ctx.fillStyle = "#e9e6e0";
    roundRect(ctx, -l / 2 + 0.5, -w / 2 + 0.3, l - 1.4, w - 0.6, 0.25); ctx.fill();
    ctx.fillStyle = "#b9b6b0";
    roundRect(ctx, -l * 0.05, -w / 2 + 0.55, 2.2, w - 1.1, 0.2); ctx.fill();
    if (l > 15) { // articulated: joint
      ctx.fillStyle = "#222"; ctx.fillRect(-l * 0.1 - 0.3, -w / 2, 0.6, w);
    }
    ctx.fillStyle = "#26313d";
    roundRect(ctx, l / 2 - 0.45, -w / 2 + 0.15, 0.35, w - 0.3, 0.1); ctx.fill();
    if (doorsOpen) {
      ctx.fillStyle = "#ffd23a";
      for (const x of [l / 2 - 1.6, -0.5, -l / 2 + 2.2]) ctx.fillRect(x - 0.6, kerbSide * (w / 2) - 0.12, 1.2, 0.24);
    }
    lights(ctx, l, w, braking);
  }
  function drawRailVehicle(ctx, a, paint, carLen, doorsOpen, kerbSide) {
    const l = a.length, w = a.width;
    const n = Math.max(1, Math.round(l / carLen));
    const seg = l / n, gap = 0.35;
    if (!(a.flags & 32)) shadow(ctx, a, w, l);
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
        for (const dx of [-seg * 0.25, seg * 0.25]) {
          for (const s of kerbSide ? [kerbSide] : [-1, 1]) ctx.fillRect(m + dx - 0.6, s * (w / 2) - 0.12, 1.2, 0.24);
        }
      }
    }
    // Pantograph on the first car of a tram.
    if (paint === TRAM_PAINT) {
      ctx.strokeStyle = "#333"; ctx.lineWidth = 0.08;
      const x = l / 2 - seg / 2;
      ctx.beginPath(); ctx.moveTo(x - 0.8, -0.5); ctx.lineTo(x + 0.8, 0.5); ctx.moveTo(x - 0.8, 0.5); ctx.lineTo(x + 0.8, -0.5); ctx.stroke();
    }
    // Driving cab glass at both ends.
    ctx.fillStyle = "#26313d";
    roundRect(ctx, l / 2 - 0.5, -w / 2 + 0.3, 0.35, w - 0.6, 0.1); ctx.fill();
    roundRect(ctx, -l / 2 + 0.15, -w / 2 + 0.3, 0.35, w - 0.6, 0.1); ctx.fill();
  }
  function drawCycle(ctx, a, scooter, paint) {
    const l = a.length;
    const coat = paint || CLOTHES[hash(a.id) % CLOTHES.length];
    ctx.fillStyle = "rgba(0,0,0,0.25)";
    ctx.beginPath(); ctx.ellipse(0.15, -0.15, l / 2, 0.3, 0, 0, 7); ctx.fill();
    // Frame / deck.
    ctx.strokeStyle = scooter ? "#2a2a2a" : "#1a1a1a";
    ctx.lineWidth = scooter ? 0.16 : 0.07;
    ctx.lineCap = "round";
    ctx.beginPath(); ctx.moveTo(-l / 2 + 0.1, 0); ctx.lineTo(l / 2 - 0.1, 0); ctx.stroke();
    // Handlebar.
    ctx.lineWidth = 0.06;
    ctx.beginPath(); ctx.moveTo(l / 2 - 0.35, -0.3); ctx.lineTo(l / 2 - 0.35, 0.3); ctx.stroke();
    // Rider: shoulders and head.
    const rx = scooter ? l / 2 - 0.55 : -0.05;
    ctx.fillStyle = coat;
    ctx.beginPath(); ctx.ellipse(rx, 0, 0.18, 0.24, 0, 0, 7); ctx.fill();
    ctx.fillStyle = scooter ? "#3a2a1e" : (hash(a.id) & 1 ? "#f2f2f2" : "#e2462f"); // hair or helmet
    ctx.beginPath(); ctx.arc(rx + 0.04, 0, 0.11, 0, 7); ctx.fill();
  }
  function drawPerson(ctx, a, t, paint) {
    const h = hash(a.id);
    const coat = paint || CLOTHES[h % CLOTHES.length];
    const hair = ["#2b1d14", "#1a1a1a", "#6b4a2b", "#c9a46a", "#8a8a8a"][(h >>> 4) % 5];
    ctx.fillStyle = "rgba(0,0,0,0.22)";
    ctx.beginPath(); ctx.ellipse(0.1, -0.1, 0.24, 0.28, 0, 0, 7); ctx.fill();
    // Legs swing a little when walking.
    if (a.speed > 0.2) {
      const sw = Math.sin(t * 7 + (h % 10)) * 0.18;
      ctx.strokeStyle = "#2a2a30"; ctx.lineWidth = 0.1; ctx.lineCap = "round";
      ctx.beginPath(); ctx.moveTo(0, 0.08); ctx.lineTo(sw, 0.1); ctx.moveTo(0, -0.08); ctx.lineTo(-sw, -0.1); ctx.stroke();
    }
    ctx.fillStyle = coat;
    ctx.beginPath(); ctx.ellipse(0, 0, 0.13, 0.22, 0, 0, 7); ctx.fill();
    ctx.fillStyle = hair;
    ctx.beginPath(); ctx.arc(0.02, 0, 0.1, 0, 7); ctx.fill();
  }

  // Draw one agent. `paint` overrides the body colour (speed colour mode).
  function drawAgent(ctx, a, o, paint) {
    const fl = a.flags | 0;
    const braking = !!(fl & 1) || (a.accel != null && a.accel < -1.5);
    const doors = !!(fl & 8);
    // Doors open on the kerb side: right in right-hand traffic.
    const kerb = o.leftHand ? 1 : -1;
    ctx.save();
    ctx.translate(a.x, a.y);
    ctx.rotate(a.heading);
    if (fl & 32) ctx.globalAlpha = 0.4;
    switch (a.kind) {
      case "car": drawCar(ctx, a, paint || CAR_PAINT[hash(a.id) % CAR_PAINT.length], braking); break;
      case "truck": drawTruck(ctx, a, braking); break;
      case "bus": drawBus(ctx, a, braking, doors, kerb); break;
      case "tram": drawRailVehicle(ctx, a, paint || TRAM_PAINT, 9.5, doors, 0); break;
      case "train": drawRailVehicle(ctx, a, paint || TRAIN_PAINT, 20, doors, 0); break;
      case "bike": drawCycle(ctx, a, false, paint); break;
      case "e_scooter": drawCycle(ctx, a, true, paint); break;
      case "pedestrian": drawPerson(ctx, a, o.t, paint); break;
      default:
        ctx.fillStyle = paint || "#ccc";
        ctx.fillRect(-a.length / 2, -a.width / 2, a.length, a.width);
    }
    if (paint && (a.kind === "bus" || a.kind === "truck")) {
      // Speed colour mode: tint other kinds with a thin outline.
      ctx.strokeStyle = paint; ctx.lineWidth = 0.25; ctx.globalAlpha = 1;
      ctx.strokeRect(-a.length / 2, -a.width / 2, a.length, a.width);
    }
    ctx.restore();
  }

  window.TrafficDetailed = { prepare, drawNetwork, drawSignals, drawAgent, PAL };
})();
