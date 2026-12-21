// Live demo page: runs the simulation core (crates/traffic-live, WebAssembly)
// in a worker and shows it with viewer.js in live mode. The density slider
// changes the demand while traffic moves (Simulation::set_demand_scale).
//
// The page defines window.LIVE_CONFIG before this script:
//   { scenario: 0 | 1, name, warmUp (s), maxScale, presets: [{ id, label, scale, info }],
//     normalInfo }
// and window.TRAFFIC_LIVE_WASM_BASE64 (live-wasm.js, from scripts/build_pages.py).
"use strict";
{
  const C = window.LIVE_CONFIG;
  const TV = window.trafficViewer;
  const $ = (id) => document.getElementById(id);
  const FRAME_DT = 0.5; // s of simulation time between frames at 1x to 4x
  const LEAD = 1.0;     // s of frames to keep ahead of the shown time
  const HIST_DT = 5;    // s between history samples (charts, throughput)
  const HIST_KEEP = 600 / HIST_DT; // 10 minutes

  // ------------------------------------------------------------ worker
  // The worker owns the WebAssembly instance, so a long step does not stop
  // the drawing. It answers each request with one message.
  const workerSrc = `
    let x = null;
    const text = () => new TextDecoder().decode(new Uint8Array(x.memory.buffer, x.tl_out_ptr(), x.tl_out_len()));
    const panic = () => { try { return new TextDecoder().decode(new Uint8Array(x.memory.buffer, x.tl_panic_ptr(), x.tl_panic_len())); } catch (e) { return ""; } };
    function frame() { x.tl_frame(); const f = text(); x.tl_stats(); return { type: "frame", frame: f, stats: text() }; }
    onmessage = async (e) => {
      const m = e.data;
      try {
        if (m.cmd === "init") {
          const { instance } = await WebAssembly.instantiate(m.bytes, {});
          x = instance.exports;
          if (x.tl_start(m.scenario, m.seed) !== 0) throw new Error("unknown scenario");
          x.tl_set_demand(m.scale);
          x.tl_time_of_day(m.tod.on, m.tod.clock, m.tod.rate);
          x.tl_weather(m.weather);
          x.tl_profile();
          postMessage({ type: "profile", profile: text() });
          // Warm-up: with the fast model on, every street runs in it (no
          // street is on the screen yet), then all come back to full detail
          // before the first frame. The page then sends the real view.
          x.tl_fast_model(m.fast);
          if (m.fast) x.tl_view(1e9, 1e9, 1e9, 1e9);
          for (let t = 0; t < m.warmUp; t += 10) {
            x.tl_advance(Math.min(10, m.warmUp - t));
            postMessage({ type: "progress", t: Math.min(m.warmUp, t + 10), of: m.warmUp });
          }
          if (m.fast) x.tl_view(-1e9, -1e9, 1e9, 1e9);
          x.tl_network();
          postMessage({ type: "network", network: text() });
          postMessage(frame());
        } else if (m.cmd === "demand") {
          x.tl_set_demand(m.scale);
        } else if (m.cmd === "incident") {
          const n = x.tl_add_incident(m.x, m.y, m.whole ? 1 : 0);
          postMessage({ type: "incident", n, error: n ? "" : JSON.parse(text()) });
        } else if (m.cmd === "clearIncidents") {
          x.tl_clear_incidents();
        } else if (m.cmd === "tod") {
          x.tl_time_of_day(m.on, m.clock, m.rate);
        } else if (m.cmd === "heat") {
          if (m.lanes) { x.tl_link_lanes(); postMessage({ type: "linkLanes", lanes: text() }); }
          x.tl_heat();
          postMessage({ type: "heat", heat: text() });
        } else if (m.cmd === "speed") {
          const n = x.tl_speed_limit(m.x, m.y, m.limit);
          postMessage({ type: "speed", n, limit: m.limit, error: n ? "" : JSON.parse(text()) });
        } else if (m.cmd === "pick") {
          const r = x.tl_pick_up(m.id);
          postMessage({ type: "pick", id: m.id, ok: r === 0, error: r === 0 ? "" : JSON.parse(text()) });
        } else if (m.cmd === "drop") {
          const r = m.back ? x.tl_put_back(m.id) : x.tl_put_down(m.id, m.x, m.y);
          postMessage({ type: "drop", id: m.id, ok: r === 0, error: r === 0 ? "" : JSON.parse(text()) });
        } else if (m.cmd === "trip") {
          const r = x.tl_trip(m.id);
          postMessage({ type: "trip", id: m.id, trip: r === 0 ? text() : null });
        } else if (m.cmd === "weather") {
          x.tl_weather(m.kind);
        } else if (m.cmd === "view") {
          x.tl_view(m.x0, m.y0, m.x1, m.y1);
        } else if (m.cmd === "fast") {
          x.tl_fast_model(m.on);
        } else if (m.cmd === "step") {
          x.tl_advance(m.seconds);
          postMessage(frame());
        }
      } catch (err) {
        postMessage({ type: "error", message: String(err && err.message || err), panic: x ? panic() : "" });
      }
    };`;
  let wasmBytes = null;
  function bytes() {
    if (!wasmBytes) {
      const b = atob(window.TRAFFIC_LIVE_WASM_BASE64);
      wasmBytes = new Uint8Array(b.length);
      for (let i = 0; i < b.length; i++) wasmBytes[i] = b.charCodeAt(i);
    }
    return wasmBytes;
  }

  // ------------------------------------------------------------ state
  let worker = null, runId = 0;
  let started = false;   // network and first frame are in the viewer
  let sentView = null, sentAt = -1e9; // last view sent to the core (fast model)
  let linkLanes = null, heat = null, heatPending = false, heatAt = -1e9; // delay map
  let trip = null, tripId = null, tripPending = false, tripAt = -1e9;    // follow camera
  let inFlight = 0;      // step requests not answered yet
  let lastT = 0;         // time of the newest frame
  let shownT = 0;        // time on the screen
  let playing = true;
  let behind = false;    // the simulation could not keep up
  let lastStats = null;
  let hist = [];         // { t, veh, peds, speed, stopped, arrived, scale }
  let seed = 2026;
  let profile = null;    // 24 hourly factors of the time-of-day demand

  const slider = $("scale"), speedSel = $("liveRate"), playBtn = $("playBtn");

  function start() {
    if (worker) worker.terminate();
    const my = ++runId;
    started = false; inFlight = 0; lastT = 0; shownT = 0; hist = []; lastStats = null; behind = false;
    linkLanes = null; heat = null; heatPending = false; heatAt = -1e9;
    trip = null; tripId = null; tripPending = false; tripAt = -1e9; $("tripCard").classList.add("hidden");
    // The new run has nothing in the hand (a reply that was pending is lost).
    held = null; landing = null; pending = false; if (handMode) setHandMode(false);
    $("drop").classList.remove("hidden");
    $("prog").textContent = "Starting the simulation core…";
    let url;
    try {
      url = URL.createObjectURL(new Blob([workerSrc], { type: "text/javascript" }));
      worker = new Worker(url);
    } catch (e) {
      $("prog").textContent = "This browser cannot start the simulation (" + e.message + ").";
      return;
    }
    worker.onmessage = (e) => { if (my === runId) onWorker(e.data); };
    worker.onerror = (e) => { if (my === runId) $("prog").textContent = "The simulation stopped: " + e.message; };
    const copy = bytes().slice(); // the worker gets its own copy
    // With time of day on, the warm-up ends at the chosen start time.
    const tod = todSetting();
    if (tod.on) tod.clock = (tod.clock - C.warmUp * tod.rate + 86400 * 1000) % 86400;
    worker.postMessage({ cmd: "init", bytes: copy.buffer, scenario: C.scenario, seed, scale: +slider.value, tod, warmUp: C.warmUp, fast: $("fastModel").checked ? 1 : 0, weather: +$("weather").value }, [copy.buffer]);
    sentView = null;
    $("seed").textContent = seed;
  }

  let network = null;
  function onWorker(m) {
    if (m.type === "progress") {
      $("prog").textContent = `Warming up: ${Math.round(m.t / 60)} of ${Math.round(m.of / 60)} minutes of traffic simulated…`;
    } else if (m.type === "profile") {
      profile = JSON.parse(m.profile);
    } else if (m.type === "network") {
      network = JSON.parse(m.network);
    } else if (m.type === "frame") {
      const f = JSON.parse(m.frame);
      lastStats = JSON.parse(m.stats);
      if (!started) {
        window.dispatchEvent(new Event("resize"));
        try {
          TV.liveStart(network, f, C.name, { keep: 600 });
        } catch (e) {
          $("prog").textContent = "The simulation output could not be shown: " + e.message;
          return;
        }
        if (C.view) TV.lookAt(C.view.x, C.view.y, C.view.scale);
        started = true;
        shownT = f.t;
      } else {
        inFlight--;
        try { TV.livePush(f); } catch (e) { console.error(e); }
      }
      lastT = f.t;
      sample(lastStats);
      showStats();
    } else if (m.type === "linkLanes") {
      linkLanes = JSON.parse(m.lanes);
    } else if (m.type === "heat") {
      heat = JSON.parse(m.heat);
      heatPending = false;
    } else if (m.type === "speed") {
      $("incHint").textContent = m.n ? (m.limit < 0 ? "Speed limit back to normal on this street." : `Speed limit ${zoneLabel(m.limit)} on this street (${m.n === 2 ? "both directions" : "one way"}).`)
        : `Not changed: ${m.error}.`;
    } else if (m.type === "pick" || m.type === "drop") {
      onHand(m);
    } else if (m.type === "trip") {
      tripPending = false;
      if (m.id === tripId) { trip = m.trip ? JSON.parse(m.trip) : null; showTrip(); }
    } else if (m.type === "incident") {
      $("incHint").textContent = m.n ? (m.n > 1 ? `Street closed: ${m.n} lanes blocked. Drivers choose other routes.` : "One lane blocked.")
        : `Not placed: ${m.error}.`;
    } else if (m.type === "error") {
      $("drop").classList.remove("hidden");
      $("prog").textContent = "The simulation stopped: " + m.message + (m.panic ? " — " + m.panic : "");
      console.error(m);
    }
  }

  // ------------------------------------------------------------ loop
  let lastTs = null;
  function tick(ts) {
    requestAnimationFrame(tick);
    if (!started) { lastTs = null; return; }
    const speed = +speedSel.value;
    if (playing) {
      if (lastTs != null) shownT += Math.min(0.25, (ts - lastTs) / 1000) * speed;
      behind = shownT > lastT + 0.05;
      if (shownT > lastT) shownT = lastT;
      TV.seek(shownT);
    } else {
      shownT = TV.time; // step keys and the scrub bar move the time
    }
    lastTs = ts;
    drawIncidents();
    drawHeat(ts);
    drawTrip(ts);
    drawHand(ts);
    sendView(ts);
    // Keep frames a little ahead of the shown time. Above 4x, frames are
    // further apart (the viewer interpolates between them).
    const dt = FRAME_DT * Math.max(1, speed / 4);
    const lead = LEAD * Math.max(1, speed / 2);
    if (inFlight < 2 && lastT + inFlight * dt < shownT + lead) {
      inFlight++;
      worker.postMessage({ cmd: "step", seconds: dt });
    }
    playBtn.textContent = playing ? "Pause" : "Play";
    const live = lastT - shownT < lead + dt + 0.5;
    $("goLive").disabled = live;
    $("liveState").textContent = !playing ? "paused" : behind ? "the simulation is at its speed limit" : live ? "live" : "replay";
    $("liveState").className = behind && playing ? "bad" : "muted";
  }

  // ------------------------------------------------------------ pick-up tool
  // "Pick up": tap a car, bicycle or person to lift it out of the traffic;
  // it wriggles in the hand. Tap a street (or a sidewalk for a person) to
  // put it down: it goes on to where it was going. Drag still moves the
  // map. Esc, or the button, puts a held road user back where it was.
  let handMode = false, held = null, pending = false, handPos = null, downAt = null;
  // Put down, and drawn on the ground at the drop point until a frame that
  // shows it there is on screen (frames made ahead while it was in the hand
  // do not have it).
  let landing = null;
  const LIFTABLE = new Set(["car", "truck", "bike", "e_scooter", "pedestrian"]);
  function handHint(t) { $("incHint").textContent = t; }
  function setHandMode(on) {
    if (!on && held && !pending) { pending = true; worker.postMessage({ cmd: "drop", id: held.id, back: true }); }
    handMode = on;
    $("pickBtn").setAttribute("aria-pressed", String(on));
    $("stage").classList.toggle("hand", on);
    if (on && incMode) { incMode = null; $("incLane").setAttribute("aria-pressed", "false"); $("incStreet").setAttribute("aria-pressed", "false"); $("zoneBtn").setAttribute("aria-pressed", "false"); $("stage").classList.remove("placing"); }
    handHint(on ? "Tap a car, bicycle or person to pick it up." : "");
  }
  $("pickBtn").onclick = () => setHandMode(!handMode);
  window.addEventListener("keydown", (e) => { if (e.key === "Escape" && handMode) setHandMode(false); });
  // The road user under a world point in the frame on the screen.
  function agentAt(wx, wy) {
    const rec = TV.recording, cam = TV.debugCam();
    if (!rec || !rec.frames.length) return null;
    let f = rec.frames[0];
    for (const g of rec.frames) { if (g.t <= TV.time + 1e-6) f = g; else break; }
    const tol = Math.max(1.0, 14 / cam.scale);
    let best = null, bestD = Infinity;
    for (const a of f.agents || []) {
      const c = Math.cos(a.heading), sn = Math.sin(a.heading), dx = wx - a.x, dy = wy - a.y;
      const lx = Math.abs(dx * c + dy * sn) - (a.length || 1) / 2, ly = Math.abs(-dx * sn + dy * c) - (a.width || 1) / 2;
      const d = Math.hypot(Math.max(lx, 0), Math.max(ly, 0));
      if (d <= tol && d < bestD) { best = a; bestD = d; }
    }
    return best;
  }
  function onHand(m) {
    pending = false;
    if (m.type === "pick") {
      if (m.ok && !handMode) {
        // The tool was closed (Esc) while the pick was on its way: put it back.
        held = null; pending = true;
        worker.postMessage({ cmd: "drop", id: m.id, back: true });
      } else if (m.ok) {
        held = Object.assign({}, held, { id: m.id, since: performance.now() });
        // Frames made before the pick still show it on the road: take it out.
        const rec = TV.recording;
        if (rec) for (const f of rec.frames) if (f.t >= TV.time - 1 && f.agents) f.agents = f.agents.filter((a) => a.id !== m.id);
        handHint(held.kind === "pedestrian" ? "Picked up! Tap a sidewalk to put them down (Esc puts them back)." : "Picked up! Tap a street to put it down (Esc puts it back).");
      }
      else { held = null; handHint(`Not picked up: ${m.error}.`); }
    } else if (m.ok) {
      if (held && held.dropAt) landing = Object.assign({}, held, { wx: held.dropAt[0], wy: held.dropAt[1], since: performance.now() });
      held = null;
      handHint(handMode ? "Put down. It goes on to where it was going. Tap another road user to pick it up." : "");
    } else {
      if (held) held.dropAt = null;
      handHint(`Not put down here: ${m.error}.`);
    }
  }
  // Taps in hand mode (a drag still moves the map).
  $("stage").addEventListener("pointerdown", (e) => { if (handMode) downAt = { x: e.clientX, y: e.clientY }; }, true);
  $("stage").addEventListener("pointermove", (e) => { if (handMode) handPos = { x: e.clientX, y: e.clientY }; }, true);
  $("stage").addEventListener("pointerup", (e) => {
    if (!handMode || !started || e.target.closest("#zoom") || !downAt) return;
    const tap = Math.abs(e.clientX - downAt.x) + Math.abs(e.clientY - downAt.y) < 8;
    downAt = null;
    if (!tap) return;
    // A tap here is ours: end the viewer's drag without its tap (follow).
    e.stopPropagation();
    $("view").dispatchEvent(new PointerEvent("pointercancel", { pointerId: e.pointerId, bubbles: true }));
    handPos = { x: e.clientX, y: e.clientY };
    if (pending) return;
    const [x, y] = worldAt(e);
    if (held) {
      pending = true;
      held.dropAt = [x, y];
      worker.postMessage({ cmd: "drop", id: held.id, x, y });
      return;
    }
    const a = agentAt(x, y);
    if (!a) { handHint("Nothing to pick up there. Tap a car, bicycle or person."); return; }
    if (!LIFTABLE.has(a.kind)) { handHint("Buses, trams and trains keep to their timetable: they cannot be picked up."); return; }
    held = { kind: a.kind, length: a.length || 4.5, width: a.width || 1.8 };
    pending = true;
    worker.postMessage({ cmd: "pick", id: a.id });
  }, true);
  // The held road user, drawn at the pointer: lifted (shadow below), and
  // wriggling. A person kicks their legs and waves their arms.
  function shownFrame() {
    const rec = TV.recording;
    if (!rec || !rec.frames.length) return null;
    let f = rec.frames[0];
    for (const g of rec.frames) { if (g.t <= TV.time + 1e-6) f = g; else break; }
    return f;
  }
  function drawHand(ts) {
    const r = $("view").getBoundingClientRect(), g = $("overlay").getContext("2d"), cam = TV.debugCam();
    let h, sx, sy, lifted;
    if (held && held.id && handPos) {
      h = held; lifted = true;
      sx = handPos.x - r.left; sy = handPos.y - r.top - 18;
    } else if (landing) {
      const f = shownFrame(), age = (ts - landing.since) / 1000;
      if (age > 10 || (f && (f.agents || []).some((a) => a.id === landing.id))) { landing = null; return; }
      h = landing; lifted = false;
      // A short fall from the hand to the ground.
      const fall = Math.max(0, 1 - age / 0.25);
      sx = (landing.wx - cam.x) * cam.scale + r.width / 2;
      sy = (cam.y - landing.wy) * cam.scale + r.height / 2 - 18 * fall;
    } else return;
    const t = (ts - h.since) / 1000;
    // Pixels per metre: a little larger than the map, and never too small
    // to see (a person about 40 px tall, a car about 40 px long).
    // On the ground it has the size of the map.
    const px = lifted ? Math.max(h.kind === "pedestrian" ? 16 : 9, Math.min(8, cam.scale) * 1.6) : Math.max(2, cam.scale);
    g.save();
    g.translate(sx, sy);
    // Shadow on the ground.
    g.fillStyle = "rgba(0,0,0,0.28)";
    if (lifted) { g.beginPath(); g.ellipse(6, 22, (h.kind === "pedestrian" ? 0.6 : h.length / 2) * px, 0.5 * px + 2, 0, 0, 7); g.fill(); }
    const swing = lifted ? Math.sin(t * 9) * 0.35 + Math.sin(t * 23) * 0.08 : 0;
    g.rotate(swing);
    if (h.kind === "pedestrian") {
      const u = px * 0.55, kick = lifted ? Math.sin(t * 14) * 0.9 : 0, wave = lifted ? Math.sin(t * 11 + 1) * 1.1 : 0;
      g.lineCap = "round"; g.strokeStyle = "#1d2433"; g.lineWidth = Math.max(2, u * 0.45);
      // Legs (kicking) and arms (waving).
      for (const [ax, ay, ang, l] of [[-0.35, 1.2, 0.3 + kick, 1.5], [0.35, 1.2, -0.3 - kick, 1.5], [-0.6, -0.2, -0.9 - wave, 1.3], [0.6, -0.2, 0.9 + wave, 1.3]]) {
        g.beginPath(); g.moveTo(ax * u, ay * u); g.lineTo((ax + Math.sin(ang) * l) * u, (ay + Math.cos(ang) * l) * u); g.stroke();
      }
      g.fillStyle = "#e85d3f"; g.beginPath(); g.roundRect(-0.75 * u, -0.6 * u, 1.5 * u, 2.0 * u, 0.5 * u); g.fill();
      g.fillStyle = "#f2c9a0"; g.beginPath(); g.arc(0, -1.15 * u, 0.6 * u, 0, 7); g.fill();
      // Surprised face.
      g.fillStyle = "#1d2433"; g.beginPath(); g.arc(-0.2 * u, -1.25 * u, 0.09 * u + 0.6, 0, 7); g.arc(0.2 * u, -1.25 * u, 0.09 * u + 0.6, 0, 7); g.fill();
      g.beginPath(); g.arc(0, -0.95 * u, 0.13 * u + 0.6, 0, 7); g.fill();
    } else {
      // A vehicle seen from above, nose up, with spinning wheels.
      const L = h.length * px, W = h.width * px, spin = lifted ? Math.sin(t * 30) * 0.15 * px : 0;
      g.fillStyle = "#222";
      for (const [wx, wy] of [[-W / 2, -L * 0.3], [W / 2, -L * 0.3], [-W / 2, L * 0.3], [W / 2, L * 0.3]]) {
        g.fillRect(wx - 0.15 * px, wy - 0.35 * px + spin, 0.3 * px, 0.7 * px);
      }
      g.fillStyle = h.kind === "truck" ? "#d9a13b" : h.kind === "car" ? "#3d7be0" : "#4caf50";
      g.beginPath(); g.roundRect(-W / 2, -L / 2, W, L, Math.min(W, L) * 0.25); g.fill();
      g.fillStyle = "rgba(200,230,255,0.85)";
      if (h.kind === "car" || h.kind === "truck") { g.fillRect(-W * 0.38, -L * 0.3, W * 0.76, L * 0.16); g.fillRect(-W * 0.38, L * 0.18, W * 0.76, L * 0.1); }
      g.strokeStyle = "#111"; g.lineWidth = 1; g.beginPath(); g.roundRect(-W / 2, -L / 2, W, L, Math.min(W, L) * 0.25); g.stroke();
    }
    g.restore();
  }

  // ------------------------------------------------------------ delay map
  // Each street coloured by how fast its traffic moves now against the
  // speed limit: green near the limit, yellow, orange, red for a queue.
  // The core sends new values every 2 s while the map is on.
  function heatColour(r) {
    if (r >= 0.75) return "rgba(46,204,64,0.45)";
    if (r >= 0.5) return "rgba(255,220,0,0.5)";
    if (r >= 0.25) return "rgba(255,133,27,0.55)";
    return "rgba(255,40,40,0.6)";
  }
  function drawHeat(ts) {
    if (!$("heatMap").checked || !started) return;
    if (!heatPending && ts - heatAt > 2000) {
      heatPending = true; heatAt = ts;
      worker.postMessage({ cmd: "heat", lanes: !linkLanes });
    }
    const net = TV.recording && TV.recording.network;
    if (!heat || !linkLanes || !net) return;
    if (!net._laneById) net._laneById = new Map(net.lanes.map((l) => [l.id, l]));
    const r = $("view").getBoundingClientRect(), g = $("overlay").getContext("2d"), cam = TV.debugCam();
    g.save(); g.lineCap = "butt"; g.lineJoin = "round";
    for (let k = 0; k < heat.length; k++) {
      if (heat[k] < 0 || !linkLanes[k]) continue;
      g.strokeStyle = heatColour(heat[k]);
      for (const id of linkLanes[k]) {
        const l = net._laneById.get(id);
        if (!l || !l.points) continue;
        g.lineWidth = Math.max(2, (l.width || 3.2) * cam.scale * 0.8);
        g.beginPath();
        l.points.forEach((q, i) => { const px = (q[0] - cam.x) * cam.scale + r.width / 2, py = (cam.y - q[1]) * cam.scale + r.height / 2; if (i) g.lineTo(px, py); else g.moveTo(px, py); });
        g.stroke();
      }
    }
    g.restore();
  }

  // ------------------------------------------------------------ follow camera
  // Tap a road user: the viewer follows it. The page asks the core for its
  // trip once a second, shows a card and draws the path it has left to go.
  const TRIP_NAMES = { car: "🚗 Car", truck: "🚚 Truck", bus: "🚌 Bus", tram: "🚋 Tram", bicycle: "🚲 Bicycle", e_scooter: "🛴 E-scooter", pedestrian: "🚶 Person" };
  function speedText(v) { return C.units === "mph" ? `${fmt(v / MPH)} mph` : `${fmt(v * 3.6)} km/h`; }
  function distText(m) {
    if (C.units === "mph") return m >= 0.1 * 1609.344 ? `${fmt(m / 1609.344, 1)} mi` : `${fmt(m / 0.3048)} ft`;
    return m >= 1000 ? `${fmt(m / 1000, 1)} km` : `${fmt(m)} m`;
  }
  function minSec(t) { const s = Math.max(0, Math.round(t)); return `${Math.floor(s / 60)}:${String(s % 60).padStart(2, "0")}`; }
  function showTrip() {
    const card = $("tripCard");
    if (!trip) { card.classList.toggle("hidden", tripId == null); if (tripId != null) card.innerHTML = "<b>Not on the road now</b><br>It has arrived, or it is in your hand."; return; }
    const t = trip, rows = [];
    let title = TRIP_NAMES[t.kind] || t.kind;
    if (t.line) title += ` ${t.line}`;
    rows.push(`<b>${title}</b>`);
    rows.push(`Now: ${t.doing}`);
    rows.push(`Speed ${speedText(t.speed)} (wants ${speedText(t.desired_speed)})`);
    if (t.load != null) rows.push(`${fmt(t.load)} on board`);
    rows.push(`Trip so far ${minSec(t.trip_time)} · to go ${distText(t.remaining)}`);
    if (t.waiting >= 1) rows.push(`Waiting ${minSec(t.waiting)}`);
    rows.push(`<span class="muted">Blue line: the way it goes. Drag the map or press Esc to stop following.</span>`);
    card.innerHTML = rows.join("<br>");
    card.classList.remove("hidden");
  }
  function drawTrip(ts) {
    const id = started ? TV.debugCam().follow : null;
    if (id == null) {
      if (tripId != null) { tripId = null; trip = null; $("tripCard").classList.add("hidden"); }
      return;
    }
    if (id !== tripId) { tripId = id; trip = null; tripAt = -1e9; tripPending = false; }
    if (!tripPending && ts - tripAt > 1000) { tripPending = true; tripAt = ts; worker.postMessage({ cmd: "trip", id }); }
    if (!trip || !trip.path || trip.path.length < 2) return;
    const r = $("view").getBoundingClientRect(), g = $("overlay").getContext("2d"), cam = TV.debugCam();
    const toS = (p) => [(p[0] - cam.x) * cam.scale + r.width / 2, (cam.y - p[1]) * cam.scale + r.height / 2];
    const me = agentsNow().find((a) => a.id === id);
    const pts = trip.path.slice();
    if (me) pts[0] = [me.x, me.y];
    g.save();
    g.lineJoin = "round"; g.lineCap = "round";
    for (const [w, col, dash] of [[6, "rgba(11,18,32,0.55)", []], [3, "#5aa9ff", [10, 7]]]) {
      g.lineWidth = w; g.strokeStyle = col; g.setLineDash(dash);
      g.lineDashOffset = -(ts / 60) % 17;
      g.beginPath();
      pts.forEach((p, i) => { const [x, y] = toS(p); if (i) g.lineTo(x, y); else g.moveTo(x, y); });
      g.stroke();
    }
    // Destination: a small flag.
    const [fx, fy] = toS(pts[pts.length - 1]);
    g.setLineDash([]);
    g.strokeStyle = "#e8eefc"; g.lineWidth = 2;
    g.beginPath(); g.moveTo(fx, fy); g.lineTo(fx, fy - 22); g.stroke();
    g.fillStyle = "#5aa9ff";
    g.beginPath(); g.moveTo(fx, fy - 22); g.lineTo(fx + 14, fy - 17); g.lineTo(fx, fy - 12); g.closePath(); g.fill();
    g.fillStyle = "#e8eefc"; g.beginPath(); g.arc(fx, fy, 3, 0, 2 * Math.PI); g.fill();
    g.restore();
  }

  // ------------------------------------------------------------ weather and night
  // Rain and snow change the drivers in the core (tl_weather). The page
  // draws the sky on the overlay: falling rain or snow, and at night a dark
  // tint with headlight beams and tail lights cut into it (own drawing).
  $("weather").onchange = () => { if (worker && started) worker.postMessage({ cmd: "weather", kind: +$("weather").value }); };
  let drops = [], skyTs = null;
  // Darkness 0 (day) to 1 (night). By the clock: dark from 20:00 to 5:00,
  // with an hour of dusk and of dawn; day when the time of day is off.
  function darkness() {
    const mode = $("light").value;
    if (mode === "day") return 0;
    if (mode === "night") return 1;
    if (!lastStats || lastStats.clock < 0) return 0;
    const h = (lastStats.clock / 3600) % 24;
    if (h >= 20 || h < 5) return 1;
    if (h >= 19) return h - 19;
    if (h < 6) return 6 - h;
    return 0;
  }
  // Road users at the time on the screen, moved between the two frames
  // around it as the viewer does.
  function agentsNow() {
    const rec = TV.recording;
    if (!rec || !rec.frames.length) return [];
    const fr = rec.frames, t = TV.time;
    let i = 0;
    while (i + 1 < fr.length && fr[i + 1].t <= t + 1e-6) i++;
    const f0 = fr[i], f1 = fr[i + 1];
    if (!f1 || !f0.agents) return f0.agents || [];
    if (!f1._byId) f1._byId = new Map((f1.agents || []).map((a) => [a.id, a]));
    const u = Math.min(1, Math.max(0, (t - f0.t) / Math.max(1e-6, f1.t - f0.t)));
    return f0.agents.map((a) => {
      const b = f1._byId.get(a.id);
      if (!b) return a;
      let dh = b.heading - a.heading;
      dh = Math.atan2(Math.sin(dh), Math.cos(dh));
      return Object.assign({}, a, { x: a.x + (b.x - a.x) * u, y: a.y + (b.y - a.y) * u, heading: a.heading + dh * u });
    });
  }
  const LIT = new Set(["car", "truck", "bus", "tram", "bike", "e_scooter"]);
  function drawSky(g, r) {
    const ts = performance.now(), dt = skyTs == null ? 0 : Math.min(0.1, (ts - skyTs) / 1000);
    skyTs = ts;
    const dark = darkness(), kind = +$("weather").value;
    if (dark > 0) {
      const cam = TV.debugCam(), sc = cam.scale;
      const toS = (x, y) => [(x - cam.x) * sc + r.width / 2, (cam.y - y) * sc + r.height / 2];
      const cars = agentsNow().filter((a) => LIT.has(a.kind) && !(a.z < -1));
      g.save();
      g.fillStyle = `rgba(8,14,34,${0.62 * dark})`;
      g.fillRect(0, 0, r.width, r.height);
      // Beams: cut the tint (destination-out), then a faint warm glow.
      const beam = (a) => {
        const len = a.kind === "bike" || a.kind === "e_scooter" ? 8 : 22, half = a.kind === "bike" || a.kind === "e_scooter" ? 0.35 : 0.42;
        const c = Math.cos(a.heading), s = Math.sin(a.heading), fx = a.x + c * (a.length || 4) / 2, fy = a.y + s * (a.length || 4) / 2;
        const [px, py] = toS(fx, fy);
        if (px < -len * sc || py < -len * sc || px > r.width + len * sc || py > r.height + len * sc) return null;
        const ang = -a.heading; // screen y points down
        return { px, py, ang, R: len * sc, half };
      };
      const beams = cars.map(beam).filter(Boolean);
      for (const pass of ["destination-out", "source-over"]) {
        g.globalCompositeOperation = pass;
        for (const b of beams) {
          const gr = g.createRadialGradient(b.px, b.py, 0, b.px, b.py, b.R);
          if (pass === "destination-out") { gr.addColorStop(0, `rgba(0,0,0,${0.9 * dark})`); gr.addColorStop(1, "rgba(0,0,0,0)"); }
          else { gr.addColorStop(0, `rgba(255,236,170,${0.22 * dark})`); gr.addColorStop(1, "rgba(255,236,170,0)"); }
          g.fillStyle = gr;
          g.beginPath(); g.moveTo(b.px, b.py); g.arc(b.px, b.py, b.R, b.ang - b.half, b.ang + b.half); g.closePath(); g.fill();
        }
      }
      // Head and tail lights.
      const dot = Math.max(1.2, 0.35 * sc);
      for (const a of cars) {
        const c = Math.cos(a.heading), s = Math.sin(a.heading), hl = (a.length || 4) / 2, hw = (a.width || 1.8) / 2 - 0.25;
        const two = a.kind !== "bike" && a.kind !== "e_scooter";
        for (const [end, col] of [[1, `rgba(255,250,215,${dark})`], [-1, `rgba(255,30,30,${0.9 * dark})`]]) {
          g.fillStyle = col;
          for (const side of two ? [-1, 1] : [0]) {
            const [px, py] = toS(a.x + c * hl * end - s * hw * side, a.y + s * hl * end + c * hw * side);
            if (px < -5 || py < -5 || px > r.width + 5 || py > r.height + 5) continue;
            g.beginPath(); g.arc(px, py, dot, 0, 2 * Math.PI); g.fill();
          }
        }
      }
      g.restore();
    }
    if (kind === 0) { drops = []; return; }
    // Rain or snow in screen space: about one drop per 2,500 px².
    const want = Math.round((r.width * r.height) / (kind === 1 ? 2500 : 3500));
    while (drops.length < want) drops.push({ x: Math.random() * r.width, y: Math.random() * r.height, v: 0.6 + Math.random() * 0.8, p: Math.random() * 6.3 });
    if (drops.length > want) drops.length = want;
    g.save();
    if (kind === 1) {
      g.fillStyle = "rgba(70,90,110,0.10)"; g.fillRect(0, 0, r.width, r.height);
      g.strokeStyle = dark > 0.5 ? "rgba(190,210,235,0.35)" : "rgba(200,215,235,0.45)"; g.lineWidth = 1;
      g.beginPath();
      for (const d of drops) {
        d.y += 900 * d.v * dt; d.x += 180 * d.v * dt;
        if (d.y > r.height) { d.y -= r.height + 20; d.x = Math.random() * r.width; }
        if (d.x > r.width) d.x -= r.width;
        g.moveTo(d.x, d.y); g.lineTo(d.x - 3 * d.v, d.y - 15 * d.v);
      }
      g.stroke();
    } else {
      g.fillStyle = "rgba(235,240,250,0.10)"; g.fillRect(0, 0, r.width, r.height);
      g.fillStyle = "rgba(255,255,255,0.85)";
      for (const d of drops) {
        d.y += 45 * d.v * dt; d.p += dt * 1.5; d.x += Math.sin(d.p) * 20 * dt;
        if (d.y > r.height) { d.y -= r.height + 10; d.x = Math.random() * r.width; }
        if (d.x > r.width) d.x -= r.width; else if (d.x < 0) d.x += r.width;
        g.beginPath(); g.arc(d.x, d.y, 1 + d.v * 1.2, 0, 2 * Math.PI); g.fill();
      }
    }
    g.restore();
  }

  // ------------------------------------------------------------ fast model
  // The core runs the streets off the screen in a fast queue model. The page
  // tells it what is on the screen (at most 4 times a second, and only
  // after the view has moved by a tenth of its size).
  function sendView(ts) {
    if (!started || ts - sentAt < 250) return;
    const r = $("view").getBoundingClientRect(), cam = TV.debugCam();
    if (!r.width || !r.height) return;
    const hw = r.width / 2 / cam.scale, hh = r.height / 2 / cam.scale;
    const v = { x0: cam.x - hw, y0: cam.y - hh, x1: cam.x + hw, y1: cam.y + hh };
    const tol = 0.1 * Math.min(v.x1 - v.x0, v.y1 - v.y0);
    if (sentView && ["x0", "y0", "x1", "y1"].every((k) => Math.abs(v[k] - sentView[k]) < tol)) return;
    sentView = v; sentAt = ts;
    worker.postMessage(Object.assign({ cmd: "view" }, v));
  }
  $("fastModel").onchange = () => {
    if (worker && started) worker.postMessage({ cmd: "fast", on: $("fastModel").checked ? 1 : 0 });
  };

  // ------------------------------------------------------------ statistics
  function sample(s) {
    const last = hist[hist.length - 1];
    if (last && s.t - last.t < HIST_DT - 1e-6) return;
    const veh = s.cars + s.buses + s.trams + s.bikes + s.scooters + s.trucks;
    hist.push({ t: s.t, veh, peds: s.pedestrians, speed: s.car_mean_speed * 3.6, stopped: s.cars_stopped_share,
      arrived: s.vehicles_arrived, factor: s.demand_factor });
    if (hist.length > HIST_KEEP) hist.shift();
    drawCharts();
  }

  const fmt = (v, d) => v.toLocaleString("en-US", { minimumFractionDigits: d || 0, maximumFractionDigits: d || 0 });
  function hhmm(c) {
    const m = Math.floor(c / 60) % 1440;
    return `${String(Math.floor(m / 60)).padStart(2, "0")}:${String(m % 60).padStart(2, "0")}`;
  }
  function clock(t) {
    const m = Math.floor(t / 60), s = Math.floor(t % 60);
    return `${m}:${String(s).padStart(2, "0")}`;
  }
  function showStats() {
    const s = lastStats;
    if (!s) return;
    const veh = s.cars + s.buses + s.trams + s.bikes + s.scooters + s.trucks;
    // Trips finished in the last 5 minutes (or since the start), per hour.
    let rate = "–";
    const old = hist.find((h) => h.t >= s.t - 300);
    if (old && s.t - old.t >= 60) rate = fmt(((s.vehicles_arrived - old.arrived) / (s.t - old.t)) * 3600);
    const rows = [
      ["Simulated time", clock(s.t)],
      ...(s.clock >= 0 ? [["Time of day", hhmm(s.clock)], ["Demand now", `${fmt(s.demand_factor, 2)} × normal`]] : []),
      ["Vehicles on the streets", fmt(veh)],
      ...($("fastModel").checked ? [["  off screen, in the fast model", fmt(s.fast_model_vehicles || 0)]] : []),
      ["  cars", fmt(s.cars)],
      ["  buses and trams", fmt(s.buses + s.trams)],
      ["  bicycles and e-scooters", fmt(s.bikes + s.scooters)],
      ...(s.trucks ? [["  trucks", fmt(s.trucks)], ["  trucks double-parked for a delivery", fmt(s.deliveries_now || 0)]] : []),
      ["People on foot", fmt(s.pedestrians)],
      ["Mean car speed", `${fmt(s.car_mean_speed * 3.6, 1)} km/h (${fmt(s.car_mean_speed * 2.23694, 1)} mph)`],
      ["Cars standing still", `${fmt(s.cars_stopped_share * 100)} %`],
      ["Trips finished per hour", rate],
      ["Mean trip time", s.vehicles_arrived ? `${fmt(s.mean_trip_time / 60, 1)} min` : "–"],
      ["Transit boardings", fmt(s.boardings)],
    ];
    $("liveStats").innerHTML = rows.map(([k, v]) => `<tr><td>${k.startsWith("  ") ? "&nbsp;&nbsp;" + k.trim() : k}</td><td>${v}</td></tr>`).join("");
    const faults = s.overlaps + s.conflict_overlaps + s.ped_conflicts;
    $("faults").innerHTML = faults ? `<span class="bad">${faults} safety faults in the core</span>` : "No collisions in the core since the start.";
    showDemand();
  }

  function showDemand() {
    const k = +slider.value;
    $("scaleOut").textContent = `${k.toFixed(2)} ×`;
    const p = C.presets.find((q) => Math.abs(q.scale - k) < 1e-6);
    for (const q of C.presets) $("p-" + q.id).setAttribute("aria-pressed", String(q === p));
    let info = p ? p.info : `${k.toFixed(2)} × normal demand`;
    let f = k;
    if (lastStats && lastStats.clock >= 0) {
      f = lastStats.demand_factor * (lastStats.demand_scale > 0 ? k / lastStats.demand_scale : 0);
      info += ` · at ${hhmm(lastStats.clock)} the time of day gives ${fmt(f, 2)} × normal`;
    }
    if (lastStats && lastStats.base_vehicles_per_hour > 0) {
      info += ` · about ${fmt(lastStats.base_vehicles_per_hour * f)} vehicles/h and ${fmt(lastStats.base_peds_per_hour * f)} people on foot/h enter`;
    }
    $("dinfo").textContent = info;
  }

  // Two small charts of the last 10 minutes: vehicles on the streets and
  // mean car speed, with the demand level as a step line.
  function drawChart(id, key, colour, unit) {
    const cv = $(id);
    const w = cv.clientWidth, h = cv.clientHeight, dpr = window.devicePixelRatio || 1;
    if (!w || !h) return;
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    const g = cv.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    if (hist.length < 2) return;
    const t0 = hist[0].t, t1 = Math.max(hist[hist.length - 1].t, t0 + 60);
    const max = Math.max(1, ...hist.map((q) => q[key])) * 1.15;
    const smax = Math.max(C.maxScale * (profile ? Math.max(...profile) : 1), 0.01);
    const X = (t) => ((t - t0) / (t1 - t0)) * (w - 4) + 2;
    g.strokeStyle = "rgba(255,255,255,.25)"; g.lineWidth = 1; g.beginPath();
    hist.forEach((q, i) => { const y = h - 2 - (q.factor / smax) * (h - 14); if (i) g.lineTo(X(q.t), y); else g.moveTo(X(q.t), y); });
    g.stroke();
    g.strokeStyle = colour; g.lineWidth = 2; g.beginPath();
    hist.forEach((q, i) => { const y = h - 2 - (q[key] / max) * (h - 14); if (i) g.lineTo(X(q.t), y); else g.moveTo(X(q.t), y); });
    g.stroke();
    g.fillStyle = "#9aa0a8"; g.font = "11px system-ui, sans-serif";
    g.fillText(`${fmt(hist[hist.length - 1][key], unit ? 1 : 0)}${unit || ""} now · max ${fmt(max / 1.15, unit ? 1 : 0)}`, 4, 11);
  }
  function drawCharts() {
    drawChart("chartVeh", "veh", "#5aa9ff", "");
    drawChart("chartSpeed", "speed", "#5fd38d", " km/h");
    drawDay();
  }

  // The 24-hour demand profile, with the clock now.
  function drawDay() {
    const box = $("dayBox");
    const on = profile && lastStats && lastStats.clock >= 0;
    box.hidden = !on;
    if (!on) return;
    const cv = $("chartDay");
    const w = cv.clientWidth, h = cv.clientHeight, dpr = window.devicePixelRatio || 1;
    if (!w || !h) return;
    cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr);
    const g = cv.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const max = Math.max(...profile), bw = (w - 4) / 24;
    const now = Math.floor(lastStats.clock / 3600) % 24;
    profile.forEach((f, i) => {
      const bh = (f / max) * (h - 16);
      g.fillStyle = i === now ? "#ffb000" : "#4a5a70";
      g.fillRect(2 + i * bw + 1, h - 12 - bh, bw - 2, bh);
    });
    const x = 2 + (lastStats.clock / 86400) * (w - 4);
    g.fillStyle = "#ffb000"; g.fillRect(x - 1, 0, 2, h - 12);
    g.fillStyle = "#9aa0a8"; g.font = "10px system-ui, sans-serif";
    for (const hr of [0, 6, 12, 18]) g.fillText(String(hr).padStart(2, "0") + ":00", 2 + hr * bw, h - 1);
  }

  // ------------------------------------------------------------ incidents
  // Mode "lane" or "street": the next tap on the map places a broken-down
  // car there (the map does not pan or follow while a mode is on).
  let incMode = null;
  const stage = $("stage"), overlay = $("overlay");
  function setIncMode(m) {
    if (handMode) setHandMode(false);
    incMode = incMode === m ? null : m;
    $("incLane").setAttribute("aria-pressed", String(incMode === "lane"));
    $("incStreet").setAttribute("aria-pressed", String(incMode === "street"));
    $("zoneBtn").setAttribute("aria-pressed", String(incMode === "speed"));
    stage.classList.toggle("placing", !!incMode);
    $("incHint").textContent = incMode ? "Tap a street on the map." : "";
  }
  function worldAt(e) {
    const r = $("view").getBoundingClientRect(), cam = TV.debugCam();
    return [cam.x + (e.clientX - r.left - r.width / 2) / cam.scale, cam.y - (e.clientY - r.top - r.height / 2) / cam.scale];
  }
  for (const type of ["pointerdown", "pointermove", "pointerup", "click", "wheel"]) {
    stage.addEventListener(type, (e) => {
      if (!incMode || handMode || e.target.closest("#zoom") || type === "wheel" || type === "pointermove") return;
      e.stopPropagation();
      e.preventDefault();
      if (type === "pointerup" && started) {
        const [x, y] = worldAt(e);
        if (incMode === "speed") worker.postMessage({ cmd: "speed", x, y, limit: +$("zoneVal").value });
        else worker.postMessage({ cmd: "incident", x, y, whole: incMode === "street" });
        setIncMode(incMode); // one placement per press: the mode goes off
      }
    }, true);
  }
  // Speed limits in the page's units; -1 = the limit as built.
  const MPH = 0.44704, KMH = 1 / 3.6;
  const ZONES = C.units === "mph" ? [10, 15, 20, 25, 30, 35, 40].map((v) => [v * MPH, `${v} mph`])
    : [20, 30, 40, 50, 60, 70].map((v) => [v * KMH, `${v} km/h`]);
  function zoneLabel(v) { const z = ZONES.find((q) => Math.abs(q[0] - v) < 1e-6); return z ? z[1] : `${(v * 3.6).toFixed(0)} km/h`; }
  $("zoneVal").innerHTML = ZONES.map(([v, t], i) => `<option value="${v}"${i === 1 ? " selected" : ""}>${t}</option>`).join("") + `<option value="-1">normal (as built)</option>`;
  $("zoneBtn").onclick = () => setIncMode("speed");
  $("incLane").onclick = () => setIncMode("lane");
  $("incStreet").onclick = () => setIncMode("street");
  $("incClear").onclick = () => { if (worker) worker.postMessage({ cmd: "clearIncidents" }); $("incHint").textContent = ""; };

  // Warning markers on top of the map.
  function drawIncidents() {
    const r = $("view").getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    if (overlay.width !== Math.round(r.width * dpr) || overlay.height !== Math.round(r.height * dpr)) {
      overlay.width = Math.round(r.width * dpr); overlay.height = Math.round(r.height * dpr);
    }
    const g = overlay.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, r.width, r.height);
    drawSky(g, r);
    const list = lastStats ? lastStats.incidents || [] : [];
    $("incCount").textContent = list.length ? `${list.length} now` : "";
    const cam = TV.debugCam();
    // Speed signs of the changed streets (own simple drawing: US style
    // white panel, or a red ring elsewhere).
    const zones = (lastStats && lastStats.speed_zones) || [];
    // The zone: an amber band along the lanes of each changed street.
    const net = TV.recording && TV.recording.network;
    if (net && zones.length) {
      if (!net._laneById) net._laneById = new Map(net.lanes.map((l) => [l.id, l]));
      g.save();
      g.strokeStyle = "rgba(255,176,0,0.28)"; g.lineCap = "round"; g.lineJoin = "round";
      for (const z of zones) for (const id of z.lanes || []) {
        const l = net._laneById.get(id);
        if (!l || !l.points) continue;
        g.lineWidth = Math.max(3, (l.width || 3.2) * cam.scale);
        g.beginPath();
        l.points.forEach((q, i) => { const px = (q[0] - cam.x) * cam.scale + r.width / 2, py = (cam.y - q[1]) * cam.scale + r.height / 2; if (i) g.lineTo(px, py); else g.moveTo(px, py); });
        g.stroke();
      }
      g.restore();
    }
    for (const z of zones) {
      const sx = (z.x - cam.x) * cam.scale + r.width / 2, sy = (cam.y - z.y) * cam.scale + r.height / 2;
      if (sx < -20 || sy < -20 || sx > r.width + 20 || sy > r.height + 20) continue;
      const n = C.units === "mph" ? Math.round(z.limit / MPH) : Math.round(z.limit * 3.6);
      g.textAlign = "center";
      if (C.units === "mph") {
        g.fillStyle = "#fff"; g.strokeStyle = "#111"; g.lineWidth = 1.5;
        g.beginPath(); g.roundRect(sx - 11, sy - 15, 22, 30, 3); g.fill(); g.stroke();
        g.fillStyle = "#111"; g.font = "bold 5.5px system-ui, sans-serif"; g.fillText("SPEED", sx, sy - 8); g.fillText("LIMIT", sx, sy - 2.5);
        g.font = "bold 11px system-ui, sans-serif"; g.fillText(String(n), sx, sy + 10);
      } else {
        g.fillStyle = "#fff"; g.strokeStyle = "#d0021b"; g.lineWidth = 3.5;
        g.beginPath(); g.arc(sx, sy, 12, 0, 7); g.fill(); g.stroke();
        g.fillStyle = "#111"; g.font = "bold 11px system-ui, sans-serif"; g.fillText(String(n), sx, sy + 4);
      }
    }
    if (!list.length) return;
    for (const i of list) {
      const sx = (i.x - cam.x) * cam.scale + r.width / 2, sy = (cam.y - i.y) * cam.scale + r.height / 2;
      if (sx < -20 || sy < -20 || sx > r.width + 20 || sy > r.height + 20) continue;
      g.beginPath(); g.moveTo(sx, sy - 13); g.lineTo(sx + 11, sy + 7); g.lineTo(sx - 11, sy + 7); g.closePath();
      g.fillStyle = i.closed ? "#ff3b30" : "#ffb000"; g.fill();
      g.lineWidth = 1.5; g.strokeStyle = "#111"; g.stroke();
      g.fillStyle = "#111"; g.font = "bold 12px system-ui, sans-serif"; g.textAlign = "center"; g.fillText("!", sx, sy + 5);
    }
  }

  // ------------------------------------------------------------ controls
  $("presets").innerHTML = C.presets.map((q) => `<button id="p-${q.id}" aria-pressed="false">${q.label}</button>`).join("");
  for (const q of C.presets) {
    $("p-" + q.id).onclick = () => { slider.value = q.scale; setDemand(); try { history.replaceState(null, "", "#" + q.id); } catch (e) { /* sandbox */ } };
  }
  function setDemand() {
    if (worker) worker.postMessage({ cmd: "demand", scale: +slider.value });
    showDemand();
  }
  // Time of day: off (constant demand), real time, or a fast day.
  const todSel = $("tod"), todStart = $("todStart");
  todStart.innerHTML = Array.from({ length: 24 }, (_, hr) => `<option value="${hr}">${String(hr).padStart(2, "0")}:00</option>`).join("");
  todStart.value = "7";
  function todSetting(keepClock) {
    const rate = todSel.value === "fast" ? 60 : 1;
    const on = todSel.value !== "off" ? 1 : 0;
    const clock = keepClock && lastStats && lastStats.clock >= 0 ? lastStats.clock : +todStart.value * 3600;
    return { on, clock, rate };
  }
  function setTod(keepClock) {
    const t = todSetting(keepClock);
    todStart.disabled = !t.on;
    if (worker && started) worker.postMessage(Object.assign({ cmd: "tod" }, t));
    showDemand();
  }
  todSel.onchange = () => setTod(true);
  todStart.onchange = () => setTod(false);
  todStart.disabled = true;
  slider.max = C.maxScale;
  slider.oninput = setDemand;
  playBtn.onclick = () => { playing = !playing; if (playing) lastTs = null; };
  $("goLive").onclick = () => { shownT = lastT; playing = true; TV.seek(shownT); };
  $("scrub").addEventListener("input", () => { shownT = TV.time; });
  // Frame steps (buttons and the , . keys) pause the live run.
  for (const id of ["stepBack", "stepFwd"]) $(id).addEventListener("click", () => { playing = false; });
  window.addEventListener("keydown", (e) => {
    const tag = e.target.tagName;
    if ((tag === "INPUT" && e.target.type !== "range") || tag === "TEXTAREA" || tag === "SELECT") return;
    if (e.key === "," || e.key === ".") playing = false;
  });
  $("restart").onclick = () => { seed = (seed * 1103515245 + 12345) % 2147483648; start(); };
  const canvas = $("view");
  const zoom = (dy) => {
    const r = canvas.getBoundingClientRect();
    canvas.dispatchEvent(new WheelEvent("wheel", { deltaY: dy, clientX: r.left + r.width / 2, clientY: r.top + r.height / 2, cancelable: true }));
  };
  $("zin").onclick = () => zoom(-250);
  $("zout").onclick = () => zoom(250);
  window.addEventListener("resize", drawCharts);

  // The slider and speed come back after a page update (claude.hot).
  const hot = window.claude && window.claude.hot;
  if (hot) hot.snapshot(() => ({ scale: +slider.value, speed: speedSel.value, tod: todSel.value, todStart: todStart.value }));
  function boot(d) {
    const fromHash = C.presets.find((q) => q.id === location.hash.slice(1));
    slider.value = d && d.scale != null ? d.scale : fromHash ? fromHash.scale : 1;
    if (d && d.speed) speedSel.value = d.speed;
    if (d && d.tod) { todSel.value = d.tod; todStart.value = d.todStart || "7"; todStart.disabled = d.tod === "off"; }
    showDemand();
    start();
    requestAnimationFrame(tick);
  }
  if (hot && hot.ready) hot.ready(boot); else boot(hot && hot.data);
  window.addEventListener("hashchange", () => {
    const q = C.presets.find((p) => p.id === location.hash.slice(1));
    if (q) { slider.value = q.scale; setDemand(); }
  });
}
