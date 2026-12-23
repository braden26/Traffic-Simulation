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
    // One message after the other: a control used while the module loads
    // must wait for it.
    let last = Promise.resolve();
    onmessage = (e) => { last = last.then(() => handle(e.data)); };
    async function handle(m) {
      try {
        if (m.cmd === "init") {
          const { instance } = await WebAssembly.instantiate(m.bytes, {});
          x = instance.exports;
          if ((m.round == null ? x.tl_start(m.scenario, m.seed) : x.tl_start_demo(m.seed, m.round)) !== 0) throw new Error("unknown scenario");
          // Junctions that the player changed before.
          for (const c of m.junctions) if (x.tl_junction_at(c.x, c.y) === 0) x.tl_junction_set(JSON.parse(text()).node, c.kind);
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
          // The people come for the last part only (they need much time).
          const walks = Math.max(0, m.warmUp - 40);
          x.tl_walks(0);
          for (let t = 0; t < m.warmUp; t += 10) {
            if (t >= walks) x.tl_walks(1);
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
          postMessage({ type: "incident", n, whole: m.whole, error: n ? "" : JSON.parse(text()) });
        } else if (m.cmd === "charge") {
          x.tl_charge(m.amount);
        } else if (m.cmd === "clearIncidents") {
          x.tl_clear_incidents();
        } else if (m.cmd === "tod") {
          x.tl_time_of_day(m.on, m.clock, m.rate);
        } else if (m.cmd === "heat") {
          if (m.lanes) { x.tl_link_lanes(); postMessage({ type: "linkLanes", lanes: text() }); }
          x.tl_heat();
          postMessage({ type: "heat", heat: text() });
        } else if (m.cmd === "watchNear") {
          x.tl_watch_near_misses(m.on);
        } else if (m.cmd === "near") {
          x.tl_near_misses();
          postMessage({ type: "near", near: text() });
        } else if (m.cmd === "speed") {
          const n = x.tl_speed_limit(m.x, m.y, m.limit);
          postMessage({ type: "speed", n, limit: m.limit, error: n ? "" : JSON.parse(text()) });
        } else if (m.cmd === "signal") {
          // At a place, a new green time of a phase, as built, or the state.
          const r = m.x != null ? x.tl_signal_at(m.x, m.y) : m.reset ? x.tl_signal_reset(m.node)
            : m.phase != null ? x.tl_signal_green(m.node, m.phase, m.green) : x.tl_signal(m.node);
          const out = JSON.parse(text());
          postMessage({ type: "signal", open: m.x != null, plan: r === 0 ? out : null, error: r === 0 ? "" : out });
        } else if (m.cmd === "junction") {
          // At a place: its type, or a new one (then the network changes).
          let r = x.tl_junction_at(m.x, m.y), out = JSON.parse(text());
          if (r === 0 && m.kind != null) { r = x.tl_junction_set(out.node, m.kind); out = JSON.parse(text()); }
          const reply = { type: "junction", set: m.kind != null, info: r === 0 ? out : null, error: r === 0 ? "" : out };
          if (r === 0 && reply.set) { x.tl_network(); reply.network = text(); reply.frame = frame(); }
          postMessage(reply);
        } else if (m.cmd === "pick") {
          const r = x.tl_pick_up(m.id);
          postMessage({ type: "pick", id: m.id, ok: r === 0, error: r === 0 ? "" : JSON.parse(text()) });
        } else if (m.cmd === "drop") {
          const r = m.back ? x.tl_put_back(m.id) : x.tl_put_down(m.id, m.x, m.y);
          const out = JSON.parse(text());
          postMessage({ type: "drop", id: m.id, back: !!m.back, ok: r === 0, spot: r === 0 ? out : null, t: x.tl_time(), error: r === 0 ? "" : out });
        } else if (m.cmd === "dest") {
          // Where the one in the hand goes; with a place: somewhere else.
          const r = m.x == null ? x.tl_destination(m.id) : x.tl_set_destination(m.id, m.x, m.y), out = JSON.parse(text());
          postMessage({ type: "dest", id: m.id, set: m.x != null, at: r === 0 ? out : null, error: r === 0 ? "" : out });
        } else if (m.cmd === "place") {
          const r = x.tl_place_new(m.kind, m.x, m.y), out = JSON.parse(text());
          postMessage({ type: "place", kind: m.kind, ok: r === 0, id: r === 0 ? out[0] : 0, spot: r === 0 ? out[1] : null, t: x.tl_time(), error: r === 0 ? "" : out });
        } else if (m.cmd === "check") {
          const r = m.id ? x.tl_check(m.id, m.x, m.y) : x.tl_check_new(m.kind, m.x, m.y), out = JSON.parse(text());
          postMessage({ type: "check", seq: m.seq, x: m.x, y: m.y, ok: r === 0, spot: r === 0 ? out : null, error: r === 0 ? "" : out });
        } else if (m.cmd === "dropLanes") {
          x.tl_drop_lanes(m.kind);
          postMessage({ type: "dropLanes", kind: m.kind, lanes: JSON.parse(text()) });
        } else if (m.cmd === "trip") {
          const r = x.tl_trip(m.id);
          postMessage({ type: "trip", id: m.id, trip: r === 0 ? text() : null });
        } else if (m.cmd === "weather") {
          x.tl_weather(m.kind);
        } else if (m.cmd === "view") {
          x.tl_view(m.x0, m.y0, m.x1, m.y1);
          postMessage({ type: "view", t: x.tl_time(), jump: m.jump });
        } else if (m.cmd === "fast") {
          x.tl_fast_model(m.on);
        } else if (m.cmd === "step") {
          x.tl_advance(m.seconds);
          postMessage(frame());
        }
      } catch (err) {
        postMessage({ type: "error", message: String(err && err.message || err), panic: x ? panic() : "" });
      }
    }`;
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
  let skipPast = null;   // the view went to another place: frames after this time show it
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
  // Junction types that the player chose: places with a roundabout (bits, demo
  // city; the first is as built), and the junctions with other signs or lights.
  const ROUND_AS_BUILT = 1;
  let round = ROUND_AS_BUILT, junctions = [], keepCam = null;
  let profile = null;    // 24 hourly factors of the time-of-day demand

  const slider = $("scale"), speedSel = $("liveRate"), playBtn = $("playBtn");

  function start() {
    if (worker) worker.terminate();
    const my = ++runId;
    started = false; inFlight = 0; lastT = 0; shownT = 0; hist = []; lastStats = null; behind = false;
    linkLanes = null; heat = null; heatPending = false; heatAt = -1e9;
    trip = null; tripId = null; tripPending = false; tripAt = -1e9; $("tripCard").classList.add("hidden");
    closeSignal(); closeJunction();
    // The new run has nothing in the hand (a reply that was pending is lost).
    held = null; landings = []; inHand.clear(); pickReq = null; pending = false; setTool(null);
    mark = null; checkBusy = false; dropLanes = {};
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
    worker.postMessage({ cmd: "init", bytes: copy.buffer, scenario: C.scenario, round: round === ROUND_AS_BUILT ? null : round, junctions, seed, scale: +slider.value, tod, warmUp: C.warmUp, fast: $("fastModel").checked ? 1 : 0, weather: +$("weather").value }, [copy.buffer]);
    near = null; nearPending = false; nearAt = -1e9;
    if ($("nearMap").checked) worker.postMessage({ cmd: "watchNear", on: 1 });
    sentView = null; skipPast = null;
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
        const at = keepCam || C.view;
        keepCam = null;
        if (at) TV.lookAt(at.x, at.y, at.scale);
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
    } else if (m.type === "view") {
      if (m.jump) skipPast = m.t;
    } else if (m.type === "near") {
      nearPending = false;
      if ($("nearMap").checked) { near = JSON.parse(m.near); showStats(); }
    } else if (m.type === "speed") {
      $("incHint").textContent = m.n ? (m.limit < 0 ? "Speed limit back to normal on this street." : `Speed limit ${zoneLabel(m.limit)} on this street (${m.n === 2 ? "both directions" : "one way"}).`)
        : `Not changed: ${m.error}.`;
    } else if (m.type === "signal") {
      onSignal(m);
    } else if (m.type === "junction") {
      onJunction(m);
    } else if (m.type === "pick" || m.type === "drop" || m.type === "place") {
      onHand(m);
    } else if (m.type === "dest") {
      onDest(m);
    } else if (m.type === "check") {
      checkBusy = false;
      if (m.seq === toolSeq && held) mark = m;
    } else if (m.type === "dropLanes") {
      dropLanes[m.kind] = m.lanes;
    } else if (m.type === "trip") {
      tripPending = false;
      if (m.id === tripId) { trip = m.trip ? JSON.parse(m.trip) : null; showTrip(); }
    } else if (m.type === "incident") {
      $("incHint").textContent = m.n ? (m.whole ? `Street closed: ${m.n} lane${m.n > 1 ? "s" : ""} blocked. Drivers choose other routes.` : "One lane blocked.")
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
      // Go on to the first frame with the road users of the new place.
      if (skipPast != null && lastT > skipPast + 1e-6) {
        const f = TV.recording.frames.find((q) => q.t > skipPast + 1e-6);
        if (f) shownT = Math.max(shownT, f.t);
        skipPast = null;
      }
      behind = shownT > lastT + 0.05;
      if (shownT > lastT) shownT = lastT;
      TV.seek(shownT);
    } else {
      shownT = TV.time; // step keys and the scrub bar move the time
    }
    lastTs = ts;
    drawIncidents();
    drawHeat(ts);
    drawNear(ts);
    drawMini(ts);
    drawTrip(ts);
    drawHand(ts);
    askSignal(ts);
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

  // ------------------------------------------------------------ pick-up and add tools
  // "Pick up": tap a car, bicycle or person to lift it out of the traffic;
  // it wriggles in the hand. Tap a street (or a sidewalk for a person) to
  // put it down: it goes on to where it was going. "Add": each tap puts a
  // new road user down. Drag still moves the map. Esc, or the button, stops
  // the tool and puts a held road user back where it was.
  //
  // While something is in the hand, the streets (or sidewalks) where it can
  // go are tinted green, and the core says for the place at the pointer
  // where it would stand (green mark) or why not (red mark).
  let tool = null;                 // null, "pick" or "add"
  let toolSeq = 0;                 // changes when the hand changes (old replies do not count)
  let held = null;                 // { id (null: a new one), kind, code, length, width, since }
  let pending = false, pickReq = null; // a pick, drop or place on its way
  let handPos = null, downAt = null;
  let quietAt = null;              // the hand is out of sight here after an add, to show the landing
  let mark = null, checkBusy = false, checkAt = -1e9, checkPos = ""; // last answer of the core for the pointer
  let dropLanes = {};              // kind code -> lane ids, from the core
  const inHand = new Map();        // id -> held, for what goes back or down
  // Put down: the fall and the bounce, the road user on the ground until a
  // frame that has it is on screen (frames made ahead do not have it), and
  // what it says about it.
  let landings = [];
  const KIND_CODE = { car: 0, truck: 1, bike: 2, e_scooter: 3, pedestrian: 4 };
  const NEW_KINDS = [["car", 4.6, 1.8], ["truck", 8, 2.5], ["bike", 1.8, 0.65], ["e_scooter", 1.2, 0.6], ["pedestrian", 0.5, 0.5], ["car", 6.7, 2.2]];
  const NAMES = ["car", "truck", "bicycle", "e-scooter", "person", "ambulance"];
  const FALL = 0.28, BOUNCE = 0.45, SAY = 2.4; // s
  const calm = window.matchMedia ? window.matchMedia("(prefers-reduced-motion: reduce)") : { matches: false };
  function handHint(t) { $("incHint").textContent = t; }
  function setHeld(h) {
    held = h; toolSeq++; quietAt = null; mark = null; checkPos = "";
    destAt = null; setAim(false);
    $("destBtn").classList.toggle("hidden", !(h && h.id));
    if (h && h.id) worker.postMessage({ cmd: "dest", id: h.id });
    if (h && h.code !== 4 && !dropLanes[h.code] && worker) worker.postMessage({ cmd: "dropLanes", kind: h.code });
  }
  // Destination of the one in the hand: a flag on the map. With the
  // "Destination" button, the next tap on the map moves it.
  let destAt = null, aiming = false;
  function setAim(on) { aiming = on; mark = null; checkPos = ""; $("destBtn").setAttribute("aria-pressed", String(on)); }
  function onDest(m) {
    pending = false;
    if (!held || held.id !== m.id) return;
    if (m.at) destAt = m.at;
    if (!m.set) return;
    setAim(!m.at);
    const them = held.code === 4;
    handHint(m.at ? `${them ? "They go" : "It goes"} to the flag. Now tap a ${them ? "sidewalk" : "street"} to put ${them ? "them" : "it"} down.` : `Not changed: ${m.error}.`);
  }
  $("destBtn").onclick = () => {
    if (!held || !held.id || pending) return;
    setAim(!aiming);
    handHint(aiming ? `Tap the ${held.code === 4 ? "sidewalk where they must" : "street where it must"} go.` : "Tap where to put it down.");
  };
  function newHeld() {
    const code = +$("addKind").value, [kind, length, width] = NEW_KINDS[code];
    return { id: null, kind, code, length, width, since: performance.now() };
  }
  // Put `h` back where it was picked up. It is out of the hand at once.
  function giveBack(h) {
    inHand.set(h.id, h);
    worker.postMessage({ cmd: "drop", id: h.id, back: true });
  }
  function setTool(t) {
    if (held && held.id) giveBack(held);
    tool = t;
    setHeld(t === "add" ? newHeld() : null);
    $("pickBtn").setAttribute("aria-pressed", String(t === "pick"));
    $("addBtn").setAttribute("aria-pressed", String(t === "add"));
    $("stage").classList.toggle("hand", !!t);
    if (t && incMode) { incMode = null; $("incLane").setAttribute("aria-pressed", "false"); $("incStreet").setAttribute("aria-pressed", "false"); $("zoneBtn").setAttribute("aria-pressed", "false"); $("sigBtn").setAttribute("aria-pressed", "false"); $("junBtn").setAttribute("aria-pressed", "false"); $("stage").classList.remove("placing"); }
    handHint(t === "pick" ? "Tap a car, bicycle or person to pick it up." : t === "add" ? addHint() : "");
  }
  function addHint() { return `Tap a ${held.code === 4 ? "sidewalk" : "street"} to add ${held.code === 3 || held.code === 5 ? "an" : "a"} ${NAMES[held.code]}. Each tap adds one (Esc stops).${held.code === 5 ? " Drivers near it move aside." : ""}`; }
  $("pickBtn").onclick = () => setTool(tool === "pick" ? null : "pick");
  $("addBtn").onclick = () => setTool(tool === "add" ? null : "add");
  $("addKind").onchange = () => setTool("add");
  window.addEventListener("keydown", (e) => {
    if (e.key !== "Escape") return;
    if (aiming) { setAim(false); handHint("Tap where to put it down."); } else if (tool) setTool(null);
    else if (incMode) setIncMode(incMode);
    else { closeSignal(); closeJunction(); }
  });
  // The road user under a world point in the frame on the screen.
  function agentAt(wx, wy) {
    const f = shownFrame();
    if (!f) return null;
    const tol = Math.max(1.0, 14 / TV.debugCam().scale);
    let best = null, bestD = Infinity;
    for (const a of f.agents || []) {
      const c = Math.cos(a.heading), sn = Math.sin(a.heading), dx = wx - a.x, dy = wy - a.y;
      const lx = Math.abs(dx * c + dy * sn) - (a.length || 1) / 2, ly = Math.abs(-dx * sn + dy * c) - (a.width || 1) / 2;
      const d = Math.hypot(Math.max(lx, 0), Math.max(ly, 0));
      if (d <= tol && d < bestD) { best = a; bestD = d; }
    }
    return best;
  }
  function land(h, m, from) {
    const words = h.code === 4 ? (h.id ? ["Whoa!", "Hey!", "Phew!", "Again?!", "Oof!"] : ["Hello!", "Hi!", "Nice day!"])
      : h.code === 5 ? ["Nee-naw!", "Wee-oo!"] : h.code >= 2 ? ["Ding ding!", "Whoa!", "Phew!"] : h.id ? ["Beep beep!", "Honk!", "Hey!"] : ["Vroom!", "Beep!"];
    landings.push(Object.assign({}, h, {
      id: m.id, length: m.spot.length, width: m.spot.width, spot: m.spot, dropT: m.t, shownAt: TV.time,
      from, since: performance.now(), say: words[Math.floor(Math.random() * words.length)], down: true,
    }));
  }
  function onHand(m) {
    if (m.type === "pick") {
      pending = false;
      const h = Object.assign({}, pickReq, { id: m.id, since: performance.now() });
      if (!m.ok) { if (tool === "pick") handHint(`Not picked up: ${m.error}.`); return; }
      // Frames made before the pick still show it on the road: take it out.
      const rec = TV.recording;
      if (rec) for (const f of rec.frames) if (f.t >= TV.time - 1 && f.agents) f.agents = f.agents.filter((a) => a.id !== m.id);
      landings = landings.filter((l) => l.id !== m.id);
      // The tool was closed (Esc) while the pick was on its way: put it back.
      if (h.seq !== toolSeq || tool !== "pick") { giveBack(h); return; }
      setHeld(h);
      handHint(h.code === 4 ? "Picked up! Tap a sidewalk to put them down (Esc puts them back), or choose a new destination." : "Picked up! Tap a street to put it down (Esc puts it back), or choose a new destination.");
    } else if (m.type === "drop" && m.back) {
      const h = inHand.get(m.id);
      if (!h) return;
      if (m.ok) { inHand.delete(m.id); land(h, m, null); return; }
      // No room there now: try again until there is.
      const my = runId;
      setTimeout(() => { if (my === runId) worker.postMessage({ cmd: "drop", id: m.id, back: true }); }, 1000);
    } else {
      pending = false;
      const what = m.type === "drop" ? inHand.get(m.id) : Object.assign({}, inHand.get("new"), { id: null });
      const mine = held && (m.type === "drop" ? held.id === m.id : !held.id);
      // (Refused after Esc: its way back is still open, see above.)
      if (m.ok || mine || m.type === "place") inHand.delete(m.type === "drop" ? m.id : "new");
      if (m.ok) {
        land(what, m, what.dropAt);
        if (m.type === "drop") {
          if (mine) { setHeld(null); handHint("Put down. It goes on to where it was going. Tap another road user to pick it up."); }
        } else if (mine) {
          mark = null; checkPos = ""; quietAt = handPos;
          handHint(`A new ${NAMES[m.kind]} joins the traffic. ${addHint()}`);
        }
      } else if (mine) {
        quietAt = null;
        mark = { ok: false, error: m.error, x: what.dropWorld[0], y: what.dropWorld[1] };
        checkPos = ""; checkAt = performance.now() + 1200; // keep the reason on screen for a moment
        handHint(m.type === "drop" ? `Not put down here: ${m.error}.` : `Not added here: ${m.error}.`);
      }
    }
  }
  // Taps in hand mode (a drag still moves the map).
  // A second finger makes it a zoom: no tap until every finger is up.
  const fingers = new Set();
  $("stage").addEventListener("pointerdown", (e) => {
    if (e.isPrimary) fingers.clear(); // the first finger (or the mouse)
    fingers.add(e.pointerId);
    downAt = tool && fingers.size === 1 ? { x: e.clientX, y: e.clientY } : null;
  }, true);
  window.addEventListener("pointerup", (e) => { fingers.delete(e.pointerId); }, true);
  window.addEventListener("pointercancel", (e) => { if (e.isTrusted) { fingers.delete(e.pointerId); downAt = null; } }, true);
  $("stage").addEventListener("pointermove", (e) => { if (tool) handPos = { x: e.clientX, y: e.clientY }; }, true);
  $("stage").addEventListener("pointerup", (e) => {
    if (!tool || !started || e.target.closest("#zoom, #mini") || !downAt) return;
    const tap = Math.abs(e.clientX - downAt.x) + Math.abs(e.clientY - downAt.y) < 8;
    downAt = null;
    if (!tap) return;
    // A tap here is ours: end the viewer's drag without its tap (follow).
    e.stopPropagation();
    $("view").dispatchEvent(new PointerEvent("pointercancel", { pointerId: e.pointerId, bubbles: true }));
    handPos = { x: e.clientX, y: e.clientY };
    if (pending) return;
    const [x, y] = worldAt(e);
    if (aiming && held) {
      pending = true;
      worker.postMessage({ cmd: "dest", id: held.id, x, y });
      return;
    }
    if (held) {
      pending = true;
      // It falls from the hand (above the pointer) to its place.
      const h = Object.assign({}, held, { dropAt: worldAt({ clientX: e.clientX, clientY: e.clientY - 18 }), dropWorld: [x, y] });
      inHand.set(h.id || "new", h);
      worker.postMessage(h.id ? { cmd: "drop", id: h.id, x, y } : { cmd: "place", kind: h.code, x, y });
      return;
    }
    const a = agentAt(x, y);
    if (!a) { handHint("Nothing to pick up there. Tap a car, bicycle or person."); return; }
    if (!(a.kind in KIND_CODE)) { handHint("Buses, trams and trains keep to their timetable: they cannot be picked up."); return; }
    pickReq = { kind: a.kind, code: KIND_CODE[a.kind], length: a.length || 4.5, width: a.width || 1.8, seq: toolSeq };
    pending = true;
    worker.postMessage({ cmd: "pick", id: a.id });
  }, true);
  function shownFrame() {
    const rec = TV.recording;
    if (!rec || !rec.frames.length) return null;
    let f = rec.frames[0];
    for (const g of rec.frames) { if (g.t <= TV.time + 1e-6) f = g; else break; }
    return f;
  }

  // Ask the core about the place at the pointer: when the pointer (or the
  // map under it) has moved, and again now and then because traffic moves.
  function askMark(ts) {
    if (!held || aiming || !handPos || pending || checkBusy) return;
    const [x, y] = worldAt({ clientX: handPos.x, clientY: handPos.y });
    const pos = `${x.toFixed(2)},${y.toFixed(2)}`;
    if (ts - checkAt < (pos === checkPos ? 400 : 60)) return;
    checkBusy = true; checkAt = ts; checkPos = pos;
    worker.postMessage({ cmd: "check", seq: toolSeq, id: held.id || 0, kind: held.code, x, y });
  }
  // Tint where the thing in the hand can go.
  function drawAllowed(g, r, cam) {
    const net = TV.recording && TV.recording.network;
    if (!net) return;
    if (!net._laneById) net._laneById = new Map(net.lanes.map((l) => [l.id, l]));
    const list = held.code === 4 ? (net._walks = net._walks || net.lanes.filter((l) => l.kind === "sidewalk"))
      : (dropLanes[held.code] || []).map((id) => net._laneById.get(id));
    const hw = r.width / 2 / cam.scale, hh = r.height / 2 / cam.scale;
    g.save();
    g.lineCap = "butt"; g.lineJoin = "round"; g.strokeStyle = "rgba(70,220,120,0.26)";
    for (const l of list) {
      if (!l || !l.points || l.points.length < 2) continue;
      if (!l._box) l._box = l.points.reduce((b, q) => [Math.min(b[0], q[0]), Math.min(b[1], q[1]), Math.max(b[2], q[0]), Math.max(b[3], q[1])], [1e9, 1e9, -1e9, -1e9]);
      if (l._box[2] < cam.x - hw || l._box[0] > cam.x + hw || l._box[3] < cam.y - hh || l._box[1] > cam.y + hh) continue;
      g.lineWidth = Math.max(2, (l.width || 3) * cam.scale * 0.9);
      g.beginPath();
      l.points.forEach((q, i) => { const px = (q[0] - cam.x) * cam.scale + r.width / 2, py = (cam.y - q[1]) * cam.scale + r.height / 2; if (i) g.lineTo(px, py); else g.moveTo(px, py); });
      g.stroke();
    }
    g.restore();
  }
  function label(g, r, text, x, y, fill, ink) {
    g.save();
    g.font = "600 13px system-ui, sans-serif"; g.textAlign = "center"; g.textBaseline = "middle";
    const w = g.measureText(text).width + 14;
    x = Math.max(w / 2 + 4, Math.min(r.width - w / 2 - 4, x)); y = Math.max(16, Math.min(r.height - 16, y));
    g.fillStyle = fill; g.beginPath(); g.roundRect(x - w / 2, y - 11, w, 22, 6); g.fill();
    g.fillStyle = ink; g.fillText(text, x, y + 0.5);
    g.restore();
  }
  // Green: the outline of where it would stand, with its direction. Red: a
  // crossed circle and the reason.
  function drawMark(g, r, cam, ts) {
    if (!mark) return;
    const at = mark.ok ? mark.spot : mark;
    const x = (at.x - cam.x) * cam.scale + r.width / 2, y = (cam.y - at.y) * cam.scale + r.height / 2;
    const pulse = calm.matches ? 0 : Math.sin(ts / 160);
    g.save();
    g.translate(x, y);
    if (mark.ok) {
      const L = Math.max(at.length * cam.scale, 12) + 6, W = Math.max(at.width * cam.scale, 12) + 6;
      g.strokeStyle = "#0b2a16"; g.fillStyle = "rgba(70,220,120,0.35)";
      const shape = () => { g.beginPath(); if (held.code === 4) g.arc(0, 0, L / 2 + 3 + pulse, 0, 7); else g.roundRect(-L / 2 - pulse, -W / 2 - pulse, L + 2 * pulse, W + 2 * pulse, 4); };
      g.rotate(-at.heading);
      shape(); g.fill(); g.lineWidth = 5; g.stroke(); g.strokeStyle = "#46dc78"; g.lineWidth = 2.5; g.stroke();
      const tip = L / 2 + 14;
      g.beginPath(); g.moveTo(tip, 0); g.lineTo(tip - 8, -6); g.lineTo(tip - 8, 6); g.closePath();
      g.strokeStyle = "#0b2a16"; g.lineWidth = 3; g.stroke(); g.fillStyle = "#46dc78"; g.fill();
    } else {
      const R = 13 + pulse, d = R * Math.SQRT1_2;
      for (const [w, c] of [[7, "rgba(40,0,0,0.75)"], [3.5, "#ff4d4d"]]) {
        g.lineWidth = w; g.strokeStyle = c;
        g.beginPath(); g.arc(0, 0, R, 0, 7); g.moveTo(-d, -d); g.lineTo(d, d); g.stroke();
      }
    }
    g.restore();
    if (!mark.ok) label(g, r, mark.error, x, y + 32, "rgba(90,10,10,0.92)", "#fff");
  }

  // The hand: the marks, the landings, and the road user at the pointer.
  function drawHand(ts) {
    if (!held && !landings.length) return;
    const r = $("view").getBoundingClientRect(), g = $("overlay").getContext("2d"), cam = TV.debugCam();
    if (quietAt && Math.hypot(handPos.x - quietAt.x, handPos.y - quietAt.y) > 10) quietAt = null;
    if (held) drawAllowed(g, r, cam);
    if (held && !quietAt) { askMark(ts); drawMark(g, r, cam, ts); }
    drawLandings(g, r, cam, ts);
    if (held && destAt) drawFlag(g, (destAt[0] - cam.x) * cam.scale + r.width / 2, (cam.y - destAt[1]) * cam.scale + r.height / 2, "#5aa9ff");
    if (held && handPos && !quietAt) {
      if (aiming) drawFlag(g, handPos.x - r.left, handPos.y - r.top, "#ffb000");
      else drawHeld(g, r, cam, ts);
    }
  }
  // A vehicle or person seen from above, as the viewer draws it, around the
  // origin; `px` pixels per metre.
  function drawTop(g, h, px, heading) {
    g.save();
    g.scale(px, -px);
    const a = { id: h.id || 0, kind: h.kind, x: 0, y: 0, heading, length: h.length, width: h.width, speed: 0, accel: 0, flags: 0 };
    window.TrafficDetailed.drawAgent(g, a, { t: 0, now: 0, decor: true }, null);
    if (h.code === 5) { g.rotate(heading); paintAmbulance(g, h.length, h.width); }
    g.restore();
  }
  // An ambulance from above, over the plain vehicle: white, a red stripe on
  // each side, a cross, and red and white lights that flash in turn. In
  // metres, front to +x.
  function paintAmbulance(g, L, W) {
    const on = calm.matches || performance.now() % 700 < 350;
    g.fillStyle = "#f6f7f8"; g.beginPath(); g.roundRect(-L / 2, -W / 2, L, W, 0.35); g.fill();
    g.fillStyle = "#d0021b";
    g.fillRect(-L / 2 + 0.2, -W / 2 + 0.12, L - 0.6, 0.22); g.fillRect(-L / 2 + 0.2, W / 2 - 0.34, L - 0.6, 0.22);
    g.fillRect(-1.7, -0.2, 1.4, 0.4); g.fillRect(-1.2, -0.7, 0.4, 1.4);
    g.fillStyle = "#27323f"; g.beginPath(); g.roundRect(L / 2 - 1.7, -W / 2 + 0.2, 0.75, W - 0.4, 0.15); g.fill();
    for (const [y, lit] of [[-0.55, on], [0.55, !on || calm.matches]]) {
      g.fillStyle = lit ? "#ff2a2a" : "#7a1018"; g.beginPath(); g.roundRect(L / 2 - 2.35, y - 0.4, 0.4, 0.8, 0.1); g.fill();
    }
  }
  function drawAmbulances(g, r, cam) {
    const ids = new Set((lastStats && lastStats.ambulances) || []);
    if (!ids.size) return;
    for (const a of agentsNow()) {
      if (!ids.has(a.id)) continue;
      const x = (a.x - cam.x) * cam.scale + r.width / 2, y = (cam.y - a.y) * cam.scale + r.height / 2;
      if (x < -40 || y < -40 || x > r.width + 40 || y > r.height + 40) continue;
      g.save();
      g.translate(x, y);
      // A glow that marks it on the whole map too.
      const u = calm.matches ? 0.5 : (performance.now() % 1000) / 1000, R = Math.max(9, 5 * cam.scale) * (0.7 + 0.8 * u);
      g.strokeStyle = `rgba(255,42,42,${0.9 * (1 - u)})`; g.lineWidth = 2.5; g.beginPath(); g.arc(0, 0, R, 0, 7); g.stroke();
      const px = Math.max(cam.scale, 1.6);
      g.rotate(-a.heading); g.scale(px, -px);
      paintAmbulance(g, a.length || 6.7, a.width || 2.2);
      g.restore();
    }
  }
  function drawLandings(g, r, cam, ts) {
    const f = shownFrame(), now = landings.length ? agentsNow() : [];
    landings = landings.filter((l) => {
      const age = (ts - l.since) / 1000, me = now.find((a) => a.id === l.id);
      // On the ground until a frame made after the drop is on screen.
      if (l.down && age > FALL + 0.15 && (me || (f && f.t > l.dropT + 1e-6) || TV.time < l.shownAt - 0.1)) l.down = false;
      if (!l.down && (age > SAY || !me)) return false;
      const at = l.down || !me ? l.spot : me;
      const fall = l.from && !calm.matches ? Math.min(1, age / FALL) : 1, k = fall * fall; // speeds up
      const wx = l.from ? l.from[0] + (at.x - l.from[0]) * k : at.x, wy = l.from ? l.from[1] + (at.y - l.from[1]) * k : at.y;
      const x = (wx - cam.x) * cam.scale + r.width / 2, y = (cam.y - wy) * cam.scale + r.height / 2;
      const hit = age - (l.from && !calm.matches ? FALL : 0); // time since it touched the ground
      const size = Math.max(l.length * cam.scale, 14);
      if (hit > 0 && hit < 0.7 && !calm.matches) {
        // A ring and puffs of dust that spread from the place.
        const gx = (l.spot.x - cam.x) * cam.scale + r.width / 2, gy = (cam.y - l.spot.y) * cam.scale + r.height / 2;
        const u = hit / 0.7, R = size * 0.5 + 26 * Math.sqrt(u);
        g.save();
        g.globalAlpha = 0.8 * (1 - u);
        g.strokeStyle = "#fff3d0"; g.lineWidth = 3 * (1 - u) + 0.5; g.beginPath(); g.arc(gx, gy, R, 0, 7); g.stroke();
        g.fillStyle = "#d8ccb4";
        for (let i = 0; i < 9; i++) { const w = i * 0.7 + (l.id % 7); g.beginPath(); g.arc(gx + Math.cos(w) * R, gy + Math.sin(w) * R, (3 + (i % 3) * 1.5) * (1 - 0.6 * u), 0, 7); g.fill(); }
        g.restore();
      }
      if (l.down) {
        const px = Math.max(2, cam.scale);
        // Nearer the eye while it falls; then it wobbles like jelly.
        const big = 1 + 0.5 * (1 - k), b = hit > 0 && hit < BOUNCE && !calm.matches ? 0.28 * Math.exp(-6 * hit) * Math.cos(26 * hit) : 0;
        g.save();
        if (k < 1) { g.fillStyle = "rgba(0,0,0,0.25)"; g.beginPath(); g.ellipse(x + 8 * (1 - k), y + 16 * (1 - k), size * 0.5, Math.max(4, l.width * px * 0.5), 0, 0, 7); g.fill(); }
        g.translate(x, y); g.rotate(-l.spot.heading); g.scale(big * (1 + b), big * (1 - b));
        drawTop(g, l, px, 0);
        g.restore();
      }
      // What it says: a speech bubble that goes with it.
      if (hit > 0.05 && age < SAY) {
        const grow = calm.matches ? 1 : Math.min(1, (hit - 0.05) / 0.12), up = Math.max(l.width * cam.scale * 0.5, 8) + 26;
        const by = y - up;
        g.save();
        g.globalAlpha = Math.min(1, (SAY - age) / 0.4);
        g.translate(x, by); g.scale(grow, grow);
        g.font = "700 14px system-ui, sans-serif"; g.textAlign = "center"; g.textBaseline = "middle";
        const w = g.measureText(l.say).width + 18;
        g.fillStyle = "#fff"; g.strokeStyle = "#1d2433"; g.lineWidth = 2; g.lineJoin = "round";
        g.beginPath(); g.roundRect(-w / 2, -13, w, 26, 10); g.stroke(); g.fill();
        g.beginPath(); g.moveTo(-5, 11); g.lineTo(0, 21); g.lineTo(6, 11); g.stroke(); g.fill();
        g.fillStyle = "#1d2433"; g.fillText(l.say, 0, 1);
        g.restore();
      }
      return true;
    });
  }
  // The held road user, drawn at the pointer: lifted (shadow below), and
  // wriggling. A person kicks their legs and waves their arms.
  function drawHeld(g, r, cam, ts) {
    const t = calm.matches ? 0 : (ts - held.since) / 1000;
    // Pixels per metre: a little larger than the map, and never too small
    // to see (a person about 40 px tall, a car about 40 px long).
    const person = held.code === 4, px = Math.max(person ? 16 : 9, Math.min(8, cam.scale) * 1.6);
    g.save();
    g.translate(handPos.x - r.left, handPos.y - r.top - 18);
    // A new one is not there yet: a little transparent.
    if (!held.id) g.globalAlpha = 0.8;
    // Shadow on the ground.
    g.fillStyle = "rgba(0,0,0,0.28)";
    g.beginPath(); g.ellipse(6, 22, (person ? 0.6 : held.length / 2) * px, 0.5 * px + 2, 0, 0, 7); g.fill();
    g.rotate(held.id ? Math.sin(t * 9) * 0.35 + Math.sin(t * 23) * 0.08 : Math.sin(t * 3) * 0.08);
    if (person) {
      const m = held.id ? 1 : 0.25, u = px * 0.55, kick = Math.sin(t * 14) * 0.9 * m, wave = Math.sin(t * 11 + 1) * 1.1 * m;
      g.lineCap = "round"; g.strokeStyle = "#1d2433"; g.lineWidth = Math.max(2, u * 0.45);
      // Legs (kicking) and arms (waving).
      for (const [ax, ay, ang, l] of [[-0.35, 1.2, 0.3 + kick, 1.5], [0.35, 1.2, -0.3 - kick, 1.5], [-0.6, -0.2, -0.9 - wave, 1.3], [0.6, -0.2, 0.9 + wave, 1.3]]) {
        g.beginPath(); g.moveTo(ax * u, ay * u); g.lineTo((ax + Math.sin(ang) * l) * u, (ay + Math.cos(ang) * l) * u); g.stroke();
      }
      g.fillStyle = "#e85d3f"; g.beginPath(); g.roundRect(-0.75 * u, -0.6 * u, 1.5 * u, 2.0 * u, 0.5 * u); g.fill();
      g.fillStyle = "#f2c9a0"; g.beginPath(); g.arc(0, -1.15 * u, 0.6 * u, 0, 7); g.fill();
      // Face: surprised in the hand.
      g.fillStyle = "#1d2433"; g.beginPath(); g.arc(-0.2 * u, -1.25 * u, 0.09 * u + 0.6, 0, 7); g.arc(0.2 * u, -1.25 * u, 0.09 * u + 0.6, 0, 7); g.fill();
      g.beginPath(); g.arc(0, -0.95 * u, 0.13 * u + 0.6, 0, 7); g.fill();
    } else {
      // The same drawing as on the map, nose up.
      drawTop(g, held, px, Math.PI / 2);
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

  // ------------------------------------------------------------ overview map
  // A small map of the whole city in the corner, while the view shows only a
  // part of it: the streets, a dot for each vehicle (red: it stands still)
  // and a frame around the view. Tap or drag on it to move the view.
  const mini = $("mini");
  let miniMap = null; // { net, box, w, h, k, streets, dots, at }
  function buildMini(net) {
    const lanes = net.lanes.filter((l) => l.points && l.points.length > 1 && l.kind !== "sidewalk" && l.kind !== "crosswalk" && l.kind !== "rail");
    const box = [1e9, 1e9, -1e9, -1e9];
    for (const l of lanes) for (const [x, y] of l.points) { box[0] = Math.min(box[0], x); box[1] = Math.min(box[1], y); box[2] = Math.max(box[2], x); box[3] = Math.max(box[3], y); }
    if (box[2] <= box[0] || box[3] <= box[1]) return null;
    const pad = 0.03 * Math.max(box[2] - box[0], box[3] - box[1]);
    box[0] -= pad; box[1] -= pad; box[2] += pad; box[3] += pad;
    const most = stage.clientWidth < 600 ? 120 : 190, k = most / Math.max(box[2] - box[0], box[3] - box[1]);
    const w = Math.round((box[2] - box[0]) * k), h = Math.round((box[3] - box[1]) * k), dpr = window.devicePixelRatio || 1;
    const layer = () => { const c = document.createElement("canvas"); c.width = w * dpr; c.height = h * dpr; c.getContext("2d").scale(dpr, dpr); return c; };
    const m = { net, box, w, h, k, dpr, size: stage.clientWidth < 600, streets: layer(), dots: layer(), at: -1e9 };
    mini.width = w * dpr; mini.height = h * dpr;
    mini.style.width = `${w}px`; mini.style.height = `${h}px`;
    const g = m.streets.getContext("2d");
    g.strokeStyle = "#77818f"; g.lineCap = "round";
    for (const l of lanes) {
      g.lineWidth = Math.max(0.6, (l.width || 3) * k);
      g.beginPath();
      l.points.forEach(([x, y], i) => { const px = (x - box[0]) * k, py = (box[3] - y) * k; if (i) g.lineTo(px, py); else g.moveTo(px, py); });
      g.stroke();
    }
    return m;
  }
  function drawMini(ts) {
    const net = TV.recording && TV.recording.network;
    if (!net) return;
    if (!miniMap || miniMap.net !== net || miniMap.size !== stage.clientWidth < 600) miniMap = buildMini(net) || { net, size: stage.clientWidth < 600 };
    const m = miniMap, cam = TV.debugCam(), r = $("view").getBoundingClientRect();
    const show = m.box && (r.width / cam.scale < 0.75 * (m.box[2] - m.box[0]) || r.height / cam.scale < 0.75 * (m.box[3] - m.box[1]));
    mini.classList.toggle("hidden", !show);
    if (!show) return;
    if (ts - m.at > 500) {
      m.at = ts;
      const g = m.dots.getContext("2d"), f = shownFrame();
      g.clearRect(0, 0, m.w, m.h);
      for (const a of (f && f.agents) || []) {
        if (a.kind === "pedestrian" || a.kind === "train") continue;
        g.fillStyle = a.speed < 0.5 ? "#ff5a4d" : "#8fd0ff";
        g.fillRect((a.x - m.box[0]) * m.k - 0.75, (m.box[3] - a.y) * m.k - 0.75, 1.5, 1.5);
      }
    }
    const g = mini.getContext("2d");
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.clearRect(0, 0, mini.width, mini.height);
    g.drawImage(m.streets, 0, 0); g.drawImage(m.dots, 0, 0);
    g.scale(m.dpr, m.dpr);
    // The view, at least a few pixels, and not outside the map.
    const vw = Math.max(6, r.width / cam.scale * m.k), vh = Math.max(6, r.height / cam.scale * m.k);
    const x = (cam.x - m.box[0]) * m.k, y = (m.box[3] - cam.y) * m.k;
    const x0 = Math.max(1, x - vw / 2), y0 = Math.max(1, y - vh / 2), x1 = Math.min(m.w - 1, x + vw / 2), y1 = Math.min(m.h - 1, y + vh / 2);
    g.fillStyle = "rgba(255,176,0,0.15)"; g.strokeStyle = "#ffb000"; g.lineWidth = 1.5;
    if (x1 > x0 && y1 > y0) { g.fillRect(x0, y0, x1 - x0, y1 - y0); g.strokeRect(x0, y0, x1 - x0, y1 - y0); }
  }
  function miniMove(e) {
    if (!miniMap || !miniMap.box) return;
    const r = mini.getBoundingClientRect(), at = (v, n) => Math.max(0, Math.min(n, v));
    TV.lookAt(miniMap.box[0] + at(e.clientX - r.left, r.width) / miniMap.k, miniMap.box[3] - at(e.clientY - r.top, r.height) / miniMap.k);
  }
  let miniHeld = false;
  mini.addEventListener("pointerdown", (e) => { miniHeld = true; mini.setPointerCapture(e.pointerId); miniMove(e); e.preventDefault(); });
  mini.addEventListener("pointermove", (e) => { if (miniHeld) miniMove(e); });
  for (const type of ["pointerup", "pointercancel"]) mini.addEventListener(type, () => { miniHeld = false; });

  // ------------------------------------------------------------ near-miss map
  // Spots where road users came close to a crash since the box was ticked:
  // larger and redder with more of them.
  let near = null, nearPending = false, nearAt = -1e9;
  $("nearMap").onchange = () => {
    near = null;
    if (worker) worker.postMessage({ cmd: "watchNear", on: $("nearMap").checked ? 1 : 0 });
    showStats();
  };
  const NEAR_COLOURS = ["255,220,0", "255,140,20", "240,40,40", "190,0,90"];
  const nearSpots = NEAR_COLOURS.map((c) => {
    const s = document.createElement("canvas"), g = s.getContext("2d");
    s.width = s.height = 64;
    const grad = g.createRadialGradient(32, 32, 2, 32, 32, 32);
    grad.addColorStop(0, `rgba(${c},0.95)`); grad.addColorStop(0.45, `rgba(${c},0.6)`); grad.addColorStop(1, `rgba(${c},0)`);
    g.fillStyle = grad; g.fillRect(0, 0, 64, 64);
    return s;
  });
  function nearRows() {
    if (!$("nearMap").checked || !near) return [];
    const [person, cross, rear] = near.counts, all = person + cross + rear;
    return [["Near misses", `${fmt(all)} in ${minSec(near.seconds)}`], ["  vehicle and person on foot", fmt(person)], ["  vehicles that cross", fmt(cross)], ["  one behind the other", fmt(rear)]];
  }
  function drawNear(ts) {
    if (!$("nearMap").checked || !started) return;
    if (!nearPending && ts - nearAt > 1000) { nearPending = true; nearAt = ts; worker.postMessage({ cmd: "near" }); }
    if (!near) return;
    const r = $("view").getBoundingClientRect(), g = $("overlay").getContext("2d"), cam = TV.debugCam();
    // Few first, so that the worst places are on top.
    for (const [wx, wy, n] of near.cells.sort((a, b) => a[2] - b[2])) {
      const x = (wx - cam.x) * cam.scale + r.width / 2, y = (cam.y - wy) * cam.scale + r.height / 2;
      const level = n >= 10 ? 3 : n >= 5 ? 2 : n >= 2 ? 1 : 0, R = Math.max(7, 4 * cam.scale) * (1 + 0.35 * level);
      if (x < -R || y < -R || x > r.width + R || y > r.height + R) continue;
      g.drawImage(nearSpots[level], x - R, y - R, 2 * R, 2 * R);
    }
  }

  // ------------------------------------------------------------ follow camera
  // Tap a road user: the viewer follows it. The page asks the core for its
  // trip once a second, shows a card and draws the path it has left to go.
  const TRIP_NAMES = { car: "🚗 Car", ambulance: "🚑 Ambulance", truck: "🚚 Truck", bus: "🚌 Bus", tram: "🚋 Tram", bicycle: "🚲 Bicycle", e_scooter: "🛴 E-scooter", pedestrian: "🚶 Person" };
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
  function drawFlag(g, fx, fy, colour) {
    g.save();
    g.lineCap = "round";
    for (const [w, c] of [[5, "rgba(11,18,32,0.7)"], [2, "#e8eefc"]]) { g.strokeStyle = c; g.lineWidth = w; g.beginPath(); g.moveTo(fx, fy); g.lineTo(fx, fy - 26); g.stroke(); }
    g.fillStyle = colour; g.strokeStyle = "rgba(11,18,32,0.7)"; g.lineWidth = 1.5;
    g.beginPath(); g.moveTo(fx + 1, fy - 26); g.lineTo(fx + 18, fy - 20); g.lineTo(fx + 1, fy - 14); g.closePath(); g.stroke(); g.fill();
    g.fillStyle = "#e8eefc"; g.beginPath(); g.arc(fx, fy, 3, 0, 2 * Math.PI); g.fill();
    g.restore();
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
    g.restore();
    const [fx, fy] = toS(pts[pts.length - 1]);
    drawFlag(g, fx, fy, "#5aa9ff");
  }

  // ------------------------------------------------------------ weather and night
  // Rain and snow change the drivers in the core (tl_weather). The page
  // draws the sky on the overlay: falling rain or snow, and at night a dark
  // tint with headlight beams and tail lights cut into it (own drawing).
  $("weather").onchange = () => { if (worker) worker.postMessage({ cmd: "weather", kind: +$("weather").value }); };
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
    // To another place: the frames made ahead have nobody there.
    const o = sentView, jump = !!o && (v.x0 > o.x1 || v.x1 < o.x0 || v.y0 > o.y1 || v.y1 < o.y0);
    sentView = v; sentAt = ts;
    worker.postMessage(Object.assign({ cmd: "view", jump }, v));
  }
  $("fastModel").onchange = () => {
    if (worker) worker.postMessage({ cmd: "fast", on: $("fastModel").checked ? 1 : 0 });
  };

  // ------------------------------------------------------------ statistics
  function sample(s) {
    const last = hist[hist.length - 1];
    if (last && s.t - last.t < HIST_DT - 1e-6) return;
    const veh = s.cars + s.buses + s.trams + s.bikes + s.scooters + s.trucks;
    hist.push({ t: s.t, veh, peds: s.pedestrians, speed: C.units === "mph" ? s.car_mean_speed / MPH : s.car_mean_speed * 3.6, stopped: s.cars_stopped_share,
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
  function chargeRows(s) {
    $("tollBox").classList.toggle("hidden", s.road_charge < 0);
    if (s.road_charge < 0) return [];
    if (s.t < tollT) toll.blur(); // a new run starts with the charge of today
    tollT = s.t;
    if (!toll.matches(":active, :focus")) { toll.value = s.road_charge; $("tollOut").textContent = `$${s.road_charge}`; }
    return [
      ["Congestion charge", s.road_charge ? `$${s.road_charge}: ${fmt((1 - s.charge_effect) * 100)} % fewer cars and trucks` : "none"],
      ["  New York, 2025 (measured)", "$9: 11 % fewer vehicles"],
    ];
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
      ...chargeRows(s),
      ...nearRows(),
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
      info += ` · about ${fmt(lastStats.base_vehicles_per_hour * f)} vehicles/h and ${fmt(lastStats.base_peds_per_hour * f)} people on foot/h want to enter`;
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
    drawChart("chartSpeed", "speed", "#5fd38d", C.units === "mph" ? " mph" : " km/h");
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
    if (tool) setTool(null);
    incMode = incMode === m ? null : m;
    $("incLane").setAttribute("aria-pressed", String(incMode === "lane"));
    $("incStreet").setAttribute("aria-pressed", String(incMode === "street"));
    $("zoneBtn").setAttribute("aria-pressed", String(incMode === "speed"));
    $("sigBtn").setAttribute("aria-pressed", String(incMode === "signal"));
    $("junBtn").setAttribute("aria-pressed", String(incMode === "junction"));
    stage.classList.toggle("placing", !!incMode);
    $("incHint").textContent = incMode === "signal" ? "Tap a junction with traffic lights." : incMode === "junction" ? "Tap a junction." : incMode ? "Tap a street on the map." : "";
  }
  function worldAt(e) {
    const r = $("view").getBoundingClientRect(), cam = TV.debugCam();
    return [cam.x + (e.clientX - r.left - r.width / 2) / cam.scale, cam.y - (e.clientY - r.top - r.height / 2) / cam.scale];
  }
  for (const type of ["pointerdown", "pointermove", "pointerup", "click", "wheel"]) {
    stage.addEventListener(type, (e) => {
      if (!incMode || tool || e.target.closest("#zoom, #mini, #sigCard, #junCard") || type === "wheel" || type === "pointermove") return;
      e.stopPropagation();
      e.preventDefault();
      if (type === "pointerup" && started) {
        const [x, y] = worldAt(e);
        if (incMode === "speed") worker.postMessage({ cmd: "speed", x, y, limit: +$("zoneVal").value });
        else if (incMode === "signal") worker.postMessage({ cmd: "signal", x, y });
        else if (incMode === "junction") worker.postMessage({ cmd: "junction", x, y });
        else worker.postMessage({ cmd: "incident", x, y, whole: incMode === "street" });
        setIncMode(incMode); // one placement per press: the mode goes off
      }
    }, true);
  }
  // Green times: the card of one signal, with a slider for each phase. The
  // core sends the queues once a second.
  let signal = null, signalAt = -1e9;
  function closeSignal() { signal = null; $("sigCard").classList.add("hidden"); }
  const HEADINGS = ["East", "Northeast", "North", "Northwest", "West", "Southwest", "South", "Southeast"];
  function phaseName(headings) {
    if (!headings.length) return "People on foot only";
    const of = new Set(headings.map((h) => (Math.round(Math.atan2(h[1], h[0]) / (Math.PI / 4)) + 8) % 8));
    const on = [2, 6, 0, 4, 1, 3, 5, 7].filter((k) => of.has(k)).map((k) => HEADINGS[k]);
    return on.map((n, i) => (i ? n.toLowerCase() : n) + (i < on.length - 1 ? "-" : "bound")).join(" and ");
  }
  function onSignal(m) {
    if (!m.plan) { if (m.open) $("incHint").textContent = `Not opened: ${m.error}. Tap nearer to the middle of a junction.`; return; }
    const card = $("sigCard"), p = m.plan;
    if (m.open) {
      closeJunction();
      $("incHint").textContent = "";
      card.innerHTML = "<b>Green times of this traffic light</b>"
        + p.phases.map((q, i) => `<div class="row"><label for="sig${i}"><span class="dot"></span>${phaseName(p.headings[i])}</label><span id="sigV${i}"></span></div>`
          + `<input id="sig${i}" type="range" step="1" min="${Math.ceil(q.least)}" max="${Math.floor(q.most)}"><div class="muted" id="sigQ${i}"></div>`).join("")
        + `<div class="foot"><span id="sigC" class="muted"></span><button id="sigReset">Reset</button><button id="sigClose">Close</button></div>`;
      p.phases.forEach((q, i) => {
        const el = $("sig" + i);
        el.oninput = () => { $("sigV" + i).textContent = `${el.value} s`; };
        el.onchange = () => { if (signal) worker.postMessage({ cmd: "signal", node: signal.node, phase: i, green: +el.value }); };
      });
      $("sigReset").onclick = () => { if (signal) { p.phases.forEach((q, i) => $("sig" + i).blur()); worker.postMessage({ cmd: "signal", node: signal.node, reset: true }); } };
      $("sigClose").onclick = closeSignal;
      card.classList.remove("hidden");
    } else if (!signal || signal.node !== p.node) return; // closed since
    signal = p;
    p.phases.forEach((q, i) => {
      const el = $("sig" + i);
      if (!el.matches(":active")) { el.value = Math.round(q.green); $("sigV" + i).textContent = `${Math.round(q.green)} s`; }
      card.querySelectorAll(".dot")[i].classList.toggle("on", q.on);
      $("sigQ" + i).textContent = q.links.length ? `${q.queue} vehicle${q.queue === 1 ? "" : "s"} standing` : "";
    });
    $("sigC").textContent = (p.adapts ? "Adapts to the traffic. Longest cycle " : "Cycle ") + `${Math.round(p.cycle)} s${p.changed ? " (changed)" : ""}`;
    $("sigReset").disabled = !p.changed;
  }
  function askSignal(ts) {
    if (!signal || ts - signalAt < 1000) return;
    signalAt = ts;
    worker.postMessage({ cmd: "signal", node: signal.node });
  }

  // Junction type: stop signs and traffic lights change in the moving traffic.
  // A roundabout has other roads: the city starts again with it.
  let junction = null;
  function closeJunction() { junction = null; $("junCard").classList.add("hidden"); }
  function onJunction(m) {
    if (!m.info) { $("incHint").textContent = `Not ${m.set ? "changed" : "opened"}: ${m.error}.`; return; }
    if (m.set) {
      // The same moment with the new junction; the replay starts here.
      const cam = TV.debugCam(), f = JSON.parse(m.frame.frame);
      network = JSON.parse(m.network);
      lastStats = JSON.parse(m.frame.stats);
      closeSignal();
      TV.liveStart(network, f, C.name, { keep: 600 });
      TV.lookAt(cam.x, cam.y, cam.scale);
      lastT = f.t; shownT = Math.min(shownT, f.t);
    }
    closeSignal();
    const j = junction = m.info, card = $("junCard");
    const kinds = [["stop", "🛑 Stop signs"], ["signal", "🚦 Traffic lights"]];
    if (j.place != null) kinds.push(["roundabout", "↻ Roundabout"]);
    $("incHint").textContent = "";
    card.innerHTML = "<b>Type of this junction</b>"
      + `<div class="kinds">${kinds.map(([k, t]) => `<button data-kind="${k}" aria-pressed="${j.kind === k}">${t}</button>`).join("")}</div>`
      + `<div class="muted">${j.kind === "signs" ? "Now: the smaller street waits, or there are no signs. " : ""}`
      + `${j.place != null ? "A change to or from a roundabout builds the roads again: the traffic starts new." : "The traffic goes on."}</div>`
      + `<div class="foot"><span></span><button id="junReset"${j.changed ? "" : " disabled"}>As built</button><button id="junClose">Close</button></div>`;
    for (const b of card.querySelectorAll("[data-kind]")) b.onclick = () => setJunction(b.dataset.kind);
    $("junReset").onclick = () => setJunction("built");
    $("junClose").onclick = closeJunction;
    card.classList.remove("hidden");
  }
  function setJunction(kind) {
    const j = junction;
    if (!j || kind === j.kind) return;
    const bit = j.place != null ? 1 << j.place : 0;
    const toRound = kind === "roundabout" || kind === "built" && (bit & ROUND_AS_BUILT) !== 0;
    junctions = junctions.filter((c) => c.x !== j.x || c.y !== j.y);
    const code = kind === "stop" ? 0 : kind === "signal" ? 1 : 2;
    if (toRound !== (j.kind === "roundabout")) {
      round = toRound ? round | bit : round & ~bit;
      if (!toRound && code < 2) junctions.push({ x: j.x, y: j.y, kind: code });
      const cam = TV.debugCam();
      keepCam = { x: cam.x, y: cam.y, scale: cam.scale };
      start();
      return;
    }
    if (code < 2) junctions.push({ x: j.x, y: j.y, kind: code });
    worker.postMessage({ cmd: "junction", x: j.x, y: j.y, kind: code });
  }

  // Speed limits in the page's units; -1 = the limit as built.
  const MPH = 0.44704, KMH = 1 / 3.6;
  const ZONES = C.units === "mph" ? [10, 15, 20, 25, 30, 35, 40].map((v) => [v * MPH, `${v} mph`])
    : [20, 30, 40, 50, 60, 70].map((v) => [v * KMH, `${v} km/h`]);
  function zoneLabel(v) { const z = ZONES.find((q) => Math.abs(q[0] - v) < 1e-6); return z ? z[1] : `${(v * 3.6).toFixed(0)} km/h`; }
  $("zoneVal").innerHTML = ZONES.map(([v, t], i) => `<option value="${v}"${i === 1 ? " selected" : ""}>${t}</option>`).join("") + `<option value="-1">normal (as built)</option>`;
  $("zoneBtn").onclick = () => setIncMode("speed");
  $("sigBtn").onclick = () => setIncMode("signal");
  $("junBtn").onclick = () => setIncMode("junction");
  // Congestion charge (Midtown).
  const toll = $("toll");
  let tollT = 0;
  toll.oninput = () => { $("tollOut").textContent = `$${toll.value}`; };
  toll.onchange = () => { if (worker) worker.postMessage({ cmd: "charge", amount: +toll.value }); };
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
    // Junctions with changed green times, and the one on the card.
    const ring = (x, y, colour, width) => {
      g.strokeStyle = colour; g.lineWidth = width;
      g.beginPath(); g.arc((x - cam.x) * cam.scale + r.width / 2, (cam.y - y) * cam.scale + r.height / 2, Math.max(9, 16 * cam.scale), 0, 7); g.stroke();
    };
    for (const [x, y] of (lastStats && lastStats.changed_signals) || []) ring(x, y, "rgba(255,176,0,0.8)", 2);
    if (signal) ring(signal.x, signal.y, "#ffb000", 4);
    for (const [x, y] of (lastStats && lastStats.changed_junctions) || []) ring(x, y, "rgba(90,169,255,0.8)", 2);
    if (junction) ring(junction.x, junction.y, "#5aa9ff", 4);
    drawAmbulances(g, r, cam);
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
    if (worker) worker.postMessage(Object.assign({ cmd: "tod" }, t));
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
  $("restart").onclick = () => { seed = (seed * 1103515245 + 12345) % 2147483648; round = ROUND_AS_BUILT; junctions = []; start(); };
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
