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
    worker.postMessage({ cmd: "init", bytes: copy.buffer, scenario: C.scenario, seed, scale: +slider.value, tod, warmUp: C.warmUp, fast: $("fastModel").checked ? 1 : 0 }, [copy.buffer]);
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
    incMode = incMode === m ? null : m;
    $("incLane").setAttribute("aria-pressed", String(incMode === "lane"));
    $("incStreet").setAttribute("aria-pressed", String(incMode === "street"));
    stage.classList.toggle("placing", !!incMode);
    $("incHint").textContent = incMode ? "Tap a street on the map." : "";
  }
  function worldAt(e) {
    const r = $("view").getBoundingClientRect(), cam = TV.debugCam();
    return [cam.x + (e.clientX - r.left - r.width / 2) / cam.scale, cam.y - (e.clientY - r.top - r.height / 2) / cam.scale];
  }
  for (const type of ["pointerdown", "pointermove", "pointerup", "click", "wheel"]) {
    stage.addEventListener(type, (e) => {
      if (!incMode || e.target.closest("#zoom") || type === "wheel" || type === "pointermove") return;
      e.stopPropagation();
      e.preventDefault();
      if (type === "pointerup" && started) {
        const [x, y] = worldAt(e);
        worker.postMessage({ cmd: "incident", x, y, whole: incMode === "street" });
        setIncMode(incMode); // one placement per press: the mode goes off
      }
    }, true);
  }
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
    const list = lastStats ? lastStats.incidents || [] : [];
    $("incCount").textContent = list.length ? `${list.length} now` : "";
    if (!list.length) return;
    const cam = TV.debugCam();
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
