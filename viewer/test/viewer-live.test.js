// Checks the live mode of viewer.js (liveStart / livePush): rolling frame
// buffer, scrub range, the frame pin after dropped frames, signal states
// carried forward, and input checks.
// Run: node viewer/test/viewer-live.test.js  (no dependencies)
"use strict";
const fs = require("fs");
const path = require("path");
const vm = require("vm");
const assert = require("assert");

// A minimal DOM: every element id exists; the canvas context ignores calls.
const VALUES = { styleMode: "simple", markStyle: "us", colourMode: "kind", rate: "1" };
const CHECKED = { optInterp: true, optUnder: true, optIds: false, optConflicts: false, optDecor: true };
function element(id) {
  return {
    id, value: VALUES[id] != null ? VALUES[id] : "", checked: !!CHECKED[id], max: 0, hidden: false,
    textContent: "", innerHTML: "", disabled: false, style: {},
    classList: { add() {}, remove() {} },
    appendChild() {}, querySelector() { return null; }, addEventListener() {},
    setPointerCapture() {}, getBoundingClientRect() { return { left: 0, top: 0, width: 800, height: 600 }; },
    getContext() { return new Proxy({}, { get: () => () => ({ width: 0 }), set: () => true }); },
    width: 800, height: 600,
  };
}
const els = new Map();
const document = {
  getElementById(id) { if (!els.has(id)) els.set(id, element(id)); return els.get(id); },
  createElement() { return element(""); },
};
const window = { devicePixelRatio: 1, addEventListener() {} };
const sandbox = {
  window, document, Math, Number, Map, Set, WeakMap, Object, Array, String, JSON, Error, Proxy, Infinity, isFinite,
  console, performance: { now: () => 0 }, requestAnimationFrame() {}, setTimeout,
  location: { search: "" }, URLSearchParams,
};
vm.runInNewContext(fs.readFileSync(path.join(__dirname, "..", "viewer.js"), "utf8"), sandbox);
const TV = window.trafficViewer;
const $ = (id) => document.getElementById(id);

let n = 0;
function check(name, fn) {
  try { fn(); n++; console.log("ok   " + name); } catch (e) { console.log("FAIL " + name + "\n     " + e.stack); process.exitCode = 1; }
}

const network = {
  type: "network", schema_version: 1,
  lanes: [{ id: 0, kind: "road", width: 3.5, points: [[0, 0], [200, 0]] }],
  signals: [{ id: 0, position: [200, 0], kind: "vehicle" }],
};
const frame = (t, extra) => Object.assign({
  type: "frame", t,
  agents: [{ id: 1, kind: "car", x: t, y: 0, heading: 0, speed: 1, length: 4.5, width: 1.8, lane: 0, s: t }],
}, extra || {});

check("liveStart shows the first frame", () => {
  TV.liveStart(network, frame(0, { signals: [{ id: 0, state: "green" }] }), "test", { keep: 600 });
  assert.strictEqual(TV.recording.frames.length, 1);
  assert.strictEqual(TV.time, 0);
});

check("the buffer keeps the last 600 frames and the scrub bar follows", () => {
  for (let k = 1; k <= 700; k++) TV.livePush(frame(k * 0.5));
  const f = TV.recording.frames;
  assert.strictEqual(f.length, 600);
  assert.strictEqual(f[0].t, 101 * 0.5);
  assert.strictEqual(f[599].t, 350);
  assert.strictEqual(+$("scrub").max, 599);
});

check("signal states are carried forward after the frame that set them is dropped", () => {
  const f = TV.recording.frames;
  assert.strictEqual(f[f.length - 1].signalState.get(0), "green");
});

check("a frame chosen with the scrub bar stays chosen when older frames are dropped", () => {
  $("scrub").oninput({ target: { value: 10 } });
  const t = TV.time;
  assert.strictEqual(t, TV.recording.frames[10].t);
  for (let k = 1; k <= 5; k++) TV.livePush(frame(350 + k * 0.5));
  TV.seek(t); // draw again at the same time
  assert.strictEqual(+$("scrub").value, 5);
  assert.strictEqual(TV.recording.frames[5].t, t);
});

check("a dropped frame is not used", () => {
  $("scrub").oninput({ target: { value: 0 } });
  const old = TV.recording.frames[0];
  TV.livePush(frame(353));
  assert.notStrictEqual(TV.recording.frames[0], old);
  TV.seek(TV.time); // the pin is gone: the nearest kept frame is drawn
  assert.strictEqual(+$("scrub").value, 0);
  assert.strictEqual(TV.recording.frames.indexOf(old), -1);
});

check("a frame that goes back in time is refused", () => {
  assert.throws(() => TV.livePush(frame(10)), /backwards/);
});

check("an agent id that is not a number is refused", () => {
  const bad = frame(400);
  bad.agents[0].id = "<img src=x>";
  assert.throws(() => TV.livePush(bad), /not a number/);
});

check("a bad first frame leaves the current run as it was", () => {
  const before = TV.recording;
  const bad = frame(0);
  bad.agents[0].x = "1";
  assert.throws(() => TV.liveStart(network, bad, "bad"), /not a number/);
  assert.strictEqual(TV.recording, before);
  TV.seek(TV.time); // draws without failing
});

check("Play at the newest live frame stays there", () => {
  const f = TV.recording.frames;
  TV.seek(f[f.length - 1].t);
  $("playBtn").onclick();
  assert.strictEqual(TV.time, f[f.length - 1].t);
  $("playBtn").onclick();
});

check("load() of a recording still works after live mode", () => {
  const text = JSON.stringify(network) + "\n" + JSON.stringify(frame(0)) + "\n" + JSON.stringify(frame(1)) + "\n";
  TV.load(text, "rec");
  assert.strictEqual(TV.recording.live, undefined);
  assert.strictEqual(TV.recording.frames.length, 2);
  assert.throws(() => TV.livePush(frame(2)), /liveStart/);
});

console.log(`${n} checks passed`);
