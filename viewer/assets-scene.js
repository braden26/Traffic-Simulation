// A small synthetic network that holds every marking and sign kind that
// detailed.js draws. The asset page (assets.html) shows it, and
// test/detailed.test.js checks what detailed.js derives from it.
//
// Right-hand traffic. x is east, y is north, metres.
// - East-west two-way street. Each direction: general lane (inside), bus
//   lane (kerb side), bike lane, sidewalk. Eastbound approach has a STOP
//   sign, westbound approach has a YIELD sign. Zebra crossings.
// - North-south one-way street, two northbound lanes, signals and
//   signalised crossings. One-way: the left edge is yellow in US style.
// Junction box: -12 < x < 12, -12 < y < 12.
"use strict";

(function (root) {
  function bezier(a, c, b, n) {
    const out = [];
    for (let i = 0; i <= n; i++) {
      const t = i / n, u = 1 - t;
      out.push([u * u * a[0] + 2 * u * t * c[0] + t * t * b[0], u * u * a[1] + 2 * u * t * c[1] + t * t * b[1]]);
    }
    return out;
  }

  function build() {
    const lanes = [];
    let id = 0;
    const lane = (kind, width, points, extra) => {
      const l = Object.assign({ id: id++, kind, width, points }, extra || {});
      lanes.push(l);
      return l;
    };
    const W = 3.2, BW = 1.6, SW = 3.0, J = 12, L = 80;
    const yIn = W / 2, yBus = W * 1.5, yBike = 2 * W + BW / 2, ySide = 2 * W + BW + SW / 2;
    const xSide = W + SW / 2 + 0.5;
    const v = { speed_limit: 11.176 }; // 25 mph

    // East-west street, west part (x from -L to -J) and east part (J to L).
    const ebW = lane("road", W, [[-L, -yIn], [-J, -yIn]], v);
    const ebWBus = lane("bus", W, [[-L, -yBus], [-J, -yBus]], v);
    lane("bike", BW, [[-L, -yBike], [-J, -yBike]]);
    const ebE = lane("road", W, [[J, -yIn], [L, -yIn]], v);
    const ebEBus = lane("bus", W, [[J, -yBus], [L, -yBus]], v);
    lane("bike", BW, [[J, -yBike], [L, -yBike]]);
    const wbE = lane("road", W, [[L, yIn], [J, yIn]], v);
    const wbEKerb = lane("road", W, [[L, yBus], [J, yBus]], v);
    lane("bike", BW, [[L, yBike], [J, yBike]]);
    const wbW = lane("road", W, [[-J, yIn], [-L, yIn]], v);
    lane("road", W, [[-J, yBus], [-L, yBus]], v);
    lane("bike", BW, [[-J, yBike], [-L, yBike]]);
    for (const s of [-1, 1]) {
      lane("sidewalk", SW, [[-L, s * ySide], [-xSide, s * ySide]]);
      lane("sidewalk", SW, [[xSide, s * ySide], [L, s * ySide]]);
    }
    // North-south one-way street (northbound), x = -1.6 and +1.6.
    const xs = [-W / 2, W / 2];
    const nbS = xs.map((x) => lane("road", W, [[x, -L], [x, -J]], v));
    const nbN = xs.map((x) => lane("road", W, [[x, J], [x, L]], v));
    for (const s of [-1, 1]) {
      lane("sidewalk", SW, [[s * xSide, -L], [s * xSide, -ySide + SW / 2]]);
      lane("sidewalk", SW, [[s * xSide, ySide - SW / 2], [s * xSide, L]]);
    }
    // Crossings: zebra across the east-west street, signalised across the
    // north-south street. Each starts 1.5 m after the lane end, so the stop
    // line is at least 4 ft (1.22 m) before the crosswalk (MUTCD 3B.16).
    lane("crosswalk", SW, [[-J + 3, -ySide], [-J + 3, ySide]], { crossing: "zebra" });
    lane("crosswalk", SW, [[J - 3, ySide], [J - 3, -ySide]], { crossing: "zebra" });
    const yCross = -J + 3;
    lane("crosswalk", SW, [[-xSide, yCross], [xSide, yCross]], { crossing: "signalised" });

    // Connectors (movements through the junction).
    const conn = (from, to, turn) => {
      const a = from.points[from.points.length - 1], b = to.points[0];
      const da = [a[0] - from.points[from.points.length - 2][0], a[1] - from.points[from.points.length - 2][1]];
      const db = [to.points[1][0] - b[0], to.points[1][1] - b[1]];
      // Control point: where the two tangents meet (straight: midpoint).
      let c = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2];
      const den = da[0] * db[1] - da[1] * db[0];
      if (Math.abs(den) > 1e-6) {
        const t = ((b[0] - a[0]) * db[1] - (b[1] - a[1]) * db[0]) / den;
        c = [a[0] + da[0] * t, a[1] + da[1] * t];
      }
      return lane(from.kind === "bus" ? "bus" : "road", W, bezier(a, c, b, 12), { connector: true, turn });
    };
    conn(ebW, ebE, "straight");
    conn(ebW, nbN[0], "left");
    conn(ebWBus, ebEBus, "straight");
    conn(wbE, wbW, "straight");
    conn(wbEKerb, wbW, "straight");
    conn(wbEKerb, nbN[1], "right");
    conn(nbS[0], nbN[0], "straight");
    conn(nbS[0], wbW, "left");
    conn(nbS[1], nbN[1], "straight");
    conn(nbS[1], ebE, "right");

    const signals = [
      { id: 0, position: [-W / 2, -J], heading: Math.PI / 2, controls: "vehicle" },
      { id: 1, position: [W / 2, -J], heading: Math.PI / 2, controls: "vehicle" },
      { id: 2, position: [-xSide, yCross - 2], heading: 0, controls: "pedestrian" },
      { id: 3, position: [xSide, yCross - 2], heading: Math.PI, controls: "pedestrian" },
    ];
    const kerb = ySide + SW / 2 + 0.6;
    const signs = [
      { id: 0, kind: "stop", position: [-J, -kerb], heading: 0, lane: ebW.id },
      { id: 1, kind: "yield", position: [J, kerb], heading: Math.PI, lane: wbE.id },
      { id: 2, kind: "speed_limit", position: [-L + 10, -kerb], heading: 0, lane: ebW.id, value: 11.176 },
      { id: 3, kind: "speed_limit", position: [W + SW + 1.1, -L + 10], heading: Math.PI / 2, lane: nbS[1].id, value: 11.176 },
      { id: 4, kind: "no_entry", position: [-(W + SW + 1.1), L - 4], heading: -Math.PI / 2 },
      { id: 5, kind: "pedestrian_crossing", position: [-J - 18, -kerb], heading: 0 },
      { id: 6, kind: "all_way_stop", position: [L - 6, -kerb], heading: 0 },
    ];
    const stops = [{ id: 0, kind: "bus", position: [-45, -yBus], name: "Asset St" }];
    const network = {
      type: "network", schema_version: 1, left_hand_traffic: false, lanes, junctions: [], stops, signals, conflicts: [], signs,
    };
    return { network, ids: { ebW: ebW.id, ebWBus: ebWBus.id, wbE: wbE.id, wbEKerb: wbEKerb.id, nbS: nbS.map((l) => l.id), wbW: wbW.id } };
  }

  // Structures: an overpass with ramps on embankments, a surface railway
  // with a level crossing and a station, a road tunnel with a cutting, and
  // buildings of each kind.
  // - Road A: east-west, two-way, y = 0. West of x = -70 it falls into a
  //   cutting and a tunnel (6 m below ground at x = -150, grade 7.5 %).
  // - Road B: north-south, two-way, x = 0. It rises on embankments at 5 %
  //   to a 6 m bridge over road A and over the railway.
  // - Railway: east-west, y = -60, at ground level, standard gauge.
  // - Road C: north-south local road at x = 90, crosses the railway at
  //   grade (level crossing with gates).
  function buildStructures() {
    const lanes = [];
    let id = 0;
    const lane = (kind, width, points, extra) => {
      const l = Object.assign({ id: id++, kind, width, points }, extra || {});
      lanes.push(l);
      return l;
    };
    const W = 3.3, SW = 2.5, L = 150;
    const sample = (a, b, n) => Array.from({ length: n + 1 }, (_, i) => a + ((b - a) * i) / n);
    // Road A elevation by x.
    const zA = (x) => (x >= -70 ? 0 : (-6 * (-70 - x)) / 80);
    const xsA = sample(-L, L, 60);
    const ptsA = (y, dir) => (dir > 0 ? xsA : xsA.slice().reverse()).map((x) => [x, y]);
    const elevA = (pts) => pts.map((p) => zA(p[0]));
    const a1 = ptsA(-W / 2, 1), a2 = ptsA(W / 2, -1);
    lane("road", W, a1, { elevation: elevA(a1), speed_limit: 13.4 });
    lane("road", W, a2, { elevation: elevA(a2), speed_limit: 13.4 });
    for (const s of [-1, 1]) {
      const p = ptsA(s * (W + SW / 2), 1);
      lane("sidewalk", SW, p, { elevation: elevA(p) });
    }
    // Road B elevation by y: 0 below |y| = 140, 6 m for |y| < 20, 5 % between.
    const zB = (y) => {
      const d = Math.abs(y);
      return d >= 140 ? 0 : d <= 20 ? 6 : (6 * (140 - d)) / 120;
    };
    const ysB = sample(-L, L, 60);
    const ptsB = (x, dir) => (dir > 0 ? ysB : ysB.slice().reverse()).map((y) => [x, y]);
    const elevB = (pts) => pts.map((p) => zB(p[1]));
    const b1 = ptsB(W / 2, 1), b2 = ptsB(-W / 2, -1);
    const bn = lane("road", W, b1, { elevation: elevB(b1), speed_limit: 13.4 });
    lane("road", W, b2, { elevation: elevB(b2), speed_limit: 13.4 });
    for (const s of [-1, 1]) {
      const p = ptsB(s * (W + SW / 2), 1);
      lane("sidewalk", SW, p, { elevation: elevB(p) });
    }
    // Railway (two tracks, 4.0 m apart) at ground level.
    const yR = -60;
    const rail = [];
    for (const dy of [-2, 2]) {
      const p = dy < 0 ? [[-L, yR + dy], [L, yR + dy]] : [[L, yR + dy], [-L, yR + dy]];
      rail.push(lane("rail", 3.0, p, { elevation: [0, 0] }));
    }
    // Road C crosses the railway at grade.
    const c1 = lane("road", W, [[90 + W / 2, -L], [90 + W / 2, -W - SW - 2]], { speed_limit: 11.2 });
    lane("road", W, [[90 - W / 2, -W - SW - 2], [90 - W / 2, -L]], { speed_limit: 11.2 });
    for (const s of [-1, 1]) lane("sidewalk", SW, [[90 + s * (W + SW / 2), -L], [90 + s * (W + SW / 2), -W - SW]]);

    const B = (bid, kind, cx, cy, w, d, height, roof, name) => ({
      id: bid, kind, height, roof, name,
      footprint: [[cx - w / 2, cy - d / 2], [cx + w / 2, cy - d / 2], [cx + w / 2, cy + d / 2], [cx - w / 2, cy + d / 2]],
    });
    const buildings = [
      B(1, "house", 30, 20, 11, 9, 7, "gable"), B(2, "house", 45, 20, 10, 9, 7, "hip"), B(3, "house", 60, 20, 12, 9, 7, "gable"),
      B(4, "shop", 30, -14, 12, 14, 5, "flat"), B(5, "shop", 43, -14, 12, 14, 5, "flat"),
      B(6, "apartment", -30, 22, 24, 14, 18, "flat"), B(7, "office", -35, -28, 24, 20, 40, "flat"),
      B(8, "industrial", 125, -90, 36, 24, 9, "flat"), B(9, "civic", 125, 30, 30, 22, 12, "flat", "School"),
      B(10, "parking", 60, -95, 28, 22, 12, "flat"), B(11, "parking", 25, -95, 24, 22, 0, "flat"),
      B(12, "station", -60, -76, 40, 10, 8, "flat", "Asset Station"),
    ];
    buildings[3].front = [0, 1]; buildings[4].front = [0, 1];
    const stops = [{ id: 0, kind: "rail", position: [-60, yR - 5], name: "Asset Station" }];
    const network = { type: "network", schema_version: 1, left_hand_traffic: false, lanes, junctions: [], stops, signals: [], conflicts: [], signs: [], buildings };
    return { network, ids: { bridgeLane: bn.id, rail: rail.map((r) => r.id), roadC: c1.id }, zA, zB, yR };
  }

  const api = { build, buildStructures };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.TrafficAssetScene = api;
})(typeof window !== "undefined" ? window : this);
