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

  const api = { build };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.TrafficAssetScene = api;
})(typeof window !== "undefined" ? window : this);
