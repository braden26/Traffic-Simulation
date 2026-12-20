# Simulation core: architecture

This document describes how the Rust simulation core (`traffic_sim`) is built.
The model choices and all parameter values come from the research documents in
`docs/research/` (passes 1-9). A later pass wins over an earlier one. The
current parameter registry is `docs/research/06-review-and-gap-research.md`
Section 3. Values tagged [V] are verified in a source, [K] are literature
values not re-read, [D] are design choices.

## 1. Crate layout

| Module | Purpose |
|---|---|
| `params` | All parameters (serde). `data/params.json` is generated from `Params::default()` by `cargo run --bin dump_params` and a test checks that the two are equal. |
| `rng` | Deterministic random numbers: SplitMix64 for spawn sampling, keyed stateless draws (`keyed_u01`, `keyed_normal`) for decisions. |
| `geom` | Polylines (offset, trim, project), Bezier connectors, intersections. |
| `network` | Network builder: links, lanes (index 0 = kerb side), connectors (junction lanes), conflict areas, sidewalks, corners, crossings, walk graph. Handedness neutral ("kerb side", "near/far turn"). |
| `car_following` | IIDM + ACC/CAH blend (coolness 0.99), ballistic update with stop-in-step rule. |
| `lane_change` | MOBIL safety and incentive (symmetric and keep-side forms). |
| `vehicle` | Vehicle classes, driver sampling (driver types), vehicle state. |
| `sim` | `Simulation`: step loop, demand and spawning, occupancy index, plans, accelerations, integration, rerouting. |
| `lane_sim` | Lane changes (MOBIL, mandatory changes, courtesy) and lateral motion of micro-vehicles. |
| `transit_sim` | Dwell process at stops (doors, alighting and boarding flows, bus bays). |
| `safety` | Safety counters: 1D body overlaps and simultaneous use of conflict areas. |
| `junction` | Junction permissions ("commit" system), gap acceptance, signal and stop rules, crossing checks. |
| `signals` | Signal controllers: fixed time, actuated, max pressure; ITE yellow, Webster, automatic plans. |
| `ped_sim`, `pedestrian` | Pedestrians on the walk graph: time-to-collision forces, density speed, crossing decisions. |
| `transit` | Bus and tram lines, stops, TCQSM dwell. |
| `rail` | Rail lines on their own track: fixed block or moving block, braking curves, stations. |
| `routing` | A* on smoothed travel times with per-agent noise; walk paths. |
| `scenarios` | Test networks (grid, signal approach, ring, T junction). |
| `snapshot` | Read-only network and frame snapshots for renderers. |
| `view` | Bridge from `snapshot` to the renderer-neutral `traffic-view-api` crate (graphics workstream). |

## 2. Step order (dt = 0.25 s)

1. Demand: spawn requests from flows and transit dispatch.
2. Time-gap drift of car drivers (Ornstein-Uhlenbeck).
3. Occupancy index per lane (main entries, lane-change shadows, tails, diverge copies).
4. Route plans: next connector per vehicle; stranded vehicles re-route.
5. Crossing occupancy, signal detection and controller update, pedestrians.
6. Junction permissions (commits).
7. Accelerations (path walk ahead), MOBIL lane changes, accelerations again if any change.
8. Lateral motion (micro-vehicles, lane-change progress).
9. Ballistic integration, lane transitions, travel-time observations.
10. Transit dwell, spawning, rail, safety checks.

Every decision uses either a fixed order (vehicle id order) or a keyed random
draw, so the same seed gives the same state hash.

## 3. Longitudinal model

IIDM (Treiber & Kesting) with the ACC blend:
`a_ACC = a_IIDM` if `a_IIDM >= a_CAH`, else
`(1 - c) a_IIDM + c [a_CAH + b tanh((a_IIDM - a_CAH) / b)]`, c = 0.99.
Extra rule from the 2026 paper (pass 6 Section 1.3): a stopped vehicle closer
than s0 stays stopped.

`path_accel` walks the planned path ahead and takes the minimum acceleration
over: the vehicle leader (any lane on the path, including diverge copies), the
stop line when the vehicle has no commit, occupied conflict areas (safety
net), transit stops, lane ends without a valid connector, and lower speed
limits ahead. Fixed stop points use `emit_stop`: the IDM gap with s0, plus
kinematic braking `v^2 / (2 d)` when that exceeds the comfortable b (the CAH
part treats s0 as free space and would overshoot with a large s0).

Calibration (pass 7 registry asks to calibrate T and a): city car T mean 1.0 s,
a mean 1.6 m/s^2. Results with the pass 7 changes: saturation flow
1,837 veh/h/ln (1.96 s headway, `signal_saturation_flow`), first-vehicle mean
acceleration 0-40 km/h 1.47 m/s^2 (field data 1.44-1.53,
`queue_start_acceleration_matches_field_data`).

Driver types (cars): normal / timid / aggressive 70/15/15 with the ratios of
the "Agents" (2008) sets. Time-gap drift: OU process around the driver's mean
T, tau 30 s, SD 0.15 s, range 0.5-1.9 s (Jiang et al. 2014; tau and SD [D]).

## 4. Lane changes

MOBIL (Kesting, Treiber, Helbing 2007) with a_thr 0.1, b_safe 3 (aggressive 4),
politeness U(0.2, 0.6). With `mobil.keep_side_law` the asymmetric form applies
(a_bias 0.3). A route bias makes lanes that need more changes later less
attractive. Mandatory changes get high urgency near the lane end; blocked
mandatory changers ask the target-lane follower for courtesy. A vehicle that
stays stopped at the end of a wrong lane for `mobil.stranded_wait` (20 s)
re-routes from its lane (or leaves by an exit link if no route exists).

During a change the vehicle is in the target lane with a lateral offset that
decays to 0; a shadow entry stays in the old lane. Two motor vehicles in one
lane always interact (no lateral filtering), so a lane changer is a leader for
the new follower at once. The new-follower search includes vehicles upstream
on connectors into the target lane.

## 5. Junctions

Connectors are Bezier lanes inside the junction. Conflict areas between
connectors (Cross, Merge) and between connectors and crossings are computed at
build time with a yield flag per side. Paths whose centrelines do not cross
but pass closer than their half widths (for example opposing turns, or a
micro-vehicle turn from the kerb lane) also get a Cross area, where the
distance is below w_b/2 + (w_a/2)|cos theta| - 0.5 m. Connectors from the same approach lane
(diverge) have a shared start zone; a body in that zone also occupies the
sibling connector (diverge copy), with position and offset measured in the
sibling's frame.

A vehicle must **commit** before it passes the stop line. Only the front
vehicle of a queue may commit. `may_commit` checks, in order:

1. Signal: green; amber with the yellow dilemma decision (ITE perception time,
   per-driver stopping deceleration); red only for turn on red after a stop.
2. Stop sign: a full stop when a conflicting road user is in sight; with no
   conflict in sight 50 % stop fully, 35 % roll at 3-6 mph, 15 % at 6-10 mph
   (`junction.stop_sign`, research pass 9, SHRP2). All-way stop:
   first-stopped first-served.
3. Do not block the box: room on the exit lane (jam storage of vehicles on it
   and reservations) and no slow last vehicle near its start.
4. Follow-up headway t_f for yielding movements.
5. Conflicts: committed users of other paths must not overlap my occupancy
   window (plus a safety headway); uncommitted priority foes need a gap of
   t_c (HCM values, per-driver factor, heavy-vehicle additions). Foes queued
   behind a stopped uncommitted vehicle are not counted. At an all-way stop,
   uncommitted foes are not priority streams.
6. Crossings: committed or walking pedestrians must not overlap; waiting
   pedestrians get the driver's yield decision (signal: walk aspect; zebra and
   courtesy crossings: logit by design and speed).

A deadlock token goes to the longest-waiting vehicle at a node (at a signal,
only one with a green aspect); with the token, stopped foes are ignored.
Safety nets in `path_accel` stop a vehicle before any conflict area that is
occupied, or that a committed user of the other path reaches first.

Gaps (pass 7): HCM two-way stop values; roundabout single-lane t_c 4.98 s,
t_f 2.61 s; multilane 4.55 s / 2.54 s.

## 6. Pedestrians

Walk graph: sidewalks along roads, corner walkways that follow the kerb, and
crossings. Sidewalk ends and crossing ends keep clear of every connector lane
(lane half width + walkway half width + 0.2 m), so turning paths do not sweep
the corners.

Motion: goal force with relaxation time 0.54 s, time-to-collision power-law
interaction (Karamouzas et al. 2014), Weidmann/Kladek density speed, walkway
constraint (strip along the edge, disc beyond its ends).

Interaction energy `E(tau) = k tau^-m exp(-tau / tau0)` with
`tau = (-b - sqrt(d)) / a`, `a = v.v`, `b = x.v`, `c = x.x - r^2`,
`d = b^2 - a c` (x, v relative position and velocity). Differentiating
`a tau^2 + 2 b tau + c = 0` gives `grad_x tau = (tau v + x) / sqrt(d)`, so
`F = -grad_x E = E (m / tau + 1 / tau0) (tau v + x) / sqrt(d)`.
`pedestrian::ttc_force` uses the equal form
`-k e^(-tau/tau0) / (a tau^m) (m/tau + 1/tau0) (v - (a x - b v) / sqrt(d))`;
a unit test checks it against a numerical gradient.

Crossing decision (HCM, pass 7 Section 2.1): critical headway
`t_c = L / v_own + 3.0 s`, plus 2 s per extra row of a group
(`N_p = max(N_c / (W_c / 2.44 m), 1)`). At signals: walk aspect, or a red
violation (early impatience, then a hazard rate). At unsignalised crossings
stopped uncommitted vehicles count as yielding. A commit expires after 4 s if
the pedestrian has not stepped on. On the crossing a pedestrian stops at the
edge of a lane strip that a vehicle occupies or that a committed vehicle will
reach before the pedestrian clears it.

Driver yield probability (pass 7 Section 2.2): logit of the zebra value
(legal priority, default 0.404 US) or the courtesy value (0.20), plus design
terms (raised +1.0, narrowed +0.7 log-odds [D]) and -0.527 per m/s above
25 mph. Set `crossings[i].design` after `build`.

## 7. Micro-vehicles, transit, rail

Bicycles and e-scooters have a lateral position in the lane (kerb keeping,
in-lane passing with lateral clearance; car passing clearance N(1.84, 0.48) m).
Lateral moves check the current lane, tails and diverge copies.

Buses and trams follow lines with stops (curbside or bay). Dwell is stepwise
(door opening, alighting and boarding streams with TCQSM times, crowding
penalty, closing; bay re-entry gap). Transit vehicles keep the lane of their
next stop.

Rail runs on its own loop track with fixed-block or moving-block authority and
braking curves (reaction time, safety margin). Station dwell uses door flow
times; the TCQSM operating margin (20 s) is a timetable margin and is not
added to the dwell.

## 8. Graphics interface

`snapshot` gives a read-only network snapshot and per-frame agent states
(ids: vehicles = unique agent key; pedestrians `(1 << 40) + key`; trains
`(2 << 40) + id`). Vehicle pose: centre on the path half a length behind the
front (through tail lanes), heading from the rear point to the front point.
`view::ViewBridge` maps this to the `traffic-view-api` crate (workspace
member, from the graphics workstream); `examples/record.rs` writes a JSON
Lines recording for the browser viewer in `viewer/`; `examples/demo.rs`
records the demonstration city (`scenarios::demo_city`, 4 x 3 blocks:
signalised arterial with a bus line, all-way stops with zebras, a tram
street, a T junction with a stop sign, a street at 30 degrees, a Y junction,
a single-lane roundabout, a freeway with a deceleration lane, off-ramp,
on-ramp and acceleration lane (eastbound only: the viewer has no bridges),
a subway loop, cars, bicycles, e-scooters, pedestrians).
`NetworkBuilder::set_end_offsets` shifts a link's reference line at its
end nodes so that the lanes of joining links line up (lane add or drop,
ramps); `Network::map_pos` maps a position to a neighbouring lane by
projection. A bus in a bay is drawn one lane
width to the kerb side (`snapshot::draw_lat`).

## 9. Tests

- Unit tests per module (models, geometry, signals, rail, parameters).
- `tests/integration.rs`: ring road determinism, saturation flow, queue start
  acceleration, signal grid, priority junction, all-way stop and uncontrolled
  grids, multilane max-pressure grid with lane changes, zebra grids in both
  handedness, bus corridor, turn on red. Each checks no 1D overlaps, no two
  users in one conflict area, no stuck vehicles and arrival shares.
- `tests/view_overlaps.rs`: independent 2D footprint check with
  `traffic_view_api::find_overlaps` on every frame (grids and the demo
  city).

Debug helpers: `TS_DEBUG=1` prints each overlap and conflict violation;
`examples/debug_stuck.rs`, `scan_overlaps.rs`, `check_kerbs.rs`,
`debug_bus.rs`, `calibrate.rs`.

## 10. Known limits and open items

- Long rigid vehicles (> 8 m) on tight turns sweep outside their lane in the
  2D view. Junction radii are not yet sized for a design truck; the footprint
  test skips vehicle pairs with such a body (pedestrian pairs still count).
  Sidewalk corners and crossing conflict zones do allow for the swept body of
  the longest truck or bus (`swept_body_distance` in network.rs).
- Road ends that meet at an acute angle are set back (`acute_end_setback`), so
  a vehicle that waits at one end keeps clear of the other road.
- Roundabouts (`scenarios::add_roundabout`, single lane): entry capacity is
  0.8-0.9 of the HCM 7 curve 1380 exp(-1.02e-3 v_c) for v_c up to 300 veh/h and
  falls to 0.5 at 900 veh/h (`examples/roundabout_capacity.rs`). An entering
  car needs the whole merge zone free, which is more than the HCM critical
  headway at heavy circulating flow. Multi-lane roundabouts are not built.
- Bus bays: the walk network does not narrow the sidewalk at a bay, so a
  bus in a bay is drawn over the sidewalk. The demo city uses kerb stops.
- Keep-side law: the "no passing on the kerb side above v_crit" part of the
  MOBIL paper is not modelled (city speeds are mostly below 60 km/h).
- Not yet built: transit assignment and mode choice (transfer penalty 15 min,
  car generalized cost `IVT_free + 1.42 IVT_congested`), mesoscopic LTM level of
  detail, rail terminal turnback, curb deliveries (dwell distribution, illegal
  parking share), e-scooter sidewalk riding, region preset files, lane-free
  mixed traffic.
- Freeway calibration is open: on a single-lane ring the model's maximum
  flow is about 1,750 veh/h/ln (city time gap T = 1.0 s for all roads),
  below the HCM 7 basic-segment capacity of 2,250-2,400 pc/h/ln. Motorway
  car-following values (pass 8 backlog) are not yet applied.
- Research pass 8 backlog: gateways and an "outside world" model, motorway
  calibration (HCM 7 capacity min(2200 + 10 (FFS - 50), 2400) pc/h/ln), truck
  parking and rest rules, EV charge dwell, rail UIC 406, HSR, airport, ferry.
- Research pass 9 backlog: traffic devices as data (humps, tables, cushions,
  bumps), all-way stop headways by case, tolls, ramp meters, RRFB, enforcement
  level, level crossing closure, work zones.
- TCQSM 4th edition rail values and HCM 7th edition exhibits were not readable
  (research pass 7 open items).
