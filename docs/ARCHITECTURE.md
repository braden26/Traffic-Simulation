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
| `scenarios` | Test networks (grid, signal approach, ring, T junction) and the demo city. |
| `manhattan` | Midtown Manhattan demonstration scenario (34th-57th St, 12th-1st Ave) from NYC open data and OpenStreetMap. |
| `snapshot` | Read-only network and frame snapshots for renderers. |
| `view` | Bridge from `snapshot` to the renderer-neutral `traffic-view-api` crate (graphics workstream). |

## 2. Step order (dt = 0.25 s)

1. Demand: spawn requests from flows and transit dispatch.
2. Time-gap and desired-speed drift of car drivers (Ornstein-Uhlenbeck).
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
1,837 veh/h/ln (1.96 s headway, `signal_saturation_flow`; 1,862 veh/h/ln
with the speed spread below, `examples/calibrate.rs`), first-vehicle mean
acceleration 0-40 km/h 1.47 m/s^2 (field data 1.44-1.53,
`queue_start_acceleration_matches_field_data`).

Driver types (cars): normal / timid / aggressive 70/15/15 with the ratios of
the "Agents" (2008) sets. Time-gap drift: OU process around the driver's mean
T, tau 30 s, SD 0.15 s, range 0.5-1.9 s (Jiang et al. 2014; tau and SD [D]).

Desired speed (cars): v0 = min(limit x v0_factor, v_max). v0_factor is drawn
per driver from N(1.04, 0.135) truncated to 0.75-1.4 (resampled, not
clamped), times the type factor (timid 0.9, aggressive 1.1). With the drift
below the SD is 14 % of the mean: 3.6 mph at a 25 mph limit, 5.0 mph at
35 mph. MnDOT 2023-22 ("Impact of Speed Limit Changes on Urban Streets")
measured an SD of 3.2-6.4 mph at a site, typically 4.7 mph, at means of
20-35 mph [V, fitted]. The mean, 1.04, agrees with the NHTSA surveys (NTSS
2009, DOT HS 811 638; NTSS III 2015: 56-60 % of drivers above the limit; the
model gives 61 %). Before, the SD was 0.19, fitted to the tails of these
national surveys. They pool many streets, so that SD also held the
differences between streets, and the cars of one street differed too much.
A driver's factor also drifts slowly about its own mean (`Params.speed_drift`: OU, tau 60 s, SD 0.03, within 3 SD) [D].

Demand: `Simulation::set_demand_scale(k)` multiplies all flow rates
(`add_flow`, `add_ped_flow`) from the next step, also while the run goes on
(live density control in a game). Scheduled trips, transit timetables and
stop passenger demand do not change. `base_demand_at(t)` gives the
generated demand before the scale.

Time of day: `Simulation::set_demand_profile(Some(DemandProfile))` and
`set_clock(clock, rate)` make the flows run at `demand_scale x profile(clock)`
(`demand_factor()`). `DemandProfile::manhattan()` is the hourly volume into
and out of the Manhattan CBD on a fall weekday (NYMTC Hub Bound 2024, 24-hour
total 1,226,315), relative to 12:00-13:00: 03:00 0.20, 08:00-09:00 1.12,
15:00-16:00 1.20 [V]; the same shape is used for pedestrians [D]. The factor
interpolates between hour middles. `rate` > 1 gives a faster game day.

Incidents: `add_incident(lane, s)` places a broken-down car (`Vehicle.disabled`)
that stands still and blocks its lane; the vehicles behind stop or change
lanes around it. It is placed only where the vehicles behind can stop. When
all car lanes of a link are blocked, the link is closed
(`TravelTimes.closed`, skipped by `route`), and vehicles whose remaining route
uses it choose a new route at once. `clear_incident`, `clear_incidents`,
`incidents`, `link_closed`.

Way around stopped vehicles (`src/sim/blockers.rs`): incidents and
double-parked trucks cut the lanes of a link into free stretches. A driver
goes from stretch to stretch; the cost of a lane is the least number of lane
changes from it to a stretch that leads to the next link (or to the next
stop or delivery point). A change between two blockers needs 30 m, or, where
there is no such way, the driver's own length plus 3 m [D].

Fast model for distant areas (`src/sim/meso.rs`, baseline Section 8.2):
`set_meso_links` or `set_meso_view(view, margin)` puts links in a queue
model of the link-transmission type. A vehicle that comes onto a meso link
and goes on in meso links leaves the vehicle list once its rear is off the
junction; it is due at the link end after the rest of the link at its own
desired speed (plus the time lost speeding up). The meso fundamental diagram
is the micro one: capacity 1,849 veh/h/ln (`MESO_SATURATION_FLOW`), storage
length + s0 per vehicle, backward wave 6.5 m/s (space freed at the exit
reaches the entry later). Between meso links a vehicle crosses in the queue
model: green aspect after 2 s start-up lost time (HCM), capacity factors
0.85 for near turns, 0.5 for far turns and from stop/yield approaches [D],
room downstream (after 120 s without room it goes anyway, like the deadlock
token). Into a micro link it comes back 40 m before the stop line
(`MESO_TAIL`) where a gap check finds room, and crosses as a normal vehicle.
A link that leaves the meso model puts its vehicles back where they have
got to, where there is room. Signal detection counts due meso vehicles.
Transit vehicles stay micro; links with stops or incidents stay micro.
A turn in the meso model loses capacity to the people per hour on its
crosswalk (HCM pedestrian adjustment), and a planned stop in the lane takes its
time and blocks one lane. Meso vehicles do not take the random en-route
re-route. Checks: `tests/meso.rs` (all-micro vs. meso on a 4x4 grid:
trips +3 %, mean trip time -12 %; no footprint overlap while the view
moves; determinism) and `live_check` (view moves every minute). Midtown
with a 500 m x 400 m view: 2.2x faster.

Pick-up tool (`src/sim/pickup.rs`): `pick_up(id)` lifts a road user (snapshot
id; not buses, trams, trains or broken-down cars) out of the simulation into
the hand (`held`); it still counts in `active_vehicles` / `active_peds`.
`put_down(id, at)` puts a vehicle on the nearest lane it may use (within
4 m; at rest, with the spawn gap checks) or a person on the nearest sidewalk
(within 12 m), with a new route to its own destination; `put_back(id)` tries
the place where it was picked up and places around it.
`place_new(what, at)` adds a new car, truck, bicycle, e-scooter or person by
the same rules; it goes to a destination of the demand flows of its class
(one at random per flow, else any that it can reach). `check_put_down` and
`check_new` give the same answer (`PutSpot`, or the reason) and change
nothing: the page asks them for the mark at the pointer. Checks:
`tests/pickup.rs`; `live_check` adds one road user every 2 s at random
places. Known limit: a truck longer than about 13 m has no room between the
entries of the small roundabout of the demo city ("do not block the box"), so
trucks there are 6.5-10 m, as in Midtown.

Speed signs and slow zones (`src/sim/zones.rs`): `set_speed_limit(link,
Some(v))` sets the limit of every motor lane of a street (cycle-only lanes
keep a lower limit) and caps the connectors out of and into it; `None` puts
back the limit as built. Drivers keep their own desired-speed factor on the
new limit and brake for a lower limit ahead as usual. `speed_zones()`.
Check: `tests/zones.rs` (20 mph on a 30 mph street: mean 12.0 -> 8.0 ->
13.0 m/s).

Kerb deliveries (`src/sim/kerb.rs`, doc 06 Section 2.6): with
`set_kerb_deliveries(share)` that share of trucks double-parks once in the
kerb lane of a link on its route (links with 2+ truck lanes and room for
20 m behind the truck, so that a long vehicle behind it does not stand in
the junction, and 20 m ahead of it), for a
log-normal dwell (median 10 min, 80th percentile 30 min, cut at 60 min,
Seattle curb study). The truck takes the kerb lane before the point and
stops only if it can do so comfortably. Drivers behind it in that lane go
around it and come back after it. The street is not closed for routes. Midtown: trucks are 5 % of
the motor vehicle demand (MTA CRZ entries, January 2025: cars 57 %, taxis
and FHVs 36 %), 6.5-10 m box trucks, and 40 % of them double-park
(`manhattan::TRUCK_SHARE`, `DOUBLE_PARK_SHARE`). Car parking search is not
modelled. Check: `tests/kerb.rs`.

Follow camera (`src/sim/trip.rs`): `trip(id)` gives a road user's trip for
a follow card: kind, line and load, speed and desired speed, trip time,
waiting time, what it does now, and the path that is left (the rest of its
lane, then the middle lane of each street of the route; a pedestrian's walk
edges) with its length. The live pages ask for it once a second
(`tl_trip`) while the viewer follows a road user.

Weather (`src/sim/weather.rs`, doc 03 Section 2, FHWA): `set_weather` with
`WeatherParams::clear`, `rain` or `snow` acts at once on every driver on
the road (desired speed factor, time gap and comfortable deceleration, and
their own means, scale by the change; clear weather gives back the drivers
as they were) and on new drivers. Rain: free-flow speed -7.5 %, time gap
x 1.29; snow: -12 %, x 1.48, deceleration x 0.8 [D]. The time-gap factors
give the FHWA capacity change on a signalised lane (rain -10.7 %, snow
-15 %, `tests/weather.rs`); the meso model scales its saturation flow by
`capacity_factor` to match. Night (headlights) is drawn by the live pages
only.

## 4. Lane changes

MOBIL (Kesting, Treiber, Helbing 2007) with a_thr 0.1, b_safe 3 (aggressive 4),
politeness U(0.2, 0.6). With `mobil.keep_side_law` the asymmetric form applies
(a_bias 0.3). A route bias makes lanes that need more changes later less
attractive. Mandatory changes get high urgency near the lane end; blocked
mandatory changers ask the target-lane follower for courtesy. A vehicle that
stays stopped at the end of a wrong lane for `mobil.stranded_wait` (20 s)
re-routes from its lane; the first vehicle at a green light holds up the lane
behind it, so it does this after 4 s. If no route exists from the lane, it
takes the shortest way out of the network.

During a change the vehicle is in the target lane with a lateral offset that
decays to 0; a shadow entry stays in the old lane. Two motor vehicles in one
lane always interact (no lateral filtering), so a lane changer is a leader for
the new follower at once. The new-follower search includes vehicles upstream
on connectors into the target lane. A new follower that closes in by more
than 0.5 m/s must also have room to stop behind the changer
(gap >= s0 + dv^2 / (2 b_safe)) [D]: the MOBIL safety check alone let a fast
follower that had just left a connector brake into a changer close ahead.

A bicycle or e-scooter keeps its lateral position when it changes lanes and
moves sideways at its own rate. The change ends only when its body is inside
the new lane; until then it keeps the shadow in the old lane, checks road
users in both lanes before each sideways step, and does not commit to a
connector. A rider that stays stopped for 8 s in a held change gives it up:
the return to the old lane is itself a lane change (shadow in the lane given
up), which is not given up a second time. A rider and a motor vehicle side
by side whose bodies do not touch are beside each other, not leader and
follower (the passing clearance applies only to a rider ahead); otherwise
the two can wait for each other at a stop line. A rider who must turn to
the near side but is away from its kerb position (after a late lane change)
waits at the stop line while someone on the kerb side could ride on beside
it, so that the turn does not cut across them.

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
   conflict in sight 25 % stop fully, 55 % roll at 3-6 mph, 20 % at 6-10 mph
   (`junction.stop_sign`, research pass 11, a design estimate between two
   sources). All-way stop:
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
only one with a green aspect, and only one with room on its exit); with the
token, foes that are stopped or can still stop comfortably are ignored.
A movement that cannot go whatever the others do (`cannot_go`: no room on the
exit, a truck or bus whose swept area is not clear, a rider who must let the
one beside it go first) gets no token and does not hold the order of an
all-way stop. A vehicle that must first serve a stop or a delivery on its
link does not commit. A driver who has stood at the line for 120 s because
of such a reason (300 s for any reason) looks for another turn whose street
has room (`reroute_to_free_exit`): without this, full streets around a block
that wait for each other never clear (`tests/jams.rs`).
Do-not-block-the-box room counts a moving vehicle on the exit lane as gone
only if it holds a commit for a connector with no signal, or can no longer
stop before its line (a vehicle that may stop at a red signal stays in the
storage). At a signal, a merge (two movements into one lane) has a courtesy
rule: after a yielding vehicle has waited 12 s at the line with a green
aspect, the priority stream lets it in. A permissive left turn that has
waited more than 5 s at the line may clear at amber when its foes stop.
A vehicle stopped behind a courtesy gap of 1 m or less is not held by it.
Safety nets in `path_accel` stop a vehicle before any conflict area that is
occupied, or that a committed user of the other path reaches first.

Turns through people: on a crossing, a car has its own, smaller part
(`Conflict::car_zone`); trucks, buses and trams use the part of the longest
body. At a signal a turning car may go up to the crosswalk of the exit road
and wait there for a gap (`Simulation::can_wait_at_crossing`), if it is alone
on its connector and in nobody's way. People with WALK do not wait for a
turning vehicle that can still stop. The side street waits until such a car
has left. Cars turn at 3.4 (tight) to 2.0 m/s2 (wide) (`JunctionParams::turn_speed`),
long vehicles at the lower value (`Lane::limit_for`).

Turn lanes (`LaneSpec::with_bay`): a lane that is open only for its last
metres before the junction (`Lane::opens`) and only for turns. No connector
leads into it, and drivers change into it. Without a turn it is a parking
lane. The views draw it as a lane along the whole road.

Swept paths (`Lane::swept`, `src/sim/swept.rs`): on a tight turn the middle
of a long body cuts the inside of the curve, into the opposite lane or over
a stop line, further than the conflict areas (lane widths) reach. At build
time each connector that trucks or buses use gets zones where the body of
the design vehicle (the longest truck or bus) touches the path of another
connector, the last 20 m of a lane into the junction or the first 20 m of a
lane out of it. A heavy vehicle commits only when no road user is in, or
committed to, such a zone at an overlapping time; other road users do not
commit across the path of a committed heavy vehicle; and a lane into the
junction whose end a zone covers gets a stop line set back by up to 8 m
(`Lane::stop_back`, a stop bar set back for turning trucks), where vehicles
wait for the junction, and they also stop there while a committed heavy
vehicle has not passed.

Gaps (pass 7): HCM two-way stop values; roundabout single-lane t_c 4.98 s,
t_f 2.61 s; multilane 4.55 s / 2.54 s.

Green times by the player (`src/sim/signal_plan.rs`): `signal_plan(node)` gives
the green time of the vehicles in each phase, its limits and the vehicles that
stand there; `set_signal_greens` sets fixed times (4 s of WALK plus the
pedestrian clearance to 90 s), `reset_signal` puts back the signal as built.
Yellow, all-red and clearance do not change. Checks: `tests/signal_plan.rs`.

Congestion charge (`demand::RoadCharge`, `src/sim/road_charge.rs`):
`set_road_charge` marks the flows that pay, `set_charge_amount` changes the
amount. Private cars and trucks make fewer trips when the charge is higher;
taxis and for-hire cars do not. Values and results: `docs/research/12`
Section 5. Checks: `tests/road_charge.rs`.

Junction type by the player (`src/sim/junction_type.rs`):
`set_junction_control` gives a junction stop signs for everyone or traffic
lights in moving traffic (signs, who yields, gaps, crossings, controller), and
`reset_junction` its control as built. The lanes stay. A roundabout has other
roads, so `scenarios::demo_city_with` builds the city again with roundabouts at
the junctions that have room (`DEMO_ROUNDABOUTS`); Midtown has no room for one.
Checks: `tests/junction_type.rs`.

Destination of a road user in the hand (`src/sim/pickup.rs`,
`set_destination`): a vehicle goes to the end of the street near the tap, a
pedestrian to the nearer end of the sidewalk. Refused when there is no route
from the place where it was picked up, so that it can always go back.

Near misses (`src/sim/near_miss.rs`, `watch_near_misses`): counts, per cell of
4 m, where road users come close to a crash (limits: `docs/research/15`). It
costs 8 to 9 % of the time of a step and is off by default. Checks:
`tests/near_miss.rs`, `examples/near_misses.rs`.

Emergency vehicles (`src/sim/emergency.rs`, `add_ambulance`): the ambulance
drives between two lanes or on the centre line where the traffic is slow, goes
past red lights slowly, and calls its green light
(`SignalParams::emergency_preemption`). Drivers near it move aside
(`Vehicle::aside`) and wait before junctions. Nothing of this runs when no
emergency vehicle is there. Values and results: `docs/research/14`. Checks:
`tests/emergency.rs`, `examples/emergency_check.rs`.

## 6. Pedestrians

Large crowds: `set_walks(false)` stops the pedestrian flows, and
`set_walks(true)` starts them with the full crowd on its way at once (a short
warm-up). `set_ped_detail(area)` limits the crowd forces to one area; people
outside it walk at their own speed and still obey the signals. The live page
sends only the people in the view, at most 5,000. Passenger stops:
`set_passenger_stops(share)` and `set_addresses` (cars drive by way of an
address and 60 % of them stop there in the kerb lane). Checks:
`tests/crowds.rs`.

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
reach before the pedestrian clears it and that can no longer stop (a vehicle
that can still stop yields to the pedestrian on the crossing, so the two do
not wait for each other). Crossing ends and corner walkways keep clear of the
lanes of every road at the node, not only of the connectors. Before a
crossing, the body stays off the first lane strip (beside the end of a short
corner edge the walkway corridor can reach over the carriageway), and the
crossing decision and the vehicles' view of a pedestrian at the kerb use
the pedestrian's real progress towards that strip, not the kerb line.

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
front (through tail lanes) projected to the chord midpoint between the
rear point and the front point, heading from the rear point to the front
point. On a curve the body cuts the inside of the arc and never swings out
over the lane beside it. A diverge copy covers the whole body (front and
rear projected into the sibling connector). Speed limit signs are placed only
where the limit changes (a link that enters the area or that a road with
another limit leads into), not on every block.
`view::ViewBridge` maps this to the `traffic-view-api` crate (workspace
member, from the graphics workstream); `examples/record.rs` writes a JSON
Lines recording for the browser viewer in `viewer/`; `examples/demo.rs`
records the demonstration city (`scenarios::demo_city`, 4 x 3 blocks:
signalised arterial with a bus line, all-way stops with zebras, a tram
street, a T junction with a stop sign, a street at 30 degrees, a Y junction,
a single-lane roundabout, a freeway with a deceleration lane, off-ramp,
on-ramp and acceleration lane each way (the ramps meet a street that crosses
the freeway on a bridge; the freeway dips 3.5 m into a cut under it),
a subway loop, cars, bicycles, e-scooters, pedestrians).
`examples/manhattan.rs` records the Midtown scenario
(`manhattan::midtown_scaled`, arguments: seconds, warm-up, frame interval,
demand scale) and checks every frame with `find_overlaps`. Demand levels
for the demo page: 0.4 light, 0.7 moderate, 1.0 normal, 1.15 rush hour.
`crates/traffic-live` runs the demo city and Midtown in the browser
(WebAssembly, plain C ABI `tl_*`) for the live demo pages;
`scripts/build_pages.py` builds both pages from `pages/` and the repository
viewer, which has a live mode (`trafficViewer.liveStart`, `livePush`).
`NetworkBuilder::set_end_offsets` shifts a link's reference line at its
end nodes so that the lanes of joining links line up (lane add or drop,
ramps); `Network::map_pos` maps a position to a neighbouring lane by
projection. A bus in a bay is drawn one lane
width to the kerb side (`snapshot::draw_lat`).

### Levels (bridges, tunnels, ramps)

Nodes have an elevation (`NetworkBuilder::set_node_z`); a link may give one
value per shape point (`LinkSpec.z`; empty = linear between its node
elevations; a direction without values takes those of the reverse
direction) and a `Structure` (`AtGrade`, `Bridge`, `Tunnel`). Junction areas
are level at the node elevation. Lanes, connectors and walk edges carry z
per point (empty = level 0) and `Network::has_levels` marks a network with
any elevation; flat networks run exactly as before. Road users and
pedestrians more than `LEVEL_SEPARATION` (2.5 m) apart in z do not
interact. `Network::plan_crossings` lists roads that cross in plan with no
shared node and less than 2.5 m apart (a missing junction or a missing
elevation). On an upgrade a motor vehicle's acceleration is capped by its
power reserve minus the grade (`GradeParams`, research doc 09 Section 2);
riders climb at the speed their power holds (Parkin and Rotheram 2010);
the time gap grows by 10 % in tunnels and on upgrades (at most 15 %). The
snapshot carries lane, crossing and walkway elevation, structures, agent z
and rail line elevation (`RailSystem::set_line_elevation`).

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
- `tests/manhattan.rs`: the Midtown network builds and a 150 s run at
  0.7 demand has no footprint overlap, red run, conflict-area overlap or
  pedestrian conflict, with cars, buses, bikes, e-scooters, pedestrians and
  trains in the frames. The long checks (one hour at 0.7, 1.0, 1.2 and 1.4)
  are run with `examples/manhattan.rs`. The Park Avenue Viaduct is a bridge
  with no plan crossing and grades under 9 %.
- `tests/levels.rs`: bridge over a street (no interaction between levels,
  no footprint overlap with z), plan crossing report, bad elevation input,
  grade speeds of trucks, cars and riders, tunnels, rail line elevation.

Debug helpers: `TS_DEBUG=1` prints each overlap and conflict violation;
`examples/debug_stuck.rs`, `scan_overlaps.rs`, `check_kerbs.rs`,
`debug_bus.rs`, `calibrate.rs`, `plan_crossings.rs`.

## 10. Known limits and open items

- Long rigid vehicles (> 8 m) on tight turns sweep outside their lane in the
  2D view. Junction radii are not yet sized for a design truck. Sidewalk
  corners, crossing conflict zones and the swept zones (Section 5) allow for
  the swept body of the longest truck or bus; a stop line set back by the
  full 8 m may still not clear an 18 m truck at a tight junction (the
  vehicle there then waits). The footprint checks (tests/view_overlaps.rs,
  with 12-18 m trucks, and `crates/traffic-live/examples/live_check.rs`)
  count all vehicle pairs.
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
  car generalized cost `IVT_free + 1.42 IVT_congested`), rail terminal
  turnback, car parking search, e-scooter sidewalk riding, region preset files, lane-free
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
- Midtown Manhattan demo simplifications: the Park Avenue Viaduct is a
  bridge with design elevations [D] (4.9 m over the cross streets, 7.0 m at
  the T junction, grades up to 8.6 %); no First Avenue tunnel (its lanes are
  on the surface road), FDR Drive or Lincoln Tunnel helix (tunnels are
  gateways at their portal roads); no bus lanes; parked vehicles stand at
  the kerbs of the streets (`LaneSpec::parking`) as scenery only: they do not
  come or go; four
  subway lines (8th, 7th, 6th and Lexington Aves) as loops; the M42
  westbound runs from 2nd Ave (the 42nd St exit at 1st Ave is exit only).
  At demand 1.0 more drivers want to enter than the streets carry
  (`VOLUME_WANTED`), and drivers stay away from full streets
  (`Simulation::set_full_at`, `FULL_VEHICLES` = 5,500): the number of vehicles
  is steady for hours (research doc 12, Section 5). The people on foot have
  their measured number.
- Scenery (`Network::scenery`, `manhattan/blocks.rs`): paved blocks, parks,
  rivers and buildings for the viewers. The simulation does not read it. The
  footprints and heights of the buildings are made by rule, not from a map.
  `examples/midtown_check.rs` compares a run with
  `data/midtown_targets.json`. Turn signs (`NetworkBuilder::ban_turn`): the
  THRU Streets of NYC DOT, and no left turn across oncoming traffic except
  from 12th Avenue southbound at 34th, 42nd and 57th St, which has a turn
  lane (`far_turn_lane`) and an own signal phase there.
- TCQSM 4th edition rail values and HCM 7th edition exhibits were not readable
  (research pass 7 open items).
