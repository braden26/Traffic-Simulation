# Traffic Simulation Research Baseline

Status: baseline (first pass). Date: 2026-12-19.
Scope: models and data for a city-builder traffic simulation. Modes: cars, trucks,
buses, pedestrians, cyclists, trams, light rail, subway.

This document uses short sentences in the style of Simplified Technical English.

> **Update:** Later passes refine this baseline. Where they differ, the later
> pass wins. See `01-pass2-verification.md`, `02-pass3-scale-demand.md`,
> `03-pass4-signals-weather-consistency.md`, `04-regional-comparison.md` and
> `05-flow-theory-and-primary-sources.md` (Section 8 there is the correction log) and
> `06-review-and-gap-research.md` (full review; current parameter registry in Section 3) and
> `07-long-distance-travel.md` (gateways, motorways, rail, HSR, air, ferries) and
> `08-traffic-devices-enforcement-construction.md` (devices, speed limits, enforcement, work zones),
> `09-bridges-tunnels-railways.md`, `10-manhattan-model.md` (Manhattan data and calibration targets) and
> `11-review-of-all-research.md` (pass 11: latest full review, correction log and open items).

## 0. How to read this document

Each value has a confidence tag:

- **[V]** Verified in this pass. I read the value in the cited source.
- **[K]** Standard value from the literature. I did not re-read the primary
  source in this pass. Verify it before you use it as a hard constant.
- **[D]** Design proposal. It is my recommendation, not a published value.

All values are starting points. Calibrate them in the game against the
validation targets in Section 9.

---

## 1. Summary of recommendations

| Layer | Recommended model | Why |
|---|---|---|
| Car longitudinal motion | IDM, with IIDM correction and small stochastic noise | Collision-free in normal conditions, 6 intuitive parameters, 25 years of validation |
| Car lane change | MOBIL, plus mandatory-change logic for turns | Uses the same IDM accelerations. Cheap. Politeness parameter gives driver variety |
| Junctions | Lane-level conflict areas + gap acceptance + signal control | Matches HCM capacity data. Prevents gridlock bugs |
| Signals | Fixed-time (Webster) baseline; actuated; max-pressure for "smart" upgrade | Max-pressure is decentralized. It is proven to stabilize queues only if links have unlimited storage (pass 6) |
| Pedestrians | Anticipatory (time-to-collision) steering, ORCA-type for scale | Modern data show interaction depends on time to collision, not distance |
| Cyclists | Own vehicle class: IDM-type longitudinal with lateral position inside a lane | Bicycle flow is wide and two-dimensional, not single-file |
| Bus / tram on street | IDM vehicle with stop-and-dwell logic; tram is track-bound, no lane change | Dwell time model from TCQSM 4th ed. research |
| Light rail / subway | Block-section (fixed or moving block) model, not car-following | This is how real rail control works. Headway is set by signalling |
| Scale | Hybrid level of detail: micro near camera, mesoscopic queues elsewhere | Micro for the whole city is too expensive. Meso can be up to ~100x faster |
| Demand | Agent trips -> mode choice (logit on generalized cost) -> route choice with congestion feedback | Avoids the "all cars on one road" failure of shortest-path-only games |

---

## 2. Car-following: Intelligent Driver Model (IDM)

### 2.1 Equations [V]

Source: Treiber, Hennecke, Helbing (2000); review "Twenty-Five Years of the
Intelligent Driver Model" (arXiv 2506.05909, 2025).

```
a_n = a * [ 1 - (v_n / v0)^delta - (s*(v_n, dv_n) / s_n)^2 ]
s*  = s0 + max(0, v_n*T + v_n*dv_n / (2*sqrt(a*b)))
dv_n = v_n - v_leader          (approach rate, positive when closing)
s_n  = bumper-to-bumper gap to leader
```

### 2.2 Parameters

| Parameter | Meaning | Highway | City | Tag |
|---|---|---|---|---|
| v0 | desired speed | 120 km/h | 54 km/h (or speed limit x driver factor) | [K] Treiber & Kesting, *Traffic Flow Dynamics* (2013), Table 11.2 |
| T | desired time gap | 1.0 s (range 0.8-2.0) | 1.0 s (range 0.8-2.0) | [K] |
| s0 | minimum standstill gap | 2 m | 2 m | [K] |
| a | max acceleration | 1.0 m/s² | 1.0 m/s² | [K] |
| b | comfortable deceleration | 1.5 m/s² | 1.5 m/s² | [K] |
| delta | acceleration exponent | 4 | 4 | [K] |

Notes:

- **T is the most influential parameter** (Punzo et al. 2015, cited in the
  2025 review) [V]. Use T to set road capacity. Calibrate it first.
- For **a > 1.5 m/s²**, IDM is string-stable for almost all other plausible
  parameters [V]. With a = 1.0 m/s² you get stop-and-go waves at high density.
  This is realistic. Do not "fix" it unless the design wants smooth flow.
- Trucks: a ≈ 0.5-0.8 m/s², T ≈ 1.5-2.0 s, v0 ≈ 80-90 km/h, length 12-18 m [K].
- Buses: a ≈ 0.8-1.2 m/s², length 12 m (articulated 18 m) [K].

### 2.3 Known weaknesses and the modern fixes [V]

From the 2025 review:

1. **Exaggerated deceleration and wrong equilibrium gaps when v > v0** (for
   example, after a speed-limit drop). Fix: use **IIDM** (Treiber & Kesting
   2013). Use IIDM as the default.
2. **Over-reaction to cut-ins** (a vehicle changes lane into a small gap and the
   follower brakes very hard). Fix: **IDM-ACC / CAH** blend (Kesting et al.
   2008). Use this in the game. Hard brakes after every lane change look bad.
3. **Deterministic. No driver variety.** Real oscillations grow in a concave
   pattern; deterministic IDM gives convex growth. Fix: add parameter
   heterogeneity per driver plus small noise (2D-IDM, SSAM, or Enhanced Human
   Driver Model with Wiener-process noise, Lindorfer et al. 2018).
   For a game: per-driver random T, v0 factor, a, and politeness are enough.
4. **Collision-free only if braking limits are not exceeded.** Clamp
   deceleration to a physical maximum (≈ 9 m/s² on dry road, MOBIL paper) [V]. If you want crashes as
   a game mechanic, generate them from a separate event model (Section 8),
   not from the car-following model.

### 2.4 Numerical integration [V, pass 2]

- Use the **ballistic update** (constant acceleration per step), not plain
  Euler. Treiber & Kanagaraj (2015) show it is more accurate for the same step
  size. Clamp speed at 0 (no reversing).
- Time step: 0.2-0.5 s is enough for IDM. Use a fixed step for determinism
  (save/load and replays must give the same result).

### 2.5 Alternatives considered

| Model | Use? | Reason |
|---|---|---|
| Krauss (SUMO default) | No | Safe-speed model, good, but IDM has better published behaviour data and smoother look |
| Newell simplified / triangular FD | Yes, for meso layer | It is the micro equivalent of the kinematic wave model with a triangular fundamental diagram. Use its parameters to make the micro and meso layers agree |
| Gipps | No | Older. IDM/IIDM is a superset in practice |
| Wiedemann (VISSIM) | No | Many parameters, proprietary calibration |
| ML / data-driven | Not now | No guarantee of safety or stability. The 2025 review recommends hybrid physics + data. Revisit later |

---

## 3. Lane changing: MOBIL

### 3.1 Criteria [V]

Source: Kesting, Treiber, Helbing (2007); traffic-simulation.de/info/info_MOBIL.html.

```
Safety:    acc'(B') > -b_safe
Incentive: acc'(M) - acc(M) > p * [ acc(B) + acc(B') - acc'(B) - acc'(B') ] + a_thr (+/- a_bias)
```

M = the vehicle that changes lane. B = old follower. B' = new follower.
Primed values are after the change. All accelerations come from IDM.

### 3.2 Parameters [V]

| Parameter | Value |
|---|---|
| politeness p | 0 to 1 in the paper; realistic 0.2-1 (corrected in pass 6; was 0-0.5) |
| b_safe | 4 m/s² in the paper (textbook: 2 m/s²); below max deceleration ≈ 9 m/s² |
| a_thr (Δa_th) | **0.1 m/s²** in the paper (corrected in pass 6; 0.2 is the online-demo value) |
| a_bias (keep-right rule) | **0.3 m/s²** in the paper (corrected in pass 6; 0.2 is the online-demo value) |

### 3.3 Additions for city traffic [D]

MOBIL is a discretionary-change model. City traffic needs more:

- **Mandatory lane change for routes.** A vehicle must reach the correct lane
  for its next turn. Add a route-based bias that grows as distance to the
  junction gets smaller. If the vehicle cannot change lane, it slows down
  and waits for a gap. Do not let it teleport.
- **Lane assignment by look-ahead.** Pick the target lane several links ahead.
  Cities: Skylines (first game) had a widely reported problem [K, player reports, not verified]: vehicles used the
  shortest path and stayed in one lane. Cities: Skylines II spreads vehicles
  over all suitable lanes [V, Paradox "Traffic AI" feature page]. Our model
  must do the same.
- **Cooperative yielding.** When a vehicle signals a mandatory change, the
  new follower can increase its gap (lower its own IDM desired speed). This
  stops the "zipper merge never works" deadlock.
- **Lane-change duration.** A lane change takes 3-5 s of lateral motion [K].
  Reserve space in both lanes during the change.

---

## 4. Junctions and signals

### 4.1 Structure [D]

- Model the road as a **lane graph**. Each lane connects to downstream lanes
  through **connectors** inside the junction.
- Precompute **conflict areas** where connectors cross or merge. A vehicle
  must reserve a conflict area before it enters. This is how SUMO and VISSIM
  handle junctions.
- **Do not let a vehicle enter a junction if its exit lane has no space**
  ("do not block the box"). This one rule prevents most gridlock bugs.
- Add a deadlock detector. If a cycle of vehicles waits for more than N
  seconds, release the vehicle with the oldest wait. Real drivers do this.

### 4.2 Capacity targets (use for validation)

- Base saturation flow at signals: **1,900 pc/h/ln** (HCM default) [V, pass 6]; 1,750 for areas < 250,000 people.
  This is ≈ 1.9 s headway per vehicle in a discharging queue.
- Start-up lost time 2.0 s; extension of effective green 2.0 s [V, pass 6].
- Unsignalized (two-way stop) gap acceptance, HCM base values for a two-lane
  major road [V-sec, pass 6: consistent with HCM ranges 4.1-7.5 s and 2.2-4.0 s; field values can be much higher]:

| Minor movement | Critical headway t_c | Follow-up headway t_f |
|---|---|---|
| Major-road left turn | 4.1 s | 2.2 s |
| Minor-road right turn | 6.2 s | 3.3 s |
| Minor-road through | 6.5 s | 4.0 s |
| Minor-road left turn | 7.1 s | 3.5 s |

  Adjustments [V]: add 1.0 s (one lane per direction) or 2.0 s (two or three
  lanes per direction) times the heavy-vehicle share to t_c.
- Single-lane roundabout entry capacity (HCM 6th ed.) [V, pass 2]:
  `c = 1380 * exp(-1.02e-3 * v_c)` pc/h, where v_c = circulating flow in pc/h.

### 4.3 Signal control

| Level | Method | Notes |
|---|---|---|
| Basic | Fixed-time. Webster cycle `C0 = (1.5L + 5) / (1 - Y)` [V, pass 6] | L = total lost time, Y = sum of critical flow ratios |
| Medium | Actuated (gap-out / max-out with detectors) | Good default for players |
| Advanced | **Max-pressure** (Varaiya 2013) | Decentralized. Needs only local queue counts. Proven to stabilize queues when demand is feasible **only if link storage is unlimited** (pass 6). Recent work adds pedestrian queues (arXiv 2406.19305) |
| Transit | Transit signal priority (green extension / early green) | Needed for trams and BRT |

---

## 5. Pedestrians

### 5.1 Model choice

- The classic **social force model** (Helbing & Molnár 1995) uses distance
  between people. It is now superseded for interaction. **Karamouzas, Skinner &
  Guy (PRL 2014)** measured real crowd data and found that the interaction
  energy follows a **power law of time-to-collision, not distance** [V].
  Form [V, pass 6]: `E(tau) = k / tau^2 * exp(-tau / tau0)`, with tau0 ≈ 3 s.
- For a game with many people, use **ORCA / RVO2** (velocity obstacles,
  reciprocal) or a time-to-collision force model. Both are anticipatory.
  RVO2 is an open-source library built for real-time multi-agent use.
- Far from the camera, pedestrians do not need collision avoidance. Move
  them along the sidewalk graph with a speed from the fundamental diagram
  (density -> speed). [D]

### 5.2 Data

| Quantity | Value | Tag |
|---|---|---|
| Free walking speed (mean) | 1.34 m/s (SD 0.26) | [V, pass 6] Weidmann 1993 |
| Jam density | 5.4 persons/m² | [V, pass 6] Weidmann 1993 |
| Speed-density (Kladek form) | `v = v0 * (1 - exp(-1.913 * (1/rho - 1/5.4)))` | [V, pass 6] |
| Max specific flow | 1.23 persons/(m·s) at 1.75 p/m², 0.70 m/s | [V, pass 6] |
| Crossing speed for signal timing | 1.07 m/s (3.5 ft/s) | [V, pass 6] US MUTCD (2009 text) |

Variation [V, pass 6, Weidmann]: age 70 ≈ 72% and age 80 ≈ 50% of mean speed; men ≈ 11% faster than women.
Use a per-agent speed distribution.

### 5.3 Pedestrian-vehicle interaction [D]

- At signals: pedestrians obey phases. Add a small share of red-light
  crossers if the design wants realism.
- At zebra crossings (unsignalized): vehicles must yield. Pedestrians use a
  gap-acceptance rule when vehicles do not yield (the critical gap is about
  `W / v_walk + 3.0 s` (HCM t_s) - see pass 2, Section 3.2, and pass 7, Section 2.1).
- Turning vehicles yield to pedestrians on the parallel crossing. This is a
  conflict area in the junction model (Section 4.1).

---

## 6. Cyclists

### 6.1 Findings

- Bicycle flow on wide paths is **two-dimensional**. Cyclists ride side by side
  and form virtual lanes. A ring experiment (3 m wide, 100 riders; arXiv
  1904.06084) found [V]:
  - Max speed in the experiment ≈ 15 km/h (≈ 4.2 m/s).
  - The fundamental diagram is **trapezoidal**: flow is almost constant from
    ≈ 0.17 to ≈ 0.50 bicycles/m².
  - Jam density ≈ 0.8 bicycles/m². Stop-and-go waves move upstream at ≈ 1.5 m/s.
  - Congested "go" flow ≈ 0.55 bicycles/(s·m) (≈ 2,000 bicycles/h per metre of width).
  - Calibrated model values: v_max 4 m/s, max acceleration 3 m/s², max
    deceleration 6 m/s².
- Single-file bicycle flow jams above ≈ 0.37 bicycles/m [V].
- Real urban cruising speeds are higher than in this experiment:
  ≈ 15-20 km/h conventional, ≈ 20-25 km/h e-bike [K] (pass 11 has measured
  values: 16.1 km/h and 19.0 km/h). Use a speed
  distribution with an e-bike share.

### 6.2 Recommended model [D]

- Longitudinal: IDM with bicycle parameters (v0 ≈ 4-6 m/s, T ≈ 1.0 s,
  s0 ≈ 1 m, a ≈ 1.0-1.5 m/s², length 1.8 m).
- Lateral: each cyclist has a continuous lateral position inside the bike
  lane. Overtake inside the lane if the lane is wider than ≈ 2 m.
- Mixed traffic (no bike lane): cyclist keeps right; cars overtake only with
  a minimum lateral clearance (1.0-1.5 m, by local law). If no clearance, the
  car follows the cyclist. This creates realistic delay on narrow roads.

---

## 7. Public transit

### 7.1 Buses [V]

Use the **TCQSM 4th edition** (TCRP, 2026). It supersedes the 3rd edition (2013).
Research for the 4th edition (TCRP RRD 116, Bunker) gives these values:

| Item | Value |
|---|---|
| Boarding, smart card | TCQSM default 2.75 s/passenger; Los Angeles 2.7 s; proposed low end of range 1.8 s |
| Boarding, cash | 4.2-4.6 s/passenger |
| Boarding, no fare | 1.6-1.75 s/passenger |
| Alighting, rear door | 0.5-1.6 s/passenger |
| All-door boarding effect | per-passenger time fell 38% (SFMTA: 3.93 -> 2.45 s) |
| Crowding penalty | +0.5 s/passenger when load > 140% of seats |
| Wheelchair boarding | +36.9 s per event |
| Door open + close | 2-5 s per stop (TCQSM 3rd ed.) |

Dwell model [D, from TCQSM structure]:

```
dwell = t_doors + max over doors( boarders_d * t_board + alighters_d * t_alight ) * crowding_factor
```

Loading-area capacity (TCQSM, in words) [V]: 3,600 s x (g/C if at a signal)
divided by (dwell x g/C + re-entry delay + time to clear its own length +
operating margin).

Bus bunching emerges by itself when dwell depends on waiting passengers.
This is correct behaviour. Players can fix it with headway-based holding.

### 7.2 Trams / streetcars [K]

- On-street running is **line-of-sight**. Use IDM with tram parameters but
  no lane change.
- Typical values: length 30-45 m, v0 50-70 km/h (on street often 50 km/h),
  service acceleration ≈ 1.0-1.3 m/s², service braking ≈ 1.3 m/s², emergency
  braking ≈ 2.5-3 m/s² (magnetic track brakes).
- Trams cannot swerve. Cars that stop on the track block the line. Give
  trams priority at signals (Section 4.3).

### 7.3 Light rail (segregated) and subway [K]

Do **not** use car-following for rail. Use **block sections**:

- Track is split into blocks. One train per block (fixed block) plus a
  safety margin.
- **Fixed block**: typical minimum headway ≈ 2-3 min.
- **Moving block (CBTC)**: separation = braking distance + safety margin.
  Typical minimum headway ≈ 90-120 s [K; to be verified in pass 2 with TCQSM
  4th ed. rail chapter].
- Line capacity is usually set by the **busiest station**:
  `h_min = train separation time + dwell + operating margin` (TCQSM structure).
- Train motion profile: accelerate at ≈ 1.0-1.3 m/s², cruise, brake at
  ≈ 1.0-1.2 m/s² service. Solve analytically per block. No per-tick physics
  is needed.

---

## 8. Scale: levels of detail for a city game

### 8.1 Problem

A full microscopic simulation of a city of 1 million people is expensive.
The player only sees a small area at one time.

### 8.2 Hybrid micro / meso model [D]

1. **Micro** (IDM + MOBIL, conflict areas) in tiles near the camera and on
   links the player inspects.
2. **Meso** elsewhere. Options:
   - **Queue/segment model** as in SUMO meso (Eissfeldt) [V]: each edge is
     split into segments. Each segment is "free" or "jammed" by occupancy.
     Exit headways (SUMO defaults): tau_ff 1.13 s, tau_fj 1.13 s,
     tau_jf 1.73 s, tau_jj 1.4 s. SUMO says meso runs up to ≈ 100x faster.
   - **Link Transmission Model** (Yperman 2006) or **Cell Transmission
     Model** (Daganzo 1994) with a triangular fundamental diagram [K].
     LTM is more exact at link level and needs fewer cells.
3. **Consistency rule:** the meso fundamental diagram must match the
   emergent micro fundamental diagram (same capacity, same free speed,
   same backward wave speed). Measure the micro FD in a test harness and
   derive the meso parameters from it. If the layers disagree, vehicles
   will jump in speed at the border.
4. **Hand-over:** when a link becomes visible, spawn micro vehicles from the
   meso queue at the correct positions (queue at the downstream end, free
   vehicles spread out). When it is hidden, collapse them back to counts.

### 8.3 Demand and routing [D]

- **Trip generation** from simulated citizens (home, work, shop, school).
- **Mode choice:** multinomial or nested logit on generalized cost
  (time + money / value of time + comfort penalties). Cities: Skylines II
  uses a cost of time, comfort, money and behaviour, with weights by age [V].
- **Route choice:** time-dependent shortest path (A* with good heuristics;
  contraction hierarchies for large networks) on **congested travel times**.
- **Avoid oscillation:** do not route everyone on current travel times.
  Use smoothed travel times (exponential moving average) and add a small
  random perturbation per agent (stochastic user equilibrium style). This
  spreads traffic over parallel roads.
- **Re-routing:** let a few agents re-route when a link is blocked
  (accident, works). Not all agents at once.
- **Parking:** model the parking search as part of the trip. Searching for
  parking is a large share of city traffic. To be researched in pass 2.

### 8.4 Accidents and events [D]

Do not get crashes from the car-following model. Use a per-segment
probability that grows with speed, density, road condition, weather and
darkness. This is the same approach as Cities: Skylines II [V].

---

## 9. Validation targets [D]

Build a headless test harness from day one. Test these emergent results:

| Test | Target |
|---|---|
| Signal queue discharge | ≈ 1,800-2,000 veh/h/ln, ≈ 1.9 s headway |
| Freeway lane capacity | ≈ 1,900-2,400 veh/h/ln (depends on T) |
| Free-flow speed | equals v0 distribution |
| Stop-and-go waves | travel upstream at ≈ 15-20 km/h (motorway) and ≈ 20-23 km/h (urban queues) [V, pass 6] |
| No collisions | zero overlaps in 24 h of simulated time |
| No permanent gridlock | deadlock detector fires < X times per hour |
| Pedestrian FD | matches Weidmann curve within ± 10% |
| Bus dwell | matches Section 7.1 formula |
| Determinism | same seed -> bit-identical state after N steps |

---

## 10. Open questions for pass 2

**Out of date.** Later passes answered most of these questions. The current list
is in `11-review-of-all-research.md`, Section 5.

1. Read the **HCM 7th edition** directly. Confirm saturation flow, TWSC and
   roundabout values in Section 4.2.
2. Read the **TCQSM 4th edition** rail and streetcar chapters. Confirm the
   headway values in Section 7.3 and the 4th-edition Exhibit for passenger
   service times.
3. Pedestrian gap acceptance at unsignalized crossings and driver yield rates.
4. Parking search models (for example, cruising-for-parking studies).
5. Mixed-traffic car-cyclist overtaking data (lateral clearance and speed).
6. E-scooters and other micromobility.
7. Performance budget: agent count per frame on target hardware; data
   layout (struct of arrays, job system, GPU option).
8. Calibration data sets: NGSIM, highD, inD (junctions with pedestrians and
   cyclists), rounD (roundabouts).

---

## 11. Sources

- Twenty-Five Years of the Intelligent Driver Model (2025): https://arxiv.org/pdf/2506.05909
- Treiber, Hennecke, Helbing, IDM original (2000): https://arxiv.org/pdf/cond-mat/0002177v1
- MOBIL description and parameters: https://traffic-simulation.de/info/info_MOBIL.html
- Kesting, Treiber, Helbing, "Modeling lane-changing decisions with MOBIL": https://fis.tu-dresden.de/portal/en/publications/modeling-lanechanging-decisions-with-mobil(ba8d3782-d462-4da9-90c8-da96007748f4).html
- SUMO car-following models: https://sumo.dlr.de/docs/Car-Following-Models/index.html
- SUMO mesoscopic model: https://sumo.dlr.de/docs/Simulation/Meso.html
- Newell's car-following model: https://en.wikipedia.org/wiki/Newell%27s_car-following_model
- Link transmission model properties: https://arxiv.org/pdf/1405.7080
- Unsignalized intersections (HCM adjustments): https://swash17.github.io/SwashSim/ChapterUnsignalized.html
- Max-pressure control review (2026): https://arxiv.org/pdf/2611.04029
- Max-pressure with pedestrian queues: https://arxiv.org/pdf/2406.19305
- Karamouzas, Skinner, Guy, universal power law (PRL 2014): https://link.aps.org/doi/10.1103/PhysRevLett.113.238701
- Power law paper PDF: https://motion.cs.umn.edu/PowerLaw/KSG-PowerLaw.pdf
- Pedestrian agent model foundations: https://arxiv.org/html/2309.12798v4
- RVO2 library: https://gamma.cs.unc.edu/RVO2/
- Pedestrian fundamental diagram studies: https://arxiv.org/pdf/physics/0506170
- Bicycle flow dynamics on wide roads: https://arxiv.org/pdf/1904.06084
- TCQSM 4th edition: https://trid.trb.org/View/1893350
- TCRP RRD 116, bus dwell time factors: https://nap.nationalacademies.org/resource/29448/9780309606608_508.pdf
- TCQSM 3rd edition, bus chapter: https://nap.nationalacademies.org/read/24766/chapter/7
- Cities: Skylines II traffic AI: https://paradoxinteractive.com/games/cities-skylines-ii/features/traffic-ai
