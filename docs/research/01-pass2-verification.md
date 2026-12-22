# Research Pass 2: Verification and Deeper Models

Status: pass 2. Date: 2026-12-19. Builds on `00-baseline.md`.
Tags: **[V]** verified in a source this pass, **[K]** standard literature value
not re-read, **[D]** design proposal.

This pass answers the open questions in Section 10 of the baseline and gives
exact equations for the models we will implement.

## 1. Changes to the baseline

| Baseline item | Change | Reason |
|---|---|---|
| IDM default parameters | Use two parameter sets (see 2.1). Keep T = 1.0-1.5 s | The ACC paper uses T = 1.5 s, a = 1.4 m/s², b = 2.0 m/s² for cars [V] |
| Roundabout capacity | Now [V]. Multilane equations added | Read in FHWA/GDOT report that quotes HCM 6th ed. |
| Rail headways | Now [V] from TCQSM 3rd ed. rail chapter. Values in Section 5 | TCQSM 4th ed. rail chapter text is not readable online. 3rd ed. values are the fallback |
| Pedestrian crossings | Driver yield rate ≈ 40% at unsignalized crossings (US data) [V] | New data, Section 3 |
| Parking | Searching cars can be 15% (Stuttgart) to 28-45% (New York) of central traffic [V] | Parking must be in the model, Section 4 |
| Car-cyclist overtaking | Mean lateral clearance 1.84 m (SD 0.48) [V] | Section 6 |
| Numerical scheme | Ballistic update confirmed. Exact rule for stops in Section 2.4 [V] | Treiber & Kanagaraj 2015 |

## 2. Car-following: exact equations

### 2.1 Parameter sets

> Superseded by pass 6 (`05-...`, Section 1.2), which lists only verified sets.

| Parameter | Set A: "City" (TFD book) [K] | Set B: "ACC paper", car [V] | Set B, truck [V] |
|---|---|---|---|
| v0 | 54 km/h | 120 km/h | 85 km/h |
| T | 1.0 s | 1.5 s | 2.0 s |
| s0 | 2 m | 2 m | 4 m |
| a | 1.0 m/s² | 1.4 m/s² | 0.7 m/s² |
| b | 1.5 m/s² | 2.0 m/s² | 2.0 m/s² |
| delta | 4 | 4 | 4 |
| c (coolness) | — | 0.99 | 0.99 |

Original IDM calibration example (2000 paper, read in pass 6) [V]:
v0 120 km/h, T **1.6 s** (Wikipedia says 1.5 s), a 0.73 m/s², b 1.67 m/s², s0 2 m, length 5 m.

Recommendation [D]: city streets use v0 = speed limit x driver factor
(normal distribution, mean 1.0, SD 0.1, clamp 0.8-1.2), T = 1.2 s (SD 0.25),
a = 1.2 m/s², b = 2.0 m/s². Calibrate T so that the signal discharge
headway is ≈ 1.9 s (Section 9 of the baseline).

**Superseded for city cars (passes 7 and 11):** use T mean 1.0 s and a mean
1.5-1.8 m/s². See `06-review-and-gap-research.md` Section 2.9. Any
recommendation above with T 1.2 s and a 1.2 m/s² is out of date.

### 2.2 IIDM (use instead of the plain IDM) [V, pass 6]

Source: Treiber & Kesting, *Traffic Flow Dynamics* (2013), Section 11.3.6.

```
z      = s* / s
a_free = a * (1 - (v/v0)^delta)                    if v <= v0
       = -b * (1 - (v0/v)^(a*delta/b))             if v >  v0

if v <= v0:
    accel = a * (1 - z^2)                          if z >= 1
          = a_free * (1 - z^(2*a / a_free))        if z <  1
if v > v0:
    accel = a_free + a * (1 - z^2)                 if z >= 1
          = a_free                                 if z <  1
```

Extra rule (pass 6, [V]): dv/dt = 0 if v = 0 and s < s0; this rule wins.

Effect: equilibrium gap is s* (not larger) when traffic is free. A vehicle
above v0 (for example, after a speed-limit drop) slows smoothly, near b, not
with an exaggerated brake.

Implementation note: when a_free is very small (v ≈ v0), the exponent
2a/a_free becomes very large. Guard: if a_free < 1e-3 then use accel = a_free * (1 - z^big) ≈ a_free.

### 2.3 ACC/CAH blend (use on top of IIDM) [V]

Source: Kesting, Treiber, Helbing (2010), arXiv 0912.3613, Eq. 2.3-2.4.

```
a_l~ = min(a_leader, a)
if v_l * (v - v_l) <= -2 * s * a_l~:
    a_CAH = v^2 * a_l~ / (v_l^2 - 2 * s * a_l~)
else:
    a_CAH = a_l~ - (v - v_l)^2 * H(v - v_l) / (2 * s)     # H = Heaviside step

if a_IIDM >= a_CAH:
    a_ACC = a_IIDM
else:
    a_ACC = (1 - c) * a_IIDM + c * (a_CAH + b * tanh((a_IIDM - a_CAH) / b))
```

c = 0.99 (realistic range 0.95-1.00) [V]. At c = 0 the model is the IDM.

Effect: when a vehicle cuts in, the follower assumes the leader keeps its
acceleration. It brakes less hard. This removes the main visual defect of
IDM in city traffic with many lane changes.

### 2.4 Time integration [V]

Source: Treiber & Kanagaraj (2015), arXiv 1403.4881.

```
v_new = v + h * acc
x_new = x + h * v + 0.5 * h^2 * acc
if v_new < 0:                       # vehicle stopped inside the step
    x_new = x - v^2 / (2 * acc)     # acc < 0 here
    v_new = 0
```

- Ballistic error ≈ 30% of Euler error at the same step [V].
- Ranking is stable for h ≤ 0.5 s [V]. Use h = 0.25 s for micro [D].
- With lane changes, RK4 was the worst scheme [V]. Do not use RK4.

## 3. Pedestrian crossings

### 3.1 Driver yielding [V]

Source: Minnesota naturalistic data set, 18 sites, 3,314 interactions
(arXiv 2312.15113).

- Overall yield rate to pedestrians at unsignalized crossings: **40.4%**.
- Site range: 0% to 70%.
- Each +1 mph vehicle speed reduces the odds of yielding by ≈ 21%.
- Wider crossings slightly increase yielding (+10% odds per foot).
- More lanes reduce yielding (descriptive only).

### 3.2 Model [D]

```
P(yield) = logistic(beta0 + beta_speed * v + beta_lanes * n_lanes + beta_marking * marked + beta_local_law)
```

- Use a high base value where local law and culture enforce yielding (for
  example, many European countries) and the US value elsewhere. Make it a
  city policy setting (enforcement, raised crossings, signs).
- If the driver does not yield, the pedestrian uses gap acceptance. Critical
  gap ≈ crossing time + safety margin: `t_c = W / v_walk + t_start` with
  t_start = 3.0 s [V pass 7, HCM t_s; was "≈ 2 s"]. W = crossing width. Groups: +2 s per extra row (pass 7, Section 2.1).
- A vehicle that yields stops before the crossing with IIDM, with a virtual
  stopped leader at the stop line.

## 4. Parking

### 4.1 Findings [V]

Source: Dutta et al., arXiv 2304.05062 (Lyon).

- Cars that cruise for parking: ≈ 15% of traffic in central Stuttgart,
  28-45% in New York (cited values).
- The simple estimate `T_search ≈ T0 / (1 - occupancy)` **underestimates**
  search time. Search time rises sharply well before 100% occupancy because
  free spots are correlated in space and time.
- Drivers accept spots by attractiveness (distance to destination, price).
  When occupancy is high, they accept almost any spot.

### 4.2 Model [D]

1. Each parking facility (curb segment, lot, garage) has capacity, price,
   occupancy.
2. Near the destination, the driver starts a search. Each candidate spot has
   utility `U = -beta_walk * walk_distance - beta_price * price`.
3. Accept with probability that rises with search time ("parking tension").
4. Meso layer: estimate search time from occupancy with a curve that rises
   steeply above ≈ 85% occupancy. Add the search distance to link flow.
5. Game result: correct parking pricing (target ≈ 85% occupancy) reduces
   cruising traffic. Correction (pass 6): the 85% value is from Dowling (2019, Seattle); Shoup's rule is "1-2 free spaces per block".

## 5. Rail and light rail capacity [V]

Source: TCQSM 3rd edition, Chapter 8 (nap.edu/read/24766/chapter/9). The
4th edition (2026) replaces it, but its rail text is not readable online.
Use these values until we can read the 4th edition.

| Item | Value |
|---|---|
| Line capacity | `trains/h = 3600 / h_min`; design capacity ≈ 75-80% of theoretical |
| `h_min` structure | train control separation + dwell (critical station) + operating margin |
| Operating margin | 15-25 s default; 10 s only for very tight operation; 35 s with relaxed loading |
| Signal clearing time | ≈ 3 s; operator reaction 3-4 s |
| Fixed block, 2-aspect | ≈ 24 trains/h |
| Fixed block, 3-aspect | ≈ 30 trains/h; overlays add 10-15% |
| Cab signalling | slightly more than fixed block |
| Automatic train operation | +2-4% capacity |
| Capacity peak speed | ≈ 25-30 mi/h (40-50 km/h) through critical station |
| Station dwell (observed lines) | ≈ 23-64 s average |
| Door open + close | ≈ 5 s heavy rail; ≈ 10 s some LRT with steps |
| Door flow | fastest ≈ 1.11 s per passenger per door stream; steps double it |
| Junction interference | rises when headway is near 2-2.5 min |
| On-street LRT | block length limits train length (Portland: 200 ft blocks -> 2-car trains) |

Moving block (CBTC) headway: TCQSM excerpt has no number. Use
`separation = v*t_reaction + v^2/(2*b_service) + safety_distance + train_length`,
then `h = separation / v`. Calibrate so that the best metro lines reach ≈ 36-40
trains/h [K, typical CBTC claims; low confidence].

Rail model for the game [D]:

- Track graph with blocks. A train may enter a block only if it is
  reserved for it.
- Fixed block: reserve whole blocks plus an overlap.
- Moving block: reserve a dynamic distance = braking distance + margin.
- Motion: constant acceleration / cruise / constant braking profile. Compute
  analytically. Per-tick physics is not needed.
- Dwell: `t_door + max_door(passengers_door * t_flow) + t_margin`, with
  t_flow ≈ 1.1-1.5 s per passenger per door stream.

## 6. Car-cyclist interaction [V]

Source: naturalistic study, n = 1,359 passing events (PMC8657691).

- Mean lateral clearance when cars pass cyclists: **1.84 m** (SD 0.48).
  Heavy vehicles 1.73 m. Motorcycles 1.97 m.
- 24% of passes were below the 1.5 m legal minimum.
- Clearance is lower when oncoming traffic is heavy. On narrow roads, drivers
  move into the opposing lane in almost all passes.

Model [D]:

- A car may pass a cyclist in the same lane if
  `lane_width - car_width - cyclist_offset >= clearance_required`,
  or if the opposing lane has a gap (overtaking sight + time check).
- Sample clearance per driver from N(1.84, 0.48), clamp ≥ 1.0 m.
- If no pass is possible, the car follows the cyclist with IIDM.

## 7. Roundabouts [V]

Source: HCM 6th ed. (2016), quoted in a GDOT/FHWA report (rosap dot 57330).
c = entry capacity (pce/h), v_c = circulating flow (pce/h).

| Case | Equation |
|---|---|
| Single-lane entry, one circulating lane | `c = 1380 * exp(-1.02e-3 * v_c)` |
| Multilane entry, one circulating lane | `c = 1420 * exp(-0.91e-3 * v_c)` |
| Two circulating lanes, right entry lane | `c = 1420 * exp(-0.85e-3 * v_c)` |
| Two circulating lanes, left entry lane | `c = 1350 * exp(-0.92e-3 * v_c)` |

Local critical headway measurements ≈ 3.3-4.2 s [V]. A pedestrian crossing
plus a second circulating lane can add more than 2 s to the critical gap [V].

Use [D]: the micro model uses gap acceptance. The HCM curve `c = A·exp(-B·v_c)`
has `A = 3600 / t_f` and `B = (t_c - t_f/2) / 3600`. So the single-lane curve
implies **t_f ≈ 2.61 s and t_c ≈ 4.98 s** (review correction: the earlier
text said t_c ≈ 4.0 s, which was wrong). The multilane curve (1420, 0.91e-3)
implies t_f ≈ 2.54 s, t_c ≈ 4.55 s. Check that the emergent capacity matches these curves.
The meso layer uses the curves directly.

## 8. Remaining open items (moved to pass 3)

1. Performance: data layout and agent budgets.
2. Calibration data sets for junctions and roundabouts.
3. Micromobility (e-scooters).
4. Route choice convergence and mode-choice parameters (value of time).
5. TCQSM 4th edition rail values (blocked: text not online).

## 9. Sources

- ACC/CAH model, Kesting, Treiber, Helbing: https://arxiv.org/pdf/0912.3613
- Numerical integration, Treiber & Kanagaraj: https://arxiv.org/pdf/1403.4881
- IDM summary and calibration example: https://en.wikipedia.org/wiki/Intelligent_driver_model
- Driver yielding, Minnesota data: https://arxiv.org/pdf/2312.15113
- Cruising for parking: https://ar5iv.labs.arxiv.org/html/2304.05062
- TCQSM 3rd ed. rail chapter: https://www.nap.edu/read/24766/chapter/9
- TCQSM 4th ed. contents: https://www.nationalacademies.org/read/29449/chapter/9
- Roundabout performance, HCM 6 equations: https://rosap.ntl.bts.gov/view/dot/57330/dot_57330_DS1.pdf
- Drivers passing cyclists: https://pmc.ncbi.nlm.nih.gov/articles/PMC8657691
