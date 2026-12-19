# Research Pass 6: Traffic-Flow Theory and Primary-Source Verification

Status: pass 6. Date: 2026-12-19. This pass has two jobs:

1. Read the primary papers that earlier passes cited from memory ([K] tags)
   and correct the values where they were wrong.
2. Add the traffic-flow theory that earlier passes did not cover:
   kinematic waves, cell and link transmission, the macroscopic fundamental
   diagram (MFD), network gridlock, instability, capacity drop, induced
   demand and the Braess paradox.

Tags: **[V]** I read the value in the cited source in this pass.
**[V-sec]** I read it in a reliable secondary source (review paper,
manual-based report), not in the original. **[K]** not verified.
**[D]** design proposal.

Section 8 is the **correction log**. It lists every value in passes 1-5 that
this pass changed.

---

## 1. Microscopic models: primary sources

### 1.1 IDM, original paper [V]

Source: Treiber, Hennecke, Helbing (2000), *Phys. Rev. E* 62, 1805;
arXiv cond-mat/0002177.

```
dv/dt = a * [ 1 - (v/v0)^delta - (s*(v, dv) / s)^2 ]
s*(v, dv) = s0 + s1*sqrt(v/v0) + T*v + v*dv / (2*sqrt(a*b))     (paper uses s1 = 0)
```

Parameters in the paper (Table I):

| v0 | T | a | b | delta | s0 | s1 | length |
|---|---|---|---|---|---|---|---|
| 120 km/h | **1.6 s** | **0.73 m/s²** | **1.67 m/s²** | 4 | 2 m | 0 m | 5 m |

Results in the paper:

- Outflow from a jam: **Q_out = 1,689 veh/h/lane** at T = 1.6 s.
- Density inside jams: 140 veh/km/lane (the bumper-to-bumper maximum with
  5 m cars is 200 veh/km, but jams settle at s0 + length + small gap).
- **Jams move upstream at ≈ 15 km/h.**
- Convective stability below 1,050 veh/h; a metastable density range exists.
- The model reproduces the congested states seen on German motorways:
  homogeneous congested traffic, oscillating congested traffic (periods
  ≈ 8-10 min in the model vs ≈ 12 min observed), pinned and moving
  localized clusters, triggered stop-and-go waves.

Note: Wikipedia gives T = 1.5 s for this example. The original paper says
1.6 s.

### 1.2 Published IDM parameter sets [V]

All sets below were read in their sources. They differ because each paper
had a different purpose.

| Source | v0 | T | s0 | a | b | Notes |
|---|---|---|---|---|---|---|
| IDM paper 2000 | 120 km/h | 1.6 s | 2 m | 0.73 | 1.67 | motorway calibration |
| MOBIL paper 2007 | 120 (car), 80 (truck), ±20% | 1.2 s | 2 m | 1.5 | 2.0 | car 4 m, truck 12 m, Δt = 0.25 s |
| "Agents for Traffic Simulation" 2008, normal | 120 | 1.5 s | 2 m | 1.4 | 2.0 | |
| same, timid | 100 | 1.8 s | 4 m | 1.0 | 1.0 | |
| same, aggressive | 140 | 1.0 s | 1 m | 2.0 | 3.0 | |
| same, truck | 85 | 2.0 s | 4 m | 0.7 | 2.0 | |
| ACC paper 2010, car / truck | 120 / 85 | 1.5 / 2.0 s | 2 / 4 m | 1.4 / 0.7 | 2.0 / 2.0 | coolness c = 0.99 |
| Stylized-facts paper 2010 | 120 | 1.0 s | 2 m | 1.2 | 1.3 | length 6 m |
| Human Driver Model paper 2006 | 128 | 1.1 s | 2 m | 1.0 | 1.5 | |
| traffic-simulation.de (online demo) | 120 / 80 | 1.5 / 1.7 s | 2 m | 0.3 | 3.0 / 2.0 | demo values, not a calibration |

Rule from the "Agents" paper [V]: for city traffic, change only v0; the
other parameters can stay. Typical update interval 0.1-0.2 s; the IDM is
approximately numerically stable up to Δt ≈ T/2.

Recommendation [D] (replaces the earlier city set): use the "Agents" driver
types as a **mixture** (for example 70% normal, 15% timid, 15% aggressive)
with v0 set from the speed limit. This gives realistic heterogeneity, which
the 2014 Jiang experiment shows is necessary (Section 4.3). Then check the
emergent discharge headway at signals (target ≈ 1.9 s, Section 5.3).

### 1.3 IIDM [V]

Sources: Treiber & Kesting (2014), arXiv 1408.5498 (cases v ≤ v0); arXiv
2607.27371 (2026), which reproduces all four cases from Treiber & Kesting
(2013) *Traffic Flow Dynamics*.

```
z = s*(v, dv) / s
s* = s0 + max(0, v*T + v*dv / (2*sqrt(a*b)))

a_free = a * (1 - (v/v0)^delta)                     if v <= v0
       = -b * (1 - (v0/v)^(a*delta/b))              if v >  v0

v <= v0:  dv/dt = a * (1 - z^2)                     if z >= 1
                = a_free * (1 - z^(2a/a_free))      if z <  1
v >  v0:  dv/dt = a_free + a * (1 - z^2)            if z >= 1
                = a_free                            if z <  1
```

The 2026 paper adds one more rule: `dv/dt = 0 if v = 0 and s < s0`, and this
rule wins over the others. This prevents a stopped vehicle from moving
backward or creeping when it is too close. **The equations in pass 2 are
correct.** Add the extra rule.

### 1.4 MOBIL, original paper [V]

Source: Kesting, Treiber, Helbing (2007), *Transportation Research Record*
1999, 86-94 (PDF from akesting.de).

```
Safety:              a~_n >= -b_safe
Symmetric incentive: (a~_c - a_c) + p * [ (a~_n - a_n) + (a~_o - a_o) ] > Δa_th
Keep-right rule, change to the right (slow) lane:
                     (a~_c - a_c) + p * (a~_o - a_o) > Δa_th - Δa_bias
Keep-right rule, change to the left (fast) lane:
                     (a~_c - a_c) + p * (a~_n - a_n) > Δa_th + Δa_bias
```

c = the changing vehicle, n = new follower, o = old follower; ~ = after the
change. Under the keep-right rule, passing on the right is prevented: if the
left-lane leader is faster than v_crit (for example 60 km/h) and the subject
is faster than that leader, the subject's right-lane acceleration is
limited to min(a_c, a~_c).

**Parameters in the paper:**

| Parameter | Value in paper | Value used in passes 1 and 4 | Status |
|---|---|---|---|
| p | 0 to 1 | 0 to 0.5 | range in paper is wider |
| Δa_th | **0.1 m/s²** | 0.2 m/s² | **corrected** |
| b_safe | 4 m/s² | 4 m/s² | correct |
| Δa_bias | **0.3 m/s²** | 0.2 m/s² | **corrected** |
| b_max | ≈ 9 m/s² (dry road) | 9 m/s² | correct |

The 0.2/0.2 values came from the traffic-simulation.de demo page, not from
the paper. The textbook table (Treiber & Kesting, Table 14.1, as shown in an
IISc lecture) gives b_safe = 2 m/s², Δa_th = 0.1, Δa_bias = 0.3, p = 0-1.
So b_safe of 2-4 m/s² is used in the literature [V-sec].

Results in the paper [V]:

- **p is the most important parameter for the lane-change rate.** A small
  p > 0 already lowers the peak rate a lot.
- Peak lane-change rate: p = 0: ≈ 1,100 (symmetric) and 1,400 (keep-right)
  changes per hour per km; p = 1: ≈ 600 and 450.
- The rate peaks at 10-15 veh/km/lane and is very small near 30 veh/km/lane.
- An on-ramp raises the local rate about 4 times.

The "Agents" paper (2008) reports realistic behaviour for 0.2 < p < 1 [V].
Recommendation [D]: per-driver p drawn from U(0.2, 0.6); Δa_th = 0.1;
Δa_bias = 0.3 where a keep-right (or keep-left) law exists; b_safe = 3 m/s²
for normal drivers, 4 m/s² for aggressive ones.

### 1.5 Human Driver Model (HDM) [V]

Source: Treiber, Kesting, Helbing (2006), *Physica A* 360, 71-88;
arXiv cond-mat/0404736.

The HDM adds four human features on top of IDM:

1. **Reaction time T'.** Evaluate the acceleration with the stimuli from
   time t - T'. Interpolate linearly between stored steps.
2. **Estimation errors.** Gap: `s_est = s * exp(V_s * w_s)`, V_s = 0.05.
   Approach rate: `dv_est = dv + s * r_c * w_dv`, r_c = 0.01 /s. The w terms
   are Wiener processes with correlation time τ = 20 s:
   `w(t+Δt) = exp(-Δt/τ) * w(t) + sqrt(2Δt/τ) * η`, η ~ N(0,1).
3. **Temporal anticipation.** Extrapolate the delayed values by T'.
4. **Spatial anticipation** of n_a leaders. Scale s0 and T by
   γ = sqrt(Σ 1/α²) (α = 1..n_a) to keep the same equilibrium gap.

Results:

- Reaction time destabilizes traffic; anticipation cancels this.
- n_a = 1: string-stable up to T' ≈ 0.8 s. n_a = 5: up to ≈ 1.3 s.
- With n_a ≥ 5, collisions start only above T' ≈ 1.8 s, which is longer than
  the time headway. So human-like reaction times do not need to cause
  crashes if drivers anticipate several vehicles ahead.

Use in the game [D]: the HDM is expensive (stored history, several leaders).
Use only the **estimation-error noise** (cheap, per-driver state) to get
realistic fluctuations. Do not add reaction delay without multi-anticipation.

### 1.6 Newell's simplified car-following and field verification [V]

Model (Newell 2002, as given in Wikipedia; checked):

```
x_i(t) = min( x_i(t - τ) + v_f * τ ,  x_{i-1}(t - τ) - δ )
τ = 1 / (w * k_j)      δ = 1 / k_j
```

The follower copies the leader's trajectory, shifted by τ in time and δ in
space. This is exactly the micro form of the kinematic wave model with a
**triangular** fundamental diagram (free speed v_f, wave speed w, jam density
k_j).

Field test (Ahn & Cassidy 2002, PATH report; queue discharge at two Oakland
signals, 2001):

- Time shift τ: 1.06-1.74 s (1.13-1.55 s at v ≈ 0).
- Space shift δ: 6.1-9.6 m (≈ 7.1 m and 9.1-9.3 m at v ≈ 0).
- Coefficient of variation of τ and δ: ≤ 0.10.
- Wave speed δ/τ ≈ 6.3 m/s ≈ **23 km/h** (derived from their table).
- One distribution fitted all waves. The congested branch is linear, which
  supports the triangular fundamental diagram.
- The model failed where a lane narrowed (lane changes).

Use [D]: these values set the target for the **urban** wave speed
(≈ 20-23 km/h) and jam spacing (≈ 7-9 m per vehicle, i.e. 110-140 veh/km/lane).

### 1.7 Krauss (SUMO default) [V]

Source: SUMO car-following documentation.

- Krauss chooses a speed that always keeps minGap. Its deceleration limit is
  hard (IDM's is soft).
- SUMO defaults: decel 4.5 m/s², emergencyDecel 9 m/s² for passenger cars.
- Decision stays: IIDM + ACC, not Krauss (no change).

---

## 2. Macroscopic theory

### 2.1 Kinematic wave (LWR) theory [V-sec]

Lighthill & Whitham (1955) and Richards (1956): traffic is a compressible
fluid with conservation of vehicles

```
∂k/∂t + ∂q/∂x = 0,      q = Q(k)   (fundamental diagram)
```

Waves move at speed dQ/dk. Shocks (sudden changes of density) move at
(q2 - q1)/(k2 - k1). The CTM and LTM below are numerical methods for LWR.
(I read the CTM report and the LTM paper, which state this; I did not read
the 1955/1956 originals.)

### 2.2 Cell Transmission Model [V]

Source: Daganzo (1993), PATH report (published 1994, *Transp. Res. B* 28).

```
Cell length = v_f * Δt
n_i(t+1) = n_i(t) + y_i(t) - y_{i+1}(t)
y_i(t)   = min{ n_{i-1}(t),  Q_i(t),  (w/v_f) * [ N_i(t) - n_i(t) ] }
Fundamental diagram: q = min{ v_f*k,  q_max,  w*(k_j - k) }   (trapezoid)
```

- Converges to LWR as Δt → 0. Shocks are captured in 1-2 cells. Update
  order does not matter, so networks with loops work.
- Example in the report: v_f = 50 mph, k_j = 180 veh/mi, q_max = 3,000 veh/h,
  Δt = 6 s, cell = 1/12 mile.

### 2.3 Link Transmission Model [V]

Source: arXiv 1405.7080 (continuous formulation of Yperman's LTM).

- Each link keeps **cumulative counts** at its entry and exit.
- **Demand (sending)**: vehicles that entered at least L/v_f ago and have not
  left, capped by capacity.
- **Supply (receiving)**: vacancies that the backward wave has made available,
  i.e. exits at least L/w ago plus k_j·L, minus entries, capped by capacity.
- A **node model** (merge with fair shares, first-in-first-out diverge)
  computes the flows between links.
- Cost scales with 1/Δt (CTM: 1/Δt²), and LTM is more accurate than CTM at the
  same Δt.

Decision [D]: use **LTM for the meso layer** (pass 1 said CTM or LTM). It
needs no cells inside links, so it is cheaper for many short city links.

### 2.4 Volume-delay functions (static) [V]

Source: Boyles, Lownes & Unnikrishnan, *Transportation Network Analysis*
(arXiv 2502.05182).

```
BPR:  t = t0 * [ 1 + α * (x/u)^β ],   α = 0.15, β = 4 common (calibrate)
```

Limitations stated in the book: no time dynamics; no queues spilling back;
congestion appears on the bottleneck link instead of upstream; x can exceed
capacity. Use BPR **only** for quick route-cost estimates in the far meso
or for planning UI tools, never for actual vehicle movement.

---

## 3. Network-level flow: the macroscopic fundamental diagram (MFD)

This is the most important theory for a city-scale game. It describes the
whole city or a district as one "reservoir".

### 3.1 Evidence that the MFD exists [V]

Source: Geroliminis & Daganzo (2008), *Transp. Res. B* 42, 759-770
(escholarship).

- Data: Yokohama downtown, ≈ 10 km², 500 loop/ultrasonic detectors (5-min
  counts) and 140 GPS taxis, December 2001.
- The district-wide flow vs occupancy is a **clean curve with little scatter**,
  even though single links scatter a lot. Single-link hysteresis vanishes
  after aggregation.
- **Maximum network flow at average occupancy ≈ 0.3 and average speed
  ≈ 13 km/h.**
- Trip completion rate is proportional to network flow: production / trip
  completions ≈ 2.3 km = average trip length in the district.
- The MFD was the same for different origin-destination patterns and times.
- Implication in the paper: control of accumulation (perimeter control,
  pricing, rationing) can keep the network at its best state.

### 3.2 When the MFD is well defined [V]

Source: Geroliminis & Sun (2011), *Transp. Res. B* 45.

- What matters is the **spatial distribution of density**, not strict
  homogeneity. Same distribution at the same mean occupancy → same flow.
- Spatial variance of occupancy at high congestion was 4-5 times higher than
  a random (binomial) model, because adjacent links are correlated.
- MFD coefficient of variation ≈ 3-4% (5-6 times smaller than one link).
- **Freeway networks (Twin Cities) do not have a well-defined MFD**: there
  is hysteresis between onset and offset of congestion, and for the same mean
  occupancy, flow is lower when density is more uneven.

### 3.3 What sets a city's capacity [V]

Source: Loder, Ambühl, Menendez, Axhausen (2019), *Scientific Reports*;
41 cities, 107 networks (mostly European, mostly < 10 km²).

- Mean critical accumulation: **653 ± 308 veh/km²**. Mean capacity:
  **12,236 ± 5,513 veh-km/h per km²**. Mean critical speed ≈ **18.8 km/h**.
- Capacity rises with road (lane-km) density but with **diminishing returns**
  (elasticity of critical accumulation to road density 0.84 < 1).
- More signalized intersections per km and more bus operations lower car
  capacity (trade-off with pedestrians and passengers).
- Networks with route concentration (high betweenness centrality) have
  lower capacity.
- Model explains ≈ 90% of variation.

### 3.4 Buses in the MFD [V]

Source: Geroliminis, Zheng, Ampountolas (2014), 3D-MFD, San Francisco
(microsimulation, ≈ 3 km², 100 junctions).

- One extra bus reduces car flow more than one car. The bus-car equivalent
  is **not constant**: ≈ 5.0 in free flow, ≈ 3.5 in heavy congestion.
- **Passenger** flow peaks with a moderate number of buses (here ≈ 2,800
  cars and 120 buses) — more buses help up to a point, then hurt.
- Dedicated bus lane test: bus capacity ≈ 70 buses/h; longer dwell (45 s vs
  25 s) cut bus capacity ≈ 15%.

### 3.5 Gridlock as an instability [V]

Source: Daganzo (2005), "Improving city mobility through gridlock control"
(PATH working paper); the same model as Daganzo (2007), *Transp. Res. B* 41.

```
dn/dt = f(t) - G(n)
```

- n = vehicles in the district, f = inflow, G(n) = trip completion rate
  (unimodal: rises to a maximum at n_m, then falls to zero at gridlock n_g).
- On the falling branch, more vehicles → fewer exits → even more vehicles.
  This **positive feedback ends in static gridlock**.
- **Metering** (bang-bang rule): admit freely when n < n_m; at n = n_m admit
  only as many as leave; stop admitting when n > n_m. This needs no forecast.
  For a FIFO system it gives the earliest departure for every vehicle.
- Real cases cited: London (cordon charge), Zurich (gating based on bus
  speeds).

### 3.6 What this means for the game [D]

1. **Validation.** Measure the emergent MFD of each district (accumulation vs
   production) in tests. It must be a low-scatter, unimodal curve. A good
   target band: critical speed 13-19 km/h; critical accumulation and capacity
   within the Loder et al. range for the district's road density.
2. **Far level of detail.** For districts far from the camera, the reservoir
   model (dn/dt = inflow - G(n), with G from that district's measured MFD)
   is a third LOD level below LTM. It is very cheap.
3. **Gridlock is real.** The simulation must be able to gridlock (the
   falling branch). Do not hide it. Give the player the real tools:
   perimeter metering at district entries, cordon pricing, signal changes,
   transit, and road diet.
4. **Bus effect.** The bus-car equivalent should emerge from the micro model
   (bus length, dwell, acceleration). Check it against 3.5-5.

---

## 4. Instability and empirical features of congestion

### 4.1 Phantom jams without a bottleneck [V]

- Sugiyama et al. (2008), *New J. Phys.* 10 033001: **22 cars on a 230 m
  circuit** (≈ 96 veh/km), drivers asked to drive 30 km/h. A jam formed
  after a few minutes with **no bottleneck** and moved backward at
  **≈ 20 km/h**. Cars outside the jam moved at ≈ 40 km/h.
- Tadaki et al. (2013), *New J. Phys.* 15 103034: 314 m circuit, 10-40 cars.
  Critical density 0.08-0.09 veh/m (between 25 and 28 cars). **Metastable**
  range (28-30 cars): free and jammed states both occur at the same
  density. Jam speed ≈ 20 km/h backward.

### 4.2 Damping waves with one controlled vehicle [V]

Stern et al. (2018), *Transp. Res. C*; arXiv 1705.01693: 260 m ring,
21-22 vehicles, one automated vehicle.

| Controller | Speed SD | Fuel | Braking events | Throughput |
|---|---|---|---|---|
| FollowerStopper (automatic) | -80.8% | -42.5% | -98.6% | **+14.1%** |
| Trained human mimicking it | -49.5% | -22.1% | -76.2% | +9.8% |
| PI controller with saturation | -54.7% | -28.1% | -74.4% | -2.5% |

Game use [D]: "smooth driving" vehicles (automated, well-trained bus drivers)
can be a late-game technology that damps stop-and-go waves. The micro model
can show this directly: give a share of vehicles a large T-buffer and low
a, b response.

### 4.3 Growth of oscillations is concave [V]

Jiang et al. (2014), *PLoS ONE* 9 e94351; arXiv 1402.2254: 25-car platoon on
a 3.2 km road in Hefei, leader at fixed speeds 7-50 km/h, GPS at 10 Hz.

- The speed standard deviation grows along the platoon in a **concave**
  way (growth rate falls along the platoon).
- **OV, FVD, IDM and inertial models all give convex growth** — the wrong
  shape.
- Fix: drop the single speed-gap relation. A 2D-IDM with a desired time gap
  that varies randomly per driver in time (T between 0.5 and 1.9 s) matched
  the data **qualitatively and quantitatively**.

Consequence [D]: in the micro model, let each driver's T drift slowly in
time (for example an Ornstein-Uhlenbeck process around the driver's mean T,
range 0.5-1.9 s). This is cheap and fixes the main known defect of IDM.
It also gives a reason for the HDM noise in Section 1.5.

### 4.4 Stylized facts of motorway congestion [V]

Source: Treiber, Kesting, Helbing (2010), *Transp. Res. B* 44, 983-1000;
arXiv 1004.5545.

- Congestion almost always forms at a **bottleneck** (on-ramp, off-ramp,
  lane drop, incident, gradient). Phantom jams usually still have a
  bottleneck downstream.
- Characteristic wave speed **c_cong ≈ -15 to -20 km/h** (depends on country
  and vehicle mix; same for all congestion types).
- Downstream front: fixed at the bottleneck or moving upstream at c_cong.
- Upstream front: no characteristic speed (depends on demand vs capacity).
- Oscillations inside congestion: periods 4-60 min, wavelengths 1-15 km;
  amplitude grows upstream.
- Localized patterns ≈ 1 km wide.
- Data caution: arithmetic-mean speeds from loop detectors overestimate
  congested speeds.

### 4.5 Three-phase theory dispute [V]

- Kerner's three-phase theory says there is no unique fundamental diagram
  and that "synchronized flow" is a separate phase.
- Treiber, Kesting, Helbing (2010) show that two-phase models with a
  fundamental diagram (such as IDM) reproduce the same main patterns,
  including the widening synchronized pattern, with suitable parameters.
  They conclude the difference "does not seem to be as big" as claimed and
  prefer simpler models with comparable predictive power.
- Still disputed: homogeneous congested traffic at strong bottlenecks; the
  mechanism of the pinch effect; the meaning of wide scattering in
  flow-density data.

Decision [D]: keep a two-phase model (IIDM), with driver heterogeneity and
slow time-gap drift (4.3). This captures the 2D scatter that three-phase
theory emphasizes without the complexity of a three-phase model.

### 4.6 Capacity drop: real, but smaller and disputed [V]

| Source | Finding |
|---|---|
| Hall & Agyemang-Duah (1991), TRR 1320; QEW Toronto, 20 days | pre-queue flow 6,432 veh/h; queue discharge 6,075 veh/h; **drop ≈ 5.8%** |
| Treiber et al. (2010) | capacity drop and hysteresis described as typical, no single number |
| Anderson & Davis (2020), *J. Public Econ.*; three California bottlenecks | **no capacity drop** at queue onset (estimates < 2%; a ≥ 5% drop rejected at 99%); the usual 5-7% drop appears only when high-flow periods are pre-selected (selection bias) |

Decision [D]: **do not hard-code a capacity drop.** Let any drop emerge from
the micro model (IDM-type models produce outflow from jams slightly below
the maximum free flow). Target: emergent drop between 0% and ≈ 6% at a
single motorway bottleneck. In dense city networks, the real loss of
throughput comes from **spillback and gridlock** (Section 3.5), which is
much larger.

### 4.7 Wave speed summary

| Context | Wave speed | Source |
|---|---|---|
| Motorway (Germany) | -15 to -20 km/h | Treiber et al. 2010 [V]; IDM paper ≈ -15 km/h [V] |
| Ring-road experiments | ≈ -20 km/h | Sugiyama 2008, Tadaki 2013 [V] |
| Urban signal queue discharge | ≈ -23 km/h | Ahn & Cassidy 2002 [V, derived] |
| Bicycle stop-and-go | ≈ -5.4 km/h (1.5 m/s) | bicycle experiment, pass 1 [V] |

---

## 5. Junction and pedestrian primaries

### 5.1 Pedestrian free speed and fundamental diagram [V]

Source: Weidmann (1993), *Transporttechnik der Fussgänger*, IVT ETH Zürich,
Schriftenreihe 90.

- Mean free walking speed **1.34 m/s** (52 sources; range 0.97-1.65).
  **SD 0.26 m/s** (17 values, 12 sources).
- Men ≈ 1.41 m/s, women ≈ 1.27 m/s (+10.9%).
- Age 70: ≈ 72% of mean speed; age 80: ≈ 50%.
- Trip purpose: commuting 1.49, business 1.61, shopping 1.16, leisure 1.10 m/s.
- Gradient: uphill 5/10/15% → 1.29/1.19/1.07 m/s; downhill → 1.38/1.40/1.40.
- Stairs (horizontal speed): up 0.610 m/s, down 0.694 m/s.
- Kladek speed-density relation (form confirmed in arXiv 1512.01426):
  `v = 1.34 * (1 - exp(-1.913 * (1/ρ - 1/5.4)))`, ρ in persons/m².
- **Maximum specific flow ≈ 1.23 persons/(m·s) at 1.75 persons/m² and
  0.70 m/s** (level, one direction). Weidmann notes this is lower than many
  literature values (1.4-1.5).
- Stairs: max 0.850 (up) and 0.979 (down) persons/(m·s) at 2.23 persons/m².

Weaknesses (Seyfried et al. 2005, arXiv physics/0506170) [V]: Weidmann's curve
merges 25 studies with different methods and mixes one- and two-directional
flow; some studies saw densities above 5.4/m². Single-file data give
required length `d = 0.36 + 1.06 v` (m).

Culture (Chattaraj, Seyfried, Chakroborty 2009, arXiv 0903.0149) [V]: free
speed is the same in India (1.27 m/s) and Germany (1.24 m/s), but Indian
pedestrians keep less personal space (0.22 m vs 0.36 m) and slow down less
with density. **Correction to pass 5**: regional differences should change
the **space need and density sensitivity**, not mainly the free speed. The
Levine & Norenzayan (1999) data measured lone people in city centres and
mostly reflects pace-of-life, not crowd flow.

### 5.2 Social force vs time-to-collision models [V]

- **Social force** (Helbing & Molnár 1995, arXiv cond-mat/9805244): driving
  term `(v0·e - v)/τ` with τ = 0.5 s; exponential repulsion V0 = 2.1 m²/s²,
  σ = 0.3 m; walls U0 = 10 m²/s², R = 0.2 m; field of view 2φ = 200°,
  weight c = 0.5 outside it; v0 ~ N(1.34, 0.26²) m/s, v_max = 1.3 v0.
  Reproduces lane formation and oscillation at narrow doors.
- **Power law** (Karamouzas, Skinner, Guy 2014, PRL 113, 238701; PDF read):
  `E(τ) = k τ^-2 exp(-τ/τ0)`, **τ0 ≈ 3 s**; force = -∇E. Fit R² = 0.92-0.94 on
  1,146 outdoor and 354 bottleneck trajectories. A distance-based force model
  **does not** reproduce the observed τ dependence. Limitation stated by the
  authors: may miss shock waves in extremely dense crowds; add a short-range
  contact force there.

Decision stays [D]: anticipatory (time-to-collision) steering for
pedestrians near the camera, plus a short-range body-contact term for dense
crowds (stations, events).

### 5.3 Signal capacity values [V]

Source: McTrans (University of Florida, HCS developer) calibration note.

| HCM default | Value |
|---|---|
| Base saturation flow | **1,900 pc/h/ln** |
| Base for areas with population < 250,000 | **1,750 pc/h/ln** |
| Start-up lost time | 2.0 s |
| Extension of effective green | 2.0 s |
| Sneakers per cycle (permitted left) | 2 |

Webster's optimum cycle [V, NIATT manual]: `C0 = (1.5 L + 5) / (1 - Σ V/s)`,
L = total lost time per cycle. Round up to a multiple of 5 s.

### 5.4 Two-way stop gap acceptance [V partly]

- HCM defaults: critical headway **4.1-7.5 s** and follow-up headway
  **2.2-4.0 s** by movement and number of lanes (LTRC 2025 report; TTI
  report shows major left 4.1 s, minor right 6.9 s and minor left 7.5 s for
  four-lane major streets). The two-lane values in pass 1 (4.1 / 6.2 / 6.5 /
  7.1 s; 2.2 / 3.3 / 4.0 / 3.5 s) are consistent with these ranges but I could
  not read the HCM exhibit itself. Status: [V-sec] for the range.
- Adjustments [V]: heavy vehicles +1.0 s (two-lane major) or +2.0 s (four- or
  six-lane) times the heavy-vehicle share; three-leg minor left -0.7 s.
- **Field data differ:** Louisiana (26 low-volume rural intersections, 2025)
  measured critical headways of **7.1-10.1 s** and follow-up **5.9-6.5 s**,
  much higher than HCM. Texas measured major-left 5.0-6.2 s (HCM 4.1).
  Drivers at quiet minor roads accept only larger gaps.

Use [D]: sample critical gaps per driver from a distribution (mean = HCM
value, SD ≈ 0.5-1.0 s), and add a "low-volume caution" term.

### 5.5 Pedestrian signal timing [V]

- US MUTCD: pedestrian clearance time based on **3.5 ft/s (1.07 m/s)** walking
  speed; slower speed may be used by engineering judgment; walk interval
  ≥ 7 s (≥ 4 s if pedestrian volume is low). Research recommends 3.0 ft/s
  where more than 20% of pedestrians are elderly (NYMTC fact sheet).
- The MUTCD 11th edition (December 2023) is now current; I did not read its
  pedestrian section, so the 3.5 ft/s value is from the earlier edition [V]
  and believed unchanged [K].

### 5.6 Max-pressure control [V]

Source: Kouvelas, Lioris, Fayazi, Varaiya (2014), "Max-pressure controller
for stabilizing queues in signalized arterial networks", TRR.

- Link pressure = (own queue / capacity - Σ turn ratio × downstream queue /
  capacity) × saturation flow. Stage pressure = max(0, Σ link pressures).
- Variants: pick the max-pressure stage at fixed intervals (MP1), or split
  the cycle's green in proportion to pressure (MP2).
- Throughput-optimality proof (Varaiya 2013) assumes **unlimited storage** on
  links and known turn ratios. With finite storage, spillback can break the
  guarantee; the authors tested it only on a 4-junction network.
- Test result: MP1 cut total travel time vs fixed-time (14.7 vs 18.2 veh-h
  with infinite storage; 16.5 vs 18.4 with finite storage).

Correction to pass 1: "proven to stabilize queues" is true **only under the
infinite-storage assumption**. In the game it is a good adaptive controller,
not a guarantee against gridlock.

### 5.7 Parking cruising [V]

Source: Shoup (escholarship, summarizing his 2005 book).

- 16 studies (1927-2001): share of traffic cruising **8-74%, average 30%**;
  average search time **3.5-13.9 min, average 8.1 min**.
- Shoup's own caution: old data, not very accurate, and selected where
  cruising was expected (underpriced, crowded downtown curbs). **Not**
  representative of all city traffic.
- The **85% occupancy** threshold comes from Dowling (2019, Seattle): cruising
  time rises fast above 85% curb occupancy. Levy, Martens & Benenson (2013)
  found the sharp rise above 92%. Shoup's own rule is "one or two open spaces
  per block" via demand-based prices.

---

## 6. Demand response: induced demand and the Braess paradox

### 6.1 Fundamental law of road congestion [V]

Source: Duranton & Turner (2011), *American Economic Review* 101(6); NBER
w15376.

- Elasticity of vehicle-km travelled to lane-km: **≈ 1.04 for interstate
  highways** (instrumental-variable estimate); ≈ 0.83-0.89 for other major
  urban roads.
- New traffic after a 10% expansion: commercial traffic 18-28%, more driving
  by residents 11-46%, migration 5-15%, diversion from other roads 0-10%.
- More bus service had no measurable effect on total vehicle-km.
- Conclusion: adding road capacity alone does not relieve congestion.

Consequence [D]: **demand must be elastic** in the game. Trip frequency,
destination choice, departure time, mode, and in the long run where people
and businesses locate, must respond to travel times. If demand is a fixed
origin-destination table, the game will wrongly show that wider roads fix
congestion.

### 6.2 Braess paradox [V-sec]

Source: Wikipedia summary with primary citations (checked).

- Adding a link can make every driver slower at user equilibrium (classic
  example: 65 min → 80 min per driver).
- Real cases: Stuttgart (1969), Seoul Cheonggyecheon expressway removal,
  New York 42nd Street (1990) and Broadway/Times Square (2009), Rouen bridge
  loss (2012), Paris region road removals. Some car trips disappear instead
  of moving to transit.
- Theory: in random networks it is about as likely as not when a random new
  route is added (Steinberg & Zangwill 1983); with linear costs, equilibrium
  can be at most 4/3 worse than optimal (Roughgarden & Tardos).

Consequence [D]: the routing model (selfish, equilibrium-seeking) will
produce Braess effects by itself. This is correct. Combined with elastic
demand (6.1), road removal can reduce traffic in the game, as in real cities.

### 6.3 Wardrop and dynamic assignment [V]

Source: Boyles et al., *Transportation Network Analysis*.

- User equilibrium: all used paths between one origin and destination have
  equal and minimal travel time. System optimum: minimum total travel time;
  it can be better for every driver.
- Dynamic user equilibrium uses **experienced** (not instantaneous) travel
  times and may not exist or be unique. Spillback means one wrong capacity
  can affect the whole network.

This supports the day-to-day learning design in pass 3 (experienced times,
smoothed scores).

---

## 7. Updated model stack [D]

| Layer | Model | Changes in this pass |
|---|---|---|
| Micro longitudinal | IIDM + ACC (c = 0.99) + per-driver type mixture + slow T drift + optional estimation noise | T drift added (Jiang 2014); driver mixture from "Agents" paper; v=0, s<s0 rule |
| Micro lateral | MOBIL with Δa_th = 0.1, Δa_bias = 0.3, p ~ U(0.2, 0.6), b_safe 3-4 | thresholds corrected |
| Meso | LTM with triangular FD derived from the micro model | LTM chosen over CTM |
| Far / district | Reservoir model with district MFD measured from micro/meso runs | new third LOD level |
| Signals | Fixed (Webster), actuated, max-pressure (no gridlock guarantee), perimeter metering | metering added |
| Demand | Elastic: trip rate, destination, departure time, mode, location | elastic demand required |
| Validation | Wave speed 15-23 km/h; discharge headway ≈ 1.9 s (1,750-1,900 pc/h/ln); MFD unimodal with critical speed ≈ 13-19 km/h; concave oscillation growth; no hard-coded capacity drop | new targets |

---

## 8. Correction log for passes 1-5

| Doc / section | Old text | Correct value | Source |
|---|---|---|---|
| 00 §2.2 | City set T = 1.0, a = 1.0, b = 1.5 [K] | Not verified. Use the verified sets in §1.2 here | §1.2 |
| 00 §3.2, 03 §6 | MOBIL a_thr = 0.2, a_bias = 0.2, p 0-0.5 | Paper: Δa_th = 0.1, Δa_bias = 0.3, p 0-1 (realistic 0.2-1) | MOBIL 2007 [V] |
| 00 §5.1 | Power law form [K] | Now [V]: E = k τ^-2 exp(-τ/τ0), τ0 ≈ 3 s | KSG 2014 |
| 00 §5.2 | Max specific flow ≈ 1.2-1.3 at 1.75-2 p/m² | 1.23 p/(m·s) at 1.75 p/m², 0.70 m/s | Weidmann [V] |
| 00 §4.3 | Max-pressure "proven to stabilize queues" | Only with unlimited link storage | Kouvelas et al. [V] |
| 00 §4.2 | Saturation flow 1,900 [K] | 1,900 [V]; 1,750 for population < 250,000 | McTrans [V] |
| 00 §9 | Stop-and-go waves 15-20 km/h [K] | Motorway 15-20 [V]; urban ≈ 23 km/h [V] | §4.7 |
| 01 §4.2 | "85% occupancy, the Shoup rule" | 85% is Dowling 2019 (Seattle); Shoup: 1-2 free spaces per block | Shoup [V] |
| 01 §2.1 | Wikipedia IDM example T = 1.5 s | Original paper T = 1.6 s | IDM 2000 [V] |
| 01 §2.2 | IIDM [K] | [V]; add rule dv/dt = 0 if v = 0 and s < s0 | arXiv 2607.27371 |
| 03 §6 | Pedestrian v0 N(1.34, 0.26) [K] | [V] | Weidmann, Helbing & Molnár |
| 04 §10.1 | Region walking-speed factor 0.85-1.10 | Free speed differs little across cultures in controlled tests; vary space need and density sensitivity instead; keep a small pace factor only | Chattaraj et al. [V] |
| 04 §5.1 | — | Note: low-volume rural critical gaps can be 7-10 s (Louisiana) | LTRC 2025 [V] |
| All | Capacity drop not specified | Do not hard-code; emergent 0-6% | §4.6 |

## 9. Remaining [K] items after this pass

- Lighthill-Whitham (1955) and Richards (1956) originals (described via CTM/LTM papers).
- HCM 7th edition exhibits (values verified through HCS/McTrans and state reports, not the manual).
- MUTCD 11th edition pedestrian section.
- TCQSM 4th edition rail chapter (text not online).
- Yperman (2006) original LTM thesis (described via the 2014 continuous formulation).
- Varaiya (2013) original proof (described via Kouvelas et al. 2014).

## 10. Sources (all read in this pass)

- IDM: https://arxiv.org/pdf/cond-mat/0002177v1
- IIDM cases v ≤ v0 (Treiber & Kesting 2014): https://arxiv.org/pdf/1408.5498
- IIDM all cases: https://arxiv.org/html/2607.27371
- MOBIL (TRR 2007): http://www.akesting.de/download/MOBIL_TRR_2007.pdf
- Agents for Traffic Simulation: https://arxiv.org/pdf/0805.0300
- Open-source microscopic traffic simulator: https://arxiv.org/pdf/1012.4913
- IDM info and demo values: https://traffic-simulation.de/info/info_IDM.html
- MOBIL textbook table (IISc lecture): https://cistup.iisc.ac.in/tarun/CE_269/Lecture_5.pdf
- Human Driver Model: https://arxiv.org/pdf/cond-mat/0404736
- Newell's model: https://en.wikipedia.org/wiki/Newell%27s_car-following_model
- Ahn & Cassidy (Newell verification): https://escholarship.org/content/qt8685r9ks/qt8685r9ks.pdf
- SUMO car-following: https://sumo.dlr.de/docs/Car-Following-Models/index.html
- Cell Transmission Model: https://escholarship.org/content/qt0b6612tk/qt0b6612tk.pdf
- Link Transmission Model: https://arxiv.org/pdf/1405.7080
- Transportation Network Analysis (BPR, Wardrop, DTA): https://arxiv.org/pdf/2502.05182
- Geroliminis & Daganzo 2008 (MFD): https://escholarship.org/content/qt1b07t4q7/qt1b07t4q7.pdf
- Geroliminis & Sun 2011: https://infoscience.epfl.ch/record/164217/files/Gerol.Sun2011.pdf
- Loder et al. 2019: https://pmc.ncbi.nlm.nih.gov/articles/PMC6841661
- 3D-MFD (buses): https://infoscience.epfl.ch/record/199625/files/NG_NZ_KA_2014.pdf
- Daganzo, gridlock control: https://escholarship.org/content/qt7w6232wq/qt7w6232wq.pdf
- Sugiyama et al. 2008: https://ir.library.osaka-u.ac.jp/repo/ouka/all/93262/NewJPhys_10_033001.pdf
- Tadaki et al. 2013: https://ir.library.osaka-u.ac.jp/repo/ouka/all/93261/NewJPhys_15_103034.pdf
- Stern et al. 2018: https://arxiv.org/pdf/1705.01693
- Jiang et al. 2014: https://arxiv.org/pdf/1402.2254
- Stylized facts / three-phase: https://arxiv.org/pdf/1004.5545
- Hall & Agyemang-Duah 1991: https://onlinepubs.trb.org/Onlinepubs/trr/1991/1320/1320-012.pdf
- Anderson & Davis 2020: https://faculty.haas.berkeley.edu/ldavis/Anderson%20and%20Davis%20JPubec%202020.pdf
- Weidmann 1993: https://www.asim.uni-wuppertal.de/fileadmin/bauing/asim/Datenbank/Data_from_literature/Fundamental_Diagrams/weidmann-1993_01.pdf
- Kladek formula: https://arxiv.org/pdf/1512.01426
- Seyfried et al. 2005: https://arxiv.org/pdf/physics/0506170
- Pedestrian FD across cultures: https://arxiv.org/pdf/0903.0149
- Social force model: https://arxiv.org/pdf/cond-mat/9805244
- Power law (KSG 2014): https://motion.cs.umn.edu/PowerLaw/KSG-PowerLaw.pdf
- HCM signal defaults (McTrans): https://mctrans.ce.ufl.edu/calibrating-driver-behavior-at-signalized-intersections/
- Webster cycle (NIATT): https://www.webpages.uidaho.edu/niatt_labmanual/Chapters/signaltimingdesign/theoryandconcepts/CycleLengthDetermination.htm
- TWSC field values (LTRC 2025): https://www.ltrc.la.gov/pdf/2025/FR_715.pdf
- TWSC field values (TTI): https://static.tti.tamu.edu/tti.tamu.edu/documents/0-5424-1.pdf
- MUTCD pedestrian timing (NYMTC): https://www.nymtc.org/portals/0/pdf/Transportation%20Safety/NYSAMPO%20TrafficSignalTimingFactSheet_2012.pdf
- Max-pressure (Kouvelas et al.): https://connected-corridors.berkeley.edu/sites/default/files/Max-Pressure%20Controller%20for%20Stabilizing%20Queues%20in%20Signalized%20Arterial%20Networks.pdf
- Shoup, cruising: https://escholarship.org/content/qt0xc27671/qt0xc27671.pdf
- Duranton & Turner: https://www.nber.org/papers/w15376.pdf
- Braess paradox: https://en.wikipedia.org/wiki/Braess%27s_paradox
