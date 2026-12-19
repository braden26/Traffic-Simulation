# Research Pass 3: Scale, Demand, Micromobility, Calibration Data

Status: pass 3. Date: 2026-12-19. Builds on `00-baseline.md` and
`01-pass2-verification.md`.
Tags: **[V]** verified in a source this pass, **[K]** standard literature value
not re-read, **[D]** design proposal.

## 1. Performance and parallel design

### 1.1 Evidence [V]

Source: MOSS, Tsinghua (arXiv 2405.12520). Open-source C++/CUDA micro simulator.

- Models: **IDM** car-following and a **randomized MOBIL** lane change. This
  is the same model family that we chose. It confirms that IDM + MOBIL works
  at city scale.
- Largest test: **2,464,950 vehicles**. Time for 3,600 steps of 1 s:
  37.7 s (RTX 4090 + 32 CPU threads). CityFlow: 3,806.7 s. MATSim: 395.5 s.
  This is ≈ 95x faster than real time for a 2.5 M vehicle city.
- Default step: 1 s.

Design lessons from MOSS [V]:

1. Each vehicle is an independent unit of work.
2. **Two phases per step**: a *prepare* phase builds a spatial index (per-lane
   linked list sorted by position) and a **read-only copy** of vehicle state.
   An *update* phase computes accelerations from the copy and writes new
   state. No locks are necessary.
3. Keep neighbour lookups cheap with the spatial index.
4. Reduce data copies.

### 1.2 Design for our game [D]

- **Data layout:** struct of arrays (SoA) per lane: position, speed, accel,
  length, driver-parameter index. Vehicles on a lane are kept sorted by
  position. The leader is the next element. No search is needed.
- **Double buffering:** read state N, write state N+1. This gives
  determinism and parallelism with no locks.
- **Job split:** one job per lane batch for car-following; one job for lane
  changes (decide in parallel, apply in a serial pass with conflict check);
  one job per junction for conflict-area reservations.
- **Determinism:** fixed step, fixed iteration order in serial passes, one
  seeded random stream per agent (counter-based RNG such as Philox or
  SplitMix keyed by agent id and tick). Do not use one global RNG in
  parallel code.
- **Budget (first target):** CPU only. Micro for ≈ 20k-50k vehicles in view;
  meso for the rest. GPU path is optional later. MOSS shows the GPU path can
  scale to millions.
- **Step sizes:** micro 0.25 s (accuracy for close following and junctions);
  meso 1-5 s; rail events are scheduled (event-driven), not stepped.

## 2. Demand: mode choice values

### 2.1 Time multipliers [V]

Source: Wardman, Chintakayala & de Jong (2016), *Transportation Research A*
94, 93-111. European meta-analysis, 3,109 valuations, 389 studies.

| Time component | Multiplier of in-vehicle time (urban) | Inter-urban |
|---|---|---|
| Walk time | 1.45 | 1.70 |
| Wait time | 1.50 | 1.76 |
| Headway (service interval) | 0.63 | 0.46 |
| Parking search time | 1.71 | — |
| Congested car time, relative to free-flow car time (the paper found congested time ≈ IVT, so free-flow time is valued lower) | 1.42 | 1.42 |
| GDP elasticity of value of time | ≈ 1.0 | |

Bus users value in-vehicle time ≈ 31% lower than the base group; car and
rail users ≈ 46% higher (this is partly a self-selection effect by income) [V].

### 2.2 Generalized cost [D]

```
GC = VoT * ( IVT_free * k_mode * k_crowd
           + 1.42 * IVT_congested          (car only; review fix: was "+1.42 * congested_extra", which double-counted)
           + 1.45 * walk
           + 1.50 * wait
           + 1.71 * parking_search
           + transfer_penalty * n_transfers )
     + money_cost
```

- VoT (value of time) per citizen: scale with the citizen's income
  (elasticity ≈ 1.0) [V].
- Use **either** the headway term (0.63 × headway, [V]) **or** an explicit wait
  (wait ≈ headway / 2 × 1.50 = 0.75 × headway), not both (review note).
- Wait time for frequent service ≈ headway / 2 [K]. For long headways
  (> ≈ 12 min), people use timetables; cap the wait [K].
- Transfer penalty: ≈ 15 min of IVT per transfer, plus the walk and wait time [V pass 7: Garcia-Martinez et al. 2018 give 15.2-17.7 min].
- Crowding multiplier k_crowd: rises above seated capacity [K].

Mode choice: nested logit. Nests: {car, taxi/ride-hail}, {walk, bike,
e-scooter}, {bus, tram, metro} [D]. The game can expose "car ownership"
as a long-term choice that sets which modes a citizen has.

## 3. Route choice and convergence

### 3.1 Evidence [V]

Source: Nagel & Flötteröd (2009), EPFL report on agent-based traffic
assignment (MATSim theory).

- Each agent keeps **several plans** (routes) with scores.
- Agents switch plans with probability `T(i -> j) = gamma * exp(beta * (S_j - S_i) / 2)`.
  This rule converges to the logit (stochastic user equilibrium) distribution.
  Using the logit formula directly every iteration is worse.
- Scores are smoothed by MSA or by a learning rate alpha.
- Smaller beta: more stable, slower convergence.

### 3.2 Design for a live game [D]

A game has no "iterations". Use **day-to-day learning in real time**:

1. Each citizen keeps 2-4 remembered routes per regular trip (home-work).
2. After each trip, update the route score: `S = (1 - alpha) * S + alpha * experienced_cost`,
   alpha ≈ 0.1-0.3.
3. Before a trip, a citizen re-plans (computes a new best route on the
   current smoothed link times) with a small probability (≈ 5-10% per trip).
   Otherwise they choose between remembered routes with the switching rule
   above.
4. Link travel times used for routing: exponential moving average over the
   last 15-30 game minutes, per time-of-day bin.
5. En-route re-routing only for incidents (blocked link) and only for a share
   of drivers (for example, those with "navigation app").

Effect: traffic spreads over parallel routes. Route flips stay small. No
"everyone jumps to the empty road" oscillation.

## 4. Micromobility: e-scooters [V]

Source: Trondheim field study, n = 204 (PMC9223420).

| Item | Value |
|---|---|
| Mean speed | 15.4 km/h (SD 3.88, range 9-27) |
| Speed on roadway | 17.2 km/h |
| Speed on cycle path | 16.6 km/h |
| Speed on sidewalk | 14.6 km/h |
| Speed in pedestrian zone | 13.5 km/h |
| Where they ride | cycle path 43%, sidewalk 28%, pedestrian zone 22%, road 7% |
| Speed when slowing for others | 12.8 km/h |

Model [D]: use the cyclist model with v0 ~ N(15.4, 3.9) km/h, length 1.2 m,
a ≈ 1.0 m/s². Infrastructure choice: cycle path when present, otherwise a
logit between sidewalk and road that depends on road speed and traffic,
and on local law. Many cities cap shared e-scooters at 20-25 km/h [K].

## 5. Calibration and validation data sets

| Data set | Content | Use for us | Licence |
|---|---|---|---|
| **inD** [V] | 4 unsignalized intersections, Aachen; > 11,500 road users, > 5,000 pedestrians and cyclists; 25 Hz drone video, ≈ 4 cm/pixel | Gap acceptance, turning speeds, pedestrian crossing behaviour | Free for non-commercial research |
| **highD** [K] | German motorways, drone | IDM / MOBIL calibration | Non-commercial |
| **rounD** [K] | Roundabouts, drone | Roundabout gap acceptance | Non-commercial |
| **openDD** [K] | Large roundabout data set (arXiv 2007.08463) | Roundabouts | Check licence |
| **NGSIM** [K] | US freeway and arterial trajectories (older, known noise) | Only with cleaning | Public |
| **HetroD** (2026) [K] | Heterogeneous traffic drone data (arXiv 2602.03447) | Mixed car/bike/ped | Check licence |

Important: we use these data sets only to **derive parameters**. A commercial
game does not ship the data. Check each licence before we use it, because
"non-commercial research" licences can block use in a commercial product.

Calibration rule (from the 2025 IDM review) [V]: calibrate on **gaps**, not on
speeds or accelerations. 1 Hz data is enough. Use ≥ 300 s per trajectory.

## 6. Open items for pass 4

1. Signal timing details (yellow, all-red).
2. Weather effects.
3. Pedestrian red-light violations.
4. Delivery vehicles and double parking.
5. Final consistency check of all parameters.

## 7. Sources

- MOSS: https://arxiv.org/html/2405.12520v1
- LPSim (multi-GPU): https://arxiv.org/html/2406.08496v2
- Wardman, Chintakayala & de Jong (2016): https://eprints.whiterose.ac.uk/104595
- Nagel & Flötteröd (2009): https://infoscience.epfl.ch/record/152368/files/NagFlo09.pdf
- E-scooters in Trondheim: https://pmc.ncbi.nlm.nih.gov/articles/PMC9223420/
- inD data set: https://arxiv.org/pdf/1911.07602
- openDD: https://arxiv.org/pdf/2007.08463
- HetroD: https://arxiv.org/html/2602.03447v1
