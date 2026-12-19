# Research Pass 4: Signals, Weather, Behaviour, and Consistency Check

Status: pass 4 (last pass of this round). Date: 2026-12-19.
Tags: **[V]** verified in a source this pass, **[K]** standard literature value
not re-read, **[D]** design proposal.

## 1. Signal change intervals [V]

Source: ITE kinematic formula, University of Idaho NIATT signal timing manual.

```
Y + R = t + V / (2a + 2*G*g) + (W + L) / V
```

| Symbol | Value |
|---|---|
| t, perception-reaction time | 1.0 s |
| a, deceleration | 10 ft/s² (3.05 m/s²) |
| g | 32.2 ft/s² (9.81 m/s²) |
| G | grade, decimal; negative for downhill |
| L | 20 ft (6.1 m) passenger car |
| V | 85th percentile approach speed or speed limit |
| W | stop line to far edge of last conflicting lane |

Typical yellow: 3.2 s (25-35 mph), 4.0 s (40-55 mph), 5.0 s (> 55 mph).
All-red: 0.5-2.0 s.

Driver decision at yellow (dilemma zone) [D]:

- Compute the stopping distance `d_stop = v*t + v^2 / (2 * b_stop)` with
  b_stop sampled per driver (2.5-4.0 m/s²).
- If the distance to stop line > d_stop: stop.
- Else if the vehicle can clear before red: go.
- Else: a small share of drivers run the red. This share is the red-light
  violation rate. It can be a "safety" stat for the player.

Stopping in the micro model: put a virtual stopped leader (v = 0) at the stop
line. IIDM then brakes smoothly.

## 2. Weather [V]

Source: FHWA, *Empirical Studies on Traffic Flow in Inclement Weather*.

| Condition | Free-flow speed | Speed at capacity | Capacity |
|---|---|---|---|
| Light rain | -2% to -3.6% | -8% to -10% | -10% to -11% |
| Rain (≈ 1.6 cm/h) | -6% to -9% | -8% to -14% | -10% to -11% |
| Light snow | -5% to -16% | -5% to -16% | -12% to -20% |
| Snow (≈ 0.3 cm/h) | -5% to -19% | -5% to -19% | -12% to -20% (no separate value) |
| Low visibility | factor 0.82-0.94 | | factor 0.80-0.90 |

Implementation [D]:

- Micro: multiply v0 by the free-flow factor. Increase T so that the emergent
  capacity falls by the table value (capacity ≈ 1 / (T + l_eff / v)). Reduce
  b and b_safe on snow (lower friction).
- Meso: scale the fundamental diagram directly with the table values.
- Pedestrians and cyclists: weather mainly changes **mode choice**, not
  speed. Add a weather term to the utility of walk, bike and e-scooter.

## 3. Pedestrian red-light violations [V]

Source: Suzhou study, ≈ 4,589 pedestrians, 16 intersections (PMC9654891).

- Overall violation rate ≈ **19%**.
- Most violations happen in the **first 10 s** of waiting.
- After 20 s of waiting, violation probability ≈ 20% (red 40-80 s), ≈ 30%
  (red 80-100 s), ≈ 40% (red 100-150 s).
- Maximum tolerated wait (all have crossed): ≈ 40 s at one-stage crossings,
  60 s mid-block, 80 s with a refuge island.
- Violation rate correlates with red time (r = 0.67), crosswalk type
  (r = 0.79), crossing distance (r = 0.57), traffic volume (r = 0.55).

Model [D]: each waiting pedestrian has a hazard rate h(t) that is high in the
first seconds and rises again with long waits. Pedestrians only cross on red
if there is a vehicle gap ≥ critical gap (pass 2, Section 3.2). Rates are
culture-dependent: expose a city setting. Long pedestrian red times then
give a visible cost to the player.

## 4. Delivery vehicles and double parking [D]

The fetch of the main source failed in this pass. Design from first principles:

- A delivery vehicle stops at the curb if a loading zone is free. Otherwise
  it stops in the travel lane (double parking) for a dwell time sampled
  from a distribution: deliveries median ≈ 10 min, 81% ≤ 30 min; service vehicles median ≈ 25 min, 27% ≥ 1 h [V pass 7, Seattle curb study]. If no legal space, ≈ 40% park illegally.
- A stopped vehicle in a lane is an obstacle with v = 0. Followers must
  change lane (mandatory change) or wait. This reduces capacity in a natural
  way. No special capacity factor is needed in micro.
- Meso: reduce link capacity by one lane for the dwell time.
- Game lever: loading zones and delivery time windows.

## 5. Consistency check across all passes

| Check | Result |
|---|---|
| IDM vs IIDM vs ACC | Use **ACC blend on IIDM** (pass 2). Baseline Section 2 is superseded on this point |
| Default T | Baseline 1.0 s and ACC paper 1.5 s. **Decision [D]: city T = 1.2 s mean**, calibrate to 1.9 s discharge headway. **Pass 7: changed to T 1.0 s, a 1.5-1.8 m/s² after calibration (see 06 §2.9)** |
| Step size | Baseline 0.2-0.5 s; pass 2 0.25 s; MOSS uses 1 s. **Keep 0.25 s for micro** because our junction logic needs it |
| Pedestrian critical gap | Baseline said 4-6 s; HCM gives `L / S_p + 3.0 s` (pass 7). Use the formula with the pedestrian's own speed. It gives ≈ 8.2 s for a 7 m crossing at 1.34 m/s, ≈ 9.5 s at the 1.07 m/s design speed (pass 7 fix: was "≈ 6 s", then "≈ 7.2 s" with t_s = 2 s) |
| Bicycle speed | Experiment 4 m/s; urban 15-20 km/h; e-scooter 15.4 km/h. Consistent. Use a per-type distribution |
| Rail headway | TCQSM 3rd ed. [V]: ≈ 30 trains/h fixed block. CBTC value still [K]. **Open** |
| Value of time | Pass 3 multipliers [V]. Transfer penalty still [K]. **Open** |
| HCM 7th ed. | Not read directly. HCM 6th ed. values used. HCM 7th ed. (2022) mainly adds new chapters; core signal and roundabout equations are believed unchanged [K]. **Open** |

## 6. Parameter registry (first version)

**Superseded in part by pass 6 (`05-flow-theory-and-primary-sources.md`, Sections 7-8).**

All defaults in one place. The code must read these from a data file, not
hard-code them.

| Agent | Parameter | Default | Source |
|---|---|---|---|
| Car | v0 | speed limit x N(1.0, 0.1) | [D] |
| Car | T | driver-type mixture (pass 6 §1.2) + slow drift 0.5-1.9 s | [D] from [V] (pass 6) |
| Car | s0 | 2 m | [V] |
| Car | a | by driver type: 1.0 / 1.4 / 2.0 m/s² | [V] (pass 6) |
| Car | b | 2.0 m/s² | [V] |
| Car | c (coolness) | 0.99 | [V] |
| Car | MOBIL p | U(0.2, 0.6) | [D] from [V] (pass 6; paper range 0-1) |
| Car | b_safe | 3-4 m/s² | [V] (paper 4; textbook 2) |
| Car | a_thr | 0.1 m/s²; keep-side bias 0.3 m/s² | [V] (pass 6 correction) |
| Car | max decel | 9 m/s² | [V] |
| Truck | v0 / T / s0 / a / b | 85 km/h / 2.0 s / 4 m / 0.7 / 2.0 | [V] |
| Bus | dwell per boarding (smart card) | 2.75 s (TCQSM default; LA measured 2.7 s) | [V] |
| Bus | dwell per alighting (rear door) | 0.5-1.6 s | [V] |
| Bus | door open+close | 2-5 s | [V] |
| Pedestrian | v0 | N(1.34, 0.26) m/s | [V] (pass 6) |
| Pedestrian | jam density | 5.4 p/m² | [V] (pass 6) |
| Cyclist | v0 | 15-20 km/h (e-bike 20-25) | [K] |
| Cyclist | a / max decel | 1.0-1.5 / 6 m/s² | [D] / [V] |
| E-scooter | v0 | N(15.4, 3.9) km/h | [V] |
| Car passing cyclist | lateral clearance | N(1.84, 0.48) m | [V] |
| Rail | operating margin | 20 s | [V] |
| Rail | door flow | 1.1-1.5 s/passenger/door stream | [V] |
| Signal | yellow | ITE formula | [V] |
| Junction | ped yield rate (US) | 0.40 | [V] |
| Ped | red violation base | 0.19 (Suzhou, China; region-dependent) | [V] |

## 7. What to do next

Research is now enough to start the code. Next steps [D]:

1. Build the lane graph and the micro core (IIDM + ACC + ballistic update)
   with a headless test harness.
2. Measure the emergent fundamental diagram. Tune T.
3. Add MOBIL and junction conflict areas. Test the "no gridlock" target.
4. Then add pedestrians, cyclists, transit, meso layer.

Open research items: TCQSM 4th ed. rail values, CBTC headways, transfer
penalty, HCM 7th ed. confirmation, delivery dwell times.

## 8. Sources

- ITE change interval, NIATT: https://www.webpages.uidaho.edu/niatt_labmanual/Chapters/signaltimingdesign/professionalpractice/IntergreenTime.htm
- NCHRP 03-95 (yellow and all-red): https://onlinepubs.trb.org/onlinepubs/nchrp/docs/NCHRP03-95_FR.pdf
- FHWA weather study: https://ops.fhwa.dot.gov/publications/weatherempirical/sect0.htm
- Pedestrian red-light violations, Suzhou: https://pmc.ncbi.nlm.nih.gov/articles/PMC9654891/
