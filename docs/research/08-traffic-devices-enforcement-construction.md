# Research Pass 9: Traffic Control Devices, Speed Limits, Enforcement and Construction

Status: pass 9. Date: 2026-12-20.
Tags: **[V]** read in the cited source in this pass, **[V-sec]** read in a
reliable secondary source, **[K]** not verified, **[D]** design proposal.

Earlier passes already cover signals (00, 03, 05), roundabout gap values
(01, 06), two-way stop gaps (05) and zebra / courtesy crossings (06). This
pass adds the other devices, speed limits, enforcement and (preliminary)
work zones.

---

## 1. How devices go into the model [D]

Every device changes one or more of these model inputs. A device must not
use a special-case script; it sets data that the normal models read.

| Model input | Devices that change it |
|---|---|
| Desired speed v0 on a link section | speed limits, humps, tables, cushions, chicanes, narrowing, cameras, work zones |
| Local speed cap at a point (vertical deflection) | hump, table, cushion, raised crossing |
| Right of way at a node | stop, yield, all-way stop, roundabout, signal, level crossing |
| Gap acceptance values | yield vs stop, roundabout type |
| Service time at a point | toll booth, ramp meter, ferry ramp |
| Lane count / capacity | work zones, lane drops, zipper merge |
| Route choice cost | modal filters, closures, tolls, work zones (diversion) |
| Driver yield probability to pedestrians | beacons (RRFB, PHB), raised crossings, in-street signs |
| Violation probability | enforcement (cameras, police), device type |

Each vehicle type can react differently (for example, a fire truck straddles
a speed cushion; a bus does not).

---

## 2. Traffic calming [V]

Source: FHWA Traffic Calming ePrimer, modules 3 and 4.

### 2.1 Vertical devices

| Device | Typical shape | Speed at the device | 85th % speed between devices | Notes |
|---|---|---|---|---|
| Speed bump (not a hump) | 1-3 ft (0.3-0.9 m) long, 3-6 in (75-150 mm) high | **≈ 5 mph (8 km/h) or less** | - | parking lots and private roads only; not used on public streets (vehicle damage, loss of control) |
| Speed hump | 12 ft (3.7 m) long (14 ft more common now), 3-4 in (75-100 mm) high | 15-20 mph (24-32 km/h) when crossing | 85th % after installation: most often **27 mph, then 25 mph** (218 humps; measurement point and spacing not stated) | fire truck delay 3-5 s; ambulance with patient up to 10 s; not for bus routes |
| Speed table | 22 ft (6.7 m): 10 ft flat top + 2 × 6 ft ramps; 3-3.5 in high | - | most often **30 mph** (≈ 5 mph higher than humps) | less delay for long vehicles |
| Speed cushion | humps with gaps (example 6-7 ft cushions, 3 ft gaps) | 15-20 mph for cars | higher average than humps | wide vehicles straddle at full speed; suits bus and fire routes |
| Offset speed table | table in one lane, ≥ 50 ft apart | - | 20-30 mph | emergency vehicles go around |
| Raised crosswalk | table form, 3-6 in high | - | 20-30 mph | bus OK if bus speed ≈ 25 mph |

- Spacing: ITE suggests **260-500 ft (80-150 m)** to hold 85th % speed at
  25-30 mph (a target, not a measured result).
- The speed reduction fades by about **0.5-1 mph per 100 ft** beyond the
  ≈ 200 ft approach and exit zones.
- Review fix (pass 9, after a user question): the first version had no
  speed bumps (a different device) and linked the 25-27 mph values to a
  spacing. The source does not state the spacing or where on the street
  the 218 sites were measured. Speed bump values: Iowa State InTrans
  TSIS FAQ and FHWA ePrimer module 3.
- Speed humps: share of vehicles ≥ 10 mph over the limit fell from 14% to
  1% (26 sites).
- **Daily volume on the street** falls: humps -20% on average (187 sites;
  range -72% to increases); tables -20%; traffic circles -29%.

### 2.2 Horizontal devices

| Device | After speed |
|---|---|
| Chicane, 1-lane 1-way | average ≈ 26 mph |
| Chicane, 2-lane 2-way | average ≈ 31-33 mph |
| Neighbourhood traffic circle | 85th % most often 27-28 mph; volume -29% |

### 2.3 Model [D]

- A vertical device = a point speed cap `v_cap(vehicle type)`. The car
  model already brakes for a lower speed ahead (IDM with a virtual "speed
  limit ahead"). Values: hump 25 km/h cars, 15 km/h buses and trucks;
  table 35 km/h; cushion 25 km/h cars, no cap for wide vehicles.
- Speed bump (parking lots, private roads): point cap ≈ 8 km/h for all
  vehicles.
- Between devices the car accelerates again. Calibration test [D]: with
  humps at 80-150 m, the 85th % speed between humps should be ≈ 25-30 mph
  (ITE target); the 218-hump data (most often 25-27 mph) is a second check.
- Each vertical device adds comfort cost (route choice) → ≈ 20% of
  through traffic diverts when an alternative exists.

---

## 3. Signs and right of way

### 3.1 Stop sign behaviour (FHWA-HRT-17-016, SHRP2 naturalistic data, rural high-speed intersections) [V]

| Minimum speed at stop | Share of **all** crossings (n = 396) |
|---|---|
| 0 mph (full stop) | **49.7%** |
| ≤ 3 mph | 65.9% |
| ≤ 6 mph | 82.3% |

- **Pass 11 correction.** The first version used 49.7% as the share of full
  stops with no other traffic. That is wrong. 49.7% is for all crossings, and
  most of these (332 of 411) had cross traffic or a queue. With no other
  traffic the **median minimum speed is 4 mph**, so fewer than half of the
  drivers stop fully. The source gives no exact share for this case.
- With both cross traffic and a queue the median is 0. With only one of the
  two, the medians are 2.5 and 0 mph (the text does not say clearly which is
  which). So some drivers roll also when other traffic is present.
- Town streets (St. Cloud, Minnesota, 4 area types, n = 2,400, with and without
  other traffic): **35% full stop, 52% rolling stop (≤ 5 mph), 13% no stop**
  (> 5 mph) [V, pass 11]. Police near the sign raise full stops.
- Model [D]: with no conflict in sight: full stop p = **0.25**, roll at
  3-6 mph p = **0.55**, faster (6-10 mph) p = **0.20**. This mix gives a median
  of ≈ 4.4 mph (source: 4 mph). With a conflict in sight: the driver gives
  way, and a full stop is the safe default. (Region and enforcement change
  these shares.)

### 3.2 Yield sign [V / K]

- Sight distance design for yield control (AASHTO Case C, TxDOT manual):
  time gap for turning from the minor road: car **8.0 s**, single-unit
  truck 10.0 s, combination truck 12.0 s; +0.5 s (car) / +0.7 s (truck)
  per extra lane crossed for left turns. These are design gaps, not
  behaviour.
- Behaviour [D]: yield approach without a full stop (approach at up to
  ≈ 60% of road speed [K, AASHTO]); same critical gap as stop control
  minus ≈ 0.5-1 s because the driver is already moving [K]. Use the
  TWSC gaps of pass 6 as a base.

### 3.3 All-way stop (HCM, geometry group 1, single lane) [V-sec]

- Base saturation headway by conflict case: 3.9 s (no conflicting
  vehicles) / 4.7 / 5.8 / 7.0 / 9.6 s (all other approaches occupied).
- Adjustments: left turn +0.2 s, right turn -0.6 s, heavy vehicle +1.7 s.
- Move-up time 2.0 s (groups 1-4), 2.3 s (groups 5-6).
- Model [D]: first-arrived first-served at the stop line, with a
  per-driver start-up time so that the headways above emerge. Test: a
  4-leg single-lane all-way stop with a queue on all legs → 7-9.6 s headway
  per approach, thus **≈ 375-525 veh/h per approach** (1,500-2,100 veh/h total).
- Pass 11 correction: the first version said 6-7 s and 500-600 veh/h. This did
  not agree with the HCM table above: 9.6 s gives 3,600 / 9.6 = 375 veh/h.
  Field data: ≈ 525 veh/h per approach with queues on the other legs, ≈ 1,100
  with no conflict (Kyte et al.); total up to ≈ 1,900 (Hebert); Bozeman 2017
  measured lower totals, 400-1,400 (mean ≈ 780-890) [V-sec, Montana State].

---

## 4. Roundabouts (types) [V]

### 4.1 Safety and delay (IIHS summary)

- Conversion from signal or stop: all crashes **-35 to -47%** (US); injury
  crashes **-72 to -80%** (US); Europe and Australia -25 to -87% injury.
- Rural high-speed sites: crashes -62%, injury -85%.
- Delay: -13 to -23% (replacing stops, 3 sites) up to -89% (3 sites); 11
  Kansas sites -65%; stops -52%. Two-lane sites in Bellingham: minor-road
  delay down, total delay **up** 12-22% (major road had to yield).
- Pedestrians: ≈ -75% pedestrian crashes (Europe). Drivers fail to yield to
  pedestrians **2-3 × more often at multilane** than single-lane
  roundabouts.
- Fuel -23 to -34%.

### 4.2 Turbo roundabout (FHWA-SA-20-019)

- Spiral lane markings with lane dividers; drivers choose lane before
  entry and cannot change lane inside.
- Capacity ≈ similar to other multilane roundabouts; Dutch estimate ≈
  **3,500 pc/h total entry** with conflicting flow 1,900-2,100 pc/h.
- Safety: -76% injury crashes (7 Dutch conversions). Raised dividers:
  4% injury crashes vs 7% with paint only (Poland).
- Entry radii 39-50 ft (12-15 m), smaller than US multilane (> 65 ft).

### 4.3 Mini-roundabout [V, pass 11]

FHWA roundabout technical summary: inscribed diameter 45-90 ft (13-27 m),
fully traversable central island, entry design speed 15-20 mph (25-30 km/h),
one entry lane, up to ≈ 15,000 veh/day without a detailed analysis (single-lane
roundabout: ≈ 25,000; two-lane: ≈ 45,000). Model as a roundabout with a
smaller critical gap and trucks driving over the island.

### 4.4 Model [D]

Roundabout type sets: lane rules (turbo = fixed lanes), gap values (pass
6), yield-to-pedestrian rate (multilane lower), entry speed cap (from
geometry: radius → max speed with lateral acceleration ≈ 0.15-0.2 g).

---

## 5. Pedestrian crossing devices [V]

FHWA-HRT-15-043 summary (staged pedestrians unless noted):

| Device | Driver yield rate |
|---|---|
| Marked crosswalk only (Michigan) | 20% |
| In-street "yield to pedestrians" gateway signs | 80% |
| Gateway signs + RRFB | 85% |
| RRFB (many studies) | **35-98%**, typical ≈ 60-85% |
| RRFB, FHWA open-road study | ≈ 59% day (circular beacon 63%); activation → 3.68 × odds of yielding |
| Pedestrian hybrid beacon (PHB / HAWK) | **96%** mean, 87-100% by site (20 sites in Tucson and Austin, 1,149 activations; FHWA-HRT-16-040) [V, pass 11] |

Model [D]: add `+device` terms to the yield logit from pass 7 §2.2:
RRFB active ≈ +1.3 on the log-odds scale (≈ × 3.7 odds); PHB → treat as a
signal (stop on solid red).

---

## 6. Speed limits [V]

### 6.1 Effect of the posted limit on actual speed

- **Signed-only 20 mph** (UK DfT 2018, 12 schemes, > 700 km): median speed
  -0.7 mph (residential), -0.9 mph (city centre); 85th % -1.1 / -1.6 mph.
  Drivers under 20 mph after: **47% residential, 65% city centre**; under
  24 mph: 70% / 85%. Journey time +3% / +5%.
- **General rule (ITF 2018, from many studies):** a limit cut of 20 km/h
  lowers mean speed by ≈ **8 km/h**; a rise of 20 km/h raises mean speed by
  ≈ **3 km/h**. Actual speed follows the limit only partly; road design
  sets most of it.

### 6.2 Speed and crashes (Elvik 2009 power model, via ITF 2018) [V-sec]

| Severity | Exponent, rural / motorway | Exponent, urban |
|---|---|---|
| Fatal crashes | 4.1 | 2.6 |
| Serious injury crashes | 2.6 | 1.5 |
| Slight injury crashes | 1.1 | 1.0 |

`crashes_after / crashes_before = (v_after / v_before)^exponent`.
Pedestrian fatality risk: 30 → 40 km/h ≈ doubles; at 50 km/h ≈ 4-5 × the
risk at 30 km/h.

### 6.3 Model [D]

- Driver desired speed: `v0 = f(road design speed, limit, enforcement)`:
  ```
  v0_mean = v_design - k_limit × (v_design - v_limit)
  k_limit ≈ 0.4 for a cut, ≈ 0.15 for a rise (from 8/20 and 3/20)
  ```
  plus the driver spread from pass 7 (× N(1.0, 0.1)). Design speed comes
  from geometry (lane width, curvature, sight lines, devices).
- Signed-only cut with no design change → small speed change (UK 20 mph).
  Player must add design changes (humps, narrowing) for a large change.
- Crash and injury outputs use the power model per link and the pedestrian
  risk curve.

---

## 7. Enforcement [V / D]

### 7.1 Speed cameras (Cochrane review, 35 studies) [V]

| Outcome near camera sites | Change |
|---|---|
| Average speed | -1 to -15% |
| Share of vehicles speeding | -14 to -65% (most -10 to -35%) |
| All crashes | -8 to -49% (most -14 to -25%) |
| Fatal + serious crashes | -11 to -44% |
| Wider area, fatal + serious | -17 to -58% (most -30 to -40%) |

### 7.2 Model [D]

- Enforcement level E (0-1) per area or point. Fixed camera: local speed
  cap at the camera (drivers slow ≈ 200 m before, speed up after: "kangaroo
  effect" [K]). Average-speed (section) camera: cap over the whole section.
- Violation probability for speeding, red light, rolling stop, illegal
  parking (pass 7 curb data: ≈ 40% illegal when no space) falls with E.
- Mobile police: a temporary area effect that fades over days to weeks
  after removal [K].
- Budget cost for the player; fines as income (optional).

---

### 7.3 Red-light cameras (Campbell review, 2020) [V, pass 11]

| Outcome | Change (95% interval) |
|---|---|
| Right-angle crashes | -24% (-45 to -10%) |
| Right-angle injury crashes | -29% (-42 to -14%) |
| Rear-end crashes | **+19%** (+9 to +31%) |
| All crashes | -2% (-9 to +7%): not significant |
| Red-light violations | one study: -61% (-70 to -50%) |

Model [D]: a camera lowers the red-running share and raises the share of
drivers who brake hard at yellow. The net effect on all crashes is about zero.

---

## 8. Toll collection [V]

| Lane type | Capacity (veh/h/lane) | Source |
|---|---|---|
| Manual, staffed, change and receipts | 350 | TxDOT/CTR 1322-2 table (design value) |
| Manual, simple flat toll (measured, Virginia 1991) | **650-705** (service time 5.1-5.5 s) | VTRC 91-R8 |
| Exact change / coin machine | 500 (design); 665-745 measured | CTR / VTRC |
| ETC lane in a plaza (with barrier) | ≈ 1,000-1,200 | CTR, VTRC literature |
| ETC at highway speed (express / open road) | ≈ 1,800 (≈ normal lane capacity) | CTR |
| Trucks at manual booths | 12.9-14.9 s → ≈ 2.7 car equivalents | VTRC |

Model [D]: a toll booth = a stop point with service time from a
distribution (manual: mean ≈ 5.3 s flat fare to ≈ 10 s with change; trucks
× 2.7); capacity = 3600 / mean service time. Open-road tolling has no stop.
A barrier (gate) adds ≈ 0.5-1 s reaction delay.

---

## 9. Motorway management devices [V]

### 9.1 Ramp meters (Minnesota 2000 shutdown study)

Meters OFF vs ON (Twin Cities, 8 weeks):
- Freeway throughput (peak VMT) **-14%**, volume -9%.
- Freeway speed -7 mph (peak period), -18 mph (peak hour); travel time
  +22%; reliability 91% worse.
- Crashes **+26%** (rear-end +15%, sideswipe +200%).
- Ramp wait with meters ≈ 2.3 min/vehicle.
- After the study: meters run fewer hours and switch to green faster (ramp
  wait limits) [V; the "4 min max wait" value is K].

Model [D]: ramp meter = signal on the ramp (one car per green, 4-15 s
cycle) controlled by mainline occupancy (ALINEA-type rule [K]); max ramp
queue → release.

### 9.2 Variable mandatory speed limits (M25 controlled motorway, TRL PPR033)

- Injury crashes **-10 to -12%** (two evaluations); with queue protection
  ≈ -30% (initial estimate).
- 5-hour peak throughput +1.5-2.5% per year early on; peak hour -1% per
  year; morning shockwaves 7 → 5; no benefit once demand far exceeds
  capacity.
- Share above the limit: 50 mph setting 31-38%; 60 mph setting 21-28%.
- Caveat in the source: no control site, so benefit is not proven.

Model [D]: VSL lowers v0 upstream of a jam or at high occupancy; it should
reduce stop-and-go waves (fits the IIDM / drift model). Effect on capacity:
small. Compliance from the table above.

### 9.3 Zipper (late) merge (MnDOT)

- Queue length **-40 to -50%** (because both lanes are used); no change in
  travel time through the zone.
- Drivers prefer early merge; message signs increase late-merge use most at
  1,200-2,000 ft before the taper (Iowa pooled fund study).

Model [D]: lane-closure rule per work zone: "early merge" (MOBIL bias to
leave the closing lane far upstream) or "zipper" (no bias until the taper,
then alternate). Same capacity, shorter queue length for zipper.

---

## 10. Network devices

### 10.1 Modal filters / low traffic neighbourhoods (Thomas & Aldred 2024) [V]

46 London LTNs (2020-21), 587 count points:

| Road | Mean change | Median change |
|---|---|---|
| Inside LTN | **-47.8%** | -33.3% |
| Boundary roads | -1.7% | +1.2% |

Inside traffic falls strongly, boundary roads change little on average
(sites vary). This means much of the traffic **disappears** (trip and mode
changes), not only diverts. Model consequence: demand must be elastic
(pass 6 decision); a fixed OD matrix would wrongly load the boundary roads.

### 10.2 Diverging diamond interchange [V-sec]

Crossover signals run **2 phases** (conventional diamond up to 6-8 phases);
fewer conflict points (WSDOT). No numbers verified in this pass. Model:
the junction tool must allow the two crossovers (vehicles drive on the
other side between them) → handedness-neutral geometry (pass 5) covers it.

### 10.3 Level crossings (MUTCD 2003, Part 8D) [V]

Pass 11: the times below are the same in Indiana's edition of the 11th MUTCD
(Part 8, current rules) [V-sec for the federal text].

- Flashing lights at least **20 s** before the train arrives.
- Gate descent starts ≥ 3 s after lights start; gate horizontal ≥ 5 s
  before the train; gate up in ≤ 12 s after the train clears.
- Lights flash 35-65 times per minute.

Closure time model [D]:
`closure = 20 s (warning) + (train_length + crossing_width) / v_train + ≈ 12 s`.
Example: 3 km freight train at 30 km/h → 20 + 360 + 12 ≈ 6.5 min. Nearby
signals need rail pre-emption (clear the tracks first).

---

## 11. Construction and work zones (preliminary) [V / K]

### 11.1 Capacity

- HCM 6th work zone queue discharge rate (freeway, pc/h/ln):
  ```
  QDR = 2093 - 154·LCSI - 194·f_Br - 179·f_AT + 9·f_LAT - 59·f_DN
  LCSI = 1 / (OR × N_open)   (OR = open lanes / normal lanes)
  f_Br = 1 soft barrier (cones), 0 hard; f_AT = 1 rural; f_LAT = 0-12 ft; f_DN = 1 night
  capacity = QDR / (1 - α), default α = 13.4% (pre-breakdown capacity)
  ```
- Work zone speed: `FFS_wz = 9.95 + 33.49·f_sr + 0.53·SL_wz - 5.6·LCSI -
  3.84·f_Br - 1.71·f_DN - 8.7·TRD` (mph).
- Field check (Iowa): real QDR and capacity often **much lower** than HCM
  (example 893 vs 1,848 pc/h/ln); capacity drop 1.5-46%. Iowa planning
  thresholds: shoulder work with cones ≈ 1,737; lane closure ≈ 1,488
  pc/h/ln.
- FHWA defaults: short-term freeway work zone 1,200-1,600 pc/h/ln;
  long-term 1,350-1,500; **urban arterial 600, rural arterial 400** per
  open lane. Bad weather -1 to -22%.

### 11.2 Driver response

- Diversion with good delay information ≈ 10% (rural freeway); Texas
  average 10% (1-28%). D.C.: mainline volume -52% average (3-90%), from
  diversion + fewer trips + congestion.
- Work zones are a known share of US congestion (≈ 10% [K, FHWA
  estimate]).

### 11.3 Game model (to build on later) [D]

- A construction project = a timed object with: closed lanes / sidewalks /
  tracks, a work-zone speed limit, a barrier type, day or night work,
  construction vehicle trips (trucks in and out), and a duration.
- Effects through existing inputs: lane count, v0 (work zone speed model),
  capacity (micro model gives it; check against QDR values), merge type
  (early / zipper), detour routes, transit diversions.
- Player choices: night work (lower capacity effect, higher cost), full
  closure for a short time vs partial closure for a long time, detour
  signs (raise diversion), public information (raise diversion to ≈ 10%+).
- Utility works (water, power) and building sites also block curb lanes and
  sidewalks; same object.
- Safety [V, pass 11]: a meta-analysis (Theofilatos et al.) finds that crashes
  rise with work zone length (coefficient ≈ 0.85). The effect of duration is
  not significant after a correction for publication bias. USA 2022: 891
  deaths in work zones; 21% of the fatal crashes were rear-end collisions.
- Open items for later: work zone duration data
  by project type, pedestrian detours, transit bridging buses, cost data.

---

## 12. Remaining open items

1. Mini-roundabout capacity equation (sizes and daily volume closed in pass 11).
2. (Closed in pass 11.) PHB yield rate.
3. Ramp meter wait limits and ALINEA gain (update interval is usually 40 s).
4. Kangaroo effect size, enforcement decay (red-light cameras closed in pass 11).
5. DDI capacity and safety numbers.
6. Work zone duration statistics by project type.

## 13. Sources (read in this pass)

- FHWA Traffic Calming ePrimer, module 3: https://highways.dot.gov/safety/speed-management/traffic-calming-eprimer/module-3-part-2
- Iowa State InTrans TSIS FAQ, speed humps vs speed bumps: https://www.intrans.iastate.edu/wp-content/uploads/2019/11/TSIS_faq9l.pdf
- FHWA Traffic Calming ePrimer, module 4: https://highways.dot.gov/safety/speed-management/traffic-calming-eprimer/module-4-effects-traffic-calming-measures-motor
- FHWA-HRT-17-016, stop behaviour (SHRP2): https://www.fhwa.dot.gov/publications/research/safety/17016/004.cfm
- HCM all-way stop method (NCHRP 08-135 guidebook): https://nchrp-08-135.github.io/Guidebook/HCMawsc.html
- TxDOT, yield control sight distance: https://www.txdot.gov/manuals/des/rdw/chapter-13--intersections/13-5-intersection-sight-distance/13-5-3-case-c-intersections-with-yield-control-on-.html
- IIHS roundabouts: https://www.iihs.org/topics/roundabouts
- FHWA-SA-20-019, turbo roundabouts: https://highways.dot.gov/sites/fhwa.dot.gov/files/2022-06/fhwasa20019_0.pdf
- FHWA-HRT-15-043, pedestrian crossing treatments: https://www.fhwa.dot.gov/publications/research/safety/15043/007.cfm
- DfT 20 mph headline report (2018): https://assets.publishing.service.gov.uk/media/5bf2bab940f0b6078acc6f4d/20mph-headline-report.pdf
- ITF 2018, speed and crash risk: https://www.itf-oecd.org/sites/default/files/docs/speed-crash-risk.pdf
- Cochrane review, speed cameras: https://www.cochrane.org/CD004607
- CTR 1322-2, electronic toll collection: https://library.ctr.utexas.edu/digitized/texasarchive/phase2/1322-2.pdf
- VTRC 91-R8, toll booth capacity: https://vtrc.virginia.gov/media/vtrc/vtrc-pdf/vtrc-pdf/91-r8.pdf
- MnDOT ramp meter study, executive summary: https://www.dot.state.mn.us/rampmeter/pdf/finalreport/execsumm.pdf
- TRL PPR033, M25 controlled motorway: https://trl.co.uk/uploads/trl/documents/PPR033.pdf
- MnDOT zipper merge: https://www.dot.state.mn.us/trafficeng/workzone/doc/When-latemerge-zipper.pdf
- Iowa pooled fund, zipper merge: https://publications.iowa.gov/52208/2/TPF-5_438__improving_effectiveness_zipper_merge_tech_brief.pdf
- Thomas & Aldred 2024, London LTNs: https://westminsterresearch.westminster.ac.uk/download/74b26baccb2dbc0d26f1ca1773b3cdcd08402ef0e79fae1908f79d77c2cb7653/6168872/1-s2.0-S2213624X23001785-main.pdf
- WSDOT, diverging diamond: https://wsdot.wa.gov/travel/traffic-safety-methods/diverging-diamond-interchange
- MUTCD 2003, Part 8D: https://mutcd.fhwa.dot.gov/htm/2003/part8/part8d.htm
- Iowa, HCM work zone capacity: https://publications.iowa.gov/34060/1/adjustment_factors_for_HCM_freeway_wz_capacity_w_cvr.pdf
- FHWA work zone analysis guide: https://ops.fhwa.dot.gov/publications/fhwahop12009/sec4.htm
