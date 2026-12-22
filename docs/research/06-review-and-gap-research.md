# Research Pass 7: Full Review and Gap Research

Status: pass 7. Date: 2026-12-19.
Tags: **[V]** read in the cited source in this pass, **[V-sec]** read in a
reliable secondary source, **[K]** not verified, **[D]** design proposal.

This pass has two parts:

1. A line-by-line review of documents 00-05. Every error found was fixed
   in place in the document, with a note "review fix" or "pass 6/7".
2. New research on the open items that the review and pass 6 listed.

---

## 1. Review: errors found and fixed

| Doc | Error | Fix |
|---|---|---|
| 01 §7 | Roundabout micro gaps "t_c ≈ 4.0 s, t_f ≈ 2.6 s" | The HCM curve `c = A·exp(-B·v_c)` has A = 3600/t_f, B = (t_c - t_f/2)/3600. Single-lane: **t_f ≈ 2.61 s, t_c ≈ 4.98 s**. Multilane (1420, 0.91e-3): t_f ≈ 2.54 s, t_c ≈ 4.55 s |
| 02 §2.2 | Generalized cost added "1.42 × congested_extra" on top of all in-vehicle time (double count) | Car time: `IVT_free + 1.42 × IVT_congested` |
| 02 §2.2 | Wait time (headway/2 × 1.5) and headway term (0.63 × headway) both available | Use one of the two, not both |
| 03 §5 | Pedestrian critical gap "≈ 6 s for a 7 m crossing" | Arithmetic error and wrong start-up time. HCM: `t_c = L/S_p + t_s`, **t_s = 3.0 s**, S_p = 1.07 m/s → 7 m crossing ≈ **9.5 s** (see §2.1) |
| 01 §3.2 | `t_start ≈ 2 s [K]` | HCM default t_s = **3.0 s** [V] |
| 00, 03 | Smart-card boarding 2.7 s | TCQSM default **2.75 s**; 2.7 s is one measured value (Los Angeles) |
| 01 §2.1 | Wikipedia IDM example T = 1.5 s | Original paper: 1.6 s |
| 04 §5.3 | "Vietnam car motorization 43/1,000 because motorcycles…" | The vehicle list mostly excludes two-wheelers; it understates motorization in South-East Asia |
| 04 §7.2 | Mexico City walk share 1% used as data | Survey artifact; do not use as a target |
| 04 §11 | Pedestrian yield base "W/N Europe 0.6-0.8 [K]" | Measured European rates vary from ≈ 4% to ≈ 96% and depend mainly on crossing design (see §2.2) |
| 00 | Many [K] tags that pass 6 verified | Tags changed to [V] with the pass number |

No error changed the main model choices.

---

## 2. Gap research

### 2.1 Pedestrian crossing at unsignalized locations (HCM method) [V]

Source: NCHRP Research Report (NAP 26518), appendix reproducing the HCM
uncontrolled-crossing method.

```
t_c   = L / S_p + t_s                     single pedestrian critical headway
        S_p = 3.5 ft/s (1.07 m/s), t_s = 3.0 s (start-up + end clearance)
N_p   = max( N_c / (W_c / 8.0 ft), 1 )    rows in a pedestrian platoon
t_c,G = t_c + 2 * (N_p - 1)               group critical headway
P(Y_i) = P_d * M_y * (1 - M_y)^(i-1)      prob. that the i-th arriving vehicle yields (one lane)
```

- L = crosswalk length, W_c = crosswalk width, N_c = pedestrians in the
  platoon, M_y = motorist yield rate, P_d = probability of a blocked lane.
- Groups need **2 s more per extra row** of people.

Use [D]: the micro model uses `t_c` per pedestrian (with S_p from the
pedestrian's own speed, not the design speed) and `t_c,G` for groups. The
yield rate M_y comes from the region and the crossing design (§2.2).

### 2.2 Driver yielding: design matters more than region [V]

| Place / study | Yield rate | Notes |
|---|---|---|
| UK zebra crossings (Anciaes et al. 2020, 3 crossings, 192 events) | **88.0%** first vehicle; **96.4%** any vehicle | UCL study |
| UK "courtesy" crossings (no legal priority; 20 sites, 745 events) | 68.9% first; 76.9% any | Stripes + visual narrowing: 96.9%; colour only: 4.3% |
| UK courtesy crossing before/after adding stripes | 20.2% → **96.9%** | design effect |
| Other UK studies cited | 37%; 30% → 62% after 6 months; range 5-97% | |
| Estonia, 16 zebras (Antov et al.) | ≈ 33% ("every third driver") | |
| Sweden (Varhelyi, cited) | 4-30% at zebras | older data |
| Switzerland (cited) | 12% → 32% after a rule change | older data |
| USA, Minnesota (pass 2) | 40.4% | |
| Japan, national (pass 5) | 53.0% (2024) | |

Factors that raise yielding in the UK data [V]: stripes, coloured surface,
visual narrowing, ramps (raised crossing), 20 mph limit, shops on the
footway, peak times, a following vehicle.

**Correction to pass 5 region table:** the regional value is only a
starting point. The game must compute yield probability mainly from the
crossing design and speed:

```
logit(M_y) = β_region + β_markings·striped + β_raised·raised + β_narrow·narrowed
           + β_speed·(v - v_ref) + β_law·legal_priority
```

Calibrate so that: unmarked courtesy crossing ≈ 5-40%; striped zebra with
legal priority ≈ 85-97% (UK); US marked crosswalk ≈ 40%; each +1 mph ≈ -21%
odds (pass 2). [D]

### 2.3 Metro frequency in practice [V]

- London Victoria line: **36 trains/h (one train every 100 s)** in the peaks
  since 22 May 2017; Siemens CBTC (commissioned 2012); 34 trains/h from May
  2016. Prerequisites: signalling, track, power, ventilation, and a rebuilt
  terminal crossover (Modern Railways).
- Moscow Metro: trains every **95 s** (≈ 38 trains/h), called the most
  frequent in the world in the same report (Yahoo/Evening Standard 2017).

Result: the pass 2 target "best metro lines ≈ 36-40 trains/h" is
**confirmed**. Terminal turnback capacity (crossovers) is often the limit,
not the signalling. The game rail model must simulate terminal turnback
(time to reverse, crossover occupancy).

### 2.4 Transfer penalty [V, abstract]

Garcia-Martinez, Cascajo, Jara-Diaz, Chowdhury, Monzon (2018), *Transp. Res.
A* 114, 52-66 (Madrid): the **pure transfer penalty = 15.2-17.7 equivalent
in-vehicle minutes**, separate from the walk and wait time of the transfer.
People may prefer a longer trip with no transfer.

Change [D]: transfer penalty default **15 min of IVT** (was "5-15 min [K]").
Make it lower for cross-platform and same-mode transfers (design option for
the player), because the study also measures an extra intermodal effect.

### 2.5 HCM 7th edition (2022) changes [V-sec]

Source: Kittelson & Associates release note.

- More than one third of HCM 6th edition computational procedures updated.
- New: connected and automated vehicle (CAV) capacity guidance; spillback
  between freeways and urban streets; lane-by-lane freeway analysis; new
  two-lane highway method; enhanced pedestrian methods at signals and
  uncontrolled crossings.
- The note does not say that the signalized-intersection vehicle method,
  TWSC or roundabout core equations changed. Status of those: still the
  HCM 6th values used in our documents [K that they are unchanged].

### 2.6 Delivery and service vehicles at the curb [V]

Source: Urban Freight Lab, "Final 50 Feet: Tracking Curb Use in Seattle"
(5 sites, 1,253 commercial vehicles).

| Dwell | All commercial vehicles |
|---|---|
| ≤ 15 min | 53.8% |
| 15-30 min | 18.4% |
| 30-60 min | 13.9% |
| > 60 min | 13.9% |

- Delivery vehicles (box truck, cargo van, trailer, cargo bike): ≈ 60% ≤ 15
  min, ≈ 81% ≤ 30 min.
- Service vehicles (vans, pickups): only 56% ≤ 30 min; 27% ≥ 1 h.
- **41% of commercial vehicles parked in unauthorized places** (passenger
  loading zones, travel and bus lanes, hydrants, intersections…).
- Passenger cars were 52% of the vehicles in commercial loading zones;
  loading-zone supply was only 11-75% of demand.

Change to pass 4 §4 [D]: replace "median ≈ 5-10 min [low confidence]" with a
distribution: deliveries log-normal with median ≈ 10 min and 80th percentile
≈ 30 min; service vehicles median ≈ 25 min with a long tail > 1 h. If no
legal space exists, ≈ 40% park illegally (double park or in a bus lane).
Player levers: loading zones, enforcement, delivery time windows, cargo bikes.

### 2.7 E-scooter speed limits in Europe [V]

Source: European Consumer Centre Germany (EVZ).

| Country | Max speed | Where |
|---|---|---|
| Germany | 20 km/h | cycle paths; else road; no pavements |
| France | 25 km/h | cycle paths; roads ≤ 50 km/h; pedestrian areas at 6 km/h |
| Netherlands | 25 km/h | cycle/moped paths; no pavements |
| Spain | 25 km/h (cities may set lower, e.g. Seville 15 km/h on cycle paths) | no pavements |
| Italy | 20 km/h | only urban roads with 50 km/h limit; not on bike lanes per source |
| Austria | 25 km/h | cycle paths; no pavements |
| Belgium | 25 km/h (Brussels rental 20 km/h) | cycle tracks or road |
| Denmark | 20 km/h | cycle lanes; no pavements |
| Sweden | 20 km/h | cycle paths; road ≤ 50 km/h |

Note: rules change often; the Italian bike-lane rule is from the source
and may be out of date. Combined with the Trondheim field data (mean 15.4
km/h; 28% rode on sidewalks where it was allowed), the model is: v0 ~
N(15.4, 3.9) km/h, clamped to the legal maximum of the region; sidewalk use
only where legal (plus a small illegal share as an enforcement lever).

### 2.8 TCQSM 4th edition rail chapter

Still not readable online (the NAP reader shows only page shells). The
rail values stay from the 3rd edition, now checked against real metro
frequencies (§2.3).

---

### 2.9 Acceleration from a standing queue (calibration check) [V-sec]

Source: Ramireddy et al. 2021 (Periodica Polytechnica Transportation
Engineering), literature table, read in this pass. The original papers
were not read.

| Source | Region | Value |
|---|---|---|
| Long (2000), TRR | not stated in the table (pass 11: "USA" removed) | mean **1.44 m/s²** from 0 to 40 km/h, starting vehicles in a queue |
| Akcelik & Besley (2001) | Australia | mean **1.53 m/s²**, max **2.69 m/s²** |
| Bogdanovic et al. (2013) | Serbia | max 1.8-2.0 m/s² (first vehicle), 1.7-1.9 m/s² (following) |
| Bokare & Maurya (2017) | India, mixed traffic | max 2.2-2.9, mean ≈ 0.5 m/s² |
| Ramireddy et al. (2021) | India, mixed traffic | mean ≈ 0.49 m/s² (0.35-0.64) |
| Bonneson (1992), TRR 1365 | USA | best-fit constant acceleration 1.12 m/s² in a discharge model; real acceleration falls as speed rises |

Result for the model:

- IDM `a` is the maximum acceleration at v = 0. With δ = 4 and v0 = 50 km/h,
  the free acceleration at 40 km/h is only `a·(1 - 0.8^4) ≈ 0.59 a`. A mean of
  1.44-1.53 m/s² over 0-40 km/h thus needs `a` ≈ 1.6-2.0 m/s².
- City default: **a mean 1.5-1.8 m/s²** (the simulation thread found 1.5 →
  1,850 veh/h/ln, 1.6 → 1.90 s headway). This is consistent with the data.
- **City time gap T mean 1.0 s** is consistent with the saturation-flow
  target (1,900 pc/h/ln ≈ 1.9 s discharge headway) and with the fact that
  queue discharge depends mainly on `a`. Keep motorway T near 1.2-1.5 s
  (Ahn & Cassidy τ 1.06-1.74 s).
- Validation test for the code: simulated mean acceleration 0-40 km/h in a
  queue ≈ 1.4-1.5 m/s²; first-vehicle peak ≈ 1.8-2.7 m/s²; discharge headway
  ≈ 1.9 s from about the 4th-5th vehicle; start-up lost time ≈ 2 s.
- India / SE Asia lane-free mode: the low means (≈ 0.5 m/s²) are averages
  over mixed vehicles and stop-go flow; do not use them as car `a`.

## 3. Updated parameter registry (replaces pass 4 §6 where different)

| Agent | Parameter | Value | Source |
|---|---|---|---|
| Car (city) | T / a | T mean 1.0 s (SD 0.25); a mean 1.5-1.8 m/s² (calibrated to 1,850-1,900 veh/h/ln) | [V-sec] §2.9 + simulation calibration |
| Car (motorway) | IDM/IIDM driver types | normal T 1.5, s0 2, a 1.4, b 2.0; timid T 1.8, s0 4, a 1.0, b 1.0; aggressive T 1.0, s0 1, a 2.0, b 3.0; mix 70/15/15 | [V] Agents 2008; mix [D] |
| Car | v0 | first proposal: speed limit × N(1.0, 0.1). The code now uses N(1.04, 0.19), clamp 0.6-1.6, which the simulation thread fitted to the NHTSA speed survey. Use the code value | [D] / code |
| Car | time-gap drift | Ornstein-Uhlenbeck around driver T, range 0.5-1.9 s | [D] from [V] Jiang 2014 |
| Car | ACC coolness c | 0.99 | [V] |
| Car | MOBIL | p ~ U(0.2, 0.6); Δa_th 0.1; Δa_bias 0.3 (keep-side law); b_safe 3 (aggressive 4) | [V] MOBIL 2007 / [D] |
| Car | max decel | 9 m/s² | [V] |
| Truck | v0 / T / s0 / a / b / length | 85 km/h / 2.0 s / 4 m / 0.7 / 2.0 / 12-18 m | [V] |
| Micro | time step | 0.25 s, ballistic update, stop rule | [V]/[D] |
| Junction | roundabout gaps (single-lane) | t_c 4.98 s, t_f 2.61 s (derived from HCM curve) | [V] derived |
| Junction | TWSC gaps | HCM ranges 4.1-7.5 s / 2.2-4.0 s; per-driver SD 0.5-1.0 s | [V-sec] / [D] |
| Signal | saturation flow target | 1,900 pc/h/ln (1,750 small cities); lost time 2.0 s | [V] |
| Signal | yellow | ITE: t 1.0 s, a 3.05 m/s² | [V] |
| Pedestrian | v0 | N(1.34, 0.26) m/s; age 70 ×0.72; age 80 ×0.50 | [V] Weidmann |
| Pedestrian | FD | Kladek: γ 1.913, ρ_max 5.4; max flow 1.23 /m/s at 1.75 /m² | [V] |
| Pedestrian | crossing gap | t_c = L / v_ped + 3.0 s; groups +2 s per extra row | [V] HCM |
| Pedestrian | interaction | power law E = k τ^-2 e^(-τ/3 s) + short-range contact | [V] |
| Driver | yield to pedestrian | logit by design and speed; zebra UK ≈ 0.88-0.96; US marked ≈ 0.40; courtesy 0.05-0.40 | [V] / [D] |
| Cyclist | v0 (free-flow) | bicycle N(16.1, 3.6) km/h; pedelec N(19.0, 5.5); 45 km/h e-bike N(24.9, 4.2) | [V] pass 11 §3.1 |
| E-scooter | v0 | N(15.4, 3.9) km/h, clamp to legal max (20 or 25 km/h) | [V] |
| Bus | boarding smart card / cash / no fare | 2.75 / 4.2-4.6 / 1.75 s per passenger | [V] |
| Bus | alighting rear door | 0.5-1.6 s per passenger | [V] |
| Rail | metro frequency limit | ≈ 36-38 trains/h (95-100 s) with CBTC; terminal turnback must be modelled | [V] |
| Rail | operating margin | 15-25 s | [V] TCQSM 3rd |
| Demand | transfer penalty | 15 min IVT (+ walk and wait) | [V] Madrid 2018 |
| Demand | walk / wait multipliers | 1.45 / 1.50 × IVT | [V] |
| Demand | elasticity of driving to road capacity | target ≈ 1.0 emergent | [V] Duranton & Turner |
| Freight | curb dwell | deliveries median ≈ 10 min, 81% ≤ 30 min; service median ≈ 25 min | [V] / [D] |
| Freight | illegal parking when no space | ≈ 40% | [V] Seattle |
| Network | MFD target | critical speed ≈ 13-19 km/h | [V] |

## 4. Remaining open items

1. TCQSM 4th edition rail and streetcar chapters (text not online).
2. HCM 7th edition exhibits (not online); core vehicle equations believed unchanged.
3. Recent mode-share data for Asian cities (2015+).
4. Calibrated lane-free (India, Vietnam) model parameters.
5. Bicycle cruising speeds: Germany is done (pass 11). China is open.

## 5. Sources (read in this pass)

- HCM uncontrolled pedestrian crossing method (NAP 26518): https://nap.nationalacademies.org/read/26518/chapter/8
- Anciaes et al. 2020, driver yielding at courtesy crossings (UCL): https://discovery-pp.ucl.ac.uk/10110297/1/Anciaes%20et%20al%202020%20Factors%20explaining%20driver%20yielding%20behaviour%20at%20courtesy%20crossings.pdf
- Antov et al., drivers at non-signalised crossings (Estonia): https://researchgate.net/profile/Dago-Antov-2/publication/298989106_Investigating_Drivers'_Behaviour_at_Non-Signalised_Pedestrian_Crossings/links/56f28e6b08aee4c8719a03ce/Investigating-Drivers-Behaviour-at-Non-Signalised-Pedestrian-Crossings.pdf
- Naturalistic yielding, inD Aachen: https://pdf.arxiv.org/pdf/2307.10879
- Victoria line 36 tph (Modern Railways): https://www.modernrailways.com/article/victoria-line-moves-36tph
- Victoria line / Moscow comparison: https://uk.news.yahoo.com/victoria-line-trains-now-run-074900380.html
- Transfer penalties (Garcia-Martinez et al. 2018): https://ideas.repec.org/a/eee/transa/v114y2018ipap52-66.html
- HCM 7th edition changes (Kittelson): https://www.kittelson.com/news-and-events/trb-to-release-the-7th-edition-of-the-highway-capacity-manual-before-the-2022-annual-meeting/
- Seattle curb use (Urban Freight Lab): https://depts.washington.edu/toolkit/sites/default/files/toolkit_downloads/Final-50-Feet-Tracking-Curb-Use-in-Seattle_0.pdf
- E-scooter rules in Europe (EVZ): https://www.evz.de/en/travelling-motor-vehicles/e-mobility/two-wheelers/e-scooter-regulations.html
- Ramireddy et al. 2021 (acceleration literature table): https://pp.bme.hu/tr/article/download/16796/9272
- Bonneson 1992 (queue discharge model): https://www.webpages.uidaho.edu/ngsim/Papers/paper0003.htm
