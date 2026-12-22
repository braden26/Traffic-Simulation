# Research Pass 11: Review of All Research

Status: pass 11. Date: 2026-12-22.
Tags: **[V]** read in the cited source in this pass, **[V-sec]** read in a
reliable secondary source, **[K]** not verified, **[D]** design proposal.

Method: read documents 00-10 again, list each value that looked wrong or did
not agree with another value, then check it against the source or by
calculation. The corrections are in the documents. This file is the record.

This pass did not open every source again. Section 4 gives the limits.

---

## 1. Corrections

### 1.1 Wrong values

| Doc | Old text | Correct | How found |
|---|---|---|---|
| 08 §3.1 | 49.7% of drivers stop fully **when no other traffic is present** | 49.7% is for **all** crossings. With no other traffic the median minimum speed is 4 mph, so fewer than half stop fully. New shares [D]: 0.25 full / 0.55 roll / 0.20 faster | FHWA-HRT-17-016 read again |
| 10 §2.1, §6 | 785,000 (≈ 800,000) private **vehicles** enter the CBD per day | 785,000 **persons**. Vehicles entering: **618,970** (2024) | NYMTC 2024 report |
| 10 §2.1, §6 | Target: vehicle accumulation 81,000 (2019) | 64,491 (2024). The 2019 value uses a Brooklyn Bridge count that NYMTC replaced. It also includes parked vehicles | NYMTC 2019 addendum, 2024 report |
| 08 §3.3 | All-way stop, all legs busy: 6-7 s, 500-600 veh/h per approach | 7-9.6 s, ≈ 375-525 veh/h per approach | calculation: 3,600 / 9.6 = 375; field data |
| 09 §2.4 | Truck holding time **in the tunnel** 14-15.5 s | Holding time at the **toll booth** (tractor-trailers) | Strickland paper read again |
| 07 §6.1 | Two independent **parallel** runways | Two non-intersecting runways in a "V" | FAA slides read again |
| 10 §1.1 | Block length east-west 198-280 m | 186-280 m (610-920 ft) | calculation |
| 07 §4.2 | Stop penalty Sprinter 70-150 s | 120-150 s (70 s is the acceleration part) | source read again |

### 1.2 Incomplete or unsupported text

| Doc | Change |
|---|---|
| 07 §3.3 | US truck driver rules: added the 14 h window, the 30 min break and the 60/70 h limits |
| 07 §3.1 | Ramp density: removed "both directions" (not in the source) |
| 07 §3.5 | Toll values: now points to 08 §8 |
| 07 §8 | EU speed limiters: [K] → [V] |
| 06 §2.9 | Long (2000): region "USA" removed (not in the source) |
| 06 §3 | Car desired speed: now points to the value fitted to NHTSA data in the code |
| 01 §2.1 | Old city-car recommendation marked as superseded |
| 00 | Max-pressure note corrected in the summary; open-question list marked as out of date |

### 1.3 Checked and correct

- HCM roundabout curves → t_c 4.98 s, t_f 2.61 s (one lane); 4.55 s, 2.54 s (two).
- Pedestrian critical gap, 7 m: 8.2 s at 1.34 m/s, 9.5 s at 1.07 m/s.
- Weidmann maximum flow: 1.23 persons/(m·s) at 1.75 persons/m² from the curve.
- Curve speed examples: 14.6 km/h (R 25 m), 308 km/h (R 4,000 m).
- Truck power 200 lb/hp = 8.2 W/kg. Level crossing example 6.5 min.
- EU rail cant, cant deficiency, gradient and radius limits (ERA text).
- All-way stop base headways 3.9 / 7.0 / 9.6 s (guidebook).
- Midtown and CBD taxi speeds 2010-2017 (chart text read in full).
- East River bridge counts 2024: NYC DOT and NYMTC agree to within 0.1%
  (Brooklyn, Manhattan, Williamsburg). Queensboro differs because of one ramp.
- Level crossing times: the same in a state edition of the 11th MUTCD.

---

## 2. What this means for the code

| Item | Change |
|---|---|
| `junction.stop_sign` | `full_stop_share` 0.5 → **0.25**, `roll_share` 0.35 → **0.55** (rest 0.20 "faster"). Keep the speeds. Correct the comment "SHRP2: 49.7 % full stops" |
| All-way stop test | Saturated single-lane, 4 legs: 375-525 veh/h per approach |
| Bicycle speed | Optional: 16.1 km/h mean, SD 3.6 (4.5 / 1.0 m/s). The current 18 km/h mean fits riders under 65 |
| Manhattan checks | Use the 2024 tables by crossing and by hour (10 §2.1b, §2.1c). Do not use 785,000 or 81,000 vehicles |
| Truck routes in Manhattan | No trucks on the Brooklyn Bridge; height limits in 09 §5 |

---

## 3. New data in this pass

### 3.1 Bicycle speeds, German naturalistic study (Schleinitz et al. 2017) [V]

85 riders with instrumented bicycles. Free-flow speed, km/h (SD):

| Rider group | Bicycle (n = 28) | Pedelec, 25 km/h assist (n = 48) | E-bike, 45 km/h assist (n = 9) |
|---|---|---|---|
| All | **16.1 (3.6)** | **19.0 (5.5)** | **24.9 (4.2)** |
| ≤ 40 years | 18.0 (2.9) | 23.6 (5.9) | 22.1 (3.5) |
| 41-64 years | 17.6 (3.4) | 18.6 (4.5) | 26.3 (4.1) |
| ≥ 65 years | 13.6 (2.8) | 15.6 (2.5) | - |
| Uphill, all | 12.9 (3.4) | 16.4 (4.6) | 21.7 (3.7) |
| Downhill, all | 18.8 (3.5) | 21.9 (6.2) | 27.9 (2.9) |

Mean trip speed (with stops): 15.3 / 17.4 / 24.5 km/h. The sample has many
older riders (11 of 28 bicycle riders are 65 or older), so the mean for a
typical city is probably a little higher.

### 3.2 Other new data (in the documents)

- Stop signs in a town: 35 / 52 / 13% (08 §3.1).
- Hybrid beacon 96% yield; mini-roundabout sizes; red-light cameras; work zone
  safety (08 §4.3, §5, §7.3, §11.3).
- Light-rail grades, height and weight limits (09 §4.1, §5).
- Manhattan 2024 vehicles by crossing and by hour; independent study of
  congestion pricing (10 §2.1b, §2.1c, §4.2).
- Airport security lane rates; EU limiters; US driver hours (07).

---

## 4. Limits of this review

- We could not read these sources in this pass, so their values stay as they
  were: HCM 7th edition exhibits, TCQSM 4th edition rail chapter, the federal
  text of the 11th MUTCD, ACRP airport data tables.
- Documents 01-05 were read again for consistency and arithmetic. Their
  sources were not all opened again; pass 6 and pass 7 did that.
- All [K] tags that remain in the documents are still not verified.
- The stop-sign shares for "no conflict in sight" are a design estimate
  between two sources. No source that we read gives them directly.

## 5. Open items (current list)

1. HCM 7th edition and TCQSM 4th edition rail text.
2. Airport show-up curves (measured).
3. ALINEA ramp-meter gain and queue limits.
4. Mode share for Asian cities after 2015 (Tokyo partly done).
5. Lane-free traffic parameters (India, Vietnam).
6. Bicycle speeds in China; bicycle acceleration values.
7. Signal offsets for Manhattan (the splits are now in doc 13 Section 7).
   Turn counts and the share of taxi stops in a travel lane in Midtown.
8. Work zone duration by project type. Enforcement decay after police leave.
9. Diverging diamond capacity and safety.
10. Stop-sign behaviour by traffic state (full stop share with and without
    a conflict).

## 6. Sources (read in this pass)

- FHWA-HRT-17-016, stop behaviour: https://www.fhwa.dot.gov/publications/research/safety/17016/004.cfm
- Stopping behaviour, St. Cloud (JTRF 2012): https://trforum.org/wp-content/uploads/2017/04/2012v51n3_07_StopControlledIntersections.pdf
- All-way stop capacity, Bozeman (Montana State): https://scholarworks.montana.edu/bitstreams/792ca8b4-358a-49d6-a5d5-e0109577e2cf/download
- All-way stop method: https://nchrp-08-135.github.io/Guidebook/HCMawsc.html
- NYMTC Hub Bound 2024: https://www.nymtc.org/sites/default/files/2026-12/2024%20Hub%20Bound%20Report.pdf
- NYMTC Hub Bound 2019 and addendum: https://www.nymtc.org/hub-bound-travel
- Cook et al., NBER 33584: https://nber.org/papers/w33584
- NYC DOT bridge report 2024 (posted limits): https://www.nyc.gov/html/dot/downloads/pdf/dot_bridgereport24.pdf
- NYC truck size and weight limits: https://www.nyc.gov/truckweightlimits
- Port Authority trucker guide, April 2026: https://www.panynj.gov/content/dam/bridges-tunnels/truckers-guides/Truckers%20Guide_Eng_Apr%202026.pdf
- Strickland, tunnel and toll data: https://onlinepubs.trb.org/Onlinepubs/hrbproceedings/33/33-032.pdf
- FAA runway rules of thumb: https://www.faa.gov/sites/faa.gov/files/airports/northwest_mountain/sponsor_guide/airport-capacity-rules-of-thumb.pdf
- FMCSA hours of service: https://www.fmcsa.dot.gov/regulations/hours-service/summary-hours-service-regulations
- EU speed limiters: https://eur-lex.europa.eu/EN/legal-content/summary/maximum-authorised-settings-for-speed-limitation-devices-in-commercial-vehicles.html
- Schleinitz et al. 2017: https://redundancy.webcms.tu-dresden.de/bu/verkehr/ivs/vpsy/ressourcen/dateien/publikationen/Schleinitz-et-al-2017-authors.pdf
- FHWA-HRT-16-040, hybrid beacons: https://www.fhwa.dot.gov/publications/research/safety/16040/006.cfm
- FHWA roundabout technical summary: https://govinfo.gov/content/pkg/GOVPUB-TD2-PURL-gpo5234/pdf/GOVPUB-TD2-PURL-gpo5234.pdf
- Red-light cameras (Campbell review): https://pmc.ncbi.nlm.nih.gov/articles/PMC8356316
- Work zone meta-analysis: https://workzonesafety.org/publication/meta-analysis-effect-road-work-zones-crash-occurrence/
- FHWA work zone facts: https://ops.fhwa.dot.gov/Wz/resources/facts_stats.htm
- TCRP track design handbook: https://nap.nationalacademies.org/read/22800/chapter/4
- Indiana MUTCD Part 8 (11th edition): https://www.in.gov/dA/42d5526716/IMUTCD-Part-8-11th-ed.pdf?language_id=1
- Springfield airport terminal study: https://www.flyspringfield.com/resources/media/user/1747686577-05-SGF-Terminal-Facility-Requirements-FINAL.pdf
- Modern EMUs, stop penalties: https://pedestrianobservations.com/2018/06/28/the-value-of-modern-emus/
- ALINEA overview: https://core.ac.uk/download/478150327.pdf
- Asian mode share (ABeam): https://www.sc-abeam.com/and_mobility/en/article/20201203-01/
