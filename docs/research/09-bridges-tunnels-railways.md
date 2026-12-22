# Research Pass 10: Bridges, Tunnels and Railway Infrastructure

Status: pass 10. Date: 2026-12-20.
Tags: **[V]** read in the cited source in this pass, **[V-sec]** read in a
reliable secondary source, **[K]** not verified, **[D]** design proposal.

Scope: how bridges, tunnels, grades and rail track geometry change traffic.
Pass 8 (07) already covers rail operations (UIC 406, acceleration, HSR
headway) and level crossings are in pass 9 (08 §10.3).

---

## 1. Bridges and tunnels as traffic objects [D]

A bridge or tunnel is a normal link with extra attributes. The traffic
model must not treat it as a special case.

| Attribute | Effect on the model |
|---|---|
| Grade profile (z along the link) | acceleration limit on upgrades (trucks most); speed drop at sags |
| Lane count and width | capacity, v0 |
| Shoulder / no shoulder | incident impact (a breakdown blocks a lane) |
| Vehicle restrictions | no trucks (Brooklyn Bridge), height limit, weight limit, hazmat ban (tunnels) |
| Levels | multi-level decks (Queensboro, Manhattan Bridge): separate links at different z |
| Shared modes | rail tracks, bike path, walkway on the same structure |
| Movable span | timed closures for ships |
| Entry / exit effect | tunnels and sags: lower capacity, lower discharge |

The graphics need: deck z profile, structure type, portal positions,
and which links share a structure.

---

## 2. Grades [V]

### 2.1 Maximum road grades (TxDOT Roadway Design Manual, from AASHTO)

| Road | Urban, level terrain | Urban, rolling |
|---|---|---|
| Local street | 8% (15-45 mph) | 8% |
| Collector | 9% (≤ 40 mph) → 6% (60 mph) | 12% → 7% |
| Arterial | 8% (30 mph) → 5% (55-60 mph) | 9% → 6% |
| Freeway | 4% (50-55 mph), 3% (60-80 mph) | 5%, 4% |

- Very constrained places: up to 15%. Grades < 5% are preferred.
- If heavy trucks > 10%: max 5% (level) / 6% (rolling).
- Critical length of grade = length where a loaded truck (200 lb/hp,
  entering at 70 mph) loses 10 mph. Over that length → climbing lane.

### 2.2 Model [D]

- Every vehicle gets `a_max(v, grade) = a_engine(v) - g × grade -
  resistance(v)`. Cars barely notice 3-5%; trucks (200 lb/hp ≈ 8.2 W/kg
  [V: 745.7 W / 90.7 kg]; review fix: was "0.12 kW/kg") slow to crawl speed on long grades. The IDM free acceleration term
  uses `min(a, a_max(v, grade))`.
- Downgrades: trucks keep a lower v0 (brake fade rule) [D].
- Grade data comes from the deck z profile.

### 2.3 Sags and tunnels are bottlenecks (Japan) [V]

Arxiv 2511.16962 (empirical validation of a continuum model at 4 Japanese
expressway sag / tunnel sites, 10 events each):

| Site | Capacity at end of bottleneck | Flow before breakdown | Queue discharge | Capacity drop |
|---|---|---|---|---|
| Nisshin (Tomei) | 1,740 | 1,705 | 1,540 | 11.5% |
| Semimaru (Meishin) | 1,552 | 1,535 | 1,398 | 9.9% |
| Takasaka (Kan-etsu) | 1,351 | 1,573 | 1,274 | 5.7% |
| Komagawa (Kan-etsu) | 1,446 | 1,513 | 1,308 | 9.5% |

(veh/h/lane). Mechanism: on the upgrade drivers keep a larger time gap,
and after the queue head they do not accelerate fully ("bounded
acceleration"). Queue discharge ≈ 10% below the flow at onset.

Model [D]: no hard-coded capacity drop (pass 6). Instead: (a) grade term
in acceleration, (b) time gap T rises slightly on upgrades and in tunnels
(≈ +5-15%), (c) drivers use reduced acceleration for a short distance
after leaving a queue. Then sags and tunnels become bottlenecks by
themselves. Calibration target: 1,350-1,750 veh/h/lane and 5-12% drop.

### 2.4 Old NYC tunnel data (Strickland, Port of NY Authority, ≈ 1953) [V]

- Lincoln Tunnel: usual peak 2,000-2,300 veh/h per two-lane tube
  (≈ 1,000-1,150 per lane).
- Holland Tunnel: 1,600-1,800 veh/h one way (two lanes) with heavy trucks
  (47% trucks in the morning eastbound; slow lane 99% trucks).
- Lincoln south tube: 3.5% downgrade ≈ 2,700 ft; slowest at the foot
  (85th % 18 mph, median 14 mph). Drivers do not add power on the level
  after the downgrade → stops. Same mechanism as §2.3.
- **Toll booth** holding time (vehicle move-up + payment): tractor-trailer
  14-15.5 s, truck 11-12.5 s, car 8-9 s. Pass 11 correction: the first version
  said that this was a time in the tunnel.

These are old values; use them only as a shape check (tunnel capacity
per lane far below the 2,400 pc/h/ln freeway value).

---

## 3. Movable bridges [V]

Washington State (WSDOT) average opening times: Montlake 4 min, Snohomish
River 7 min, First Avenue South 11 min, Steamboat Slough 14 min, Hood
Canal 30 min. Road delay is longer than the opening (queue discharge).

- Rush-hour bans on openings are common (examples: I-5 weekdays 6:30-9:00
  and 14:30-18:00; First Ave S 6-9 and 15-18).
- NYC DOT 2024: 7,143 openings, 10,124 vessels passed (city-owned
  movable bridges).

Model [D]: movable span = signal with long red, scheduled by ship
arrivals, blocked in peak windows set by the player; road side gets
gates like a level crossing.

---

## 4. Railway infrastructure [V]

### 4.1 Gradients

| Line type | Value | Source |
|---|---|---|
| EU new passenger-dedicated line (TSI INF) | ≤ 35‰ (3.5%), if 10 km average ≤ 25‰ and ≤ 6 km continuous at 35‰ | ERA TSI INF |
| Platform tracks, stabling tracks (new) | ≤ 2.5‰ | ERA TSI INF |
| US historic standard ruling grade | 2.2% | Wikipedia "Ruling grade" |
| Example heavy freight ruling grades | 0.43-1.4% (SP Overland Route) | same |
| Curve compensation | grade − ≈ 0.04% per degree of curve | same |
| Light rail / tram, main track | any length ≤ 4%; ≤ 750 m long: ≤ 6%; ≤ 150 m long: ≤ 7%; absolute maximum 9% unless the vehicle allows less [V, pass 11] | TCRP |

### 4.2 Curves

- EU new lines: minimum radius 150 m; reverse curves 150-300 m need care.
- Cant: design max 160 mm (mixed, ballasted) / 180 mm (passenger); in
  service ≤ 180-190 mm; at platforms ≤ 110 mm.
- Cant deficiency (passenger): 153 mm (≤ 160 km/h), 100 mm (160-300 km/h).
- Light rail (TCRP track design handbook): main line minimum 150 m
  (desired), 90 m absolute (ballasted), **25 m** absolute (embedded /
  street track, most common LRV minimum); superelevation ≤ 150 mm;
  unbalance 75-115 mm. Desirable LRT speed 65-90 km/h.
- Curve speed [K, standard formula]: for standard gauge,
  `E_a + E_u (mm) = 11.8 × V² (km/h) / R (m)` →
  `V_max = sqrt((E_a + E_u) × R / 11.8)`.
  Example: R = 25 m, E_a = 0, E_u = 100 → V ≈ 14.6 km/h (street tram
  curve). R = 4,000 m, 180 + 100 → V ≈ 308 km/h.

### 4.3 Platforms (TSI INF) [V]

Usable length 400 m (high-speed), 200-400 m (other main lines), 50-200 m
(local). Height 550 or 760 mm (EU). Platform length limits train length,
and so line capacity in passengers.

### 4.4 Model [D]

- Track = links with grade, curve radius, cant, max speed (from the curve
  formula and the line limit), signalling block data, electrification.
- Junctions: switches with diverging speed (for example 40-80 km/h [K]);
  flat junctions create conflicts (use UIC 406 occupancy), flyovers do not.
- Train speed limit per track segment = min(line limit, curve limit,
  switch limit); train dynamics from pass 8 (tractive effort, braking).
- Rail on bridges: same structure object as roads (Manhattan and
  Williamsburg bridges carry subway tracks next to roads).

---

## 5. Height, weight and vehicle restrictions [V, pass 11 / D]

| Structure | Limit | Source |
|---|---|---|
| New York City streets, trucks | height 13 ft 6 in (4.11 m); 80,000 lb (36.3 t); tractor-trailer length 55 ft | NYC DOT |
| Brooklyn Bridge | **11 ft 0 in**; posted 3 tons; no trucks, no buses, no commercial traffic | NYC DOT bridge report 2024 |
| Williamsburg Bridge | trucks on the outer roadways only | same |
| Queensboro Bridge | trucks on the lower inner roadways only; upper level: buses but no trucks | same |
| Lincoln Tunnel | 13 ft 0 in | Port Authority, April 2026 |
| Holland Tunnel | **12 ft 6 in** | same |
| George Washington, Goethals, Bayonne, Outerbridge | 13 ft 6 in | same |

Proposal: each link has optional
max height, max weight, max length, vehicle class bans (trucks, hazmat,
commercial vehicles on parkways). Route choice for trucks must respect
them; a truck that ignores a height limit causes a "bridge strike"
incident (a common real event at low bridges) [K].

## 6. Sources (read in this pass)

- TxDOT Roadway Design Manual, grades: https://www.txdot.gov/manuals/des/rdw/chapter-4--basic-design-criteria/4-8-vertical-alignment/4-8-1-grades.html
- Sag and tunnel capacity drop (Japan): https://arxiv.org/html/2511.16962v1
- Strickland, Port of NY Authority tunnel capacity: https://onlinepubs.trb.org/Onlinepubs/hrbproceedings/33/33-032.pdf
- WSDOT movable bridges: https://wsdot.wa.gov/travel/roads-bridges/movable-bridges-state-routes
- NYC DOT bridge report 2024: https://www.nyc.gov/html/dot/downloads/pdf/dot_bridgereport24.pdf
- ERA TSI INF consultation text: https://www.era.europa.eu/system/files/2022-10/INF%20TSI%20consultation.pdf
- TCRP light rail track design handbook: https://nap.nationalacademies.org/read/22800/chapter/4
- Ruling grade: https://en.wikipedia.org/wiki/Ruling_grade
