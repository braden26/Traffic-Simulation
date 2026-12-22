# Research Pass 8: Long-Distance Travel

Status: pass 8. Date: 2026-12-20.
Tags: **[V]** read in the cited source in this pass, **[V-sec]** read in a
reliable secondary source, **[K]** not verified, **[D]** design proposal.

Scope: interstates and motorways, heavy rail and conventional passenger
rail, high-speed rail, airports and airplanes, ferries and passenger ships,
intercity coaches, car-carrying trains, EV charging on corridors, and
holiday peaks.

---

## 1. What this means for a city game

A city game shows one city (or a region). Most of a long trip happens off
the map. The game must simulate correctly **the part of the trip that is on
the map**:

1. **Gateways**: motorway entry points, the intercity / high-speed rail
   station, the airport, the ferry or cruise terminal, the coach station.
2. **Access and egress traffic** to and from each gateway (car drop-off,
   parking, rental cars, taxis, ride-hail, transit).
3. **Through traffic** on motorways (trucks and cars that only pass through).
4. **Time profiles**: people arrive at a gateway before a departure, and
   arrive from a gateway in waves after an arrival.

Proposal [D]: an **"outside world" model** (abstract network of other
cities) gives external trip demand by mode; the micro and meso simulation
covers only the map. The long leg off the map is a timed "teleport" with a
schedule (rail, air, ship) or a travel time (road).

---

## 2. Mode choice for long trips

### 2.1 United States (NHTS 2001-02) [V]

Long trip = destination ≥ 50 miles (80 km) from home.

| Item | Value |
|---|---|
| Personal vehicle share | ≈ 89% |
| Air | > 7% |
| Bus | ≈ 2% |
| Train | < 1% |
| Trips < 250 mi (400 km) by personal vehicle | 97% |
| Trips ≥ 1,500 mi (2,400 km) | 82% air, 15% car |
| Public modes > car | from ≈ 750 mi (1,200 km) |
| Purpose | pleasure 56%, business 16%, commuting 13%, personal business 13% |
| Distance mix | 50-499 mi ≈ 90%, 500-999 mi ≈ 5%, ≥ 1,000 mi ≈ 5% |

Note: the data is old (2001-02). The US had no high-speed rail. Use this as
the "car country, no HSR" preset.

### 2.2 Rail against air [V / V-sec]

| Finding | Source |
|---|---|
| Rail share against air rises sharply below ≈ 5 h rail time (inflection) | Rodrigue, *Geography of Transport Systems* 6th ed. 2024, 132 city pairs [V-sec] |
| Rail time < 3 h → rail usually > 70% of the rail + air market | same |
| Paris-Lyon HSR: rail time 4 h → 2 h; rail share ≈ 40% → 90% | same |
| Switching point near 4 h; HSR competitive below 3-4 h; not competitive above 5-6 h | Steer, citing EC 2006 study [V-sec] |
| Europe, 297 routes with both modes: rail faster door-to-door on 68 (≈ 1/4) | EC DG REGIO 2023 [V] |
| Rail speed ≈ 175 km/h is enough to beat air on time | EC 2023 [V] |
| Each hour of transfer time on rail = 1.62 h worse rail performance (regression) | EC 2023 [V] |
| Air door-to-door assumption: car to airport + 1 h at airport + flight + 30 min at destination airport + car | EC 2023 method [V] |
| Rail door-to-door assumption: car to station + 15 min before departure + ride + car | EC 2023 method [V] |

### 2.3 China: HSR effect on air (Chen 2017, J. Transport Geography 62) [V]

Panel 2001-2014, 295 city pairs. Change in air passengers after HSR entry:

| Distance | Air passengers |
|---|---|
| ≤ 500 km | ≈ -18 to -21% |
| 500-800 km | ≈ **-34 to -36%** (largest) |
| > 800 km | ≈ -22 to -24% |

Inverse U-shape: short trips have little air to lose (cars and buses
dominate), long trips stay with air. OAG (2026): Chinese airlines cut seats
on routes < 800 km by 7% from 2016 to 2026, while seats on routes > 800 km
grew 91%. China HSR > 50,000 km at end of 2025 [V-sec].

### 2.4 Game model [D]

Use a nested logit over modes for external trips, with door-to-door
generalized cost:

```
GC_mode = access_time + terminal_time + line_haul_time + egress_time
        + transfers × 15 min + fare / VOT + reliability_penalty
terminal_time: car 0; coach 10 min; rail 15 min; HSR 15-20 min; air 60 + 30 min
```

Calibration targets (by preset):
- No HSR, car country: car ≈ 97% under 400 km; air > 80% over 2,400 km.
- With HSR: rail ≥ 70% of rail + air when rail time < 3 h; ≈ 40-50% at 4 h;
  small above 5-6 h.

---

## 3. Motorways and interstates

### 3.1 HCM basic freeway segment (HCM 7th ed., as quoted) [V-sec]

```
FFS = 75.4 - f_LW - f_RLC - 3.22 × TRD^0.84        (mi/h)
c   = min(2200 + 10 × (FFS - 50), 2400)  pc/h/ln   (55 ≤ FFS ≤ 75)
BP  = [1000 + 40 × (75 - FFS)] × CAF²             breakpoint
S   = FFS                                           if v_p ≤ BP
S   = FFS - (FFS - c/D_c) × (v_p - BP)² / (c - BP)²  if BP < v_p ≤ c
D_c = 45 pc/mi/ln (density at capacity)
f_HV = 1 / (1 + P_T × (E_T - 1)); E_T = 2.0 level, 3.0 rolling
```

- Lane width: 12 ft → 0; 11 ft → -1.9 mi/h; 10 ft → -6.6 mi/h.
- TRD = on-ramps + off-ramps from 3 mi upstream to 3 mi downstream, divided
  by 6 mi. Count one direction of travel only [K: the texts that we can read
  do not state the direction; pass 11 removed "both directions"].
- LOS by density (pc/mi/ln): A ≤ 11, B ≤ 18, C ≤ 26, D ≤ 35, E ≤ 45, F > 45.

Use: these are **calibration targets** for the micro model on motorways,
not equations to run. The micro model with motorway parameters (T ≈ 1.2-1.5
s) must give ≈ 2,200-2,400 pc/h/ln and a flat speed-flow curve to ≈ 1,000-
1,400 pc/h/ln.

### 3.2 Trucks [V]

- Large combination trucks (5+ axles): ≈ **17% of traffic on rural
  interstates**, ≈ 6% on urban interstates (2001; rural share grew from 14%
  in 1991) (BTS, from FHWA Highway Statistics).
- Freight-heavy corridors are much higher (example: I-40 AZ/NM ≈ 10,000
  non-local trucks/day).

### 3.3 Driver rest rules (create rest-stop and truck-parking demand) [V]

| Region | Rule |
|---|---|
| USA (FMCSA), trucks | max 11 h driving after 10 h off duty; no driving after the 14th hour on duty; 30 min break after 8 h of driving; max 60 h in 7 days or 70 h in 8 days (reset: 34 h off) [V, pass 11] |
| EU (Reg. 561/2006) | max 9 h/day (10 h twice a week); 56 h/week; 90 h/2 weeks; 45 min break after 4.5 h (may split 15 + 30); daily rest 11 h (9 h up to 3 times/week); weekly rest 45 h (24 h every second week) |

Truck parking (USA) [V]:
- Public rest areas: 1,771 sites, 31,249 truck spaces; commercial truck
  stops: 3,382 sites, ≈ 168,000-285,000 spaces.
- Public rest areas get ≈ 23% of demand but have ≈ 10% of supply.
- Drivers prefer rest areas for naps < 2 h (45%); truck stops for > 2 h
  (79%).
- Shortage peaks late evening to early morning; trucks park on shoulders
  and ramps when full (Tennessee: ≈ 40% of parked trucks outside spaces).
- ≈ 1,700 interstate miles are > 30 mi from any rest area or truck stop.

Game use [D]: long-haul trucks have a "hours driven" counter. They need a
parking space near the motorway at night. If none exists, they park on
ramps (safety and congestion penalty). This gives the player a reason to
build truck stops and logistics parks at the city edge.

### 3.4 EV charging on corridors [V]

- US paid DC fast charging: average **42 min per session**, 22.0 kWh; free
  DC fast charging: 78 min, 40.7 kWh (EVWATTS, 2020-2023, 2.4 million
  sessions, Tesla excluded).

Game use [D]: long-distance EVs stop at chargers; service areas need
charger counts sized for ≈ 40 min occupancy (queue if full). Price changes
dwell (free charging nearly doubles it).

### 3.5 Tolls [K / D]

**Superseded:** measured toll values are in `08-traffic-devices-enforcement-construction.md`
Section 8.

No toll-lane capacity values were readable in this pass (FHWA pages had no
numbers). Common planning values (not verified): manual cash ≈ 350-400
veh/h/lane; ETC lane at a plaza ≈ 1,000-1,200; open-road tolling at full
lane capacity. Use open-road tolling as default for modern presets; toll
plazas only as an older or regional option.

### 3.6 Holiday peaks [V]

- US Thanksgiving 2024: 79.9 million travelers over 7 days, 71.7 million by
  car (90%), 5.84 million by air. Worst driving times: Tuesday 13:00-19:00
  and Wednesday 13:00-17:00. Delay on the worst metro routes ≈ 2.1-2.3 ×
  normal (INRIX via AAA).
- China Spring Festival 2025 (40 days): 9.02 billion inter-regional trips:
  road ≈ 8.39 billion, rail 513 million, air 90.2 million.

Game use [D]: a calendar of holiday events that multiplies external trip
demand (×2 or more on peak days) and moves the peak to the afternoon
before the holiday.

---

## 4. Heavy rail and conventional passenger rail

### 4.1 Capacity (UIC 406) [V]

Recommended occupancy time rates (compressed timetable / period):

| Line type | Peak hour | Daily |
|---|---|---|
| Dedicated suburban | 85% | 70% |
| Dedicated high-speed | 75% | 60% |
| Mixed traffic | 75% | 60% |

Game use [D]: line capacity indicator = compressed occupancy / period. Above
75% (mixed) the game warns that delays will spread. Mixed speeds (fast
passenger + slow freight) use capacity much faster than uniform speeds;
this is the main reason to build passing loops or separate lines.

### 4.2 Train performance [V-sec]

| Train | Initial acceleration |
|---|---|
| Modern EMU (Stadler FLIRT) | ≈ 1.2 m/s² |
| US EMU (M-8) | ≈ 0.9 m/s² |
| Electric locomotive-hauled (Amtrak Sprinter) | ≈ 0.44 m/s² |
| Diesel locomotive-hauled (MBTA) | ≈ 0.3 m/s² (assumed by author) |

- Stop penalty to 160 km/h (accelerate + brake, excluding dwell): FLIRT ≈
  45 s; M-8 ≈ 75 s; Sprinter ≈ 120-150 s (≈ 70 s of this is acceleration);
  MBTA diesel ≈ 185 s
  (Pedestrian Observations, from a train performance calculator).
- Dwell: 30 s at most stations, 60 s at main terminals (TransitMatters,
  observed in Paris and Zurich). Schedule padding: Switzerland 7%; US
  commuter rail ≥ 15%.

Game model [D]: trains use a simple tractive-effort curve
`a(v) = min(a0, P / (m·v)) - resistance(v)`, with a0 and power per mass by
train type, plus a constant service braking rate (≈ 0.5-1.0 m/s²).

### 4.3 Freight trains [V]

- US Class I average through train ≈ 77 cars (2022), up from ≈ 60 (2005);
  peak ≈ 89 (2021). Long trains 9,300-12,000+ ft (2.8-3.7 km); CN limit
  12,000 ft with distributed power.
- Long freight trains block level crossings for many minutes and do not fit
  older passing sidings.

Game use [D]: freight trains as long, slow, low-acceleration rail vehicles;
level crossing closure time = (train length + approach) / speed. A 3 km
train at 30 km/h closes a crossing for > 6 min. This gives the player a
reason to build grade separations.

---

## 5. High-speed rail

### 5.1 Tokaido Shinkansen (benchmark) [V / V-sec]

| Item | Value |
|---|---|
| Max speed | 285 km/h (since 2015) |
| Nozomi trains per hour | **12** (since 14 March 2020, after all trains became 285 km/h capable) |
| Tokyo-Shin-Osaka | all Nozomi < 2 h 30 min; fastest 2 h 21 min |
| Train | 16 cars, ≈ 400 m, **1,323 seats** (N700 series) |
| Acceleration | 2.6 km/h/s ≈ 0.72 m/s² |
| Daily services | 365 (2016) |
| Daily passengers | 452,000 (2016) |

Note: speed harmonization (all trains same top speed) raised capacity. This
is the same lesson as UIC 406: uniform speed = more paths.

### 5.2 Headway with ETCS (Emery 2009, STRC) [V]

| System at 300 km/h | Technical headway | Practical headway | Paths/h/direction |
|---|---|---|---|
| TVM 300 | - | 4 min | 12 |
| ETCS L2, 1 km blocks | 120 s | 3 min | 16 |
| ETCS L3 moving block | 108 s | 3 min | 16 |
| Improved braking (research) | 69-81 s | 2.5 min | 19 |

Braking: service brake max ≈ 1.05 m/s² (1.2 below 230 km/h, 0.7 at 230-300
km/h); emergency min ≈ 0.8-1.0 m/s². Assumptions: 400 m train, 100 m
overlap.

Game values [D]: HSR line ≈ 12-16 trains/h/direction; braking 0.7-1.2 m/s²
(speed-dependent); stopping from 300 km/h needs ≈ 4-6 km. Stations need
through tracks for non-stopping trains (a stop costs several minutes of
line capacity).

---

## 6. Airports and airplanes

### 6.1 Runway capacity rules of thumb (FAA, 2006) [V]

| Configuration | IFR | VFR |
|---|---|---|
| 1 runway, arrivals only | 30/h (≈ 2 min) | ≈ 40/h |
| 1 runway, departures only | ≈ 60/h | ≈ 60/h |
| 1 runway, mixed | 30 arr + 30 dep | 34 + 34 (max 40 + 40) |
| 2 non-intersecting runways in a "V", operations independent | 30 arr + 60 dep | 40 + 60 |
| 2 non-intersecting runways in a "V", operations dependent | 30 + 30 | 40 + 40 |
| 2 intersecting runways | 30 + 30 | 34 + 34 |

Pass 11 fix: the first version said "parallel runways". The source shows "V"
layouts and has no values for parallel runways.

### 6.2 Aircraft turnaround (EUROCONTROL CODA) [V]

| Wake category | P10 | Median | P90 |
|---|---|---|---|
| Medium (A320, 737) | 25-31 min | **45-52 min** | 80-93 min |
| Heavy (wide-body) | 60-67 min | **90-106 min** | 150-168 min |

(Two rows per category exist in the source; the labels are unclear. Use
the range.)

### 6.3 Load factor [V]

IATA 2024: total load factor **83.5%** (record); international 83.2%,
domestic 84.0%.

Passengers per flight = seats × 0.835 × local share (local share = the
fraction that starts or ends in this city, not connecting).

### 6.4 Terminal processes [D, partly K]

- Show-up curve: no verified public data found in this pass. Use a
  triangular curve per departure (illustrative values from the PolyU
  teaching model): earliest 1.9 h, latest 0.45 h before departure; for
  international flights shift ≈ 1 h earlier [D].
- Security lane: example rate 120 passengers/h/lane (30 s each, PolyU
  model, illustrative); staff lanes every 15 min to hold average wait ≤ 3
  min [D]. Planning values of one US airport
  study (Springfield, 2022): 100 pax/h/lane standard, 150 pax/h/lane PreCheck [V, pass 11].
- Arriving passengers leave the terminal in a wave ≈ 15-45 min after
  landing (bags take longer) [D].

### 6.5 Airport ground access (US, GAO 2025 survey table) [V]

| Airport | Transit share | Car-based share |
|---|---|---|
| JFK | 19% (15% rail) | 78% |
| Newark | 13% | 84% |
| LaGuardia | 13% | 85% |
| Reagan National | 12% | 82% |
| Boston Logan | 11% (+8% charter bus) | 77% |
| Seattle-Tacoma | 9% (8% light rail) | 77% |
| Dulles | 8% | 86% |
| Denver | 6% (4% rail) | 86% |
| San Francisco | 5% | 90% |
| Baltimore/Washington | 4% | 88% |

- Typical vehicle occupancy at the curb (ACRP 2024): private car 1.2,
  rental 1.4, taxi 1.4, ride-hail 1.2, shared van 5.0, hotel shuttle 3.2,
  public transit 6.4, charter bus 20.5 [V].
- Airport employees: ≈ 17-19% transit at Denver and Seattle; ≈ 4% national
  average [V].
- European and Asian hub airports with direct rail have much higher
  transit shares [K, not verified in this pass].

Game use [D]: airport = big trip generator with a curbside (drop-off and
pick-up lanes with dwell and double parking), parking garages, rental car
center, ride-hail lot, and rail/bus links. Drop-off and pick-up trips are
**two car trips per passenger** (to and from the airport), which makes
curbside congestion a player problem.

---

## 7. Ferries and passenger ships

### 7.1 Ferry terminals (TCRP / NASEM 2023, "Quantitative Procedures for Designing and Operating Ferry Services") [V]

Vehicle ferries:
- Loading/unloading ≈ **10.7 vehicles/min per ramp lane** (5.6 s each;
  Lummi Island analysis).
- Toll booth ≈ 2.5 vehicles/min (150/h) per booth (WSF planning).
- Holding area: 1.25 × vessel capacity (small terminals) to 2 × (large);
  WSF 1.5 × per destination; Cape May 2.5 ×.
- Vessel space: car = 1 AEU; RV / single-unit truck / bus = 3 AEU;
  semi-trailer = 5 AEU; over-height car = 1.5 AEU.

Passenger ferries:
- Fare check: cash 14-15, fare card 21-26, mobile 15-20 pax/min per
  station.
- Staten Island Ferry: two 12 ft aprons ≈ 400 pax/min.
- Bow loading ≈ 25-30% faster than side loading.
- Wait in terminal: ≈ 15 min max tolerable with little seating.

Reliability: Washington State Ferries on-time = departure within 10 min;
goal 95%; actual 72-92% by quarter (2021-2025). Long dwell from heavy car
loads is the main cause [V].

### 7.2 Car-carrying trains (Eurotunnel LeShuttle) [V]

- Check-in window: 2 h to 1 h before departure; boarding starts 25 min
  before; crossing ≈ 35 min; passengers stay in their cars.
- Same pattern as a vehicle ferry: holding lanes + timed boarding.

### 7.3 Cruise ships [K]

Turnaround day: thousands of passengers leave and thousands board in one
day (morning disembark, midday to afternoon embark). No numeric timeline
was found in this pass. Model [D]: a cruise call = one large disembark wave
in the morning and one embark wave over ≈ 4-5 h, with heavy taxi, bus and
parking demand. Treat as a scheduled event.

---

## 8. Intercity coaches [V-sec / K]

- Europe: top 3 operators hold > 70% of passengers in most countries
  (UK > 90%); airport links grew from 15.2% to 27.3% of coach traffic;
  intercity share fell from 81.7% to 69.9% (TRASPOL 2025, 2019-2024).
- US NHTS: bus ≈ 2% of long trips [V].
- Speed limiters in the EU: buses and coaches (M2, M3) 100 km/h; trucks (N2,
  N3) 90 km/h [V, pass 11: EUR-Lex summary of Directives 92/6/EEC and 2002/85/EC].

Game use [D]: coach = bus vehicle type on motorways with v0 ≤ 100 km/h
(EU) and a coach station or kerbside stop (curb dwell ≈ 10-20 min for
loading bags [D]).

---

## 9. Proposed gateway parameter set [D]

| Gateway | Arrival before departure | Dwell / processing | Access modes |
|---|---|---|---|
| Airport | domestic 0.45-1.9 h triangular; international +1 h | security ≈ 100-150 pax/h/lane | car drop-off, park, rental, taxi, ride-hail, rail, bus |
| HSR / intercity rail | ≈ 15 min (EC 2023 method) | train dwell 1-2 min (HSR), 30-60 s (regional) | transit, walk, car, taxi |
| Coach station | ≈ 10-15 min | bus dwell 10-20 min | transit, walk, car |
| Vehicle ferry | 30-60 min (holding lanes) | 10.7 veh/min/lane | car, truck, foot passengers |
| Car train | 1-2 h (LeShuttle) | board from 25 min before | car, truck |
| Motorway | - | rest every 4.5 h (EU) / 11 h (US truck limit) | - |

---

## 10. Remaining open items

1. Verified airport show-up curves (ACRP Report 25 / IATA ADRM are not
   free).
2. (Closed in pass 9.) Toll lane capacities.
3. Air-rail share on the US Northeast Corridor (Amtrak data).
4. Airport rail access shares outside the US (Oslo, Zurich, Hong Kong).
5. Cruise turnaround timelines with numbers.
6. (Closed in pass 11.) EU speed limiter rule.

## 11. Sources (read in this pass)

- BTS, America on the Go, long-distance patterns (NHTS 2001): https://www.bts.gov/archive/publications/america_on_the_go/long_distance_transportation_patterns/entire
- EC DG REGIO 2023, rail vs air: https://ec.europa.eu/regional_policy/sources/work/2023-rail-vs-air_en.pdf
- Rodrigue, Geography of Transport Systems, rail vs air: https://transportgeography.org/contents/chapter5/rail-transportation-pipelines/passenger-rail-market-share-against-air-inter-city/
- Steer, Rail or air: https://na.steergroup.com/en-us/insights/rail-or-air
- Chen 2017, HSR impacts on air in China: https://pmc.ncbi.nlm.nih.gov/articles/PMC7127363
- OAG, HSR and China aviation: https://www.oag.com/blog/high-speed-rail-china-aviation
- HCM basic freeway segments (course notes quoting HCM 7th): https://swash17.github.io/Freeway-Operations-Simulation/04-HCM_BasicFwySeg.html
- BTS, truck loadings on interstates: https://www.bts.gov/archive/publications/transportation_statistics_annual_report/2003/chapter_02/vehicle_loadings_on_the_interstate_highway_system
- FHWA truck parking report: https://ops.fhwa.dot.gov/Freight/documents/cmvrptcgr/index.htm
- FHWA truck parking supply study: https://www.fhwa.dot.gov/publications/research/safety/01158/3.cfm
- EU driving time rules: https://transport.ec.europa.eu/transport-modes/road/social-provisions/driving-time-and-rest-periods_en
- DOE FOTW 1319, DC fast charging sessions: https://www.energy.gov/cmei/vehicles/articles/fotw-1319-december-4-2023-ev-charging-paid-dc-fast-charging-stations-average
- AAA Thanksgiving 2024: https://newsroom.aaa.com/2024/11/nearly-80-million-americans-expected-to-travel-over-thanksgiving/
- China Spring Festival 2025: https://english.www.gov.cn/archive/statistics/202502/23/content_WS67bac78cc6d0868f4e8efe63.html
- UIC 406 (2013): https://tamannaei.iut.ac.ir/sites/tamannaei.iut.ac.ir/files/files_course/uic406_2013.pdf
- Train acceleration and stop penalties: https://pedestrianobservations.com/2018/06/28/the-value-of-modern-emus/
- TransitMatters regional rail appendix: https://transitmatters.org/appendix-b-technical-information
- NASEM 2024, Long Freight Trains: https://www.nationalacademies.org/read/27807/chapter/4
- Tokaido Shinkansen: https://wikiwand.com/en/articles/Tokaido_Shinkansen
- 12 Nozomi timetable (Trafficnews, 2020): https://trafficnews.jp/post/94525/3
- N700 series: https://en.wikipedia.org/wiki/N700
- Emery 2009, HSR capacity with ETCS: https://www.strc.ch/2009/Emery.pdf
- FAA airport capacity rules of thumb: https://www.faa.gov/sites/faa.gov/files/airports/northwest_mountain/sponsor_guide/airport-capacity-rules-of-thumb.pdf
- EUROCONTROL turnaround times: https://ansperformance.eu/economics/cba/standard-inputs/chapters/turnaround_time.html
- IATA 2024 traffic: https://www.iata.org/en/pressroom/2025-releases/2025-01-30-01/
- PolyU terminal operations model: https://www.polyu.edu.hk/aae/AAEVirtualLab/modules/terminal-operations/
- GAO 2025, airport ground access: https://files.gao.gov/reports/GAO-26-107817/index.html
- ACRP 2024, airport curbside operations: https://www.nationalacademies.org/read/27952/chapter/5
- NASEM 2023, ferry services (passenger): https://www.nationalacademies.org/read/26748/chapter/5
- NASEM 2023, ferry services (vehicle): https://www.nationalacademies.org/read/26748/chapter/6
- WSF on-time performance: https://wsdot.wa.gov/about/data/gray-notebook/gnbhome/mobility/ferries/ontime.htm
- LeShuttle, on the day: https://leshuttle.com/uk-en/travelling-with-us/before-you-go/on-the-day
- TRASPOL 2025 coach market: https://www.traspol.polimi.it/en/?p=2952
