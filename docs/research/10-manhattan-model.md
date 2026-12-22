# Research Pass 10b: Manhattan Data and Calibration Model

Status: pass 10. Date: 2026-12-20.
Tags: **[V]** read in the cited source in this pass, **[V-sec]** read in a
reliable secondary source, **[K]** not verified, **[D]** design proposal.

Purpose: a data set and a list of calibration targets so that the
simulation can run a Manhattan scenario and compare the result with real
measurements.

---

## 1. Street network

### 1.1 Grid geometry (Commissioners' Plan of 1811) [V-sec]

| Item | Value |
|---|---|
| Grid rotation | ≈ 29° east of true north |
| Cross streets (numbered, E-W) | 60 ft (18.3 m) wide |
| Wide crosstown streets | 100 ft (30.5 m): 14, 23, 34, 42, 57, 72, 79, 86, 96, 106, 116, 125, 135, 145, 155 St |
| Avenues (N-S) | 100 ft (30.5 m) wide |
| Block N-S | ≈ 200 ft (61 m) + 60 ft street → ≈ 260 ft (79 m) per step; ≈ 20 blocks per mile |
| Block E-W (between avenues) | 1st-2nd 650 ft; 2nd-3rd 610 ft; 3rd-6th 920 ft; 6th-12th 800 ft (186-280 m) |
| Counts | 12 numbered avenues + A-D; 155 cross streets in the plan; ≈ 2,000 blocks |
| Broadway | older road, diagonal, not part of the plan (creates the "bowtie" squares: Times, Herald, Madison, Union) |
| South of Houston / Greenwich Village | not on the grid (older irregular streets) |

Note: grid dimensions are from the plan; real built widths vary
(sidewalks, bike lanes, plazas). Use OSM or NYC LION geometry for real
lane counts.

### 1.2 Operations [V / K]

- Signalized intersections: **2,862 in Manhattan**, 13,543 citywide
  (NYC DOT, March 2022) [V].
- Cycle lengths: 45-120 s depending on area [V]; typical values 60, 90 or
  120 s. NYC DOT gives **90 s** for 7th Avenue and West 34th Street [V, pass 11].
- Most avenues and most cross streets are **one-way** (alternating
  directions on the streets); wide crosstown streets are mostly two-way
  [K, use network data].
- Avenues are coordinated ("green wave"). NYC DOT 2026: new green waves at
  **15 mph** on 1st, 2nd and 8th Avenues (parts); 3rd Ave (59-96 St) green
  wave: overnight speeding down, daytime speeds about the same; cyclists
  crossing on green 81% → 85% [V].
- Default speed limit 25 mph citywide [K, since 2014]. No right turn on red
  in NYC unless a sign allows it [K]. (Region preset: NYC = RTOR off.)
- Leading pedestrian intervals: 2,173 installed citywide by September 2017;
  city reports show ≈ 300-800 more each year in 2022-2024 [V, pass 11]. The
  locations are open data ("VZV Leading Pedestrian Intervals").

---

## 2. Demand: the Manhattan CBD (south of 60th Street)

### 2.1 Hub Bound Travel (NYMTC), persons per weekday [V]

| Item | 2019 | 2024 |
|---|---|---|
| Persons entering + leaving (24 h) | 7.66 million | ≈ 6.3 million |
| Persons entering (24 h) | 3.86 million | 3.20 million |
| Peak hour entering (8-9 AM) | 619,503 | 452,000 |
| Peak hour leaving (5-6 PM) | - | 406,000 |
| **Persons** entering in autos, taxis, vans, trucks | 909,782 | ≈ 785,000 |
| **Vehicles** entering (autos, taxis, vans, trucks) | 727,934 (see the caution) | **618,970** |
| Vehicles leaving | 715,725 | 607,345 |
| Buses entering | 11,190 | 9,067 |
| Net accumulation of vehicles, peak (12-1 PM) | 80,998 (see the caution) | **64,491** |
| Bicycle trips (in + out) | ≈ 65,600 | ≈ 98,000 (1.6% share) |

2019 entering by mode (24 h): subway 2,227,992 (≈ 58%); auto, taxi, van,
truck 909,782 (≈ 24%); suburban / intercity rail 344,461 (≈ 9%); bus
276,226 (≈ 7%); ferry 61,021 (≈ 2%); bicycle 32,510 (≈ 1%); tram 3,716.

2019 peak hour entering (8-9 AM): subway 401,319; suburban rail 96,589;
auto/taxi/van/truck 54,796; bus 50,512; ferry 12,020; bicycle 3,781.

**Pass 11 correction.** The first version gave 785,000 as *vehicles*. It is
*persons*. The 2024 report gives 618,970 vehicles.

Net accumulation = vehicles in minus vehicles out. (If you add the hourly
values of §2.1c from midnight, the peak is 57,676; from the minimum at 4 AM it
is 69,016. The report prints 64,491 and does not explain its zero point.)
It does **not** count the ≈ 76,000 vehicles that CBD residents own, and it
includes parked vehicles. It is not the number of vehicles that move. Do not
compare it directly with the vehicle count of the simulation.

Vehicles entering + leaving by sector (2019): 60th Street 595,669;
Brooklyn 413,190; Queens 251,233; New Jersey 183,567; total 1,443,659.
**Caution for 2019.** NYMTC published an addendum in April 2021: the Brooklyn
Bridge count in the 2019 report is not accurate. The better count is 64,560
in + 56,943 out = 121,503 (report: 104,395 + 53,737 = 158,132). With this count,
the 2019 total is ≈ 688,000 vehicles in and ≈ 1,407,000 in + out, and the 2019
peak accumulation (80,998) is too high. **Use 2024 as the base year.**

### 2.1b Vehicles by crossing, 2024 (NYMTC, one fall weekday) [V, pass 11]

| Crossing | In, 24 h | Out, 24 h | In, 8-9 AM | Out, 5-6 PM |
|---|---|---|---|---|
| FDR Drive (at 60th St) | 82,034 | 66,265 | 4,891 | 3,029 |
| West Side Highway (at 60th St) | 58,775 | 49,581 | 4,313 | 2,273 |
| Other 60th St avenues (sum) | 129,623 | 130,921 | 6,769 | 8,213 |
| Brooklyn Bridge | 46,993 | 56,042 | 2,646 | 2,835 |
| Manhattan Bridge | 35,373 | 34,906 | 2,273 | 2,335 |
| Williamsburg Bridge | 41,752 | 46,180 | 2,206 | 2,530 |
| Hugh L. Carey Tunnel | 34,808 | 27,215 | 3,166 | 1,952 |
| Queens-Midtown Tunnel | 47,901 | 37,736 | 3,470 | 2,537 |
| Queensboro Bridge (without the ramp that goes north) | 48,557 | 64,980 | 2,921 | 4,062 |
| Holland Tunnel | 43,654 | 38,020 | 2,410 | 2,041 |
| Lincoln Tunnel (+ 5,514 buses each way) | 49,500 | 55,499 | 3,722 | 3,350 |
| **Total** | **618,970** | **607,345** | **38,787** | **35,157** |

Avenues at 60th St, in 24 h: Second 33,419; Columbus 20,814; Fifth 16,395;
Park 15,844; Lexington 12,889; Broadway 11,774; West End 10,523; York 7,965.
Out: First 26,601; Third 20,711; Park 15,915; York 15,136; Amsterdam 15,114;
Madison 12,331; Central Park West 10,217; Broadway 8,133; West End 6,763.

### 2.1c Vehicles by hour, 2024 [V, pass 11]

| Hour | In | Out | Hour | In | Out |
|---|---|---|---|---|---|
| 0 | 12,044 | 18,589 | 12 | 29,499 | 28,447 |
| 1 | 7,580 | 10,787 | 13 | 29,432 | 30,878 |
| 2 | 5,458 | 6,965 | 14 | 30,996 | 33,431 |
| 3 | 5,815 | 5,896 | 15 | 32,308 | 37,160 |
| 4 | 10,191 | 8,159 | 16 | 31,487 | 36,543 |
| 5 | 23,310 | 14,007 | 17 | 31,510 | 35,157 |
| 6 | 35,270 | 22,531 | 18 | 31,293 | 34,835 |
| 7 | 38,501 | 26,937 | 19 | 30,189 | 34,386 |
| 8 | 38,787 | 25,975 | 20 | 27,333 | 32,372 |
| 9 | 35,921 | 24,742 | 21 | 26,612 | 30,766 |
| 10 | 31,526 | 26,399 | 22 | 24,639 | 30,319 |
| 11 | 30,194 | 26,986 | 23 | 19,075 | 25,078 |

Use this table for the 24-hour demand curve. The curve is flat: from 6 AM to
8 PM each hour has 4.8-6.3% of the daily entries.

### 2.2 East River bridges (NYC DOT, 2024 averages) [V]

| Bridge | Vehicles/day | Cyclists/day | Pedestrians/day | Road lanes | Rail |
|---|---|---|---|---|---|
| Brooklyn | 103,051 | 5,504 | 28,845 | 5, **no trucks** | - |
| Manhattan | 70,293 | 6,391 | 3,413 | 7 (upper + lower) | 4 subway tracks (the source says "four transit train lines") |
| Williamsburg | 87,987 | 8,645 | 4,440 | 8 (4 roadways × 2); trucks on the outer roadways only | 2 tracks (J, M, Z) |
| Queensboro | 129,874 | 7,568 | 2,785 | 8 (4 upper, 4 lower); trucks on the lower level only; south outer roadway is for pedestrians since 2025 | - |

These counts agree with §2.1b to within 0.1%, except Queensboro: the 129,874
includes vehicles that use the ramp to the north and do not enter the CBD
(NYMTC count without them: 113,537) [pass 11].

Bike counts 2019 → 2024: 20,624 → 28,108 on the four bridges.

### 2.3 Transit [V]

- Subway 2019: 472 stations, > 665 mainline track miles, 6,684 cars, 1.698
  billion trips/year, **5.5 million per average weekday**. Busiest:
  Times Sq-42 St 65.0 M/year; Grand Central 45.7 M; 34 St-Herald Sq 39.4
  M; 14 St-Union Sq 32.4 M; Fulton St 27.7 M.
- Bus 2019: 5,927 buses; 234 local, 20 SBS, 73 express routes; 2.2 million
  weekday trips. Busiest: M15 (14.5 M/year).
- Citywide bus average speed ≈ 7.4 mph (2015-2017) [V].

### 2.4 Pedestrians [V]

- Times Square: 200,000-250,000 pedestrians/day; ≈ 220,000 in 2024; up to
  330,000 on peak days (27 cameras, 33 count zones).
- ≈ 50% of trips in the Manhattan core are on foot; 95-97% of transit
  connections are on foot (NYC DOT 2018).

### 2.5 Citywide mode share (2017 survey, NYC DOT) [V]

Car 32%, walk 28%, subway 23%, bus 8%, for-hire vehicle 3%, bike 3%,
other 3%.

---

## 3. Speeds (calibration targets) [V]

| Area | Value | Source |
|---|---|---|
| CBD average taxi speed, 2010-2017 | 9.1, 8.8, 9.1, 8.5, 8.0, 7.4, 7.2, 7.1 mph | NYC DOT Mobility Report 2018 (checked in pass 11) |
| Midtown core (35th-59th St, 9th Ave to East River), 2010-2017 | 6.4, 6.1, 6.5, 5.9, 5.5, 5.1, 5.0, 5.0 mph; ≈ 30% slower than CBD | same |
| Midtown core 2024 (before pricing) | **< 5 mph**, record low | RPA, from NYC DOT taxi / FHV GPS data |
| CBD (zone) 2024 | ≈ 7 mph | same |

---

## 4. Congestion pricing (Congestion Relief Zone, from 5 January 2025)

### 4.1 Rules [V]

- Zone: Manhattan local streets at and south of 60th Street; FDR Drive,
  West Side Highway / Route 9A and Hugh L. Carey Tunnel links to West
  Street are excluded.
- Peak 05:00-21:00 weekdays, 09:00-21:00 weekends; overnight 75% lower.
- Tolls (E-ZPass, peak / overnight): car and small commercial **$9 /
  $2.25**; motorcycle $4.50 / $1.05; small truck and some buses $14.40 /
  $3.60; large truck and tour bus $21.60 / $5.40. Cars charged once per day.
- Tunnel crossing credits (peak only): up to $3 car, $7.20 small truck, $12
  large truck (Lincoln, Holland, Queens-Midtown, Carey).
- Taxi / black car $0.75 per trip, high-volume FHV $1.50 per trip.
- Planned rise: $12 (2028), $15 (2031).

### 4.2 First-year results (MTA / Governor, January 2026) [V]

| Item | Change |
|---|---|
| Vehicle entries | **-11%**, ≈ 27 million fewer, ≈ 73,000 fewer per day |
| VMT in the zone | -7.1% |
| Weekday speeds in the zone | +4% (weekends +6.2%); trucks +5.6% |
| AM rush speeds on crossings | +23% average: Holland +51%, Queensboro +29.3%, Williamsburg +28.3%, Lincoln +24.7%, Queens-Midtown +18.4%, Brooklyn +15%, Carey +10.8%, Manhattan Br +6.7% |
| Bus speeds in zone | +2.3% |
| Transit trips into zone | subway +9%, express bus +7.8%, local bus +8.4% |
| Crashes / injuries in zone | -7% / -8% |
| Noise complaints (horns) | -17% |
| PM2.5 | -22% (Cornell study) |
| Outside the zone | BQE -5%, Cross Bronx -7.4%, Major Deegan -7.1% (no displacement increase) |
| Net revenue | ≈ $550 million (year) |

Note: these are agency results (most compare with 2024). Treat them as
official claims, not peer-reviewed.

Independent study (Cook et al., NBER working paper 33584, Google Maps data,
September 2024 to February 2025) [V, pass 11]:

- Speeds in the zone rose by **11%** (abstract) to ≈ 15% (weekday peak hours,
  later text of the paper); raw values 8.2 → 9.7 mph. The effect is near zero
  before 11 AM and more than 20% from 1 PM to 7 PM.
- Roads that zone trips use most: ≈ +16%. Roads that they use least: ≈ +4%.
- No significant change in PM2.5. This does not agree with the -22% above.

The MTA speed gain (+4%) and the study gain (+11 to +15%) differ because the
data, hours and periods differ. Use +4 to +15% as the target band.

Model check [D]: with elastic demand and a $9 cordon cost (VOT from pass
3), the model should give ≈ -10% car entries, a small speed rise inside
(because entries fall less than capacity limits bind), large speed rises
at the crossings (bottlenecks), and no rise on bypass roads.

---

## 5. Open data for a Manhattan scenario [V]

| Need | Data set |
|---|---|
| Street geometry, lanes, direction | NYC LION street centerline [K: name known, not opened]; or OpenStreetMap |
| Taxi and FHV trips (OD by taxi zone, times) | TLC Trip Record Data: yellow (2009-), green (2013-), FHV (2015-), HVFHV (2019-); monthly Parquet; taxi zone shapefile; `cbd_congestion_fee` field from 2025 |
| Traffic counts | NYC Open Data "Automated Traffic Volume Counts" (ATR counts at bridges and roads; JSON / CSV) |
| CBD entries by mode and hour | NYMTC Hub Bound Travel (annual) |
| Taxi / FHV speeds in the CBD | MTA "Central Business District Taxi and For-Hire Vehicle Speeds, beginning October 2019" (data.gov) |
| Bridge counts | NYC DOT bridge pages and East River bridge count series 1980-2024 |
| Subway ridership | MTA ridership data (station level) |
| Pedestrians | Times Square Alliance counts; NYC DOT bi-annual pedestrian counts [K] |

---

## 6. Proposed Manhattan scenario [D]

1. **Area**: Manhattan south of 60th Street (the CBD) first; the full
   island later. Edges = the river crossings + 60th Street sector.
2. **Network**: generated from OSM / LION (lanes, one-way, turn bans);
   signals at all 2,862 Manhattan locations; 90 s cycle with avenue
   progression (offsets from a 15-30 mph wave).
3. **Demand** (weekday): car + taxi + truck entries from Hub Bound by
   hour and sector; inner trips from TLC zones (taxi / FHV), scaled to
   total vehicles; pedestrians and subway from Hub Bound and station
   ridership; buses from GTFS [K].
4. **Rules**: NYC preset (RTOR off, 25 mph, LPIs, "don't block the box"
   [K]).
5. **Targets** (pass when within ±15%):
   - Vehicles entering ≈ 619,000 per weekday, by crossing (§2.1b) and by hour
     (§2.1c), 2024.
   - Net accumulation peak ≈ 64,500 at 12-1 PM (includes parked vehicles;
     compare in minus out, not the number of moving vehicles).
   - CBD average speed ≈ 7 mph; Midtown core < 5 mph (2024 base).
   - Bridge daily volumes from §2.2.
   - AM peak hour (8-9) persons entering in road vehicles ≈ 55,000 (2019).
   - With pricing on: entries -11%, speeds +4 to +15%, crossing speeds +7-51%.
6. **Scale**: ≈ 620,000 vehicle entries/day + ≈ 3-4 million transit and
   walking trips → micro simulation for vehicles is possible (pass 3
   budget); pedestrians in meso / aggregated form except hot spots (Times
   Square).

## 7. Remaining open items

1. LION data format and turn-restriction tables.
2. Real signal timing plans (NYC DOT does not publish them in the pages
   read).
3. (Closed in pass 11.) Hourly vehicle entries and exits: §2.1c.
4. NYC DOT pedestrian count program values.
5. Peer-reviewed evaluation of congestion pricing (pass 11 added a working
   paper; a journal version was not read).

## 8. Sources (read in this pass)

- Commissioners' Plan of 1811: https://en.wikipedia.org/wiki/Commissioners%27_Plan_of_1811
- NYC DOT traffic signals: https://www.nyc.gov/html/dot/html/infrastructure/signals.shtml
- NYC DOT green wave (amNY, 2026): https://www.amny.com/nyc-transit/dot-green-wave-signal-timing-manhattan/
- NYC Street Design Manual, signal timing: https://www.nycstreetdesign.info/geometry/signal-timing-applications
- Hub Bound Travel 2019: https://www.nymtc.org/portals/0/pdf/hub%20bound/2019%20hub%20bound/dm_tds_hub_bound_travel_2019.pdf
- Hub Bound Travel 2024, full report: https://www.nymtc.org/sites/default/files/2026-12/2024%20Hub%20Bound%20Report.pdf
- Addendum to Hub Bound 2019 (Brooklyn Bridge): https://www.nymtc.org/sites/default/files/rfp/ADDENDUM-to-HB2019_April_2021.pdf
- Cook et al., congestion pricing in New York: https://nber.org/papers/w33584
- NYC DOT Barnes Dance study 2017 (cycle lengths, LPI count): https://www.nyc.gov/html/dot/downloads/pdf/barnes-dance-study-sept2017.pdf
- Hub Bound Travel 2024 summary (Metro Magazine): https://www.metro-magazine.com/news/manhattans-central-business-district-travel-climbs-to-63-million-daily-trips-as-transit-leads-growth
- NYC DOT Brooklyn / Manhattan / Williamsburg / Queensboro bridge pages: https://www.nyc.gov/html/dot/html/infrastructure/brooklyn-bridge.shtml , https://www.nyc.gov/html/dot/html/infrastructure/manhattan-bridge.shtml , https://www.nyc.gov/html/dot/html/infrastructure/williamsburg-bridge.shtml , https://nyc.gov/html/dot//html/infrastructure/queensboro-bridge.shtml
- East River bridge bicycle counts 1980-2024: https://nyc.gov/html/dot/downloads/pdf/east-river-bridge-counts-24hrs-1980-2024.pdf
- MTA subway and bus facts 2019: https://www.mta.info/agency/new-york-city-transit/subway-bus-facts-2019
- Times Square Alliance counts: https://www.timessquarenyc.org/business-community/market-research-data
- NYC DOT Mobility Report 2018: https://www.nyc.gov/html/dot/downloads/pdf/mobility-report-2018-print.pdf
- RPA, congestion 2024: https://rpa.org/latest/lab/congestion-has-never-been-worse-the-need-for-congestion-pricing-never-greater
- MTA Congestion Relief Zone toll: https://www.mta.info/fares-tolls/tolls/congestion-relief-zone/about
- MTA first-anniversary results: https://www.mta.info/press-release/icymi-less-traffic-better-transit-its-first-anniversary-governor-hochul-celebrates
- TLC trip record data: https://www.nyc.gov/site/tlc/about/tlc-trip-record-data.page
- NYC automated traffic volume counts: https://catalog.data.gov/dataset/automated-traffic-volume-counts
- MTA CBD taxi / FHV speeds data set: https://catalog.data.gov/dataset/mta-central-business-district-vehicle-speeds-beginning-october-2019
