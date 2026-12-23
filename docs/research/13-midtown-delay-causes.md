# Pass 13: why Midtown avenues are slow at midday

Question (2026-12-22): the model had a median avenue speed of 11.0 mph, the
E-ZPass data 4.9 mph (doc 12). This document gives measured values for the
causes. Tags: [V] read in the source or calculated here from the open data,
[V-sec] read through an automatic page reader, [K] not verified, [D] design
value or estimate.

## 1. Summary

1. The 4.9 mph value is good. Six other days (October to December 2026) give
   5.1 mph. Trip records of taxis and ride-hail cars and bus data agree.
2. The street system without traffic permits about 22 mph (03:00-05:00). So
   the signal timing alone does not cause the low speed.
3. The model had far too few people on the crosswalks. The real mean is about
   1,130 people per hour on each crosswalk. This is the largest known gap: the
   test of the core thread went from 11.0 to 6.8 mph with 8 times more people.
4. There are about 9,000 taxi and ride-hail stops per hour in the area.
5. Some links are slow because of a queue at a tunnel or a bridge, not because
   of the avenue itself.
6. No source was found for the share of taxi stops in a travel lane in Midtown
   or for a full set of turn counts. Sections 5 and 4 give estimates [D].

## 2. Do the two speeds measure the same thing?

### 2.1 E-ZPass data (Open Data `6a2s-2t65`)

Calculated here [V]: 35 avenue links between 34th and 57th Street, 11:00-14:00,
Wednesdays 14, 21 and 28 October, 4 and 18 November, 2 December 2026. A record
holds the median travel time of the tagged vehicles in 15 minutes. Records
with zero samples (26 %) were not used.

| Quantity | Value |
|---|---|
| Median of the link medians | 5.1 mph (doc 12, spring 2026: 4.9) |
| Median of the link space-mean speeds | 4.7 mph |
| Total length / total time of all links | 4.5 mph |
| Samples per record, typical | 3-48 |

Median link speed by hour (mph): 0 h 16.2, 1 h 18.5, 2 h 21.7, 3 h 21.9,
4 h 22.3, 5 h 21.4, 6 h 17.2, 7 h 10.7, 8 h 8.7, 9 h 6.5, 10 h 6.0, 11 h 5.6,
12 h 5.1, 13 h 4.6, 14 h 5.4, 15 h 5.7, 16 h 5.1, 17 h 5.0, 18 h 6.5, 19 h 8.1,
20 h 8.4, 21 h 8.8, 22 h 9.3, 23 h 10.7.

### 2.2 Other data

| Source | Value |
|---|---|
| Yellow taxi trips in the area, weekdays May 2026, 11-14 h (36,794 trips) | 3.6 mph door to door; fit 284 s + 5.2 mph [V] |
| Uber and Lyft trips, same area and time (40,033 trips) | 3.9 mph door to door; fit 268 s + 5.2 mph [V] |
| Buses, 12-14 h, September and October 2026 (MTA `kufs-yh3x`), stops included | 1st Ave 5.4, 2nd 4.4, 6th 3.4, 7th 3.9, 8th 2.4, Lexington 3.9, 11th 6.1; 34th St 4.4, 42nd 4.0, 57th 3.1 mph [V] |

The fit has an error in the distance variable, so 5.2 mph can be somewhat high
and the fixed time somewhat long.

### 2.3 Differences of definition

| Item | E-ZPass | `examples/midtown_check.rs` |
|---|---|---|
| Vehicles | only those that pass both readers, 7-8 blocks apart | all cars on the link, also those that turn |
| Junctions | included | time and distance in the junction are left out |
| Average | median travel time | total distance / total time |
| Stops for passengers | included when the vehicle continues to the next reader | none in the model yet |

The left-out junctions make the model value too LOW by approximately 5-10 %
[D], because the vehicles do not stop there. The median makes the E-ZPass value
about 8 % HIGHER than a space mean. Thus the real gap is a little larger than
11.0 against 4.9. Recommended: measure in the model as the readers do. Record
the time of each vehicle that passes 34th and 42nd (42nd and 49th, 49th and
57th) Street on one avenue, and compare the medians.

### 2.4 Links with a queue from outside

| Link | Fall 2026 | Probable cause [D] |
|---|---|---|
| 8th Ave northbound, 34th-42nd | 2.1 mph | bus terminal, Penn Station, Lincoln Tunnel |
| 10th Ave northbound, 34th-42nd | 2.5 mph | Lincoln Tunnel entrance |
| 6th Ave northbound, 34th-42nd | 2.5 mph | Herald Square |
| 2nd Ave southbound, 57th-49th | 2.8 mph | Queensboro Bridge, Queens-Midtown Tunnel |

Do not add more people or taxi stops only to reach these values. A limit on
the flow into the tunnels is the correct model.

## 3. People on foot

### 3.1 Sources

- MIT City Form Lab model (Sevtsuk, Basu and others, Nature Cities 2025): a
  flow for each sidewalk side and crosswalk of the city, calibrated to 1,011
  counts, for 2018-2019. Weekday hours 08:00, 12:30 and 17:00. Read from the
  Vital City map tiles [V]. These are estimates, not counts.
- NYC DOT counts, `cqsj-cfgu`, May and September 2026 [V]. AM is 07-09 h and PM
  16-19 h on a weekday. MD is 12-14 h on a SATURDAY.
- Two environmental studies with counts of 2019 near Grand Central [V-sec].

The values for all 336 junctions and all blocks are in the project files,
`research/data/midtown_pedestrians_2019.json`. The licence of the source is
not known, so the table is not in this repository.

### 3.2 Check of the MIT values

| Sum of 14 DOT sites | MIT model 2018-2019 | DOT 2026 |
|---|---|---|
| Weekday morning, people/h | 36,400 | 30,600 |
| Weekday evening | 50,500 | 52,500 |
| Saturday midday | 21,300 | 41,000 |
| Weekday midday | 43,200 | no count |

The weekday evening sum agrees within 4 %, but single sites differ by up to
1.8 times (8th Ave at 44th Street: 3,600 against 6,600). The DOT value is a
mean of three hours and the MIT value is one peak hour. Do not use the weekend
values. Nine DOT sites with counts in both years had 18 % fewer people in May
2026 than in May 2019.

**Weekday midday = 0.85 x the DOT weekday PM count per hour** [D]. Basis: MIT
0.86 at the 14 sites. The Grand Central counts give 0.66-0.85 of the PM PEAK
hour, which is higher than the three-hour mean.

### 3.3 Weekday midday values (people per hour, both directions)

| Avenue | One crosswalk across the avenue | One crosswalk across the side street | Both sidewalks of the avenue |
|---|---|---|---|
| 11th | 210 | 268 | 580 |
| 10th | 334 | 388 | 740 |
| 9th | 759 | 912 | 1,670 |
| 8th | 1,304 | 1,389 | 2,770 |
| 7th | 1,558 | 1,682 | 3,490 |
| 6th | 1,867 | 1,657 | 3,770 |
| 5th | 1,948 | 1,782 | 3,810 |
| Madison | 1,834 | 1,778 | 3,820 |
| Park | 1,218 | 1,388 | 2,430 |
| Lexington | 1,469 | 1,626 | 3,230 |
| 3rd | 1,178 | 1,441 | 2,860 |
| 2nd | 603 | 767 | 1,510 |
| 1st | 245 | 304 | 615 |

All crosswalks: mean 1,134, 10 % below 239, median 1,177, 90 % below 1,901.
Cross streets, both sidewalks: mean 1,270-2,580 by street (42nd 2,580, 57th
2,160, 34th 1,980), mostly 2,000-4,000 between 8th and Lexington and 250-1,000
west of 10th and east of 2nd Avenue.

Counts of 2019 at 12:15-13:15 [V-sec]: Lexington Ave at 42nd Street 1,736 to
2,415 for each crosswalk; Madison Ave at 42nd Street 1,502 and 1,841.

## 4. Turning cars that wait for people

HCM method (FHWA-RD-98-106) [V-sec]:

- `v_g = v_ped x C / g` (people per hour of green, not more than 5,000)
- occupancy `OCC = v_g / 2000` up to 1,000, then `0.4 + v_g / 10000` (max 0.9)
- factor on the saturation flow `A = 1 - OCC` when the turning lanes are as
  many as the receiving lanes, `A = 1 - 0.6 OCC` when there are more receiving
  lanes (the car can go around the people)

Capacity of one turn lane, calculated with 1,900 veh/h, 0.90 for a city centre,
0.85 for the turn radius [D] and a cycle of 90 s:

| People/h on the crosswalk | Out of the avenue (47 s green), one receiving lane | same, two or more lanes | Out of the street (33 s), one lane | same, two or more lanes |
|---|---|---|---|---|
| 250 | 577 | 650 | 351 | 424 |
| 500 | 396 | 541 | 247 | 361 |
| 1,000 | 310 | 490 | 174 | 318 |
| 1,500 | 237 | 446 | 102 | 274 |
| 2,000 | 165 | 402 | 53 | 245 |

Use this table to test the model at one junction. A model in which each car
waits until the full crosswalk is empty gives values that are too low, and the
queue then blocks a through lane. The method stops at 5,000 people per
hour of green, so the street values at 2,000 are at its limit.

Share of vehicles that turn: no full count was found. Known values: turn
volumes below 120 veh/h in the peak hour at typical mixing zones of Manhattan
avenues (NYC DOT 2018), below 100 for the right turn from 9th Avenue at 42nd
Street, up to 200 for the left turn from 43rd Street into 9th Avenue (NYC DOT,
Hell's Kitchen) [V-sec]. With 900-1,900 veh/h on an avenue this is about
5-13 % for one turn movement. Design value: 10 % [D].

## 5. Taxi and ride-hail stops

TLC trip files of May 2026, 20-21 weekdays, 12 taxi zones (48, 50, 100, 161,
162, 163, 164, 170, 186, 229, 230, 233), 12:00-14:00 [V]:

| Per hour | Pick-ups | Drop-offs |
|---|---|---|
| Yellow taxis | 1,770 | 1,750 |
| Uber and Lyft | 2,860 | 2,620 |
| Total | 4,630 | 4,370 |

Together 9,000 stops per hour. The value of doc 12 (5,100 + 5,100, year 2023)
is 10-17 % higher. Black cars and other small companies are not included.
The zones are a little larger than the model area. The evening is higher:
7,000 pick-ups per hour at 18 h. Highest zones at midday: Midtown Center (161)
714 pick-ups and 717 drop-offs, Times Square (230) 485 and 472, Midtown East
(162) 484 and 492.

Only 23 % (ride-hail) to 36 % (yellow) of the trips that start in the area
also end there.

Time at the kerb:

| Stop | Median | Mean | 90 % |
|---|---|---|---|
| Uber, arrival to start of trip (86,703 trips) [V] | 47 s | 76 s | 121 s |
| Lyft, same (27,867 trips) [V] | 49 s | 84 s | 206 s |
| Drop-off, Seattle [V-sec] | 11 s | 32 s [D, log-normal fit] | 72 s |
| Stop in the travel lane, Seattle (all) [V-sec] | 14 s | - | - |

Suggested [D]: pick-up log-normal, median 48 s, sigma 0.95, cut at 300 s;
drop-off median 11 s, sigma 1.47, cut at 180 s. A yellow taxi on the street
picks up faster than an ordered car: median 20 s.

Share in a travel lane: in Seattle 7-26 %, higher when the loading zone was
occupied [V-sec]. No Midtown count was found. The metered kerb was full at
midday: Midtown East 104 % and Midtown West 66 % (after the toll, camera
survey of 10 and 8 block faces) [V-sec]. Suggested [D]: 60 % of the stops in the
lane next to the parked cars, with 40-80 % as the test range. The other stops
use a bus stop, a hydrant or a free place.

The model area has about 630 street and avenue blocks, so one block has
approximately 14 stops per hour. At a mean of 60 s and 60 % in the lane, a block has a stopped car in a travel
lane for about 14 % of the time. This agrees with the small effect in the test
of the core thread (11.0 to 10.0 mph).

## 6. Deliveries and double parking

Camera survey for the toll (NYC DOT, one picture each 5 minutes, one weekday,
metered block faces) [V-sec]: double-parked vehicles in one day, before and
after the toll: Midtown East 17 and 19 on 10 block faces, Midtown West 10 and
18 on 9. About half were commercial vehicles. This is approximately 2 per
block face per day, so double parking of trucks is not the main cause on
these blocks. A picture each 5 minutes misses most short stops.

Kerb lanes of the avenues are often not travel lanes at midday: the rush-hour
lanes on 6th, 8th and 9th Avenue are open only 16-19 h (Section 7).

## 7. Signals and lanes

| Item | Value |
|---|---|
| Cycle | 90 s (three NYC sources) [V-sec] |
| Avenue green / street green | 45-49 s / 31-35 s, and 5 s of yellow and all-red for each phase [V-sec]; 45-46 s at 9th Ave and 42nd-43rd St [V-sec] |
| Model | 57 % of the vehicle green, about 46 s: correct |
| Head start for people (LPI) | 7 s or more [V-sec]; 7 s at 9th Ave and 41st St |
| Junctions with an LPI | 225 of the 336 junction positions (67 %) [V, `xc4v-ntf4`, December 2026] |
| Phases only for people | 11 places at junctions, and mid-block signals on 34th, 42nd, 53rd and 57th St [V, `8kuj-2n3u`] |
| Green wave at 15 mph | 3rd Ave 60th-96th St (2025); 1st, 2nd and 8th Ave south of 34th St (2026). Not in the model area [V-sec] |

LPI by avenue (of 24 streets): 11th 17, 10th 24, 9th 22, 8th 21, 7th 21,
6th 17, 5th 4, Madison 13, Park 15, Lexington 12, 3rd 16, 2nd 23, 1st 19,
12th 1. An LPI of 7 s takes 7 of about 46 s (15 %) from the cars of the phase
in which it is used.

Lanes that cars cannot use at midday (`ycrg-ses3`) [V]: 5th Ave two bus lanes
(24 h), Madison two bus lanes (24 h; the data call them shared), 1st, 2nd and
3rd one bus lane (24 h on many blocks), Lexington one (to 13 h or 24 h),
34th St one for each direction, 42nd St one on most blocks. The model counts
travel lanes from the street centre line file and has no bus lanes. NYC DOT
(2017) gives 2-3 lanes for general traffic on 5th Avenue, where the model has 4.
Check the lane counts of 5th and Madison first.

## 8. What to change in the model, in order

1. People on foot as in Section 3.3 (in work in the core thread). Check one
   junction against the table of Section 4.
2. Bus lanes on 5th and Madison Avenue (two lanes), then 1st, 2nd, 3rd,
   Lexington, 34th and 42nd. Cars may enter only to turn right.
3. LPI of 7 s at 67 % of the junctions.
4. Taxi stops: 9,000 per hour, times of Section 5. Trips that start and end in
   the area also add the missing traffic on the cross streets.
5. Limit of the flow into the Lincoln Tunnel and to the Queensboro Bridge.
6. Measure speed between virtual readers (Section 2.3).

## 9. Limits

- MIT values are a model for 2018-2019.
- Turn shares and the share of taxi stops in a travel lane are estimates.
- Offsets of the signals are not public.
- Blocked junctions and work zones have no numbers for Midtown yet.

## 10. Sources

- E-ZPass 2026: https://data.cityofnewyork.us/d/6a2s-2t65
- Pedestrian counts: https://data.cityofnewyork.us/d/cqsj-cfgu
- LPI: https://data.cityofnewyork.us/d/xc4v-ntf4 ; pedestrian phases: https://data.cityofnewyork.us/d/8kuj-2n3u
- Bus lanes: https://data.cityofnewyork.us/d/ycrg-ses3
- TLC trip files: https://www.nyc.gov/site/tlc/about/tlc-trip-record-data.page
- Bus segment speeds: https://data.ny.gov/d/kufs-yh3x
- MIT pedestrian model: https://www.nature.com/articles/s44284-025-00383-y ; map: https://vital-city-nyc.github.io/pedestrian-flows-nyc/
- 175 Park Avenue FEIS, chapter 9: https://www.nyc.gov/assets/planning/download/pdf/applicants/env-review/proj-commodore/09-feis.pdf
- 343 Madison Avenue FEIS, chapter 9: https://www.nyc.gov/assets/planning/download/pdf/applicants/env-review/343-madison-ave/09-feis.pdf
- FHWA-RD-98-106, chapter 4: https://www.fhwa.dot.gov/publications/research/safety/pedbike/98106/chapter4_2.cfm
- 5th Avenue lanes (NYC DOT 2017): https://www.nyc.gov/html/dot/downloads/pdf/5th-ave-61-34th-sept2017.pdf
- Cycling at a Crossroads: https://www.nyc.gov/html/dot/downloads/pdf/cycling-at-a-crossroads-2018.pdf
- Hell's Kitchen study: https://nyc.gov/html/dot/downloads/pdf/2014-hells-kitchen-final-report.pdf
- Midtown pedestrian network (signal splits): https://www.nyc.gov/assets/planning/download/pdf/plans/transportation/mmp1_full.pdf
- Barnes Dance study (LPI, cycle): https://www.nyc.gov/html/dot/downloads/pdf/barnes-dance-study-sept2017.pdf
- Seattle passenger loading: https://urbanfreightlab.com/wp-content/uploads/2023/04/Testing-Curbside-to-Mitigate.pdf
- Toll parking study: https://www.nyc.gov/html/dot/downloads/pdf/central-business-district-tolling-program-parking-study.pdf
- Green wave: https://www.nyc.gov/html/dot/html/pr2026/nyc-dot-to-install-green-wave-signal-timing.shtml and https://www.nyc.gov/html/dot/html/pr2025/bike-lane-traffic-signal-third-ave.shtml
