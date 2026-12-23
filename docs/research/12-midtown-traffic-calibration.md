# Pass 12: speed spread and Midtown midday traffic

Question (2026-12-22): do the cars of the model differ too much in speed, and
does the Midtown scenario look like a Manhattan street in the day? Both were
wrong. Tags: [V] read in the source, [D] design value.

## 1. Speed spread between drivers of one street

| Source | Value |
|---|---|
| MnDOT 2023-22, urban streets with limits of 20-35 mph | SD of the speed at one site 3.2-6.4 mph, typically 4.7 mph; 85th percentile about 4.1 mph above the mean [V] |
| NHTSA NTSS 2009 and 2015 | 56-60 % of free-flowing drivers above the limit, 31-37 % more than 5 mph above [V]. These surveys pool many streets |

The old fit (SD 0.19 of the limit) matched the tails of the NHTSA surveys.
Those tails also hold the differences between streets. The new factor is
N(1.04, 0.135), cut to 0.75-1.4. With the driver types and the slow drift the
SD is 14 % of the mean (before: 19 %): 3.6 mph at a 25 mph limit, 5.0 mph at
35 mph. 90 % of the drivers want 0.82-1.29 x the limit (before: 0.73-1.37).

## 2. Midtown weekday midday

| Quantity | Value | Source |
|---|---|---|
| Avenues | about 900-2,400 veh/h | NYC DOT counts, Open Data `7ym2-wayt` [V] |
| Cross streets | 270-1,180, typically 400-650 veh/h | same [V] |
| Avenue speed, 34th-57th St, 11:00-14:00 | median 4.9 mph, 1.7-16.9 mph | E-ZPass readers, Open Data `6a2s-2t65` [V] |
| Speed in the congestion zone, 2025 | 8.4-9.7 mph | MTA [V] |
| Vehicles into the CBD, fall weekday | 727,934 (2019), 618,970 (2024) | NYMTC Hub Bound, doc 10 [V] |
| Effect of the toll on entries, 2025 | -11 % | New York State, January 2026 [V] |
| Turn bans on the THRU Streets | 36, 37, 45, 46, 49, 50, 53, 54 St | NYC DOT 2002 [V] |
| Taxi and FHV stops, 12:00-13:00 | about 5,100 pick-ups and 5,100 drop-offs per hour | TLC trips 2023 [V] |

`data/midtown_targets.json` holds the counts and speeds. The median count is
from 2017, so the counts are multiplied by 0.77 (0.85 x 0.89 = 0.76) [D: one
value for all].

## 3. Model against data

`examples/midtown_check`, full model, warm-up 1,500 s, then 400 s, seeds 1
and 2. "First step" is the model of PR 36, with too few people on foot and no
passenger stops.

| | First step | Now (demand 1.0) | Data |
|---|---|---|---|
| Mean speed of all cars, junctions included | 9.3 mph | 5.1 mph | 5.7 mph (taxi trips 11:00-14:00, doc 13) |
| Median speed on the avenue parts | 11.0 mph | 5.4-5.8 mph | 4.9 mph |
| Cars, trucks and buses per lane-km | 14.9 | 18.9 | - |
| Avenue volumes / old counts | 0.83 | 0.40 | 0.77 |
| Cross street volumes / old counts | 0.48 | 0.50 | 0.77 |

What changed (with the lane choice of PR 37, which took the avenues from about
7.1 to 5.6 mph and their volumes from 0.50 to 0.40):

- **People on foot**: each avenue and street has its measured number of
  people (doc 13): about 45,000 people are on the streets at one time.
- **Passenger stops**: 70 % of the cars go to an address inside the area on
  their way, and 60 % of them stop in the kerb lane there [D].
- **Fast model**: a turn loses capacity to the people on the crosswalk (HCM
  pedestrian adjustment), and a stop in the lane blocks that lane.
- **Demand 1.0** is now 0.6 of the volume of today (changed again in
  Section 5). With
  the full volume the queues grow from the start.

Open:

- The speeds are near the data, but the streets carry only 50-60 % of the
  volume of today at these speeds. Tests at 0.9 of the volume of today
  (warm-up 1,000 s, then 270 s; two seeds differ by up to 0.04):

  | Test | Avenues | Cross streets |
  |---|---|---|
  | As it is | 0.52 | 0.54 |
  | 5 % of the people on foot | 0.67 | 0.76 |
  | Two lanes on the one-lane streets | 0.52 | 0.53 |
  | Bias away from lanes with turning cars | 0.50-0.54 | 0.54-0.57 |
  | The same, lane plan for the next junction only | 0.56-0.59 | 0.55-0.61 |

  Turns that wait for people hold the edge lanes of the avenues: 83 % of the
  cars there go straight on, most of them because they turn within the next
  300 m. The lane choice changes little. (An earlier
  version of this text said that one junction alone is not stricter than the
  HCM. That was wrong, see Section 4.) The counts themselves (most from
  2012-2019, before lanes went to buses and bicycles) can also be too high for
  today: NYC DOT gives 750-1,000 vehicles per hour as the peak of 6th Avenue in
  2026, and the counts of 2017 here have 1,650-1,900. Bus lanes and the early
  walk signal (LPI) are not in the model; both take capacity from cars.
- At demand 1.0 the number of vehicles still grows slowly: about 4,700 after
  one hour and 5,900 after two hours (fast model).

## 4. Turns through people on the crosswalk

The model let too few cars turn through people. The example that compared one
junction with the HCM was wrong: it had turns on red, and it counted cars that
missed the turn. Turning cars per hour (`examples/turn_capacity.rs`):

| Turn | People/h | Before | Now | HCM |
|---|---|---|---|---|
| Avenue into a street, 1 exit lane | 1,000 | 136 | 218 | 310 |
| Avenue into a street, 2 exit lanes | 1,000 | 154 | 238 | 490 |
| Street into an avenue | 1,000 | 158 | 186 | 318 |
| Avenue into a street, 1 exit lane | 1,500 | 138 | 186 | 237 |
| Avenue into a street, 2 exit lanes | 1,500 | 136 | 202 | 446 |
| Street into an avenue | 1,500 | 78 | 130 | 274 |

What changed:

- A car kept clear of the part of the crosswalk that a 10 m truck needs. It now
  has its own part.
- A driver waited at the stop line until the whole way was free. A turning car
  now goes up to the crosswalk and waits there for a gap.
- Cars turn at the speeds of the NACTO guide (9 mph at 15 ft radius, 15 mph at
  45 ft): side acceleration 3.4 m/s2 in a tight turn, 2.0 m/s2 from 20 m.
- The avenues with a bicycle lane have a left turn lane of 40 m, about six
  parking spaces (NYC DOT: 8th and 9th Avenue have a turn lane or a mixing zone
  at most of these junctions). Upstream of it is parking.

Still open: with two or more exit lanes real drivers go around the people into
the free lane; in the model each turn has one exit lane.

Midtown at demand 1.0, 1,500 s, then 500 s, seeds 1 and 2:

| | Before | Now |
|---|---|---|
| Avenue volumes / old counts | 0.41, 0.42 | 0.49, 0.42 |
| Cross street volumes / old counts | 0.38, 0.42 | 0.44, 0.47 |
| Mean speed of all cars | 5.2, 5.3 mph | 5.9, 6.1 mph |
| Trips that ended | 3,320, 3,263 | 3,571, 3,571 |
| Vehicles on the streets | 3,385, 3,390 | 3,151, 3,055 |

One hour (3,000 s, then 500 s, seeds 1 and 2):

| | Before | Now | Now, demand 1.17 |
|---|---|---|---|
| Avenue volumes / old counts | 0.43, 0.44 | 0.50, 0.48 | 0.50, 0.51 |
| Cross street volumes / old counts | 0.41, 0.47 | 0.50, 0.53 | 0.53, 0.56 |
| Mean speed of all cars | 3.4, 3.5 mph | 4.3, 4.0 mph | 3.3, 3.2 mph |
| Trips that ended | 6,844, 6,924 | 7,562, 7,531 | 8,012, 7,576 |
| Vehicles on the streets | 5,274, 5,298 | 4,620, 4,778 | 5,961, 6,310 |

The queues still grow in the first hour, more slowly than before. Thus demand
1.0 stays at 0.6 of the volume of today. Tried without a clear gain: a second
rule for the lane choice (drivers leave a lane that they need only after a
later junction), and a lane plan of 90 m in place of 300 m (more missed turns).

## 5. Faults of the model that heavy traffic showed (corrected)

- Delivery trucks stopped so near a junction that the next truck stood in
  the junction for the whole delivery (up to one hour).
- A driver in the wrong lane at a green light held up the lane for 20 s, and
  for ever when no route led on from that lane.
- Side street drivers got no place in an avenue that was full at each of
  their green lights.
- Crowd forces pushed pedestrians who waited between two lanes back into the
  lane that they had left.

- Crowds in both directions on one crosswalk locked for ever. People now keep
  to their own side, and people who are stuck squeeze past each other.
- Some walks started on a crosswalk, without a look at the signal.
- People at a red signal stepped out in front of cars that had a green light,
  and held them for the whole green time.
- Cars that chose a new route forgot their passenger stop (54 % of the stops).
- A turning truck that waited for people stopped with its front corner on the
  crosswalk.

## 6. The congestion charge

The volumes of the model are those of today, with the $9 charge in them. For
another amount, the number of trips changes (`demand::RoadCharge`):

| | Measured, 2025 [V] | Model |
|---|---|---|
| All entries, $9 against no charge | -11 % | -12 % (cars and trucks) |
| Private cars | -19 % (65.7 % of the entries before, 59.8 % after) | -19 % |
| Trucks | -2 % | -2 % |
| Taxis and for-hire cars, trips | +1.4 % | 0 |
| Speed in the zone, weekdays | +4 % (MTA), +11 % and more (NBER 33584) | +3.5 % |

The first four lines are set from the data; only the speed is a result of the
model: 4 pairs of runs (seeds 1-4, 1,500 s + 400 s) gave a mean car speed of
4.9-5.1 mph with no charge and 5.1-5.3 mph with $9, faster in each pair by
0.1-0.2 mph.

Limits: the number of trips follows `exp(-k x charge)`, which is measured only
at $0 and $9 [D]; new trips react at once, real drivers need weeks; the model
has no other routes around the zone and no change of the time of a trip.
Trips that stay on 12th Avenue (Route 9A) are free, as in the real rules.

## 7. Sources

- MnDOT 2023-22: Impact of Speed Limit Changes on Urban Streets
- NYC DOT Automated Traffic Volume Counts: https://data.cityofnewyork.us/d/7ym2-wayt
- NYC DOT Midtown travel times: https://data.cityofnewyork.us/d/6a2s-2t65
- First year of the toll: https://www.governor.ny.gov/news/less-traffic-better-transit-its-first-anniversary-governor-hochul-celebrates-transformational
- Midtown speeds 2010-2017 (about 5 mph): https://www.nyc.gov/html/dot/downloads/pdf/mobility-report-2018-print.pdf
- MTA, Congestion Relief Zone Tolling, First Evaluation Report (January 2026), tables 2-1 to 2-3, 2-6, 3-2: https://www.railwayage.com/wp-content/uploads/2026/01/CBDTP_evaluationreport_FIN_v1-1_123125.pdf
- Cook et al., congestion pricing in New York: https://nber.org/papers/w33584
- NYC DOT, 8th and 9th Avenue bicycle lanes (2011): https://www.nyc.gov/html/dot/downloads/pdf/201109_8th_9th_cb4_slides.pdf
- NYC DOT, Cycling at a Crossroads (2018): https://www.nyc.gov/html/dot/downloads/pdf/cycling-at-a-crossroads-2018.pdf
- NYC DOT, 6th Avenue (June 2026): https://www.nyc.gov/html/dot/downloads/pdf/sixth-ave-watts-st-w59-st-cb5-jun2026.pdf
- FHWA-HRT-21-105, table 6 (turn speeds): https://www.fhwa.dot.gov/publications/research/safety/21105/21105.pdf

## 5. Density: vehicles, people and the picture (2026-12-23)

Midtown still looked empty. Four causes:

- **Too few vehicles.** The model had about 16 vehicles for each km of lane.
  The measured flow and speed of an avenue lane give about 30 [D: flow /
  speed]. A fixed demand cannot hold a high density: a little too much and the
  queues grow for ever. Now 0.9 of the volume of today wants to enter, and
  drivers stay away from full streets (`Simulation::set_full_at`): with 5,500
  vehicles in the area, bicycles and queues at the edges included, half of the
  new trips do not start.
- **Too few people on the crosswalks**: 666 per hour in the mean, against
  1,155 in the data (doc 13). The walks did not cross the road at their start.
  Now 1,063.
- **No parked vehicles.** The streets have parked vehicles at the kerbs (a
  street of 30 ft with one or two lanes has them on both sides). They are
  scenery and do not move.
- **Houses and grass** between the streets, which the viewer put there. Now
  paved blocks with tall buildings, parks and the rivers.

Full model, 4,500 s, then 500 s:

| | 4,500 vehicles, seed 1 | 5,500, seed 1 | 5,500, seed 2 | Data |
|---|---|---|---|---|
| Cars, trucks and buses at the end | 3,856 | 4,585 | 4,723 | - |
| The same per lane-km | 19.8 | 23.5 | 24.2 | about 30 |
| Avenue volumes / old counts | 0.42 | 0.41 | 0.46 | 0.77 |
| Cross street volumes / old counts | 0.45 | 0.45 | 0.44 | 0.77 |
| Median speed on the avenue parts | 6.3 mph | 5.5 mph | 5.5 mph | 4.9 mph |
| Mean speed of all cars | 4.4 mph | 3.4 mph | 3.8 mph | 5.7 mph |
| Trips that ended | 11,299 | 10,833 | 11,942 | - |

Open: the streets carry about 0.6 of the volume of today, as before. More
vehicles give a street that looks right, not more trips, and the mean speed is
now below the data.
