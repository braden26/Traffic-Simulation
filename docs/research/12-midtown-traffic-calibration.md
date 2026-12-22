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
| Taxi and FHV stops, 12:00-13:00 | about 5,100 pick-ups and 5,100 drop-offs per hour | TLC trips 2023 [V], not modelled |

`data/midtown_targets.json` holds the counts and speeds. The median count is
from 2017, so the counts are multiplied by 0.77 (0.85 x 0.89 = 0.76) [D: one
value for all].

## 3. Model against data

| | Before | Now (demand 1.0) |
|---|---|---|
| Vehicles after 30 min | about 1,600 | about 3,900 |
| Cars, trucks and buses per lane-km | 8.5 | 14.9 |
| Avenue volumes / old counts (target 0.77) | 0.45 | 0.83 |
| Cross street volumes / old counts (target 0.77) | 0.29 | 0.48 |
| Median speed on the avenue parts | 9.7 mph | 11.0 mph |
| Mean speed of all cars | - | 8.4 mph |

The avenues still flow faster than the E-ZPass data (which also counts the
stops of taxis and of vehicles that stand). Taxi stops at the kerb are the
next step to close this gap.

## 4. Faults of the model that heavy traffic showed (corrected)

- Delivery trucks stopped so near a junction that the next truck stood in
  the junction for the whole delivery (up to one hour).
- A driver in the wrong lane at a green light held up the lane for 20 s, and
  for ever when no route led on from that lane.
- Side street drivers got no place in an avenue that was full at each of
  their green lights.
- Crowd forces pushed pedestrians who waited between two lanes back into the
  lane that they had left.

## 5. Sources

- MnDOT 2023-22: Impact of Speed Limit Changes on Urban Streets
- NYC DOT Automated Traffic Volume Counts: https://data.cityofnewyork.us/d/7ym2-wayt
- NYC DOT Midtown travel times: https://data.cityofnewyork.us/d/6a2s-2t65
- First year of the toll: https://www.governor.ny.gov/news/less-traffic-better-transit-its-first-anniversary-governor-hochul-celebrates-transformational
- Midtown speeds 2010-2017 (about 5 mph): https://www.nyc.gov/html/dot/downloads/pdf/mobility-report-2018-print.pdf
