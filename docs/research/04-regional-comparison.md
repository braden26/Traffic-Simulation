# Research Pass 5: Regional Comparison of Traffic Patterns and Design

Status: pass 5. Date: 2026-12-19. Builds on passes 1-4.
Tags: **[V]** verified in a source this pass, **[K]** standard literature value
not re-read, **[D]** design proposal.

Regions: North America (US, Canada), Europe (with sub-groups), East Asia
(Japan, China, South Korea, Taiwan, Hong Kong, Singapore), South and
South-East Asia (India, Vietnam, Indonesia, Thailand), Australia and New
Zealand, Latin America, Middle East and Africa.

## 1. Summary: the differences that change the simulation

| # | Difference | Main regions | Effect on the simulation |
|---|---|---|---|
| 1 | Driving side | Left: UK, Ireland, Japan, Australia, NZ, India, Indonesia, Thailand, Singapore, Hong Kong, South Africa. Right: most others | Mirror all junction geometry and rules |
| 2 | Turn on red | Default allowed: US, Canada (except Montreal), China, South Korea. Sign/arrow only: most of Europe, Japan, Taiwan, Brazil. Prohibited: UK, Ireland, Italy, NZ | Junction capacity, pedestrian conflicts |
| 3 | Junction type | Roundabouts: France, UK, Netherlands, Spain, Australia. All-way stops: North America, South Africa. Signals: everywhere. Priority-to-the-right: continental Europe minor streets | Default junction control per region |
| 4 | Lane discipline | Strict: North America, Europe, Japan, Australia. Weak / lane-free: India, much of South-East Asia | Needs a 2D "lane-free" model for those regions |
| 5 | Vehicle mix | Motorcycles dominate in Vietnam, Indonesia, Taiwan, India. E-bikes are mass mode in China | New agent classes; PCU-based capacity |
| 6 | Street network | US/Canada grid (φ = 0.43); Europe organic (φ = 0.03) | Map generator and route diversity |
| 7 | Mode share | US car 64-85% (except NYC); Europe car 22-42%; Tokyo car 12%, HK 12% | Demand model constants per region |
| 8 | Transit form | Metro: East Asia. Tram: Europe, Melbourne. BRT: Latin America. Bus: everywhere | Which transit the player gets first |
| 9 | Pedestrian priority | Strong in law: UK (2022 code), much of Europe. Measured yield: US ≈ 40%, Japan 53% (2024) | Pedestrian crossing model parameters |
| 10 | Urban speed defaults | 30 km/h spreading in Europe; 50 km/h common; US 20-35 mph; Japan 60 km/h statutory, 30 km/h residential | v0 distributions; safety stats |

## 2. Driving side [K]

- Left-hand traffic: UK, Ireland, Malta, Cyprus, Japan, India, Pakistan,
  Bangladesh, Sri Lanka, Indonesia, Malaysia, Singapore, Thailand, Hong Kong,
  Macau, Australia, New Zealand, South Africa and most of southern/eastern Africa,
  and some Caribbean states. About one third of the world population.
- Right-hand traffic: the Americas, continental Europe, China (mainland),
  South Korea, Taiwan, the Middle East, most of Africa.

Implementation [D]: store all geometry and rules in a **handedness-neutral**
form ("near-side turn" and "far-side turn" instead of "right turn" and "left
turn"). One flag mirrors the whole rule set. Rules that use "near side":
turn on red, hook turn, two-step turns, keep-near-side (MOBIL bias), give way
to the right/left at uncontrolled junctions, roundabout direction.

## 3. Junction control by region

### 3.1 Turn on red [V]

Source: Wikipedia "Turn on red" (checked 2026-12).

| Region | Rule |
|---|---|
| United States | Allowed after stop by default since 1980. Prohibited in New York City unless signed. **Banned in Washington DC from 1 Jan 2025**. Atlanta voted to ban it in central areas (2026). Seattle signs "no turn on red" by default at rebuilt junctions. On red arrow: prohibited in ≈ 17 states |
| Canada | Allowed after stop. Prohibited on the Island of Montreal |
| Mexico | Allowed except in Mexico City |
| Germany | Only with green-arrow sign, after full stop |
| France | Only with flashing amber arrow; no priority |
| Netherlands, Belgium, Denmark | Only with sign |
| Poland, Czechia, Spain, Austria, others | Only with green arrow |
| UK, Ireland, Italy | Prohibited |
| China | Generally allowed unless red arrow |
| Japan | Only with sign / green arrow |
| South Korea | Allowed |
| Taiwan | Prohibited unless green arrow |
| Australia | Left turn on red only where signed (small areas of NSW, SA, NT, ACT); Queensland ended it in 2021 |
| New Zealand | Prohibited |
| India | Free left turn generally prohibited; some cities allow it or show a left signal |
| Brazil | Only with sign (since April 2021) |

Trend: North American cities are moving away from turn on red for
pedestrian safety. A game set in "modern US" should let the player ban it
per junction or citywide.

### 3.2 Roundabouts [V]

Source: DiscoverCars roundabout count (OpenStreetMap-based), Statista.

| Country | Roundabouts | Per km² | Per million people |
|---|---|---|---|
| France | 42,986 | 78.5 | 664 (another source: 967) |
| UK | 25,976 | 107.4 | 384 |
| Italy | 18,172 | 61.5 | 309 |
| Spain | 15,053 | 30.1 | 317 |
| Netherlands | 3,817 | 113.4 | 217 |
| Portugal | 4,851 | 53 | 473 |
| Belgium | 2,051 | 67.7 | 176 |

The US and Germany use roundabouts less [V, no number in source]. US total is
≈ 10,000 and growing [K]. Australia uses many roundabouts, especially in
Brisbane and suburban areas [V, qualitative].

UK special case: **mini-roundabouts** (painted, traversable centre) are common
on residential streets [K].

### 3.3 All-way stops and priority-to-the-right [V]

- All-way stops: common in the US, Canada, Mexico, South Africa, Liberia; also
  rural Australia and the UAE. Rare in Europe. **The UK prohibited them in 2002**.
- US/Canada rule: first to stop goes first. Same time: vehicle on the right
  goes first. Straight before turning.
- Continental Europe: on small uncontrolled junctions, **priority to the
  right** is the default (France, Germany, Belgium, Netherlands and others).
  Larger junctions use signs, roundabouts or signals.

Implementation [D]: unsignalized junction default by region:

| Region | Minor-street default |
|---|---|
| US/Canada | Two-way stop on minor; all-way stop on equal streets |
| Continental Europe | Priority to the right on residential streets; give-way signs on main roads; roundabouts at busier junctions |
| UK | Give-way lines on minor; mini-roundabouts |
| Japan | Stop sign on narrow street; wider road has priority |
| Australia/NZ | Give way / stop on minor; roundabouts common |

Priority to the right needs a special deadlock rule (four vehicles arrive at
the same time). Real drivers resolve it by gesture; use the "oldest wait
goes first" rule from the baseline.

### 3.4 Special turn manoeuvres [V]

- **Hook turn (Melbourne, Australia):** at signed junctions in the CBD, cars
  turn right (far-side) **from the left lane**. The car moves to the far left
  of the junction, waits, and turns when the cross street gets green. This
  keeps the centre clear for trams. Cyclists and e-scooters may use hook
  turns at most junctions. Rules 34-36, Road Safety Road Rules 2017.
- **Two-step turn (Japan, also cyclists in UK 2022 code and many EU
  countries):** bicycles and mopeds turning across traffic cross straight
  first, turn, and wait for the next green.
- **Median U-turn / "Michigan left" (US Michigan, also widespread in Mexico,
  the Gulf states and some Asian arterials):** no direct far-side turns.
  Drivers go straight, U-turn at a median opening, then turn near-side. This
  removes left-turn phases at the main junction. Michigan left is
  documented by FHWA [V, source list]; the Middle East and Mexico usage is
  [K].
- **Japan green arrows** show only with a circular red. A right-turn arrow
  also allows a U-turn [V].

### 3.5 Signal operation [V]

Source: Wikipedia "Variations in traffic light operation".

| Feature | Where |
|---|---|
| Red + amber before green (1-3 s) | Most of Europe (Germany, UK, Austria, Sweden, Switzerland), Hong Kong, Israel, Pakistan, UAE, Argentina |
| Flashing green for vehicles before amber | Austria, Croatia, Estonia (China: "reduce speed now") |
| Flashing green = protected near-far turn | Ontario, Quebec (advance green) |
| Flashing yellow arrow = permissive left | US (MUTCD) |
| Steady green arrow = fully protected | US, Canada |
| Green arrow does not guarantee full protection | UK, Ireland, Australia, Hong Kong |
| Pedestrian countdown timers | US/Canada (required on new installs), China, Russia, India, Thailand, Vietnam, Indonesia (also vehicle countdowns where fixed-time) |
| Flashing red pedestrian "finish crossing" phase | Australia, NZ |
| Bus/tram priority signals (white "B"/"T") | Australia, NZ, many European cities |
| Arrow-only 3-light signals | Some Chinese cities |

Placement [K]: US/Canada mostly put signal heads on the **far side** of the
junction (span wire or mast arm). Europe mostly puts them on the **near
side** at the stop line (drivers cannot see them if they pass the line).
Effect for the game: European drivers stop more exactly at the stop line;
US drivers may creep. Visual only, low simulation impact.

Pedestrian scramble ("Barnes dance"): Shibuya (Tokyo) is the famous case;
also used in Japan, Hong Kong, Taiwan, some US and Canadian cities, and
London Oxford Circus [K]. It is an all-pedestrian phase that removes
turn-pedestrian conflict but costs vehicle green time.

## 4. Speed limits [V]

Source: Wikipedia "Speed limits by country" (checked 2026-11).

| Country | Urban default | Rural | Motorway |
|---|---|---|---|
| USA | 20-35 mph (32-56 km/h), by state/street | 50-70 mph | 55-80 mph |
| Canada | 30-50 km/h | 60-100 | 100-120 |
| Germany | 50 km/h | 100 | no general limit (130 advisory) |
| France | 50 km/h | 80-90 | 130 (110 in rain) |
| UK | 30 mph (48 km/h); 20 mph zones | 60 mph | 70 mph |
| Netherlands | 50 km/h; 30 km/h residential (≈ 70% of urban streets) | 80 | 130 (daytime 100 since 2020 [K]) |
| Spain | 30-50 km/h | 80-90 | 120 |
| Japan | 60 km/h statutory; 30 km/h residential zones | 60 | 80-120 |
| China | 30-60 km/h | 80 | 100-120 |
| South Korea | 30-60 km/h | 80 | 80-120 |
| India | 50 km/h | 60 | ≤ 120 |
| Australia | 40-60 km/h (50 default) | 100-130 | 100-110 |
| New Zealand | 30-50 km/h | 60-100 | 100-110 |
| Brazil | 30-80 km/h | 100 | 110 |
| Singapore | 50 km/h | 60 | 90 |

Trend [K]: European cities move to 30 km/h as the urban default: Spain
national rule for one-lane-per-direction urban streets (May 2021), Paris
(2021), Brussels (2021), Bologna (2024), Wales 20 mph default (Sept 2023,
partly reversed 2024-25). In the game: make "default urban speed limit" a
city policy with safety and noise effects.

## 5. Driver behaviour and capacity

### 5.1 Saturation flow by country [V]

Source: compilation table in "A New Perspective for Saturation Flows at
Signalized Intersections" (ResearchGate 331073517). Values are veh/h/lane
from national manuals or studies. Methods differ; use as relative values.

| Country / manual | Saturation flow |
|---|---|
| USA (HCM 6/7) | 1,900 pc/h/ln [V, pass 6]; 1,750 for areas < 250,000 people; older TRB value 1,800 |
| Canada (CCG 2008) | 1,500-2,100 |
| Germany (HBS) | 2,000 |
| Denmark (DANCAP) | 2,000 |
| Greece | 1,972 |
| Malaysia | 1,945 |
| England (Kimber et al. / Webster) | 2,080 / 1,800 |
| Finland | 1,750 |
| Serbia | 1,600-2,120 |
| Australia (Akçelik / Miller) | 1,270-1,850 / 1,710 |
| Brazil | 1,660 |
| Egypt | 1,617 |
| Chile | 1,603 |
| India (mixed traffic, per lane-equivalent) | 1,232 |

Interpretation [D]: in a homogeneous car stream, saturation flow is
1,800-2,100 veh/h/ln in North America, Europe, and developed Asia. Lower
values are usually from mixed traffic (two-wheelers, pedestrians in the
stream), narrow lanes, or old data. **Do not lower IDM T per region to copy
these numbers.** Get lower values from the vehicle mix and from lane width.

### 5.2 Heterogeneous, weak-lane-discipline traffic (India, South-East Asia) [V]

Source: review of heterogeneous traffic modelling, India (Springer s40890-016-0010-0).

- Vehicles fill gaps **regardless of lane markings**. Capacity is measured for
  the **whole carriageway**, not per lane. Car-following is a special case of
  "gap filling".
- Small vehicles creep through gaps to the front of a queue at signals.
- Lateral clearance grows with speed (linear interpolation):

| Vehicle | Lateral clearance at 0 km/h | at 60 km/h | Size (L x W) |
|---|---|---|---|
| Bus | 0.4 m | 1.0 m | 10.1 x 2.43 m |
| Car | 0.3 m | 0.7 m | 3.72 x 1.44 m |
| Auto-rickshaw | 0.2 m | 0.7 m | 3.2 x 1.40 m |
| Motorized two-wheeler | 0.1 m | 0.7 m | 1.87 x 0.64 m |

- PCU (passenger car unit) by area-speed method: `PCU_i = (V_car / V_i) * (A_car / A_i)`.
- Models used there: HETEROSIM, MIXINET, force-field models, cellular automata,
  2D car-following.

Recommended design [D]: a **lane-free mode** for these regions.

- Each vehicle has a continuous lateral position on the carriageway.
- Longitudinal: IIDM to the nearest leader that overlaps laterally
  (with the lateral clearance above added to the widths).
- Lateral: move toward the lateral position with the best "free space ahead"
  (a simple potential field), limited by lateral speed ≈ 0.5-1.0 m/s.
- At signals: small vehicles fill the space in front of cars.
- This is the same model as the cyclist lateral model in pass 1 (Section 6.2).
  We can build one 2D model and use it for bicycles everywhere and for all
  vehicles in lane-free regions.

### 5.3 Motorcycle-dominated traffic [K]

Vietnam, Indonesia, Taiwan, Thailand and parts of India and China have very
high two-wheeler shares (Vietnam has only 43 vehicles per 1,000 people in the
list in Section 7.1 [V]; that list mostly counts four-wheeled vehicles, so
motorcycles are missing from it [K]). Taiwan uses
**motorcycle waiting boxes** ahead of the stop line and two-stage left turns
for scooters. Use the lane-free mode and add motorcycle boxes as a junction
feature.

### 5.4 Pedestrian yielding by drivers [V]

| Place | Measured stop rate at unsignalized crossings | Source |
|---|---|---|
| USA (Minnesota, 18 sites) | 40.4% | arXiv 2312.15113 |
| Japan (national, JAF 2024, 94 sites) | **53.0%** (record high; was ≈ 23-30% in 2020-21) | JAF |

Legal differences [V]:

- **UK, from January 2022**: new Highway Code puts the most vulnerable road
  users first. Drivers **should give way to pedestrians crossing or waiting to
  cross** at side-road junctions. Drivers must give way at zebra crossings.
  Overtake cyclists with ≥ 1.5 m at up to 30 mph, more at higher speed.
  Cyclists going straight have priority over vehicles turning into side roads.
- **Japan**: drivers must yield to pedestrians (law), but measured compliance is
  only about half.
- **US**: yield law at crosswalks varies by state; compliance ≈ 40% in
  measured data.

Model [D]: the region sets the base yield probability (logit intercept);
local road speed and design change it (pass 2, Section 3).

## 6. Network form [V]

Source: Boeing (2019), "Urban Spatial Order", 100 cities (arXiv 1808.00600).

| Region | Grid order φ | Orientation entropy | 4-way junction share | Mean node degree | Median segment length |
|---|---|---|---|---|---|
| US/Canada | 0.427 | 3.003 | 0.334 | 3.09 | 98.8 m |
| Asia/Oceania | 0.123 | 3.439 | 0.184 | 2.84 | 80.6 m |
| Latin America | 0.081 | 3.490 | 0.257 | 2.97 | 77.5 m |
| Middle East/Africa | 0.081 | 3.490 | 0.162 | 2.88 | 65.8 m |
| Europe | 0.033 | 3.547 | 0.172 | 2.81 | 78.7 m |

- US/Canada cities are ≈ 13 times more grid-ordered than European cities.
- Europe has more 3-way (T) junctions and shorter, irregular blocks.
- Circuity is almost the same everywhere (1.04-1.06).

Game effect [D]: the player builds the network, so we do not force a form.
But: (1) the "region preset" map generator and AI-built roads should follow
these statistics; (2) T-junctions and irregular angles must work well, not
only 4-way 90° junctions.

## 7. Car ownership and mode share

### 7.1 Motor vehicles per 1,000 people [V]

Source: Wikipedia list (checked 2026-12). Year in brackets. Review note: the
list mostly excludes motorcycles and mopeds, so it understates motorization
in South-East Asia, India and Taiwan [K].

| Country | Vehicles/1,000 | Country | Vehicles/1,000 |
|---|---|---|---|
| New Zealand | 881 (2023) | South Korea | 520 (2023) |
| United States | 800 (2024) | Netherlands | 513 (2024) |
| Australia | 781 (2024) | Brazil | 443 (2023) |
| Italy | 753 (2024) | Mexico | 405 (2025) |
| Canada | 750 (2024) | Thailand | 391 (2016) |
| Japan | 720 (2024) | China | 333 (2025) |
| France | 667 (2024) | Singapore | 172 (2023) |
| Germany | 627 (2024) | Hong Kong | 124 (2022) |
| UK | 584 (2024) | Indonesia | 100 (2025) |
| | | Vietnam | 43 (2020); India 38 (2024) |

Important: **ownership is not use**. Japan owns 720/1,000 but Tokyo car
mode share is 12%. Singapore and Hong Kong limit ownership by policy
(quota and cost).

### 7.2 Mode share by city [V]

Source: Wikipedia "Modal share" tables (mostly commute; survey methods and
years differ).

| City | Year | Walk | Cycle | Transit | Car |
|---|---|---|---|---|---|
| Los Angeles | 2016 | 3% | 1% | 5% | 85% |
| Seattle | 2016 | 4% | 1% | 10% | 77% |
| Chicago | 2024 | 7% | 2% | 21% | 51% |
| New York City | 2019 | 31% | 1% | 32% | 30% |
| Toronto | 2021 | 5% | 1% | 16% | 76% |
| Montreal | 2016 | 5% | 2% | 22% | 70% |
| London | 2020 | 26% | 2.5% | 44.5% | 27% |
| Paris | 2020 | 40% | 2% | 22% | 34% |
| Berlin | 2023 | 34% | 18% | 26% | 22% |
| Munich | 2023 | 33% | 21% | 22% | 24% |
| Vienna | 2024 | 30% | 11% | 34% | 25% |
| Copenhagen | 2021 | 30% | 26% | 18% | 26% |
| Amsterdam | 2020 | 5% | 30% | 19% | 42% |
| Madrid | 2018 | 34% | 0.5% | 25% | 40% |
| Tokyo | 2008 | 23% | 14% | 51% | 12% |
| Hong Kong | 2011 | 11% | 0.5% | 77% | 12% |
| Singapore | 2011 | 22% | 1% | 44% | 33% |
| Seoul | 2014 | n/a | 4% | 66% | 23% |
| Shanghai | 2009-11 | 27% | 20% | 33% | 20% |
| Beijing | 2005-11 | 21% | 32% | 26% | 21% |
| Sydney | 2020 | 5% | 1% | 27% | 65% |
| Melbourne | 2016 | 4% | 2% | 19% | 76% |
| Bogotá | 2019 | 24% | 7% | 43% | 15% |
| Mexico City | 2019 | 1% | 1% | 71% | 22% |
| São Paulo | 2017 | 32% | 1% | 36% | 31% |

Notes:
- Tokyo, 23 wards, 2018: rail 33%, bus 3% of trips (ABeam) [V-sec, pass 11].
  This is much lower than 51% in 2008; the areas and definitions probably
  differ. Use ≈ 35-50% transit as the band.
- Asian values are old (2005-2014). Chinese cycling shares in that period
  dropped and then rose again with e-bikes (Section 8.2) [K].
- Review note: Mexico City walk 1% is almost certainly a survey definition
  (walk-only trips not counted), not real behaviour. Do not use it as a target.
- Use these as **calibration targets for region presets**, not as fixed
  outputs. Mode share in the game must emerge from the player's network and
  policies.

## 8. Cycling and micromobility by region

### 8.1 Netherlands and Denmark (best practice) [V]

Source: Wikipedia "Protected intersection" (CROW-based guidance).

- **Protected intersection**: corner refuge islands; bike crossing set back
  ≈ 5 m from the road at signalized junctions; buffer 2-5 m (signalized) or
  > 5 m (unsignalized); one-way cycle track ≥ 2 m (most Dutch ≥ 2.5 m).
- Signal options: separate bike phase; leading green for bikes; hold the
  turning cars; or **all-directions green for cyclists** ("simultaneous green",
  Dutch: *tegelijk groen*).
- Cyclists often may turn near-side on red without stopping.
- Dutch history: shared "integrated" streets (1940s-70s) led to a 65% drop in
  cycling distance and +174% cyclist fatality rate per km over three decades.
  Separated infrastructure reversed this.

Game effect [D]: cycling share depends strongly on **separation** of
infrastructure, not only on its presence. The mode-choice utility for bikes
must include a "safety/comfort" term that is high only for protected
paths and low-speed streets.

### 8.2 China: e-bikes as a mass mode [V]

Source: ITDP (April 2026).

- Beijing: > 7 million e-bikes for > 20 million people, growing > 1 million
  per year. A busy subway station can have ≈ 10,000 bikes and e-bikes parked
  per day.
- Guangzhou: > 9 million daily cycling trips in 2024 (+9%), **more than the
  metro**. > 5.6 million registered e-bikes. 2,966 km of non-motorized lanes
  built 2022-2024 (82% street coverage in six districts).
- National fleet ≈ 350 million e-bikes [K, secondary source].
- Chinese arterials often have a **separate non-motorized lane** behind a
  physical barrier [K].
- Bike/e-bike **parking** at stations is a real capacity problem.

### 8.3 Japan [V/K]

- Bicycles and mopeds use **two-step turns** across traffic [V].
- Cyclists often ride on sidewalks where allowed [K]; 2026 rule changes
  introduced fines ("blue tickets") for cyclist offences [K, nippon.com guide].
- Many residential streets are narrow with **no sidewalk**; pedestrians,
  bikes and cars share the space at low speed [K].

### 8.4 North America and Australia [V/K]

- Cycling shares are 1-2% in most cities (Section 7.2).
- Protected infrastructure is growing in some cities; most streets are
  shared or have painted lanes [K].

## 9. Public transit by region

### 9.1 East Asia: metro-dominant, very high loads [V]

- Tokyo rail transit share ≈ 51% of trips (2008); Hong Kong 77% (2011).
- Tokyo peak congestion rate (fiscal 2023): **136%** average; Osaka 115%;
  Nagoya 123%. Before the pandemic, the worst lines were near 200%. 136%
  means people can sit or hold a strap, with almost no body contact
  (nippon.com, MLIT data).
- Through-running of suburban lines into subway lines is common in Tokyo [K].

Game effect [D]: crowding is a main quality term in East Asian presets.
Model crowding level (load / capacity) and its effect on dwell time and
mode choice.

### 9.2 Europe and Melbourne: trams and light rail [V]

Largest tram/light-rail networks by route length:

| City | km |
|---|---|
| Melbourne | 250 |
| Moscow | ≈ 208 |
| Saint Petersburg | 205.5 |
| Cologne | 198 |
| Paris | 196.6 |
| Berlin | 193.6 |
| Milan | 180.2 |
| Vienna | 177 |
| Katowice area | 175.5 |
| Gothenburg | 160 |
| Budapest | 156.9 |
| Los Angeles (light rail) | 153.7 |
| Brussels | 150.4 |
| Dallas (light rail) | 150 |

- 11 of the top 14 are in Europe (including Russia). Melbourne is first.
- US systems in the list are mostly **light rail** (segregated); European and
  Melbourne systems have much **street running** with mixed traffic [K].

### 9.3 Latin America: Bus Rapid Transit [V]

Source: Global BRTData.

- Latin America has the largest BRT ridership: **≈ 21 million riders per day**;
  Asia is second with less than half of that.
- Peak loads (passengers/hour/direction): Rio de Janeiro 65,400 (BRS corridor,
  2012); Bogotá ≈ 49,000 (2018); Belo Horizonte 35,000; Istanbul 30,000;
  Guangzhou 27,000; Lima 22,800; Curitiba 20,500; Brisbane 19,900;
  Dar es Salaam 18,000.
- These loads equal metro-class capacity. Key design: **passing lanes at
  stations**, multiple docking bays, level boarding, off-board fare payment [K].

Game effect [D]: BRT must be a first-class transit type, with station
capacity based on docking bays (TCQSM loading-area method, pass 1 Section 7.1)
and passing lanes.

### 9.4 Informal transit [K]

Minibus taxis (South Africa, Kenya "matatu"), "combi"/"colectivo" (Latin
America), "jeepney" (Philippines), auto-rickshaws (India). These stop
anywhere on demand and dominate transit in many cities. Optional later
feature: "stop-anywhere" bus agent with demand-responsive routes.

## 10. Pedestrians by region

### 10.1 Walking speed [V, old data]

Source: Levine & Norenzayan (1999), 31 countries, lone pedestrians over
60 ft in city centres. **This data is old and measured lone, fast walkers.**
Use only the **relative** differences.

| Fastest | s / 60 ft | ≈ m/s | Slowest | s / 60 ft | ≈ m/s |
|---|---|---|---|---|---|
| Ireland | 11.13 | 1.64 | Brazil | 16.76 | 1.09 |
| Netherlands | 11.45 | 1.60 | Romania | 16.72 | 1.09 |
| Switzerland | 11.80 | 1.55 | Syria | 15.95 | 1.15 |
| England | 12.00 | 1.52 | Jordan | 15.79 | 1.16 |
| Germany | 12.01 | 1.52 | Indonesia | 14.82 | 1.23 |
| USA | 12.03 | 1.52 | Singapore | 14.75 | 1.24 |
| Japan | 12.11 | 1.51 | China | 14.26 | 1.28 |

- Predictors: GDP per capita (r = 0.61), individualism (r = -0.60 with
  collectivism), hot climate is slower (r = -0.47). In a joint regression no
  single factor dominated.

Model [D]: region factor on pedestrian v0 in the range 0.85-1.10 of the
Weidmann 1.34 m/s. Add a temperature term (hot weather is slower).

### 10.2 Red-light crossing [V]

Suzhou (China) data: ≈ 19% violation rate; strongly tied to red time
(pass 4). Cultural differences are large [K]: low violation rates in Japan
and Germany, high in many other places. Make it a region parameter and a
policy effect (enforcement, shorter cycles).

## 11. Region presets for the game [D]

One data file per region. The code reads these values. Values are first
estimates from this pass; calibrate in testing.

| Parameter | North America | W/N Europe | UK/Ireland | Japan | China | India / SE Asia | Australia/NZ | Latin America |
|---|---|---|---|---|---|---|---|---|
| Driving side | R | R | L | L | R | L (India, Indonesia, Thailand) / R (Vietnam) | L | R |
| Turn on red | allowed (city may ban) | sign/arrow only | prohibited | sign only | allowed | mostly prohibited | sign only, rare | varies; sign (Brazil) |
| Default minor junction | 2-way / all-way stop | priority to right | give way; mini-roundabout | stop sign, wider road priority | signals / give way | uncontrolled, gap forcing | give way; roundabouts | stop / give way |
| Roundabout frequency | low | high (FR, NL, ES) / medium (DE) | very high | low | low | medium | high | medium |
| Signal style | far-side, FYA, ped countdown | near-side, red-amber | near-side, red-amber | arrows with red, scrambles | countdowns, flashing green | countdowns | flashing red ped, B/T signals | varies |
| Urban speed default | 25-35 mph | 50 km/h, 30 trend | 30 mph, 20 trend | 60 statutory, 30 residential | 30-60 | 50 | 50 | 30-80 |
| Lane discipline | strict | strict | strict | strict | medium | lane-free mode | strict | medium |
| Two-wheeler share | very low | low (bikes high in NL/DK) | low | medium (bikes) | high (e-bikes) | very high (motorcycles) | very low | medium |
| Ped yield base (see pass 7 §2.2: design matters more) | 0.40 | 0.04-0.33 measured (Sweden, Estonia, Switzerland) [V pass 7] | zebra 0.88-0.96; courtesy 0.05-0.97 by design [V pass 7] | 0.53 | low [K] | low [K] | medium [K] | low [K] |
| Ped red violation | medium | low (DE) – medium | medium | low | medium-high (0.19) | high | medium | high |
| Ped speed factor (pass 6: prefer space-need factor; free speed varies little) | 1.00 | 1.00-1.05 | 1.00 | 1.00 | 0.90 | 0.85-0.90 | 1.00 | 0.85-0.90 |
| Main transit | bus, light rail, few metros | tram + metro + S-Bahn | bus, metro (London) | heavy rail + metro | metro + bus + e-bike feeder | bus, metro growing, informal | bus, trams (Melbourne), heavy rail | BRT, metro, informal |
| Car ownership (per 1,000) | 750-800 | 510-670 | 580 | 720 (low use in cities) | 330 | 40-100 | 780-880 | 400-450 |

## 12. Consequences for the architecture [D]

1. **Rule set as data.** Every rule in Sections 3-5 is a parameter, not code.
   One region file + per-city policy overrides + per-junction overrides.
2. **Handedness-neutral geometry.** Mirror with one flag (Section 2).
3. **One 2D model for two jobs.** Bicycles/e-scooters everywhere and all
   vehicles in lane-free regions use the same lateral-position model.
4. **Junction controller types:** signal (with region signal style), two-way
   stop, all-way stop, priority-to-the-right, roundabout (normal and mini),
   hook-turn junction, median U-turn, pedestrian scramble phase.
5. **Transit types:** bus, BRT (passing lanes, multi-bay stations), tram
   (street running, hook-turn compatibility), light rail, metro, heavy/
   suburban rail with through-running, informal minibus (later).
6. **Policies the player can change** that the research shows are real
   levers: turn on red, urban speed default, protected cycle infrastructure,
   pedestrian crossing priority, enforcement, parking price, transit signal
   priority.

## 13. Open items

1. Measured pedestrian yield rates for Europe (Germany, Netherlands, France)
   and China. Only [K] values above.
2. Saturation flow for modern Japan, China and South Korea (the Japan paper
   could not be read).
3. Lane-free model calibration data (India, Vietnam). Candidate: data sets
   from IIT Madras and others.
4. Recent mode-share data for Asian cities (current data is 2005-2014).
5. Gulf states: driving behaviour and U-turn arterial data.
6. Africa: minibus-taxi operations data.

## 14. Sources

- Turn on red: https://en.wikipedia.org/wiki/Turn_on_red
- Variations in traffic light operation: https://en.wikipedia.org/wiki/Protected_turn
- All-way stop: https://en.wikipedia.org/wiki/All-way_stop
- Roundabouts by country: https://discovercars.com/blog/roundabouts
- Roundabouts per million (Statista): https://statista.com/chart/23279/roundabouts-per-one-million-inhabitants-selected-countries
- Hook turns (Victoria): https://transport.vic.gov.au/road-rules-and-safety/hook-turns
- Japan traffic rules (JAF): https://english.jaf.or.jp/driving-in-japan/traffic-rules
- JAF crosswalk stop survey 2024: https://jafmate.jp/car/traffic_topics_20241108_1196627.html
- UK Highway Code 2022 changes: https://gov.uk/government/news/the-highway-code-8-changes-you-need-to-know-from-29-january-2022
- Speed limits by country: https://en.wikipedia.org/wiki/Speed_limits_by_country
- Saturation flow compilation: https://www.researchgate.net/publication/331073517_A_New_Perspective_for_Saturation_Flows_at_Signalized_Intersections
- Heterogeneous traffic review (India): https://link.springer.com/content/pdf/10.1007/s40890-016-0010-0.pdf
- Median U-turn (FHWA): https://www.fhwa.dot.gov/publications/research/safety/07033/
- Boeing, Urban Spatial Order: https://arxiv.org/pdf/1808.00600
- Vehicles per capita: https://en.wikipedia.org/wiki/Cars_per_capita
- Modal share: https://en.wikipedia.org/wiki/Modal_share
- Protected intersection: https://en.wikipedia.org/wiki/Protected_intersection
- China e-bikes (ITDP 2026): https://itdp.org/2026/04/07/managing-chinas-e-bike-boom-stmagazine-37/
- Tokyo train congestion: https://www.nippon.com/en/japan-data/h02082/
- Largest tram networks: https://en.wikipedia.org/wiki/List_of_largest_currently_operating_tram_and_light_rail_transit_systems
- BRT peak loads: https://brtdata.org/indicators/systems/peak_load_passengers_per_hour_per_direction
- BRT ridership by region: https://statista.com/statistics/561227/bus-rapid-transit-networks-worldwide-by-region-daily-ridership
- Levine & Norenzayan (1999), pace of life: https://deepblue.lib.umich.edu/bitstream/handle/2027.42/67419/10.1177_0022022199030002003.pdf
- Pedestrian red-light violations (Suzhou): https://pmc.ncbi.nlm.nih.gov/articles/PMC9654891/
- Driver yielding (Minnesota): https://arxiv.org/pdf/2312.15113
