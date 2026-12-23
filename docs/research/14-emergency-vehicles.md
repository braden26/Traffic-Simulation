# 14: Emergency vehicles on a call

Date: 2026-12-23. **[V]** read in the source, **[D]** design value.

## 1. Rules and data

- New York Vehicle and Traffic Law 1104 **[V]**: with siren and red light, an
  emergency vehicle may go past a red light or a stop sign after it slows
  down, and exceed the speed limit, with due regard for the others.
- Law 1144 **[V]**: other drivers yield, go to the edge of the road, clear of
  the junctions, and stop until it has passed.
- Time saved by lights and siren (NHTSA / EMS.gov report, 2017) **[V]**: 1.7 to
  3.6 minutes for each call (Syracuse 1.8, San Francisco 1.9, Minneapolis 3.0,
  Washington 3.6). The report advises a full stop at a red light.
- Distance at which drivers react **[V]**: SUMO uses 25 m. A driving simulator
  study found 23 m, and 84 m with a warning in the car
  (doi:10.3389/frsc.2020.00019).

## 2. Model (`src/sim/emergency.rs`)

| Item | Value |
|---|---|
| Body | 6.7 x 2.2 m [D] |
| Wish speed | 1.4 x the speed limit [D] (SUMO example: 1.5) |
| Between two lanes, or on the centre line | at most 7 m/s [D] |
| Past a red light or a stop sign | at most 4.5 m/s, and only when the way is clear [D] |
| Drivers react | at 25 to 60 m, each at an own distance [D] |
| Others stay out of a junction | 7 s before it arrives [D] |
| Signals | green light from 150 m (demo city); no reaction in Midtown [D] |

Vehicles wider than a car do not make room: they drive on. On a street with one
lane in each direction it uses the centre line. On a ramp with one lane it stays
in the queue, and the major road lets this queue out.

## 3. Results

The same trip, at the same time, with a car and with an ambulance
(`examples/emergency_check.rs`):

| Case | Pairs | Less time |
|---|---|---|
| Demo city, traffic 1.6, seeds 1 to 4 | 37 | 45, 40, 50 and 34 % |
| Midtown, traffic 1.0 (before the last corrections) | 3 | 25, 33 and 39 % |

In the three Midtown trips it saves 1.6 to 3.1 minutes (1.0 to 2.5 km), which
agrees with the measured 1.7 to 3.6 minutes. Three trips are a small sample.

Limits: the queue at the stop sign of the freeway ramp of the demo city holds
it for some minutes; drivers do not go into a red light to make room; there is
no hospital or incident that gives it a destination.
