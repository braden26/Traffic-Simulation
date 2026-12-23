# 15: Near misses

Date: 2026-12-23. **[V]** read in the source, **[V-sec]** read in a secondary
source, **[D]** design value.

## 1. Limits

| Measure | Limit | Source |
|---|---|---|
| Time to collision (TTC) | 1.5 s | Default of the FHWA Surrogate Safety Assessment Model (SSAM), FHWA-HRT-08-051 **[V]** |
| Post-encroachment time (PET), person and vehicle | 1.5 s | Limit for dangerous conflicts (Fu et al.); the highest class of Hupfer also has 1.5 s **[V-sec]**, table of conflict studies in NTUA paper 653 |
| PET, two vehicles that cross | 1.5 s | The same value [D] |
| Least speed of the vehicle | 16 km/h | Hupfer calls PET of 5 s or more at 16 km/h or less safe **[V-sec]**; use as a limit for each PET is [D] |

Other studies use PET limits from 1 to 3 s, so the count depends on the limit.
Compare places, or one place before and after a change; do not compare the
numbers with other studies.

SSAM also uses the trajectories of a simulation. PET of 0 is a collision there.

## 2. Results (`examples/near_misses.rs`)

| Case | Time | Vehicle and person | Vehicles that cross | One behind the other |
|---|---|---|---|---|
| Demo city, traffic 1.6 | 600 s | 57 | 42 | 82 |
| Midtown, traffic 1.0 | 120 s | 247 | 1 | 92 |

In Midtown, most are between a vehicle and a person. Vehicles that cross are
rare there: nearly all junctions have signals.

Limits: the drivers of the model do not make the errors that cause crashes, so
the map shows where conflicts are frequent, not how many crashes occur. The
fast model has no positions, so its streets do not count.

## 3. Sources

- https://www.fhwa.dot.gov/publications/research/safety/08051/02.cfm
- https://www.nrso.ntua.gr/geyannis/wp-content/uploads/geyannis-pc653.pdf
