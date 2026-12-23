//! Delay and queues at the junctions of a run, measured from the vehicles.
//!
//! **Area.** A vehicle counts for a junction while it is on a road that ends
//! there or on the paths inside it. A roundabout (its connected nodes with
//! roundabout control) is one junction, and only the streets into it count:
//! the ring itself has priority. The entry of a street is a part of the street.
//!
//! **Delay** is the time lost against the speed that the driver wants there:
//! each second at speed `v` adds `1 - v / v_wanted` seconds. On a turning path
//! the wanted speed is the speed for that curve, so a turn as such is no
//! delay. Time at a bus stop, a delivery stop or a breakdown does not count.
//! The mean is per vehicle that went through (control delay, HCM ch. 19-22).
//!
//! **Queue**: a vehicle is in a queue from the time that it is slower than
//! [`QUEUE_SPEED`] until it is faster than [`FREE_SPEED`] (a queue that moves
//! up is still a queue). A queue is such vehicles in one lane, one behind the
//! other, the first one near the stop line. Its length goes from the stop line
//! to the rear of the last one.
//!
//! **Level of service** A to F: the HCM 6th ed. limits of the mean delay, for
//! signals (Exhibit 19-8) or for signs and roundabouts (Exhibit 20-2).

use std::collections::{HashMap, VecDeque};

use traffic_sim::network::{LaneId, LinkId, NodeControl, NodeId};
use traffic_sim::vehicle::Vehicle;
use traffic_sim::Simulation;

use crate::format::RoadRef;

/// Below this speed (m/s) a vehicle joins a queue (5 ft/s, HCM).
pub const QUEUE_SPEED: f64 = 1.5;
/// Above this speed (m/s) a vehicle is out of the queue.
pub const FREE_SPEED: f64 = 5.0;
/// The first vehicle of a queue stands within this distance of the stop line (m).
const QUEUE_START: f64 = 12.0;
/// The largest gap between two vehicles of one queue (m).
const QUEUE_GAP: f64 = 12.0;
/// Time between two looks at the queues (s).
const QUEUE_EVERY: f64 = 1.0;
/// Results are kept per period of this length (s).
const PERIOD: f64 = 60.0;
/// A queue that comes this near to the start of a road fills it (m).
const FULL_MARGIN: f64 = 10.0;

/// The measures of one approach or of a whole junction.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize)]
pub struct Measures {
    /// Vehicles that went through in the time measured.
    pub vehicles: u64,
    pub vehicles_per_hour: f64,
    /// Mean delay per vehicle (s); None when no vehicle went through.
    pub delay: Option<f64>,
    /// "A" (good) to "F" (over capacity), from the delay.
    pub level: Option<char>,
    /// Vehicles in the queues now, all lanes.
    pub queue_now: usize,
    /// Mean number of vehicles in the queues.
    pub queue_mean: f64,
    /// Longest queue of one lane (m).
    pub queue_max: f64,
}

/// One road into a junction.
#[derive(Clone, Debug, serde::Serialize)]
pub struct ApproachReport {
    pub road: RoadRef,
    #[serde(flatten)]
    pub m: Measures,
    /// The longest queue reached the start of the road, so the traffic could
    /// not get in: the true queue and delay are larger.
    pub full: bool,
}

/// One junction. `node` is the index in `Scenario::nodes`.
#[derive(Clone, Debug, serde::Serialize)]
pub struct JunctionReport {
    pub node: usize,
    #[serde(flatten)]
    pub m: Measures,
    pub approaches: Vec<ApproachReport>,
}

/// Totals of one approach in one period.
#[derive(Clone, Copy, Debug, Default)]
struct Sums {
    passed: u64,
    delay: f64,
    /// Sum of the vehicles in the queues over the looks.
    queued: u64,
    queue_max: f64,
}

struct Approach {
    /// The link that ends at the junction, and the link before it where a
    /// street divides in front of a roundabout.
    links: Vec<LinkId>,
    node: NodeId,
    road: RoadRef,
    queue_now: usize,
}

struct Period {
    start: f64,
    /// Queue looks in this period.
    looks: u64,
    sums: Vec<Sums>,
}

/// A vehicle on its way through a junction area.
struct Visit {
    approach: usize,
    delay: f64,
    queued: bool,
    /// The last step that saw it (to forget vehicles that are gone).
    seen: u64,
}

/// Measures delay and queues while a simulation runs: call
/// [`JunctionMeter::step`] after each simulation step.
pub struct JunctionMeter {
    approaches: Vec<Approach>,
    /// Approach of each link, if its end is a junction.
    of_link: Vec<Option<usize>>,
    /// The junction of each roundabout node (see [`Rings`]).
    ring: Vec<Option<NodeId>>,
    visits: HashMap<u64, Visit>,
    periods: VecDeque<Period>,
    keep: usize,
    ticks: u64,
    last: f64,
    next_look: f64,
    /// Scratch: vehicles per approach lane, (front s, length, in a queue).
    by_lane: HashMap<LaneId, Vec<(f64, f64, bool)>>,
}

impl JunctionMeter {
    /// `links` as in `Loaded::links`. `window`: keep the last so many seconds
    /// (whole minutes); None keeps all.
    pub fn new(
        sim: &Simulation,
        links: &HashMap<RoadRef, LinkId>,
        window: Option<f64>,
    ) -> JunctionMeter {
        let net = &sim.net;
        let rings = Rings::find(sim);
        let mut approaches: Vec<Approach> = links
            .iter()
            .filter_map(|(r, &l)| {
                let (from, to) = (net.links[l].from, net.links[l].to);
                let ring = rings.ring[to];
                if ring.is_some() && (rings.ring[from] == ring || rings.divides[from]) {
                    return None; // on the ring, or a part of the approach of a street
                }
                let mut route = vec![l];
                let node = if rings.divides[to] {
                    if rings.ring[from].is_some() {
                        return None; // an exit
                    }
                    let entry = onward(sim, l).next()?;
                    route.insert(0, entry);
                    rings.ring[net.links[entry].to]?
                } else {
                    ring.unwrap_or(to)
                };
                (ring.is_some() || rings.divides[to] || is_junction(sim, to)).then(|| Approach {
                    links: route,
                    node,
                    road: r.clone(),
                    queue_now: 0,
                })
            })
            .collect();
        approaches.sort_by(|a, b| (a.node, &a.links).cmp(&(b.node, &b.links)));
        let mut of_link = vec![None; net.links.len()];
        for (i, a) in approaches.iter().enumerate() {
            for &l in &a.links {
                of_link[l] = Some(i);
            }
        }
        JunctionMeter {
            approaches,
            of_link,
            ring: rings.ring,
            visits: HashMap::new(),
            periods: VecDeque::new(),
            keep: window.map_or(usize::MAX, |w| (w / PERIOD).ceil().max(1.0) as usize),
            ticks: 0,
            last: sim.time,
            next_look: sim.time,
            by_lane: HashMap::new(),
        }
    }

    /// Take the state of the simulation after a step.
    pub fn step(&mut self, sim: &Simulation) {
        let dt = sim.time - self.last;
        self.last = sim.time;
        self.ticks += 1;
        if self
            .periods
            .back()
            .is_none_or(|p| sim.time > p.start + PERIOD + 1e-9)
        {
            self.periods.push_back(Period {
                start: sim.time - dt,
                looks: 0,
                sums: vec![Sums::default(); self.approaches.len()],
            });
            while self.periods.len() > self.keep {
                self.periods.pop_front();
            }
        }
        let sums = &mut self.periods.back_mut().unwrap().sums;
        for v in sim.vehicles.iter().filter(|v| v.alive) {
            let lane = &sim.net.lanes[v.lane];
            // The approach whose junction area the vehicle is in now, and the
            // junction behind it.
            let (here, behind) = match lane.link {
                Some(l) => (self.of_link[l], Some(sim.net.links[l].from)),
                None => {
                    let from = lane.from_lane.and_then(|q| sim.net.lanes[q].link);
                    (from.and_then(|l| self.of_link[l]), None)
                }
            };
            let old = self.visits.get(&v.agent_key).map(|o| o.approach);
            if old != here {
                if let Some(o) = self.visits.remove(&v.agent_key) {
                    // It went through, if it is on a road out of that junction.
                    if behind.map(|n| self.ring[n].unwrap_or(n))
                        == Some(self.approaches[o.approach].node)
                    {
                        sums[o.approach].passed += 1;
                        sums[o.approach].delay += o.delay;
                    }
                }
            }
            if let Some(a) = here {
                let o = self.visits.entry(v.agent_key).or_insert(Visit {
                    approach: a,
                    delay: 0.0,
                    queued: false,
                    seen: 0,
                });
                o.seen = self.ticks;
                let stop = at_stop(v);
                o.queued = !stop && v.v < if o.queued { FREE_SPEED } else { QUEUE_SPEED };
                if !stop {
                    let wanted = v.driver.desired_speed(lane.speed_limit);
                    o.delay += dt * (1.0 - v.v / wanted).clamp(0.0, 1.0);
                }
            }
        }
        let now = self.ticks;
        self.visits.retain(|_, o| o.seen == now);
        if sim.time >= self.next_look - 1e-9 {
            self.next_look = sim.time + QUEUE_EVERY;
            self.look(sim);
        }
    }

    /// Measure the queues now.
    fn look(&mut self, sim: &Simulation) {
        self.by_lane.values_mut().for_each(Vec::clear);
        for v in sim.vehicles.iter().filter(|v| v.alive) {
            let link = sim.net.lanes[v.lane].link;
            if link.is_some_and(|l| self.of_link[l].is_some()) {
                let slow = self.visits.get(&v.agent_key).is_some_and(|o| o.queued);
                let e = self.by_lane.entry(v.lane).or_default();
                e.push((v.s, v.driver.length, slow));
            }
        }
        let p = self.periods.back_mut().unwrap();
        p.looks += 1;
        for (i, a) in self.approaches.iter_mut().enumerate() {
            a.queue_now = 0;
            // Metres of queue on the links nearer to the junction.
            let mut before = 0.0;
            for &link in &a.links {
                let mut longest: f64 = 0.0;
                for &lane in &sim.net.links[link].lanes {
                    let Some(vs) = self.by_lane.get_mut(&lane) else {
                        continue;
                    };
                    let end = sim.net.lanes[lane].length;
                    vs.sort_by(|x, y| y.0.total_cmp(&x.0));
                    let (mut n, mut rear, mut reach) = (0, end, QUEUE_START);
                    for &(s, length, slow) in vs.iter() {
                        if rear - s > reach {
                            break;
                        }
                        if slow {
                            n += 1;
                            rear = s - length;
                            reach = QUEUE_GAP;
                        } else if n > 0 {
                            break;
                        }
                    }
                    a.queue_now += n;
                    if n > 0 {
                        longest = longest.max(end - rear);
                    }
                }
                if longest > 0.0 {
                    let q = &mut p.sums[i].queue_max;
                    *q = q.max(before + longest);
                }
                // The queue goes on in the street before, if it fills this link.
                let length = sim.net.links[link].length;
                if longest < length - FULL_MARGIN {
                    break;
                }
                before += length;
            }
            p.sums[i].queued += a.queue_now as u64;
        }
    }

    /// The seconds that the results cover now.
    pub fn time_measured(&self) -> f64 {
        self.periods.front().map_or(0.0, |p| self.last - p.start)
    }

    /// The results, by node.
    pub fn report(&self, sim: &Simulation) -> Vec<JunctionReport> {
        let hours = self.time_measured() / 3600.0;
        let looks: u64 = self.periods.iter().map(|p| p.looks).sum();
        let measures = |s: Sums, queue_now: usize, control: NodeControl| {
            let delay = (s.passed > 0).then(|| s.delay / s.passed as f64);
            Measures {
                vehicles: s.passed,
                vehicles_per_hour: if hours > 0.0 {
                    round1(s.passed as f64 / hours)
                } else {
                    0.0
                },
                delay: delay.map(round1),
                level: delay.map(|d| level_of_service(d, control == NodeControl::Signal)),
                queue_now,
                queue_mean: round1(s.queued as f64 / looks.max(1) as f64),
                queue_max: round1(s.queue_max),
            }
        };
        let mut out: Vec<JunctionReport> = Vec::new();
        let mut total = Sums::default();
        let mut now = 0;
        for (i, a) in self.approaches.iter().enumerate() {
            let control = sim.net.nodes[a.node].control;
            if out.last().is_none_or(|j| j.node != a.node) {
                out.push(JunctionReport {
                    node: a.node,
                    m: Measures::default(),
                    approaches: Vec::new(),
                });
                (total, now) = (Sums::default(), 0);
            }
            let mut s = Sums::default();
            for p in &self.periods {
                add(&mut s, &p.sums[i]);
            }
            add(&mut total, &s);
            now += a.queue_now;
            let length: f64 = a.links.iter().map(|&l| sim.net.links[l].length).sum();
            let j = out.last_mut().unwrap();
            j.approaches.push(ApproachReport {
                road: a.road.clone(),
                m: measures(s, a.queue_now, control),
                full: s.queue_max > length - FULL_MARGIN,
            });
            j.m = measures(total, now, control);
        }
        out
    }
}

fn add(t: &mut Sums, s: &Sums) {
    t.passed += s.passed;
    t.delay += s.delay;
    t.queued += s.queued;
    t.queue_max = t.queue_max.max(s.queue_max);
}

fn round1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0
}

/// The vehicle stands for a reason that is not the traffic.
fn at_stop(v: &Vehicle) -> bool {
    v.disabled
        || v.transit.as_ref().is_some_and(|t| t.dwell.is_some())
        || v.delivery.as_ref().is_some_and(|d| d.until.is_some())
}

/// Roundabouts: each ring counts as one junction.
struct Rings {
    /// For each roundabout node, the first node of its ring (the junction).
    ring: Vec<Option<NodeId>>,
    /// Nodes where a street divides into the entry and the exit of a ring.
    divides: Vec<bool>,
}

impl Rings {
    fn find(sim: &Simulation) -> Rings {
        let net = &sim.net;
        let round = |n: NodeId| net.nodes[n].control == NodeControl::Roundabout;
        let mut ring = vec![None; net.nodes.len()];
        for first in 0..net.nodes.len() {
            if !round(first) || ring[first].is_some() {
                continue;
            }
            let mut open = vec![first];
            while let Some(n) = open.pop() {
                if ring[n].is_some() {
                    continue;
                }
                ring[n] = Some(first);
                let node = &net.nodes[n];
                let next = node.out_links.iter().map(|&l| net.links[l].to);
                let back = node.in_links.iter().map(|&l| net.links[l].from);
                open.extend(next.chain(back).filter(|&m| round(m)));
            }
        }
        let divides = (0..net.nodes.len())
            .map(|n| {
                let node = &net.nodes[n];
                let from_ring = |l: LinkId| ring[net.links[l].from].is_some();
                ring[n].is_none()
                    && node.in_links.iter().any(|&l| !from_ring(l))
                    && node.in_links.iter().all(|&l| {
                        from_ring(l)
                            || (onward(sim, l).count() == 1
                                && onward(sim, l).all(|o| ring[net.links[o].to].is_some()))
                    })
            })
            .collect();
        Rings { ring, divides }
    }
}

/// The links that a vehicle on link `l` can take next.
fn onward(sim: &Simulation, l: LinkId) -> impl Iterator<Item = LinkId> + '_ {
    let link = &sim.net.links[l];
    let node = &sim.net.nodes[link.to];
    node.out_links
        .iter()
        .copied()
        .filter(move |&o| link.reverse != Some(o))
}

/// A node where traffic can have to wait: three or more roads, a control that
/// stops traffic, or crossings. A plain bend or a road end is not one.
fn is_junction(sim: &Simulation, node: NodeId) -> bool {
    let n = &sim.net.nodes[node];
    if n.boundary || n.connectors.is_empty() {
        return false;
    }
    let links = n
        .in_links
        .iter()
        .map(|&l| sim.net.links[l].from)
        .chain(n.out_links.iter().map(|&l| sim.net.links[l].to));
    let mut ends: Vec<NodeId> = links.collect();
    ends.sort_unstable();
    ends.dedup();
    ends.len() >= 3
        || !n.crossings.is_empty()
        || matches!(n.control, NodeControl::Signal | NodeControl::AllWayStop)
}

/// HCM level of service of a mean control delay (s per vehicle).
pub fn level_of_service(delay: f64, signal: bool) -> char {
    let limits = if signal {
        [10.0, 20.0, 35.0, 55.0, 80.0]
    } else {
        [10.0, 15.0, 25.0, 35.0, 50.0]
    };
    let k = limits.iter().take_while(|&&l| delay > l).count();
    ['A', 'B', 'C', 'D', 'E', 'F'][k]
}
