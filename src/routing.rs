//! Route choice on the link graph and pedestrian paths on the walk graph.
//!
//! Pass 3 Section 3.2: route on smoothed (EMA) link travel times with small
//! per-agent cost noise, so that traffic spreads over parallel roads and the
//! "everyone jumps to the empty road" oscillation does not happen.

use crate::network::{LinkId, ModeMask, Network, Turn, WalkEdgeId, WalkNodeId};
use crate::params::RoutingParams;
use crate::rng::{hash_words, stream, u64_to_unit};
use std::cmp::Ordering;
use std::collections::BinaryHeap;

#[derive(Clone, Copy, PartialEq)]
struct HeapItem {
    f: f64,
    g: f64,
    node: usize,
}
impl Eq for HeapItem {}
impl Ord for HeapItem {
    fn cmp(&self, o: &Self) -> Ordering {
        // Min-heap on f, then on node index for determinism.
        o.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal).then_with(|| o.node.cmp(&self.node))
    }
}
impl PartialOrd for HeapItem {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

/// Smallest smoothed travel time of a link, as a share of its free-flow
/// time (drivers may go faster than the limit).
const EMA_FLOOR: f64 = 0.5;

/// Smoothed link travel times.
#[derive(Clone, Debug)]
pub struct TravelTimes {
    pub ema: Vec<f64>,
    pub free_flow: Vec<f64>,
    /// Links closed to traffic (incidents on every motor lane): route()
    /// does not use them, except as the start link.
    pub closed: Vec<bool>,
    /// Turns (link, next link) whose car lanes all have an incident near
    /// the stop line (no room to go around it and come back into the lane):
    /// route() does not use them. Few at a time, so a list.
    pub blocked_turns: Vec<(LinkId, LinkId)>,
    /// Per link: how much longer (s, smoothed) the vehicles that leave it to
    /// each next link take for it than the mean vehicle (the queue of a turn
    /// lane, a short green for a turn).
    turn_extra: Vec<Vec<(LinkId, f64)>>,
    /// Per link: straight distance (m) from the end of the link before it to
    /// its own end (the longest, if there is more than one link before it).
    reach: Vec<f64>,
}

/// Smoothing of the extra time of a turn, and the time (s) in which it fades
/// when nobody makes the turn [D].
const TURN_ALPHA: f64 = 0.1;
const TURN_MEMORY: f64 = 900.0;

impl TravelTimes {
    pub fn new(net: &Network) -> Self {
        let ff: Vec<f64> = net.links.iter().map(|l| l.length / l.speed_limit.max(1.0)).collect();
        let closed = vec![false; ff.len()];
        let turn_extra = vec![Vec::new(); ff.len()];
        let end = |l: LinkId| net.links[l].reference.last();
        let mut reach: Vec<f64> = net.links.iter().map(|l| l.reference.first().distance(l.reference.last())).collect();
        for l in 0..reach.len() {
            for nxt in net.successor_links(l, ModeMask::MAX) {
                reach[nxt] = reach[nxt].max(end(l).distance(end(nxt)));
            }
        }
        Self { ema: ff.clone(), free_flow: ff, closed, blocked_turns: Vec::new(), turn_extra, reach }
    }

    /// True if a link is closed or a turn is blocked now.
    pub(crate) fn closures(&self) -> bool {
        !self.blocked_turns.is_empty() || self.closed.contains(&true)
    }

    /// The highest speed (m/s) in a straight line on any link now.
    fn top_speed(&self) -> f64 {
        self.reach.iter().zip(&self.ema).map(|(d, t)| d / t).fold(0.1, f64::max)
    }

    /// Record the time `t` on `link` of a vehicle that leaves it to `next`.
    pub fn observe_turn(&mut self, link: LinkId, next: LinkId, t: f64) {
        let extra = t - self.ema[link];
        let turns = &mut self.turn_extra[link];
        match turns.iter_mut().find(|x| x.0 == next) {
            Some(x) => x.1 += TURN_ALPHA * (extra - x.1),
            None => turns.push((next, TURN_ALPHA * extra)),
        }
    }

    /// Extra time (s) of the turn from `link` to `next`, 0 or more.
    pub fn turn_delay(&self, link: LinkId, next: LinkId) -> f64 {
        self.turn_extra[link].iter().find(|x| x.0 == next).map_or(0.0, |x| x.1.max(0.0))
    }

    /// `dt` seconds go by: old observations of turns fade.
    pub fn fade(&mut self, dt: f64) {
        let f = (-dt / TURN_MEMORY).exp();
        self.turn_extra.iter_mut().flatten().for_each(|x| x.1 *= f);
    }

    /// Record an experienced traversal time.
    pub fn observe(&mut self, link: LinkId, t: f64, alpha: f64) {
        let e = &mut self.ema[link];
        *e = (1.0 - alpha) * *e + alpha * t.max(self.free_flow[link] * EMA_FLOOR);
    }
}

/// Deterministic per-agent noise factor in [1 - n, 1 + n].
fn noise(seed: u64, agent: u64, link: LinkId, n: f64) -> f64 {
    let u = u64_to_unit(hash_words(&[seed, stream::ROUTE_NOISE, agent, link as u64]));
    1.0 + n * (2.0 * u - 1.0)
}

/// Fastest route from the end of `from` to the end of `to` for mode mask `m`.
/// Returns the list of links including `from` and `to`.
pub fn route(
    net: &Network,
    tt: &TravelTimes,
    p: &RoutingParams,
    m: ModeMask,
    from: LinkId,
    to: LinkId,
    seed: u64,
    agent: u64,
) -> Option<Vec<LinkId>> {
    if from == to {
        return Some(vec![from]);
    }
    let n = net.links.len();
    let goal = net.links[to].reference.last();
    // Admissible: the straight way to the goal at the highest speed of all
    // links, less the cost noise.
    let pace = (1.0 - p.cost_noise) / tt.top_speed();
    let h = |l: LinkId| net.links[l].reference.last().distance(goal) * pace;
    let mut g = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    let mut heap = BinaryHeap::new();
    let mut after = Vec::new();
    g[from] = 0.0;
    heap.push(HeapItem { f: h(from), g: 0.0, node: from });
    while let Some(HeapItem { g: gc, node, .. }) = heap.pop() {
        if gc > g[node] {
            continue;
        }
        if node == to {
            break;
        }
        let d_in = net.links[node].reference.end_dir();
        net.successors_into(node, m, &mut after);
        for &nxt in &after {
            if tt.closed.get(nxt).copied().unwrap_or(false) || tt.blocked_turns.contains(&(node, nxt)) {
                continue;
            }
            // (No better, also without the delay of the turn.)
            if gc + tt.ema[nxt] * (1.0 - p.cost_noise) >= g[nxt] {
                continue;
            }
            let turn = net.classify_turn(d_in, net.links[nxt].reference.start_dir());
            let pen = if turn == Turn::Far { p.far_turn_penalty } else { 0.0 } + tt.turn_delay(node, nxt);
            let cost = tt.ema[nxt] * noise(seed, agent, nxt, p.cost_noise) + pen;
            let ng = gc + cost;
            if ng < g[nxt] {
                g[nxt] = ng;
                prev[nxt] = node;
                heap.push(HeapItem { f: ng + h(nxt), g: ng, node: nxt });
            }
        }
    }
    if !g[to].is_finite() {
        return None;
    }
    let mut path = vec![to];
    let mut cur = to;
    while cur != from {
        cur = prev[cur];
        path.push(cur);
    }
    path.reverse();
    Some(path)
}

/// Shortest walking path between two walk nodes. Returns the edges in order.
pub fn walk_path(net: &Network, from: WalkNodeId, to: WalkNodeId) -> Option<Vec<WalkEdgeId>> {
    if from == to {
        return Some(vec![]);
    }
    let n = net.walk_nodes.len();
    let goal = net.walk_nodes[to].pos;
    let mut g = vec![f64::INFINITY; n];
    let mut prev_edge = vec![usize::MAX; n];
    let mut heap = BinaryHeap::new();
    g[from] = 0.0;
    heap.push(HeapItem { f: net.walk_nodes[from].pos.distance(goal), g: 0.0, node: from });
    while let Some(HeapItem { g: gc, node, .. }) = heap.pop() {
        if gc > g[node] {
            continue;
        }
        if node == to {
            break;
        }
        for &e in &net.walk_nodes[node].edges {
            let edge = &net.walk_edges[e];
            let nxt = edge.other(node);
            // Small penalty for crossings (expected wait) [D].
            let pen = if edge.crossing.is_some() { 10.0 } else { 0.0 };
            let ng = gc + edge.geom.length() + pen;
            if ng < g[nxt] {
                g[nxt] = ng;
                prev_edge[nxt] = e;
                heap.push(HeapItem { f: ng + net.walk_nodes[nxt].pos.distance(goal), g: ng, node: nxt });
            }
        }
    }
    if !g[to].is_finite() {
        return None;
    }
    let mut edges = Vec::new();
    let mut cur = to;
    while cur != from {
        let e = prev_edge[cur];
        edges.push(e);
        cur = net.walk_edges[e].other(cur);
    }
    edges.reverse();
    Some(edges)
}
