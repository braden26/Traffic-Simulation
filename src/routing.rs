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
}

impl TravelTimes {
    pub fn new(net: &Network) -> Self {
        let ff: Vec<f64> = net.links.iter().map(|l| l.length / l.speed_limit.max(1.0)).collect();
        let closed = vec![false; ff.len()];
        Self { ema: ff.clone(), free_flow: ff, closed, blocked_turns: Vec::new() }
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
    let max_speed = net.links.iter().map(|l| l.speed_limit).fold(1.0, f64::max);
    let goal = net.links[to].reference.first();
    // Admissible: no link costs less than EMA_FLOOR of its length at the
    // highest limit, less the cost noise.
    let h = |l: LinkId| net.links[l].reference.last().distance(goal) / max_speed * EMA_FLOOR * (1.0 - p.cost_noise);
    let mut g = vec![f64::INFINITY; n];
    let mut prev = vec![usize::MAX; n];
    let mut heap = BinaryHeap::new();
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
        for nxt in net.successor_links(node, m) {
            if tt.closed.get(nxt).copied().unwrap_or(false) || tt.blocked_turns.contains(&(node, nxt)) {
                continue;
            }
            let turn = net.classify_turn(d_in, net.links[nxt].reference.start_dir());
            let pen = if turn == Turn::Far { p.far_turn_penalty } else { 0.0 };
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
