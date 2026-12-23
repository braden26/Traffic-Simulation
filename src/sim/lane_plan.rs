//! Lane choice for the turns after the next junction: a driver who turns
//! left in three short blocks moves over in all of them, not only in the
//! last one, where a queue closes the way.

use super::Simulation;
use crate::network::{LaneId, LinkId, ModeMask};

/// Distance (m) after the current link in which a driver knows the turns
/// and chooses the lane for them [D].
const PLAN_DISTANCE: f64 = 300.0;
/// The lanes for the turns after the current link (`Simulation::make_lane_plan`).
#[derive(Clone, Debug, Default)]
pub struct LanePlan {
    /// Route index of the link that the plan is for.
    at: Option<usize>,
    /// By lane index on that link: for a driver who leaves it from this lane.
    after: Vec<Ahead>,
    /// By lane index on the link after it: for a driver who enters it there.
    next: Vec<Ahead>,
}

/// What comes for a driver in one lane.
#[derive(Clone, Copy, Debug)]
struct Ahead {
    /// Lane changes to make.
    changes: u8,
    /// Distance (m) without a change; then the lane must be changed.
    run: f64,
}

/// From here no lane leads on.
const NO_LANE: Ahead = Ahead { changes: 100, run: 0.0 };

impl LanePlan {
    pub(crate) fn is_for(&self, k: usize) -> bool {
        self.at == Some(k)
    }

    /// Changes after link `k` for a driver who leaves it from lane `index`.
    pub(crate) fn changes_after(&self, k: usize, index: usize) -> i32 {
        self.after.get(index).filter(|_| self.is_for(k)).map_or(0, |a| a.changes as i32)
    }

    /// How far (m) after link `k` a driver can go on from lane `index`
    /// without a lane change.
    pub(crate) fn run_after(&self, k: usize, index: usize) -> f64 {
        self.after.get(index).filter(|_| self.is_for(k)).map_or(0.0, |a| a.run)
    }

    /// Changes after link `k` for a driver who enters the link after it in
    /// lane `index`.
    pub(crate) fn changes_from_next(&self, k: usize, index: usize) -> Option<i32> {
        self.next.get(index).filter(|_| self.is_for(k)).map(|a| a.changes as i32)
    }
}

impl Simulation {
    /// The lane plan for a vehicle on link `route[k]`.
    pub(crate) fn make_lane_plan(&self, m: ModeMask, route: &[LinkId], k: usize, plan: &mut LanePlan) {
        plan.at = Some(k);
        plan.after.clear();
        plan.next.clear();
        // The last link that counts.
        let (mut last, mut dist) = (k, 0.0);
        while last + 1 < route.len() && dist < PLAN_DISTANCE {
            last += 1;
            dist += self.net.links[route[last]].length;
        }
        // Backwards, link by link.
        for q in (k + 1..=last).rev() {
            let lanes = &self.net.links[route[q]].lanes;
            let leave: Vec<Ahead> = lanes
                .iter()
                .map(|&j| {
                    if q < last {
                        self.ahead_from(j, route[q + 1], m, &plan.next)
                    } else if self.net.lanes[j].allows(m) && (q + 1 >= route.len() || self.leads_to(j, route[q + 1], m)) {
                        Ahead { changes: 0, run: PLAN_DISTANCE }
                    } else {
                        NO_LANE
                    }
                })
                .collect();
            let len = self.net.links[route[q]].length;
            plan.next.clear();
            plan.next.extend(leave.iter().enumerate().map(|(i, a)| Ahead {
                changes: (0..leave.len()).map(|j| leave[j].changes.saturating_add(i.abs_diff(j) as u8)).min().unwrap_or(0),
                run: len + a.run,
            }));
        }
        if last > k {
            let lanes = &self.net.links[route[k]].lanes;
            plan.after.extend(lanes.iter().map(|&j| self.ahead_from(j, route[k + 1], m, &plan.next)));
        }
        // No lane is right to the end of the plan: it says nothing.
        for lanes in [&mut plan.after, &mut plan.next] {
            lanes.iter_mut().filter(|a| a.changes >= NO_LANE.changes).for_each(|a| a.changes = 0);
        }
    }

    pub(crate) fn leads_to(&self, lane: LaneId, link: LinkId, m: ModeMask) -> bool {
        self.reach[lane].iter().any(|&(to, um)| to == link && um & m != 0)
    }

    /// The best of `next` (by lane index of link `to`) that a connector from
    /// lane `j` leads to.
    fn ahead_from(&self, j: LaneId, to: LinkId, m: ModeMask, next: &[Ahead]) -> Ahead {
        let mut best = NO_LANE;
        for &c in &self.net.lanes[j].next {
            let cl = &self.net.lanes[c];
            let Some(t) = cl.to_lane.map(|t| &self.net.lanes[t]).filter(|t| t.link == Some(to) && cl.allows(m)) else { continue };
            let a = next[t.index];
            if a.changes < best.changes || (a.changes == best.changes && a.run > best.run) {
                best = a;
            }
        }
        best
    }
}
