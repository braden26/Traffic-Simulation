//! Safety counters: lane overlaps of bodies and simultaneous use of a
//! conflict area. A correct model keeps all of them at zero.

use crate::network::PathRef;
use crate::sim::{Occ, Simulation};
use crate::vehicle::{Vehicle, VehicleId};

impl Simulation {
    // ------------------------------------------------------------------
    // Safety check
    // ------------------------------------------------------------------

    pub(crate) fn safety_check(&mut self) {
        let mut overlaps = 0;
        for lane in 0..self.occ.len() {
            let list = &self.occ[lane];
            // The list is sorted by front position, not by rear: a long body
            // further ahead can reach back past a shorter one. Stop the search
            // only when even the longest body in the lane cannot reach back.
            let max_len = list.iter().map(|o| o.len).fold(0.0, f64::max);
            for i in 0..list.len() {
                let f = list[i];
                let fv = &self.vehicles[f.veh];
                for l in list[..i].iter().rev() {
                    // Two diverge copies: both bodies are on other connectors,
                    // where their real overlap (if any) is counted. A diverge
                    // copy has one lateral offset (taken at the front) while
                    // the body curves away, so with a narrow micro-vehicle on
                    // either side the 1D test gives false overlaps; there the
                    // 2D footprint test (tests/view_overlaps.rs) decides.
                    let either_diverge = l.diverge || f.diverge;
                    if l.veh == f.veh || (l.diverge && f.diverge) || (either_diverge && (l.micro || f.micro)) {
                        continue;
                    }
                    if l.pos - max_len >= f.pos + 0.05 {
                        break;
                    }
                    if self.lat_overlap_raw(fv, f.lat, l) && f.pos > l.pos - l.len + 0.05 && f.pos - f.len < l.pos {
                        overlaps += 1;
                        if std::env::var("TS_DEBUG").is_ok() {
                            let lv = &self.vehicles[l.veh];
                            eprintln!(
                                "t={:.2} overlap lane {lane} ({:?}, conn={}) follower {} {:?} pos {:.2} lat {:.2} main {} v {:.2} | leader {} {:?} pos {:.2} len {:.2} lat {:.2} main {} v {:.2}",
                                self.time, self.net.lanes[lane].modes, self.net.lanes[lane].is_connector(), f.veh, fv.class, f.pos, f.lat, f.main, f.v, l.veh, lv.class, l.pos, l.len, l.lat, l.main, l.v
                            );
                        }
                    }
                }
            }
        }
        self.stats.overlaps += overlaps;
        // Conflict areas: simultaneous occupation by users of both paths.
        let mut cv = 0;
        let mut pc = 0;
        for l in 0..self.net.lanes.len() {
            if self.occ[l].is_empty() {
                continue;
            }
            for k in &self.net.lanes[l].conflicts {
                let inside: Vec<VehicleId> = self.occ[l]
                    .iter()
                    .filter(|o| !o.diverge && o.pos > k.my_begin + 0.1 && o.pos - o.len < k.my_end - 0.1)
                    .map(|o| o.veh)
                    .collect();
                if inside.is_empty() {
                    continue;
                }
                match k.other {
                    PathRef::Lane(o) => {
                        if o < l || k.kind != crate::network::ConflictKind::Cross {
                            continue;
                        }
                        if let Some(x) = self.occ[o].iter().find(|x| {
                            !x.diverge && !inside.contains(&x.veh) && x.pos > k.other_begin + 0.1 && x.pos - x.len < k.other_end - 0.1
                        }) {
                            cv += 1;
                            if std::env::var_os("TS_DEBUG").is_some() {
                                let a = &self.vehicles[inside[0]];
                                let b = &self.vehicles[x.veh];
                                eprintln!(
                                    "t={:.2} conflict overlap lanes {} / {} kind {:?} | A {} {:?} lane {} s {:.2} v {:.2} committed {:?} | B {} {:?} lane {} s {:.2} v {:.2} committed {:?} | zones [{:.2},{:.2}] [{:.2},{:.2}]",
                                    self.time, l, o, k.kind, a.id, a.class, a.lane, a.s, a.v, a.committed, b.id, b.class, b.lane, b.s, b.v, b.committed, k.my_begin, k.my_end, k.other_begin, k.other_end
                                );
                            }
                        }
                    }
                    PathRef::Crossing(x) => {
                        // (The largest of the zones of those inside.)
                        let zones = inside.iter().map(|&u| k.crossing_part(self.vehicles[u].class));
                        let (from, to) = zones.fold((f64::INFINITY, f64::NEG_INFINITY), |z, q| (z.0.min(q.0), z.1.max(q.1)));
                        if let Some(p) =
                            self.crossing_occ[x].iter().find(|p| p.on && p.s + p.radius > from + 0.1 && p.s - p.radius < to - 0.1)
                        {
                            pc += 1;
                            if std::env::var_os("TS_DEBUG").is_some() {
                                let v = &self.vehicles[inside[0]];
                                eprintln!(
                                    "t={:.2} ped conflict crossing {} ctl {:?} lane {} veh {} s {:.2} v {:.2} a {:.2} committed {:?} | ped {} s {:.2} dir {} speed {:.2} committed {} area [{:.2},{:.2}] my [{:.2},{:.2}]",
                                    self.time, x, self.net.crossings[x].control, l, v.id, v.s, v.v, v.a, v.committed, p.ped, p.s, p.dir, p.speed, p.committed, k.other_begin, k.other_end, k.my_begin, k.my_end
                                );
                            }
                        }
                    }
                }
            }
        }
        self.stats.conflict_overlaps += cv;
        self.stats.ped_conflicts += pc;
    }

    /// Physical overlap test (no clearance margins).
    fn lat_overlap_raw(&self, me: &Vehicle, my_lat: f64, o: &Occ) -> bool {
        (my_lat - o.lat).abs() < (me.driver.width + o.width) / 2.0 - 0.05
    }
}
