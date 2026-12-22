//! Transit dwell at stops: door times, alighting and boarding flows
//! (TCQSM), and leaving a bus bay.

use crate::car_following::acc as acc_model;
use crate::sim::Simulation;
use crate::transit::Stop;
use crate::vehicle::VehicleId;

impl Simulation {
    // ------------------------------------------------------------------
    // Transit dwell
    // ------------------------------------------------------------------

    pub(crate) fn transit_update(&mut self, dt: f64) {
        let tp = self.params.transit.clone();
        let stop_speed = self.params.junction.stop_speed;
        for id in 0..self.vehicles.len() {
            if !self.vehicles[id].alive || self.vehicles[id].transit.is_none() {
                continue;
            }
            let (line_id, next_stop, dwelling) = {
                let t = self.vehicles[id].transit.as_ref().unwrap();
                (t.line, t.next_stop, t.dwell.is_some())
            };
            let nstops = self.lines[line_id].stops.len();
            if !dwelling {
                let next_stop = self.skip_missed_stops(id, line_id, next_stop);
                if next_stop >= nstops {
                    continue;
                }
                let sid = self.lines[line_id].stops[next_stop];
                let st = &self.stops[sid];
                let v = &self.vehicles[id];
                if v.lane == st.lane && v.v < stop_speed && (st.pos - v.s).abs() < 2.5 {
                    let load = v.transit.as_ref().unwrap().load;
                    let last = next_stop + 1 == nstops;
                    let share = self.lines[line_id].alight_share;
                    let alight = if last { load } else { (load as f64 * share).round() as u32 };
                    let bay = st.bay;
                    let t = self.vehicles[id].transit.as_mut().unwrap();
                    t.in_bay = bay;
                    t.dwell = Some(crate::vehicle::Dwell {
                        stop: sid,
                        phase: crate::vehicle::DwellPhase::Opening,
                        timer: 0.0,
                        alight_remaining: alight.min(load),
                        alight_progress: 0.0,
                        board_progress: 0.0,
                        total_time: 0.0,
                        boarded: 0,
                        alighted: 0,
                    });
                }
                continue;
            }
            // Dwell process.
            let line = self.lines[line_id].clone();
            let last = next_stop + 1 == nstops;
            let mut done = false;
            let mut leave_bay = false;
            {
                let t = self.vehicles[id].transit.as_mut().unwrap();
                let dw = t.dwell.as_mut().unwrap();
                dw.timer += dt;
                dw.total_time += dt;
                use crate::vehicle::DwellPhase::*;
                match dw.phase {
                    Opening => {
                        if dw.timer >= tp.door_open_close / 2.0 {
                            dw.phase = Exchange;
                            dw.timer = 0.0;
                        }
                    }
                    Exchange => {
                        dw.alight_progress += dt * line.alight_streams.max(1) as f64 / tp.alight;
                        while dw.alight_progress >= 1.0 && dw.alight_remaining > 0 {
                            dw.alight_progress -= 1.0;
                            dw.alight_remaining -= 1;
                            dw.alighted += 1;
                            t.load -= 1;
                            self.stats.alightings += 1;
                        }
                        if dw.alight_remaining == 0 {
                            dw.alight_progress = dw.alight_progress.min(1.0);
                        }
                        let tb = crate::transit::board_time(&line, t.load, &tp);
                        let st = &mut self.stops[dw.stop];
                        let can_board = !last && t.load < t.capacity && st.waiting_for(line_id) > 0;
                        if can_board {
                            dw.board_progress += dt * line.board_streams.max(1) as f64 / tb;
                            while dw.board_progress >= 1.0 && t.load < t.capacity && st.take_one(line_id) {
                                dw.board_progress -= 1.0;
                                t.load += 1;
                                dw.boarded += 1;
                                self.stats.boardings += 1;
                            }
                        } else {
                            dw.board_progress = 0.0;
                        }
                        let more_board = !last && t.load < t.capacity && st.waiting_for(line_id) > 0;
                        if dw.alight_remaining == 0 && !more_board {
                            dw.phase = Closing;
                            dw.timer = 0.0;
                        }
                    }
                    Closing => {
                        if dw.timer >= tp.door_open_close / 2.0 {
                            if t.in_bay {
                                dw.phase = Leaving;
                                dw.timer = 0.0;
                            } else {
                                done = true;
                            }
                        }
                    }
                    Leaving => {
                        leave_bay = true;
                    }
                }
            }
            if leave_bay && self.bay_exit_safe(id) {
                done = true;
            }
            if done {
                let t = self.vehicles[id].transit.as_mut().unwrap();
                t.dwell = None;
                t.in_bay = false;
                t.next_stop += 1;
            }
        }
    }

    /// The next stop of a transit vehicle, if it is on the link where the
    /// vehicle is.
    pub(crate) fn next_stop_on_link(&self, id: VehicleId) -> Option<&Stop> {
        let v = &self.vehicles[id];
        let t = v.transit.as_ref()?;
        let st = &self.stops[*self.lines[t.line].stops.get(t.next_stop)?];
        let link = self.net.lanes[v.lane].link?;
        (self.net.lanes[st.lane].link == Some(link)).then_some(st)
    }

    /// Skip the stops that vehicle `id` can no longer serve: the stop link is
    /// not ahead on its route, or the vehicle is already past the stop on
    /// that link. Returns the new next stop index.
    fn skip_missed_stops(&mut self, id: VehicleId, line_id: usize, mut next_stop: usize) -> usize {
        let nstops = self.lines[line_id].stops.len();
        while next_stop < nstops {
            let st = &self.stops[self.lines[line_id].stops[next_stop]];
            let v = &self.vehicles[id];
            let lane = &self.net.lanes[v.lane];
            let stop_link = self.net.lanes[st.lane].link;
            let ahead = v.route[v.route_idx.min(v.route.len())..].iter().position(|&l| Some(l) == stop_link);
            let missed = match ahead {
                None => true,
                // On the stop link: past the stop (with the dwell tolerance),
                // or already on a connector that leaves the link.
                Some(0) => lane.is_connector() || (lane.link == stop_link && v.s > st.pos + 2.5),
                Some(_) => false,
            };
            if !missed {
                break;
            }
            next_stop += 1;
            self.stats.missed_stops += 1;
            let t = self.vehicles[id].transit.as_mut().unwrap();
            t.next_stop = next_stop;
            if next_stop == nstops {
                // The last stop (where everyone alights) is missed: the
                // riders leave at the end of the route, so that alightings
                // still balance boardings.
                self.stats.alightings += t.load as u64;
                t.load = 0;
            }
        }
        next_stop
    }

    pub(crate) fn bay_exit_safe(&self, id: VehicleId) -> bool {
        let v = &self.vehicles[id];
        let mp = &self.params.mobil;
        for o in &self.occ[v.lane] {
            if o.veh == id {
                continue;
            }
            // Body overlap.
            if o.pos > v.s - v.driver.length - 1.0 && o.pos - o.len < v.s + 1.0 {
                return false;
            }
            if o.pos <= v.s - v.driver.length {
                // Nearest follower: must not need to brake harder than b_safe.
                let f = &self.vehicles[o.veh];
                let p = f.driver.idm();
                let v0 = f.driver.desired_speed(self.net.lanes[v.lane].speed_limit);
                let a = acc_model(&p, f.v, v0, v.s - v.driver.length - o.pos, 0.0, 0.0);
                return a > -mp.b_safe;
            }
        }
        true
    }
}
