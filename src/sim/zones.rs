//! Speed signs and slow zones: the player changes the speed limit of a
//! street while traffic moves (a 20 mph zone near a school, for example).
//! Drivers take the new limit at once: each keeps their own desired speed
//! factor on it (`Driver::desired_speed`), and drivers who come towards a
//! lower limit brake for it before the sign as for any lower limit ahead.
//! Turning movements out of and into the street are capped by the new
//! limit too; cycle-only lanes keep their lower limit.
use super::Simulation;
use crate::network::{modes, LinkId};

impl Simulation {
    /// Set the speed limit (m/s) of every lane of `link`, or with None put
    /// back the limit of the network as built. Errors for a limit outside
    /// 2-40 m/s (about 5-90 mph).
    pub fn set_speed_limit(&mut self, link: LinkId, limit: Option<f64>) -> Result<(), String> {
        if link >= self.net.links.len() {
            return Err("no such street".into());
        }
        if let Some(v) = limit {
            if !(2.0..=40.0).contains(&v) {
                return Err(format!("a speed limit of {v:.1} m/s is outside 2-40 m/s"));
            }
        }
        if self.base_limits.is_empty() {
            self.base_limits = self.net.lanes.iter().map(|l| l.speed_limit).collect();
            self.base_link_limits = self.net.links.iter().map(|l| l.speed_limit).collect();
        }
        let lanes = self.net.links[link].lanes.clone();
        for &q in &lanes {
            let base = self.base_limits[q];
            let motor = self.net.lanes[q].modes & modes::MOTOR != 0;
            self.net.lanes[q].speed_limit = match limit {
                None => base,
                Some(v) if motor => v,
                Some(v) => v.min(base),
            };
        }
        let lim = limit.unwrap_or(self.base_link_limits[link]);
        self.net.links[link].speed_limit = lim;
        self.zone_limits.retain(|z| z.0 != link);
        if let Some(v) = limit {
            self.zone_limits.push((link, v));
        }
        // Connectors out of and into the street: their built limit (turn
        // speed), capped by the limits on both sides.
        for c in 0..self.net.lanes.len() {
            let cl = &self.net.lanes[c];
            if !cl.is_connector() {
                continue;
            }
            let (Some(a), Some(b)) = (cl.from_lane, cl.to_lane) else { continue };
            if !lanes.contains(&a) && !lanes.contains(&b) {
                continue;
            }
            let v = self.base_limits[c].min(self.net.lanes[a].speed_limit).min(self.net.lanes[b].speed_limit);
            self.net.lanes[c].speed_limit = v;
        }
        let len = self.net.links[link].length;
        self.travel_times.free_flow[link] = len / lim.max(1.0);
        Ok(())
    }

    /// Streets with a changed speed limit: (link, limit in m/s).
    pub fn speed_zones(&self) -> &[(LinkId, f64)] {
        &self.zone_limits
    }
}
