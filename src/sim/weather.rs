//! Weather while traffic moves: rain and snow lower the desired speed,
//! raise the time gap and (on snow) lower the comfortable deceleration of
//! every driver (FHWA values, see `WeatherParams::rain` and `snow`). A
//! change acts at once on the drivers on the road, not only on new ones,
//! and the meso model of distant areas takes the matching capacity.
use super::Simulation;
use crate::params::WeatherParams;

impl Simulation {
    /// The weather now.
    pub fn weather(&self) -> &WeatherParams {
        &self.params.weather
    }

    /// Change the weather. Each driver keeps their own spread: their speed
    /// factor and time gap (and their own means) scale by the change, so a
    /// return to clear weather gives back the drivers as they were.
    pub fn set_weather(&mut self, w: WeatherParams) -> Result<(), String> {
        w.check()?;
        let old = self.params.weather.clone();
        let rv = w.free_speed_factor / old.free_speed_factor;
        let rt = w.time_gap_factor / old.time_gap_factor;
        let rb = w.decel_factor / old.decel_factor;
        let scale = |d: &mut crate::vehicle::Driver| {
            d.v0_factor *= rv;
            d.v0_factor_mean *= rv;
            d.idm_t *= rt;
            d.idm_t_mean *= rt;
            d.idm_b = (d.idm_b * rb).min(0.9 * d.max_decel);
        };
        for v in self.vehicles.iter_mut().filter(|v| v.alive) {
            scale(&mut v.driver);
        }
        for ml in self.meso.links.iter_mut() {
            for m in ml.queue.iter_mut() {
                scale(&mut m.veh.driver);
            }
        }
        for h in self.held.iter_mut() {
            if let super::HeldBody::Vehicle(v) = &mut h.body {
                scale(&mut v.driver);
            }
        }
        self.params.weather = w;
        Ok(())
    }
}
