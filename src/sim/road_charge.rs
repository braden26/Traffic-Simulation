//! A charge to drive into the area: it changes the number of car and truck
//! trips of the flows (see [`RoadCharge`]).

use super::{Flow, Simulation};
use crate::demand::RoadCharge;
use crate::network::LinkId;
use crate::vehicle::VehicleClass;

impl Simulation {
    /// Put a charge on the flows, but not on those from `origin` to `dest`
    /// for which `free(origin, dest)` is true (roads outside the zone).
    /// Call it after `add_flow`: later flows are free.
    pub fn set_road_charge(&mut self, charge: RoadCharge, free: impl Fn(LinkId, LinkId) -> bool) {
        for f in &mut self.flows {
            f.charged = !free(f.origin, f.dest);
        }
        self.road_charge = Some(charge);
    }

    pub fn road_charge(&self) -> Option<&RoadCharge> {
        self.road_charge.as_ref()
    }

    /// Change the amount ($ for a private car). New trips follow it from the
    /// next step; cars on the road complete their trips. Returns false when
    /// the scenario has no charge.
    pub fn set_charge_amount(&mut self, amount: f64) -> bool {
        assert!(amount.is_finite() && amount >= 0.0, "the charge must be finite and >= 0");
        let Some(c) = &mut self.road_charge else { return false };
        c.amount = amount;
        true
    }

    /// Factor of the charge on the rate of flow `f`.
    pub(super) fn charge_factor(&self, f: &Flow) -> f64 {
        self.road_charge.as_ref().filter(|_| f.charged).map_or(1.0, |c| c.factor(f.class))
    }

    /// Cars and trucks per hour that start trips under the charge, at demand
    /// scale 1.0, for the charge `amount` ($).
    pub fn charged_trips(&self, amount: f64) -> f64 {
        let Some(c) = &self.road_charge else { return 0.0 };
        let c = RoadCharge { amount, ..c.clone() };
        let motor = |f: &&Flow| f.charged && matches!(f.class, VehicleClass::Car | VehicleClass::Truck);
        self.flows.iter().filter(motor).map(|f| f.rate * 3600.0 * c.factor(f.class)).sum()
    }

    /// Share of the new cars that stop for passengers. Only taxis and
    /// for-hire cars stop, and the charge does not change their number: with
    /// more private cars, the share is smaller.
    pub(super) fn passenger_share_now(&self) -> f64 {
        let cars = self.road_charge.as_ref().map_or(1.0, |c| c.factor(VehicleClass::Car));
        (self.passenger_share / cars).min(1.0)
    }
}
