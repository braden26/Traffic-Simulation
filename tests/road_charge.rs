//! The congestion charge of Midtown gives the measured change in entries.

use traffic_sim::demand::RoadCharge;
use traffic_sim::manhattan::midtown_scaled;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

#[test]
fn nine_dollars_give_the_entries_of_2025() {
    let mut city = midtown_scaled(Params::default(), 1, 600.0, 1.0);
    let sim = &mut city.sim;
    // The charge of today is in the volumes already.
    assert_eq!(sim.road_charge().unwrap().amount, 9.0);
    let (now, base) = (sim.base_demand_at(0.0).0, sim.charged_trips(9.0));
    // Measured: 11 % fewer entries (MTA, January to October 2025).
    let change = base / sim.charged_trips(0.0) - 1.0;
    assert!((-0.13..=-0.10).contains(&change), "{change}");
    // A higher charge gives fewer trips; trips on Route 9A, bicycles and
    // taxis stay.
    assert!(sim.set_charge_amount(0.0));
    let free = sim.base_demand_at(0.0).0;
    assert!(sim.set_charge_amount(1e6));
    let most = sim.base_demand_at(0.0).0;
    assert!(most < now && now < free, "{most} {now} {free}");
    assert!((free - now - (sim.charged_trips(0.0) - base)).abs() < 1e-6);
    let taxis = 1.0 - RoadCharge::new_york_2025().private_share;
    assert!(most > taxis * 0.9 * now, "{most} {now}");
}

#[test]
fn classes_change_as_measured() {
    let c = RoadCharge::new_york_2025();
    let free = RoadCharge { amount: 0.0, ..c.clone() };
    assert_eq!(c.factor(VehicleClass::Car), 1.0);
    assert!((1.0 / free.factor(VehicleClass::Truck) - 0.98).abs() < 1e-9);
    assert_eq!(free.factor(VehicleClass::Bicycle), 1.0);
    // Private cars alone: 19 % fewer with $9.
    let private = 1.0 + (free.factor(VehicleClass::Car) - 1.0) / c.private_share;
    assert!((1.0 / private - 0.81).abs() < 0.005, "{private}");
}
