//! Rain and snow while traffic moves: the drivers on the road take the new
//! weather at once, the saturation flow at a signal falls by the FHWA
//! capacity change, and clear weather gives back the drivers as they were.

use traffic_sim::params::WeatherParams;
use traffic_sim::scenarios;
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::Params;

/// Vehicles that pass the stop line of a saturated signal approach in
/// 1,800 s, with the weather set after a 200 s warm-up.
fn discharged(w: WeatherParams, seed: u64) -> usize {
    let (mut sim, l1, l2) = scenarios::signal_approach(400.0, 1, 40.0, 40.0, Params::default(), seed);
    sim.add_flow(VehicleClass::Car, l1, l2, 1500.0, 0.0, 3600.0);
    sim.run_for(200.0);
    sim.set_weather(w).unwrap();
    let mut seen = std::collections::HashSet::new();
    let start: std::collections::HashSet<u64> = sim.vehicles.iter().filter(|v| v.alive && v.route_idx == 1).map(|v| v.agent_key).collect();
    let end = sim.time + 1800.0;
    while sim.time < end {
        sim.step();
        for v in sim.vehicles.iter().filter(|v| v.alive && v.route_idx == 1) {
            if !start.contains(&v.agent_key) {
                seen.insert(v.agent_key);
            }
        }
    }
    seen.len()
}

#[test]
fn rain_and_snow_lower_the_saturation_flow() {
    let total = |w: fn() -> WeatherParams| (1..=3).map(|s| discharged(w(), s)).sum::<usize>() as f64;
    let clear = total(WeatherParams::clear);
    let rain = total(WeatherParams::rain) / clear;
    let snow = total(WeatherParams::snow) / clear;
    println!("rain {rain:.3} snow {snow:.3} of clear");
    // FHWA: rain -10 to -11 %, snow -12 to -20 % (with a margin for the
    // start-up loss of each green and the sample).
    assert!((0.85..=0.94).contains(&rain), "rain {rain}");
    assert!((0.78..=0.90).contains(&snow), "snow {snow}");
    assert!(snow < rain);
}

#[test]
fn drivers_on_the_road_take_the_weather_and_clear_weather_restores_them() {
    let (mut sim, l1, l2) = scenarios::signal_approach(400.0, 1, 40.0, 40.0, Params::default(), 3);
    sim.add_flow(VehicleClass::Car, l1, l2, 900.0, 0.0, 3600.0);
    sim.run_for(120.0);
    let before: Vec<_> = sim.vehicles.iter().filter(|v| v.alive).map(|v| v.driver.clone()).collect();
    assert!(before.len() > 5);
    sim.set_weather(WeatherParams::snow()).unwrap();
    for (d0, v) in before.iter().zip(sim.vehicles.iter().filter(|v| v.alive)) {
        let d = &v.driver;
        assert!((d.v0_factor / d0.v0_factor - 0.88).abs() < 1e-9);
        assert!((d.idm_t / d0.idm_t - 1.48).abs() < 1e-9);
        assert!((d.idm_b / d0.idm_b - 0.8).abs() < 1e-9);
    }
    // New drivers are sampled in the same weather.
    assert_eq!(sim.weather(), &WeatherParams::snow());
    sim.set_weather(WeatherParams::clear()).unwrap();
    for (d0, v) in before.iter().zip(sim.vehicles.iter().filter(|v| v.alive)) {
        let d = &v.driver;
        assert!((d.v0_factor - d0.v0_factor).abs() < 1e-9 && (d.idm_t - d0.idm_t).abs() < 1e-9 && (d.idm_b - d0.idm_b).abs() < 1e-9);
    }
    let bad = WeatherParams { time_gap_factor: 0.5, ..WeatherParams::clear() };
    assert!(sim.set_weather(bad).is_err());
    assert_eq!(sim.weather(), &WeatherParams::clear());
}
