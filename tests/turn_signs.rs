//! "No turn" signs and turn lanes (`NetworkBuilder::ban_turn`,
//! `ban_turn_for`, `far_turn_lane`), and a driver in a lane from which no
//! route leads to the destination.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{modes, LaneSpec, LinkId, LinkSpec, ModeMask, Network, NetworkBuilder, NodeControl, Turn};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{Params, Simulation};

/// A crossroads of three-lane roads: west approach, then the exits to the
/// north (far side), the east (straight on) and the south (near side).
fn crossroads(signs: impl Fn(&mut NetworkBuilder, LinkId, [LinkId; 3])) -> (Network, LinkId, [LinkId; 3]) {
    let mut b = NetworkBuilder::new();
    let c = b.add_node(Vec2::ZERO, NodeControl::Priority);
    let mut end = |x: f64, y: f64| b.add_node(Vec2::new(x, y), NodeControl::Priority);
    let (w, n, e, s) = (end(-150.0, 0.0), end(0.0, 150.0), end(150.0, 0.0), end(0.0, -150.0));
    let lanes = || vec![LaneSpec::road(); 3];
    let west = b.add_link(LinkSpec::new(w, c, lanes()));
    let out = [n, e, s].map(|x| b.add_link(LinkSpec::new(c, x, lanes())));
    signs(&mut b, west, out);
    (b.build(&Params::default()).expect("valid network"), west, out)
}

/// The turns from lane `i` of `link` for a class.
fn turns(net: &Network, link: LinkId, i: usize, mask: ModeMask) -> Vec<Turn> {
    let lane = net.links[link].lanes[i];
    net.lanes[lane].next.iter().filter(|&&c| net.lanes[c].allows(mask)).map(|&c| net.lanes[c].turn).collect()
}

#[test]
fn a_banned_turn_has_no_connector_for_its_vehicles() {
    let (car, bike) = (modes::CAR, modes::BICYCLE);
    let far = |net: &Network, west, mask| turns(net, west, 2, mask).contains(&Turn::Far);
    let (net, west, _) = crossroads(|_, _, _| {});
    assert!(far(&net, west, car) && far(&net, west, bike));
    let (net, west, _) = crossroads(|b, w, out| b.ban_turn(w, out[0]));
    assert!(!far(&net, west, car) && far(&net, west, bike), "motor vehicles only");
    let (net, west, _) = crossroads(|b, w, out| {
        b.ban_turn(w, out[0]);
        b.ban_turn_for(w, out[0], modes::MICRO);
    });
    assert!(!far(&net, west, car) && !far(&net, west, bike));
}

#[test]
fn a_far_turn_lane_only_turns() {
    let (net, west, _) = crossroads(|b, w, _| b.far_turn_lane(w));
    let car = modes::CAR;
    assert_eq!(turns(&net, west, 2, car), vec![Turn::Far]);
    assert_eq!(turns(&net, west, 1, car), vec![Turn::Straight]);
    assert!(turns(&net, west, 0, car).contains(&Turn::Straight));
}

/// A car in the turn lane whose destination cannot be reached from there
/// takes the way out: it does not block the lane for ever.
#[test]
fn a_driver_with_no_route_from_the_lane_goes_on() {
    let (net, west, out) = crossroads(|b, w, _| b.far_turn_lane(w));
    let mut sim = Simulation::new(net, Params::default(), 1);
    let lane = sim.net.links[west].lanes[2];
    let len = sim.net.lanes[lane].length;
    // Straight on is the destination; two standing cars close the way into
    // the next lane.
    let next = sim.net.links[west].lanes[1];
    sim.add_incident(next, len - 1.0).unwrap();
    sim.add_incident(next, len - 8.0).unwrap();
    sim.spawn_vehicle_at(VehicleClass::Car, vec![west, out[1]], lane, len - 1.0, 0.0);
    sim.run_for(90.0);
    assert_eq!(sim.stats.arrived, 1, "the car left over the turn");
}
