//! A node with only two roads (a plain joint) at any bend angle: the network
//! builds, every connector has a length, and traffic passes the bend.

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, NetworkBuilder, NodeControl};
use traffic_sim::vehicle::VehicleClass;
use traffic_sim::{Params, Simulation};

#[test]
fn two_road_joint_builds_at_every_bend_angle() {
    let p = Params::default();
    for lanes in [1usize, 2] {
        for sidewalk in [0.0, 2.0] {
            for deg in (0..=175).step_by(5) {
                // Road a-b comes from the north; road b-c leaves at `deg` of
                // deflection (0 = straight on).
                let th = (deg as f64).to_radians();
                let mut b = NetworkBuilder::new();
                let na = b.add_node(Vec2::new(0.0, 160.0), NodeControl::Priority);
                let nb = b.add_node(Vec2::new(0.0, 80.0), NodeControl::Priority);
                let nc = b.add_node(Vec2::new(80.0 * th.sin(), 80.0 - 80.0 * th.cos()), NodeControl::Priority);
                let spec = vec![LaneSpec::road(); lanes];
                let (ab, ba) = b.add_road(na, nb, spec.clone(), 0, sidewalk);
                let (bc, cb) = b.add_road(nb, nc, spec, 0, sidewalk);
                let net = b.build(&p).unwrap_or_else(|e| panic!("{deg} deg, {lanes} lanes: {e}"));
                for l in net.lanes.iter().filter(|l| l.is_connector()) {
                    assert!(l.length > 0.5, "{deg} deg: connector {} is {:.3} m long", l.id, l.length);
                }
                let mut sim = Simulation::new(net, p.clone(), 1);
                sim.add_flow(VehicleClass::Car, ab, bc, 400.0, 0.0, 300.0);
                sim.add_flow(VehicleClass::Car, cb, ba, 400.0, 0.0, 300.0);
                sim.run_for(420.0);
                let st = &sim.stats;
                assert_eq!(st.overlaps + st.conflict_overlaps, 0, "{deg} deg: {st:?}");
                assert!(st.arrived as f64 > 0.9 * st.spawned as f64, "{deg} deg, {lanes} lanes: {st:?}");
            }
        }
    }
}

#[test]
fn one_way_road_that_folds_back_is_an_error_not_a_panic() {
    // n2 -> n0 -> n1 on one line: the one-way road turns back 180 degrees at
    // n0 and the lane ends meet head on (scenario editor random test).
    let p = Params::default();
    for deg in [0.0f64, 0.1, 1.0] {
        let th = deg.to_radians();
        let mut b = NetworkBuilder::new();
        let n0 = b.add_node(Vec2::new(0.0, 240.0), NodeControl::Priority);
        let n1 = b.add_node(Vec2::new(160.0 * th.sin(), 240.0 - 160.0 * th.cos()), NodeControl::Priority);
        let n2 = b.add_node(Vec2::new(0.0, 160.0), NodeControl::Priority);
        b.add_link(traffic_sim::network::LinkSpec::new(n2, n0, vec![LaneSpec::road()]));
        b.add_link(traffic_sim::network::LinkSpec::new(n0, n1, vec![LaneSpec::road()]));
        let e = b.build(&p).err().unwrap_or_else(|| panic!("{deg} deg: fold-back built"));
        assert!(e.0.contains("no room for a connector"), "{deg} deg: {e}");
    }
}
