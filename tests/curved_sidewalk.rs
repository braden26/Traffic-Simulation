//! A sidewalk along a curved road follows the kerb, not the chord between
//! its two ends (finding from the scenario editor).

use traffic_sim::geom::Vec2;
use traffic_sim::network::{LaneSpec, NetworkBuilder, NodeControl};
use traffic_sim::Params;

#[test]
fn sidewalk_follows_a_curved_road() {
    let mut b = NetworkBuilder::new();
    let a = b.add_node(Vec2::new(0.0, 0.0), NodeControl::Uncontrolled);
    let c = b.add_node(Vec2::new(150.0, 100.0), NodeControl::Uncontrolled);
    let (l, r) = b.add_road(a, c, vec![LaneSpec::road()], 0, 2.5);
    b.link_spec_mut(l).shape = vec![Vec2::new(60.0, 40.0), Vec2::new(100.0, 90.0)];
    b.link_spec_mut(r).shape = vec![Vec2::new(100.0, 90.0), Vec2::new(60.0, 40.0)];
    let net = b.build(&Params::default()).expect("network builds");
    let reference = &net.links[l].reference;
    // The road is two lanes of 3.25 m (one each way): the sidewalk centre
    // line is 3.25 + 1.25 m from the reference line.
    let want = 3.25 + 1.25;
    let mut checked = 0;
    for e in net.walk_edges.iter().filter(|e| e.crossing.is_none() && e.geom.length() > 50.0) {
        let len = e.geom.length();
        for k in 1..20 {
            let p = e.geom.point_at(len * k as f64 / 20.0);
            let (_, lat) = reference.project(p);
            assert!((lat.abs() - want).abs() < 0.6, "walk edge {} is {:.2} m from the road centre (want {want})", e.id, lat.abs());
        }
        checked += 1;
    }
    assert_eq!(checked, 2, "one sidewalk on each side");
}
