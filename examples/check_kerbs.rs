//! Debug helper: clearance between the walk network (sidewalks, corners and
//! crossing ends) and vehicle paths. Prints the worst points.
use traffic_sim::network::{LaneSpec, NodeControl};
use traffic_sim::scenarios;
use traffic_sim::signals::ControlMode;
use traffic_sim::Params;

fn main() {
    let multi = std::env::args().nth(1).as_deref() == Some("multi");
    let lanes = if multi { vec![LaneSpec::road(), LaneSpec::motor()] } else { vec![LaneSpec::road()] };
    let g = scenarios::grid(3, 3, 150.0, NodeControl::Signal, lanes, ControlMode::Actuated { passage_time: 3.0 }, Params::default(), 7);
    let net = &g.sim.net;
    let mut rows = Vec::new();
    for e in &net.walk_edges {
        if e.crossing.is_some() {
            continue;
        }
        let len = e.geom.length();
        let n = (len / 0.5).ceil() as usize;
        for i in 0..=n {
            let p = e.geom.point_at(len * i as f64 / n as f64);
            for l in &net.lanes {
                // Clearance from the walkway edge to the lane edge.
                let d = l.geom.distance_to(p) - e.width / 2.0 - l.width / 2.0;
                rows.push((d, e.id, l.id, l.is_connector(), p.x, p.y));
            }
        }
    }
    rows.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap());
    for r in rows.iter().take(8) {
        println!("walk edge {} to lane {} (connector {}): {:.2} m at ({:.2},{:.2})", r.1, r.2, r.3, r.0, r.4, r.5);
    }
}
