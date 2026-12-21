//! Lists roads that cross in plan without a junction or level separation.
use traffic_sim::{scenarios, Params};
fn main() {
    for (name, sim) in [
        ("demo", scenarios::demo_city(Params::default(), 1, 60.0).sim),
        ("midtown", traffic_sim::manhattan::midtown(Params::default(), 1, 60.0).sim),
    ] {
        let pc = sim.net.plan_crossings();
        println!("{name}: {} plan crossings, has_levels {}", pc.len(), sim.net.has_levels);
        for c in pc.iter().take(10) {
            println!("  {:?}", c);
        }
    }
}
