//! Writes the default parameter registry to stdout as JSON.
//! Usage: cargo run --bin dump_params > data/params.json
fn main() {
    println!("{}", traffic_sim::Params::default().to_json());
}
