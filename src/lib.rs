//! # traffic_sim
//!
//! Multimodal microscopic traffic simulation core for a city-builder game:
//! cars, trucks, buses, trams, bicycles, e-scooters, pedestrians and
//! segregated rail.
//!
//! Model choices follow the research documents in `docs/research/` (passes
//! 1-9; a later pass wins). See `docs/ARCHITECTURE.md` for how the pieces fit together.

// Ids are indices into arrays (lanes, nodes, vehicles), so index loops are
// the clearest form; the builder and router take plain parameters.
#![allow(clippy::needless_range_loop, clippy::too_many_arguments)]

pub mod car_following;
pub mod demand;
pub mod geom;
pub mod junction;
pub mod lane_change;
mod lane_sim;
pub mod manhattan;
pub mod network;
pub mod params;
mod ped_alone;
pub mod ped_sim;
pub mod pedestrian;
pub mod rail;
pub mod rng;
pub mod routing;
mod safety;
pub mod scenarios;
pub mod scenery;
pub mod signals;
pub mod sim;
pub mod snapshot;
pub mod transit;
mod transit_sim;
pub mod vehicle;
pub mod view;

pub use network::{Network, NetworkBuilder};
pub use params::Params;
pub use sim::Simulation;
