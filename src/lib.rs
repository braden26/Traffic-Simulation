//! # traffic_sim
//!
//! Multimodal microscopic traffic simulation core for a city-builder game:
//! cars, trucks, buses, trams, bicycles, e-scooters, pedestrians and
//! segregated rail.
//!
//! Model choices follow the research documents in `docs/research/` (passes
//! 1-5). See `docs/ARCHITECTURE.md` for how the pieces fit together.

pub mod car_following;
pub mod geom;
pub mod junction;
pub mod lane_change;
pub mod network;
pub mod params;
pub mod ped_sim;
pub mod pedestrian;
pub mod rail;
pub mod rng;
pub mod routing;
pub mod scenarios;
pub mod signals;
pub mod sim;
pub mod snapshot;
pub mod transit;
pub mod vehicle;
pub mod view;

pub use network::{Network, NetworkBuilder};
pub use params::Params;
pub use sim::Simulation;
