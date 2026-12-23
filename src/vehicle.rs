//! Vehicle classes and per-vehicle state.

use crate::car_following::Idm;
use crate::network::{modes, LaneId, LinkId, ModeMask};
use crate::params::{Params, VehicleClassParams};
use crate::rng::SplitMix64;
use crate::sim::lane_plan::LanePlan;
use serde::{Deserialize, Serialize};

pub type VehicleId = usize;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum VehicleClass {
    Car,
    Truck,
    Bus,
    Tram,
    Bicycle,
    EScooter,
}

impl VehicleClass {
    pub fn mask(self) -> ModeMask {
        match self {
            VehicleClass::Car => modes::CAR,
            VehicleClass::Truck => modes::TRUCK,
            VehicleClass::Bus => modes::BUS,
            VehicleClass::Tram => modes::TRAM,
            VehicleClass::Bicycle => modes::BICYCLE,
            VehicleClass::EScooter => modes::ESCOOTER,
        }
    }
    pub fn is_micro(self) -> bool {
        matches!(self, VehicleClass::Bicycle | VehicleClass::EScooter)
    }
    pub fn params(self, p: &Params) -> &VehicleClassParams {
        match self {
            VehicleClass::Car => &p.car,
            VehicleClass::Truck => &p.truck,
            VehicleClass::Bus => &p.bus,
            VehicleClass::Tram => &p.tram,
            VehicleClass::Bicycle => &p.bicycle,
            VehicleClass::EScooter => &p.escooter,
        }
    }
    /// Climbing parameters (None for trams: electric, ample power).
    pub fn climb(self, p: &Params) -> Option<&crate::params::ClimbParams> {
        match self {
            VehicleClass::Car => Some(&p.grade.car),
            VehicleClass::Truck => Some(&p.grade.truck),
            VehicleClass::Bus => Some(&p.grade.bus),
            VehicleClass::Tram => None,
            VehicleClass::Bicycle => Some(&p.grade.bicycle),
            VehicleClass::EScooter => Some(&p.grade.escooter),
        }
    }
    pub fn can_change_lane(self) -> bool {
        self != VehicleClass::Tram
    }
}

/// Driver type (pass 7 registry: mix 70/15/15 for cars).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DriverType {
    Normal,
    Timid,
    Aggressive,
}

/// Driver and vehicle parameters sampled at spawn.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Driver {
    pub dtype: DriverType,
    /// Current desired time gap T (s); drifts around `idm_t_mean` for cars.
    pub idm_t: f64,
    /// The driver's own mean time gap (s).
    pub idm_t_mean: f64,
    pub idm_s0: f64,
    pub idm_a: f64,
    pub idm_b: f64,
    pub idm_delta: f64,
    pub coolness: f64,
    pub max_decel: f64,
    pub v0_factor: f64,
    /// The driver's own mean v0 factor (`v0_factor` drifts around it for
    /// cars; see `SpeedDriftParams`).
    #[serde(default)]
    pub v0_factor_mean: f64,
    pub v_max: f64,
    pub politeness: f64,
    pub length: f64,
    pub width: f64,
    pub lc_duration: f64,
    /// Critical-gap scale (driver heterogeneity).
    pub tc_factor: f64,
    /// Deceleration the driver accepts to stop at yellow (m/s^2).
    pub yellow_decel: f64,
    /// Lateral clearance this driver keeps when passing a cyclist (m).
    pub pass_clearance: f64,
    pub heavy: bool,
    /// Power at the wheels per unit mass for climbing (W/kg); 0: no grade
    /// effect (trams).
    #[serde(default)]
    pub climb_power: f64,
}

impl Driver {
    pub fn sample(class: VehicleClass, p: &Params, rng: &mut SplitMix64) -> Driver {
        let c = class.params(p);
        let w = &p.weather;
        // Driver type: cars only (the "Agents" sets are car sets).
        let (dtype, f) = if class == VehicleClass::Car {
            let dt = &p.driver_types;
            let u = rng.unit();
            if u < dt.share_timid {
                (DriverType::Timid, dt.timid)
            } else if u < dt.share_timid + dt.share_aggressive {
                (DriverType::Aggressive, dt.aggressive)
            } else {
                (DriverType::Normal, crate::params::DriverTypeFactors { time_gap: 1.0, min_gap: 1.0, accel: 1.0, decel: 1.0, v0: 1.0 })
            }
        } else {
            (DriverType::Normal, crate::params::DriverTypeFactors { time_gap: 1.0, min_gap: 1.0, accel: 1.0, decel: 1.0, v0: 1.0 })
        };
        // Cars with time gap drift: one T range after the driver-type and
        // weather factors (the drift range); otherwise the class range only.
        let d = &p.time_gap_drift;
        let t = if class == VehicleClass::Car && d.enabled {
            let g = f.time_gap * w.time_gap_factor;
            c.time_gap.sample_in(rng, d.min * w.time_gap_factor / g, d.max * w.time_gap_factor / g) * g
        } else {
            c.time_gap.sample(rng) * f.time_gap * w.time_gap_factor
        };
        let mut d = Driver {
            dtype,
            idm_t: t,
            idm_t_mean: t,
            idm_s0: c.min_gap * f.min_gap,
            idm_a: c.accel.sample(rng) * f.accel,
            // b may not exceed the physical maximum.
            idm_b: (c.decel * f.decel * w.decel_factor).min(0.9 * c.max_decel),
            idm_delta: c.delta,
            coolness: c.coolness,
            max_decel: c.max_decel,
            v0_factor: c.v0_factor.sample(rng) * f.v0 * w.free_speed_factor,
            v0_factor_mean: 0.0,
            v_max: c.v_max.sample(rng),
            politeness: c.politeness.sample(rng),
            length: c.length.sample(rng),
            width: c.width,
            lc_duration: c.lane_change_duration,
            tc_factor: p.junction.tc_driver_factor.sample(rng),
            yellow_decel: p.signal.yellow_stop_decel.sample(rng),
            pass_clearance: p.cyclist.car_pass_clearance.sample(rng),
            heavy: c.heavy,
            // Drawn last, so that the draws above are as before.
            climb_power: class.climb(p).map_or(0.0, |cp| cp.power_per_mass.sample(rng)),
        };
        d.v0_factor_mean = d.v0_factor;
        d
    }

    pub fn idm(&self) -> Idm {
        Idm {
            t_gap: self.idm_t,
            s0: self.idm_s0,
            a: self.idm_a,
            b: self.idm_b,
            delta: self.idm_delta,
            coolness: self.coolness,
            b_max: self.max_decel,
        }
    }

    /// Desired speed on a lane with the given limit.
    pub fn desired_speed(&self, limit: f64) -> f64 {
        (limit * self.v0_factor).min(self.v_max).max(0.5)
    }
}

/// Stop-and-dwell state of a bus or tram.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct TransitState {
    pub line: usize,
    /// Index into the line's stop list of the next stop to serve.
    pub next_stop: usize,
    pub load: u32,
    pub capacity: u32,
    pub seats: u32,
    pub dwell: Option<Dwell>,
    /// Bus is in a bay (off the travel lane).
    pub in_bay: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum DwellPhase {
    Opening,
    Exchange,
    Closing,
    /// Doors closed, waiting for a gap to leave a bay.
    Leaving,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Dwell {
    pub stop: usize,
    pub phase: DwellPhase,
    pub timer: f64,
    pub alight_remaining: u32,
    pub alight_progress: f64,
    pub board_progress: f64,
    pub total_time: f64,
    pub boarded: u32,
    pub alighted: u32,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Vehicle {
    pub id: VehicleId,
    pub alive: bool,
    pub class: VehicleClass,
    pub driver: Driver,
    // Kinematics.
    pub lane: LaneId,
    /// Front bumper position along the lane (m).
    pub s: f64,
    pub v: f64,
    pub a: f64,
    /// Lateral offset from the lane centre (m), positive towards the road centre.
    pub lat: f64,
    // Lane change.
    pub lc_from: Option<LaneId>,
    pub last_lc_time: f64,
    // Route.
    pub route: Vec<LinkId>,
    pub route_idx: usize,
    /// Next lane on the plan (connector at the end of a link lane, or the
    /// exit lane of a connector).
    pub plan_next: Option<LaneId>,
    // Junction.
    pub committed: Option<LaneId>,
    pub amber_go: Option<bool>,
    pub stopped_at_line: bool,
    pub stop_time: f64,
    pub wait_time: f64,
    /// Previous lanes that the vehicle body may still cover.
    pub tail: [Option<LaneId>; 2],
    // Bookkeeping.
    pub depart_time: f64,
    pub enter_link_time: f64,
    pub stuck_time: f64,
    pub transit: Option<TransitState>,
    /// Space reserved on the exit lane of the committed connector: (lane, metres).
    pub reservation: Option<(LaneId, f64)>,
    /// +1 if the current lane change goes towards the road centre, -1 towards the kerb.
    pub lc_side: f64,
    /// The current lane change is a return to the old lane after a held
    /// change was given up (it is not given up a second time).
    pub lc_aborted: bool,
    /// Stable key of this road user for keyed random draws.
    pub agent_key: u64,
    /// A broken-down vehicle (incident): it stands still where it is, has no
    /// route plan and blocks its lane until it is cleared
    /// (`Simulation::add_incident`, `clear_incident`).
    #[serde(default)]
    pub disabled: bool,
    /// A planned kerb delivery (trucks; `Simulation::set_kerb_deliveries`).
    #[serde(default)]
    pub delivery: Option<Delivery>,
    /// The lane that the driver must change into soon but cannot yet.
    #[serde(default)]
    pub(crate) merge_to: Option<LaneId>,
    /// The lane in which the driver, in a queue, has let in a vehicle, or
    /// has come in themselves: they let in nobody more there.
    #[serde(default)]
    pub(crate) let_in: Option<LaneId>,
    /// An emergency vehicle on a call (`Simulation::add_ambulance`), and
    /// whether it drives between two lanes now (its lane and `lc_from`).
    #[serde(default)]
    pub emergency: bool,
    #[serde(default)]
    pub(crate) in_gap: bool,
    /// Or partly in this lane of the oncoming traffic.
    #[serde(default)]
    pub(crate) oncoming: Option<LaneId>,
    /// The driver has moved aside for an emergency vehicle.
    #[serde(skip)]
    pub(crate) aside: Option<crate::sim::Aside>,
    /// Lane changes for the turns after the next junction.
    #[serde(skip)]
    pub(crate) lane_plan: LanePlan,
}

/// A delivery stop: double-parked in the kerb lane (`lanes[0]`) of `link`
/// with the front at `s`, for `dwell` seconds; `until` is set once stopped.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Delivery {
    pub link: LinkId,
    pub s: f64,
    pub dwell: f64,
    pub until: Option<f64>,
}

impl Vehicle {
    /// A vehicle that stands with its rear at the start of lane 0, with no
    /// route yet: the start values of a new vehicle.
    pub fn at_rest(class: VehicleClass, driver: Driver, agent_key: u64, time: f64) -> Self {
        Vehicle {
            id: 0,
            alive: true,
            class,
            lane: 0,
            s: driver.length,
            v: 0.0,
            a: 0.0,
            lat: 0.0,
            lc_from: None,
            last_lc_time: f64::NEG_INFINITY,
            route: Vec::new(),
            route_idx: 0,
            plan_next: None,
            committed: None,
            amber_go: None,
            stopped_at_line: false,
            stop_time: 0.0,
            wait_time: 0.0,
            tail: [None, None],
            depart_time: time,
            enter_link_time: time,
            stuck_time: 0.0,
            transit: None,
            reservation: None,
            lc_side: 0.0,
            lc_aborted: false,
            agent_key,
            disabled: false,
            delivery: None,
            merge_to: None,
            let_in: None,
            emergency: false,
            in_gap: false,
            oncoming: None,
            aside: None,
            lane_plan: LanePlan::default(),
            driver,
        }
    }
    /// Take a new route; it starts with the current link.
    pub(crate) fn set_route(&mut self, route: Vec<LinkId>) {
        self.route = route;
        self.route_idx = 0;
        self.lane_plan = LanePlan::default();
    }
    pub fn rear(&self) -> f64 {
        self.s - self.driver.length
    }
    pub fn current_link(&self) -> LinkId {
        self.route[self.route_idx]
    }
    pub fn is_last_link(&self) -> bool {
        self.route_idx + 1 >= self.route.len()
    }
    /// The link of a planned stop (delivery or passengers) that is still
    /// ahead: a new route leads over it.
    pub fn stop_ahead(&self) -> Option<LinkId> {
        self.delivery.as_ref().filter(|d| d.until.is_none() && self.route[self.route_idx + 1..].contains(&d.link)).map(|d| d.link)
    }

    /// Stopped for a kerb delivery.
    pub fn delivering(&self) -> bool {
        self.delivery.as_ref().is_some_and(|d| d.until.is_some())
    }
}
