//! Parameter registry.
//!
//! Research pass 4, Section 6: "All defaults in one place. The code must read
//! these from a data file, not hard-code them." The defaults below are the
//! registry values; `data/params.json` is the same set as a data file. A test
//! checks that the two agree. Load a modified file with [`Params::from_json`].
//!
//! Tags in comments: [V] verified source, [K] literature value, [D] design
//! value. Section numbers refer to `docs/research/`.

use crate::rng::SplitMix64;
use serde::{Deserialize, Serialize};

/// Truncated normal distribution (resample-free: clamp).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Normal {
    pub mean: f64,
    pub sd: f64,
    pub min: f64,
    pub max: f64,
}

impl Normal {
    pub const fn fixed(v: f64) -> Self {
        Self { mean: v, sd: 0.0, min: v, max: v }
    }
    pub const fn new(mean: f64, sd: f64, min: f64, max: f64) -> Self {
        Self { mean, sd, min, max }
    }
    pub fn sample(&self, rng: &mut SplitMix64) -> f64 {
        if self.sd <= 0.0 {
            return self.mean.clamp(self.min, self.max);
        }
        (self.mean + self.sd * rng.normal()).clamp(self.min, self.max)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Uniform {
    pub min: f64,
    pub max: f64,
}

impl Uniform {
    pub fn sample(&self, rng: &mut SplitMix64) -> f64 {
        rng.uniform(self.min, self.max)
    }
}

/// Parameters for one vehicle class. Per-driver values are sampled at spawn.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct VehicleClassParams {
    /// Desired speed = min(speed_limit x v0_factor, v_max).
    pub v0_factor: Normal,
    /// Top speed of the vehicle or rider (m/s).
    pub v_max: Normal,
    /// IDM desired time gap T (s).
    pub time_gap: Normal,
    /// IDM minimum standstill gap s0 (m).
    pub min_gap: f64,
    /// IDM maximum acceleration a (m/s^2).
    pub accel: Normal,
    /// IDM comfortable deceleration b (m/s^2).
    pub decel: f64,
    /// IDM acceleration exponent delta.
    pub delta: f64,
    /// ACC coolness factor c (0 = plain IIDM).
    pub coolness: f64,
    /// Physical maximum deceleration (m/s^2).
    pub max_decel: f64,
    /// MOBIL politeness p.
    pub politeness: Uniform,
    /// Vehicle length (m).
    pub length: Normal,
    /// Vehicle width (m).
    pub width: f64,
    /// Duration of a lane change (s).
    pub lane_change_duration: f64,
    /// Heavy vehicle for HCM critical-gap adjustment.
    pub heavy: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MobilParams {
    /// Maximum safe deceleration imposed on the new follower (m/s^2), normal
    /// and timid drivers. [V] literature 2-4; [D] 3 (pass 7 registry).
    pub b_safe: f64,
    /// Same, aggressive drivers (m/s^2). [D] 4 (pass 7 registry).
    pub b_safe_aggressive: f64,
    /// Changing threshold (m/s^2). Must be below the smallest IDM a.
    /// [V] 0.1 (MOBIL 2007 paper; pass 6 Section 1.4).
    pub a_thr: f64,
    /// Keep-side law (keep right in RHT, keep left in LHT): use the asymmetric
    /// MOBIL rule with bias `a_bias`. Region setting; false = symmetric rule
    /// (passing on both sides allowed, as on most US city streets).
    pub keep_side_law: bool,
    /// Asymmetric bias towards the kerb-side lane (m/s^2). [V] 0.3.
    pub a_bias: f64,
    /// Minimum time between two lane changes of one vehicle (s). [D]
    pub cooldown: f64,
    /// Distance before the lane end where mandatory changes get full urgency (m). [D]
    pub mandatory_horizon: f64,
    /// A follower accepts to slow by up to this to let a mandatory changer in (m/s^2). [D]
    pub courtesy_decel: f64,
    /// A vehicle stopped at the end of a lane without a connector to its
    /// route gives up the lane change and re-routes after this time (s). [D]
    pub stranded_wait: f64,
}

/// Multipliers of one driver type relative to the class values.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct DriverTypeFactors {
    pub time_gap: f64,
    pub min_gap: f64,
    pub accel: f64,
    pub decel: f64,
    pub v0: f64,
}

/// Driver-type mixture for cars (pass 7 registry). The "Agents" paper (2008)
/// sets are normal T 1.5, s0 2, a 1.4, b 2.0; timid T 1.8, s0 4, a 1.0, b 1.0;
/// aggressive T 1.0, s0 1, a 2.0, b 3.0 (motorway values) [V]. The city class
/// values are the normal type; the other types use the same ratios to normal
/// [D], and v0 x 0.9 / x 1.1 [D]. Mix 70/15/15 [D].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DriverTypeParams {
    pub share_timid: f64,
    pub share_aggressive: f64,
    pub timid: DriverTypeFactors,
    pub aggressive: DriverTypeFactors,
}

/// Slow random drift of each car driver's desired time gap T (pass 6
/// Section 4.3, Jiang et al. 2014: a 2D-IDM with T varying in time between
/// 0.5 and 1.9 s reproduces the concave growth of speed oscillations along
/// a platoon). Ornstein-Uhlenbeck process around the driver's own mean T.
/// The process form and tau / sd are [D]; the range is [V].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TimeGapDriftParams {
    pub enabled: bool,
    /// Correlation time (s). [D]
    pub tau: f64,
    /// Stationary standard deviation around the driver's mean T (s). [D]
    pub sd: f64,
    /// Range of T (s). [V] 0.5-1.9.
    pub min: f64,
    pub max: f64,
}

/// HCM two-way-stop critical headway t_c and follow-up headway t_f (s).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct GapPair {
    pub t_c: f64,
    pub t_f: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct JunctionParams {
    /// Left turn from the major road (far turn) [K] HCM.
    pub major_far_turn: GapPair,
    /// Minor-road right turn (near turn) [K] HCM.
    pub minor_near_turn: GapPair,
    /// Minor-road through [K] HCM.
    pub minor_through: GapPair,
    /// Minor-road left turn (far turn) [K] HCM.
    pub minor_far_turn: GapPair,
    /// Single-lane roundabout entry. [V] derived from the HCM 6 capacity
    /// curve c = 1380 exp(-1.02e-3 v_c): t_f = 2.61 s, t_c = 4.98 s (pass 7).
    pub roundabout_entry: GapPair,
    /// Multilane roundabout entry (HCM curve 1420, 0.91e-3): t_f 2.54, t_c 4.55 (pass 7).
    pub roundabout_entry_multi: GapPair,
    /// t_c increase for a heavy vehicle when the major road has 1 lane per direction [V].
    pub heavy_tc_add_one_lane: f64,
    /// Same, 2 or more lanes per direction [V].
    pub heavy_tc_add_multi_lane: f64,
    /// Critical-gap scale per driver (heterogeneity). Pass 7: per-driver SD
    /// of t_c 0.5-1.0 s; SD 0.13 of the scale gives 0.53-0.92 s over the
    /// HCM t_c range 4.1-7.1 s. [D]
    pub tc_driver_factor: Normal,
    /// Safety headway between two occupancy windows of one conflict area (s). [D]
    pub conflict_headway: f64,
    /// Time horizon for foes in gap acceptance (s). [D]
    pub foe_horizon: f64,
    /// A vehicle starts to request permission when it is this many seconds
    /// before the stop line (at current speed). [D]
    pub request_time: f64,
    /// Minimum request distance (m). [D]
    pub request_distance: f64,
    /// Waiting time after which the longest waiting vehicle at a node gets the
    /// deadlock token (s). [D] baseline 4.1
    pub deadlock_wait: f64,
    /// Comfortable lateral acceleration for turn speeds (m/s^2). [D]
    pub turn_lateral_accel: f64,
    /// Speed below which a vehicle counts as stopped (m/s).
    pub stop_speed: f64,
    /// Stuck vehicles are removed after this time (s). 0 = never. [D]
    pub teleport_after: f64,
    /// Stop-sign behaviour when no conflicting road user is in sight
    /// (research pass 9 Section 4, SHRP2: 49.7 % full stops). With a
    /// conflicting road user in sight every driver stops fully.
    #[serde(default)]
    pub stop_sign: StopSignCompliance,
}

/// Shares of drivers who, with no conflict in sight, stop fully, roll
/// slowly through, or roll faster; the rest of the shares is "faster".
/// Region or enforcement parameter.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StopSignCompliance {
    /// Share that stops fully.
    pub full_stop_share: f64,
    /// Share that rolls through at `roll_speed` (3-6 mph).
    pub roll_share: f64,
    /// Rolling speed at the line, m/s.
    pub roll_speed: Uniform,
    /// Speed at the line of the remaining drivers, m/s.
    pub fast_speed: Uniform,
}

impl Default for StopSignCompliance {
    fn default() -> Self {
        StopSignCompliance {
            full_stop_share: 0.5,
            roll_share: 0.35,
            roll_speed: Uniform { min: 3.0 * MPH, max: 6.0 * MPH },
            fast_speed: Uniform { min: 6.0 * MPH, max: 10.0 * MPH },
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SignalParams {
    /// Driver perception-reaction time for the yellow decision (s) [V] ITE.
    pub reaction_time: f64,
    /// Per-driver stopping deceleration at yellow (m/s^2) [D] pass 4 Section 1.
    pub yellow_stop_decel: Uniform,
    /// ITE deceleration for yellow timing (m/s^2) [V].
    pub ite_decel: f64,
    /// Default all-red time (s) [V] range 0.5-2.0.
    pub all_red: f64,
    /// Pedestrian clearance walking speed (m/s) [K] MUTCD 3.5 ft/s.
    pub ped_clearance_speed: f64,
    /// Minimum WALK interval (s) [K] MUTCD.
    pub min_walk: f64,
    /// Start-up lost time per phase (s) [K].
    pub startup_lost_time: f64,
    /// Base saturation flow (veh/h/lane). [V] HCM 1,900 pc/h/ln (1,750 in
    /// small cities, pass 7 registry). Used for signal timing only; the
    /// simulated flow is emergent.
    pub saturation_flow: f64,
    /// Near-side turn on red after a full stop (pass 5 Section 3.1: allowed by
    /// default in the US, Canada, China, South Korea; prohibited or sign-only
    /// in most of Europe, UK, Japan, NZ). Region setting.
    pub turn_on_red: bool,
    /// Red + amber interval before green (s). 0 in North America; 1-3 s in
    /// most of Europe (pass 5 Section 3.5). Drivers treat it as red.
    pub red_amber: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct PedestrianParams {
    /// Free walking speed (m/s) [K] Weidmann 1993.
    pub speed: Normal,
    /// Body radius (m) [D].
    pub radius: f64,
    /// Jam density (1/m^2) [K].
    pub jam_density: f64,
    /// Kladek gamma (1/m^2) [K].
    pub kladek_gamma: f64,
    /// Time-to-collision energy scale k [K] Karamouzas et al. 2014.
    pub ttc_k: f64,
    /// Interaction time horizon tau0 (s) [V] about 3 s.
    pub ttc_tau0: f64,
    /// Power-law exponent (2 in the paper) [V].
    pub ttc_power: f64,
    /// Goal-force relaxation time (s) [K].
    pub relaxation_time: f64,
    /// Neighbour search radius (m) [D].
    pub neighbour_radius: f64,
    /// Maximum interaction acceleration (m/s^2) [D] numerical safety.
    pub max_accel: f64,
    /// Start-up and end clearance time t_s in the critical headway
    /// t_c = L / S_p + t_s (s). [V] HCM 3.0 s (pass 7 Section 2.1).
    pub crossing_start_time: f64,
    /// Extra critical headway per extra row of a pedestrian group (s). [V] HCM 2.0.
    pub group_row_time: f64,
    /// Crosswalk width per row of pedestrians (m). [V] HCM 8 ft = 2.44 m.
    pub group_row_width: f64,
    /// Driver yield probability at the reference speed at a marked crossing
    /// with legal pedestrian priority (zebra). Region setting: [V] US marked
    /// crosswalk 0.404 (Minnesota); UK zebra 0.88-0.96 (pass 7 Section 2.2).
    pub driver_yield_at_ref: f64,
    /// Same, at an unmarked crossing without legal priority (courtesy).
    /// [V] range 0.05-0.40 (pass 7 Section 2.2); [D] 0.20.
    pub courtesy_yield_at_ref: f64,
    /// Log-odds added for a raised crossing (ramp). [D] design effect, pass 7
    /// Section 2.2 (UK sites with ramps, stripes and narrowing reach 0.97).
    pub yield_raised_logit: f64,
    /// Log-odds added for a visually narrowed carriageway at the crossing. [D]
    pub yield_narrowed_logit: f64,
    /// Reference speed for driver_yield_at_ref (m/s) [D] 25 mph.
    pub driver_yield_ref_speed: f64,
    /// Log-odds change per m/s of vehicle speed [V] -21 % odds per mph.
    pub driver_yield_speed_coef: f64,
    /// Probability to cross on red in the first 10 s of waiting (with a gap) [D] pass 4 Section 3.
    pub red_violation_early: f64,
    /// Hazard rate after 20 s of waiting (1/s) [D] pass 4 Section 3.
    pub red_violation_late_rate: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CyclistParams {
    /// Lateral clearance when a car passes a cyclist (m) [V] N(1.84, 0.48), clamp >= 1.0.
    pub car_pass_clearance: Normal,
    /// Lateral clearance between two cyclists side by side (m) [D].
    pub bike_bike_clearance: f64,
    /// Distance from the kerb edge to the cyclist's outer edge (m) [D].
    pub kerb_margin: f64,
    /// Maximum lateral speed for in-lane manoeuvres (m/s) [D].
    pub lateral_speed: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct TransitParams {
    /// Boarding time per passenger, smart card (s) [V] TCQSM default 2.75 (pass 7).
    pub board_smart_card: f64,
    /// Boarding time per passenger, cash (s) [V] 4.2-4.6.
    pub board_cash: f64,
    /// Boarding time per passenger, no fare / prepaid (s) [V] 1.75 (pass 7).
    pub board_free: f64,
    /// Alighting time per passenger per door stream (s) [V] 0.5-1.6.
    pub alight: f64,
    /// Door open + close time (s) [V] 2-5.
    pub door_open_close: f64,
    /// Extra time per passenger when load exceeds crowding_threshold x seats (s) [V].
    pub crowding_penalty: f64,
    /// Load / seats ratio above which the crowding penalty applies [V].
    pub crowding_threshold: f64,
    /// Time per wheelchair boarding (s) [V].
    pub wheelchair_time: f64,
    /// Probability that a boarding passenger uses a wheelchair [D].
    pub wheelchair_share: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RailParams {
    /// Service acceleration (m/s^2) [K].
    pub accel: f64,
    /// Service braking (m/s^2) [K].
    pub service_brake: f64,
    /// Operator / system reaction time (s) [V] 3-4.
    pub reaction_time: f64,
    /// Moving-block safety distance (m) [D].
    pub moving_block_margin: f64,
    /// Door open + close (s) [V] about 5 heavy rail.
    pub door_open_close: f64,
    /// Passenger flow time per door stream (s) [V] 1.1-1.5.
    pub door_flow: f64,
    /// Timetable operating margin used in `RailSystem::min_headway` (s); not added to station dwell [V] 15-25 -> 20.
    pub operating_margin: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RoutingParams {
    /// EMA weight for link travel times [D] pass 3 Section 3.2.
    pub ema_alpha: f64,
    /// Per-agent multiplicative noise on link costs (+/- fraction) [D].
    pub cost_noise: f64,
    /// Turn penalty for a far turn (s) [D].
    pub far_turn_penalty: f64,
    /// Probability to re-plan when a vehicle enters a new link [D] pass 3: 5-10 % per trip.
    pub reroute_probability: f64,
}

/// Weather factors [V] FHWA (pass 4 Section 2).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct WeatherParams {
    /// Multiplier on desired speed.
    pub free_speed_factor: f64,
    /// Multiplier on time gap T (raise to reduce capacity).
    pub time_gap_factor: f64,
    /// Multiplier on comfortable decel b and b_safe (lower on snow).
    pub decel_factor: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SimParams {
    /// Micro time step (s) [D] pass 2 Section 2.4 and pass 4 Section 5.
    pub dt: f64,
    /// Right- or left-hand traffic.
    pub left_hand_traffic: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Params {
    pub sim: SimParams,
    pub car: VehicleClassParams,
    pub truck: VehicleClassParams,
    pub bus: VehicleClassParams,
    pub tram: VehicleClassParams,
    pub bicycle: VehicleClassParams,
    pub escooter: VehicleClassParams,
    pub driver_types: DriverTypeParams,
    pub time_gap_drift: TimeGapDriftParams,
    pub mobil: MobilParams,
    pub junction: JunctionParams,
    pub signal: SignalParams,
    pub pedestrian: PedestrianParams,
    pub cyclist: CyclistParams,
    pub transit: TransitParams,
    pub rail: RailParams,
    pub routing: RoutingParams,
    pub weather: WeatherParams,
}

const KMH: f64 = 1.0 / 3.6;
const MPH: f64 = 0.44704;

impl Default for Params {
    fn default() -> Self {
        Params {
            sim: SimParams { dt: 0.25, left_hand_traffic: false },
            // Pass 4 registry: v0 = limit x N(1.0, 0.1); T N(1.2, 0.25) clamp 0.8-2.0;
            // s0 2; a 1.2; b 2.0; c 0.99; p U(0, 0.5); max decel 9.
            // CALIBRATED (pass 4 asks to calibrate T and a to a 1.9 s discharge
            // headway): with the registry values the simulated queue discharge
            // is 2.27 s (1,585 veh/h). Queue discharge depends mainly on a.
            // T mean 1.0 s (TFD city set, pass 2 Set A) and a mean 1.5 m/s^2
            // give 1.95 s (1,850 veh/h), inside the 1,800-2,000 target
            // (baseline Section 9). See examples/calibrate.rs.
            // Re-calibrated after pass 7 (driver-type mix, T drift, MOBIL): a 1.5
            // gives 1,808 veh/h; a 1.6 gives 1,848 veh/h (1.95 s), inside the
            // pass 7 registry range a 1.5-1.8 and target 1,850-1,900.
            car: VehicleClassParams {
                v0_factor: Normal::new(1.0, 0.1, 0.8, 1.2),
                v_max: Normal::fixed(180.0 * KMH),
                time_gap: Normal::new(1.0, 0.25, 0.8, 2.0),
                min_gap: 2.0,
                accel: Normal::new(1.6, 0.15, 1.0, 2.2),
                decel: 2.0,
                delta: 4.0,
                coolness: 0.99,
                max_decel: 9.0,
                politeness: Uniform { min: 0.2, max: 0.6 },
                length: Normal::new(4.5, 0.3, 3.6, 5.4),
                width: 1.8,
                lane_change_duration: 3.0,
                heavy: false,
            },
            // Pass 2 Section 2.1, Set B truck [V]: 85 km/h, T 2.0, s0 4, a 0.7, b 2.0.
            truck: VehicleClassParams {
                v0_factor: Normal::new(1.0, 0.05, 0.9, 1.1),
                v_max: Normal::new(85.0 * KMH, 3.0 * KMH, 80.0 * KMH, 90.0 * KMH),
                time_gap: Normal::new(2.0, 0.2, 1.5, 2.5),
                min_gap: 4.0,
                accel: Normal::new(0.7, 0.08, 0.5, 0.9),
                decel: 2.0,
                delta: 4.0,
                coolness: 0.99,
                max_decel: 7.0,
                politeness: Uniform { min: 0.2, max: 0.6 },
                length: Normal::new(14.0, 2.0, 10.0, 18.0),
                width: 2.55,
                lane_change_duration: 4.5,
                heavy: true,
            },
            // Baseline 2.2 [K]: a 0.8-1.2, length 12 m.
            bus: VehicleClassParams {
                v0_factor: Normal::new(1.0, 0.05, 0.9, 1.05),
                v_max: Normal::fixed(80.0 * KMH),
                time_gap: Normal::new(1.5, 0.15, 1.2, 2.0),
                min_gap: 2.5,
                accel: Normal::new(1.0, 0.1, 0.8, 1.2),
                decel: 1.5,
                delta: 4.0,
                coolness: 0.99,
                max_decel: 6.0,
                politeness: Uniform { min: 0.3, max: 0.6 },
                length: Normal::fixed(12.0),
                width: 2.55,
                lane_change_duration: 4.0,
                heavy: true,
            },
            // Baseline 7.2 [K]: length 30-45 m, 50-70 km/h, a 1.0-1.3, service brake 1.3,
            // emergency 2.5-3.
            tram: VehicleClassParams {
                v0_factor: Normal::fixed(1.0),
                v_max: Normal::fixed(70.0 * KMH),
                time_gap: Normal::fixed(2.0),
                min_gap: 3.0,
                accel: Normal::fixed(1.1),
                decel: 1.3,
                delta: 4.0,
                coolness: 0.99,
                max_decel: 2.8,
                politeness: Uniform { min: 0.0, max: 0.0 },
                length: Normal::fixed(35.0),
                width: 2.65,
                lane_change_duration: 0.0,
                heavy: true,
            },
            // Pass 4 registry: v0 15-20 km/h (e-bike 20-25); a 1.0-1.5; max decel 6 [V].
            bicycle: VehicleClassParams {
                v0_factor: Normal::fixed(1.0),
                v_max: Normal::new(18.0 * KMH, 3.0 * KMH, 11.0 * KMH, 27.0 * KMH),
                time_gap: Normal::new(1.0, 0.15, 0.7, 1.5),
                min_gap: 1.0,
                accel: Normal::new(1.2, 0.15, 1.0, 1.5),
                decel: 1.5,
                delta: 4.0,
                coolness: 0.99,
                max_decel: 6.0,
                politeness: Uniform { min: 0.2, max: 0.6 },
                length: Normal::fixed(1.8),
                width: 0.65,
                lane_change_duration: 1.5,
                heavy: false,
            },
            // Pass 3 Section 4 / pass 7 Section 2.7 [V]: v0 N(15.4, 3.9) km/h, clamped
            // to the legal maximum of the region: 25 km/h (FR, NL, ES, AT, BE) by
            // default; set v_max.max to 20 km/h for DE, IT, DK, SE.
            escooter: VehicleClassParams {
                v0_factor: Normal::fixed(1.0),
                v_max: Normal::new(15.4 * KMH, 3.9 * KMH, 9.0 * KMH, 25.0 * KMH),
                time_gap: Normal::new(1.0, 0.15, 0.7, 1.5),
                min_gap: 1.0,
                accel: Normal::new(1.0, 0.1, 0.8, 1.2),
                decel: 1.5,
                delta: 4.0,
                coolness: 0.99,
                max_decel: 5.0,
                politeness: Uniform { min: 0.2, max: 0.6 },
                length: Normal::fixed(1.2),
                width: 0.6,
                lane_change_duration: 1.5,
                heavy: false,
            },
            driver_types: DriverTypeParams {
                share_timid: 0.15,
                share_aggressive: 0.15,
                timid: DriverTypeFactors { time_gap: 1.8 / 1.5, min_gap: 4.0 / 2.0, accel: 1.0 / 1.4, decel: 1.0 / 2.0, v0: 0.9 },
                aggressive: DriverTypeFactors { time_gap: 1.0 / 1.5, min_gap: 1.0 / 2.0, accel: 2.0 / 1.4, decel: 3.0 / 2.0, v0: 1.1 },
            },
            time_gap_drift: TimeGapDriftParams { enabled: true, tau: 30.0, sd: 0.15, min: 0.5, max: 1.9 },
            mobil: MobilParams {
                b_safe: 3.0,
                b_safe_aggressive: 4.0,
                a_thr: 0.1,
                keep_side_law: false,
                a_bias: 0.3,
                cooldown: 4.0,
                mandatory_horizon: 120.0,
                courtesy_decel: 2.0,
                stranded_wait: 20.0,
            },
            junction: JunctionParams {
                major_far_turn: GapPair { t_c: 4.1, t_f: 2.2 },
                minor_near_turn: GapPair { t_c: 6.2, t_f: 3.3 },
                minor_through: GapPair { t_c: 6.5, t_f: 4.0 },
                minor_far_turn: GapPair { t_c: 7.1, t_f: 3.5 },
                roundabout_entry: GapPair { t_c: 4.98, t_f: 2.61 },
                roundabout_entry_multi: GapPair { t_c: 4.55, t_f: 2.54 },
                heavy_tc_add_one_lane: 1.0,
                heavy_tc_add_multi_lane: 2.0,
                tc_driver_factor: Normal::new(1.0, 0.13, 0.7, 1.3),
                conflict_headway: 1.0,
                foe_horizon: 12.0,
                request_time: 6.0,
                request_distance: 40.0,
                deadlock_wait: 15.0,
                turn_lateral_accel: 2.0,
                stop_speed: 0.3,
                teleport_after: 0.0,
                stop_sign: StopSignCompliance::default(),
            },
            signal: SignalParams {
                reaction_time: 1.0,
                yellow_stop_decel: Uniform { min: 2.5, max: 4.0 },
                ite_decel: 3.05,
                all_red: 1.5,
                ped_clearance_speed: 1.07,
                min_walk: 7.0,
                startup_lost_time: 2.0,
                saturation_flow: 1900.0,
                turn_on_red: true,
                red_amber: 0.0,
            },
            pedestrian: PedestrianParams {
                speed: Normal::new(1.34, 0.26, 0.6, 2.0),
                radius: 0.22,
                jam_density: 5.4,
                kladek_gamma: 1.913,
                ttc_k: 1.5,
                ttc_tau0: 3.0,
                ttc_power: 2.0,
                relaxation_time: 0.54,
                neighbour_radius: 6.0,
                max_accel: 5.0,
                crossing_start_time: 3.0,
                group_row_time: 2.0,
                group_row_width: 8.0 * 0.3048,
                driver_yield_at_ref: 0.404,
                courtesy_yield_at_ref: 0.20,
                yield_raised_logit: 1.0,
                yield_narrowed_logit: 0.7,
                driver_yield_ref_speed: 25.0 * 0.44704,
                // ln(0.79) per mph = -0.2357 per mph = -0.5273 per m/s.
                driver_yield_speed_coef: -0.5273,
                red_violation_early: 0.12,
                red_violation_late_rate: 0.004,
            },
            cyclist: CyclistParams {
                car_pass_clearance: Normal::new(1.84, 0.48, 1.0, 3.0),
                bike_bike_clearance: 0.3,
                kerb_margin: 0.25,
                lateral_speed: 0.6,
            },
            transit: TransitParams {
                board_smart_card: 2.75,
                board_cash: 4.4,
                board_free: 1.75,
                alight: 1.0,
                door_open_close: 3.5,
                crowding_penalty: 0.5,
                crowding_threshold: 1.4,
                wheelchair_time: 36.9,
                wheelchair_share: 0.0,
            },
            rail: RailParams {
                accel: 1.1,
                service_brake: 1.1,
                reaction_time: 3.5,
                moving_block_margin: 50.0,
                door_open_close: 5.0,
                door_flow: 1.3,
                operating_margin: 20.0,
            },
            routing: RoutingParams { ema_alpha: 0.1, cost_noise: 0.1, far_turn_penalty: 6.0, reroute_probability: 0.05 },
            weather: WeatherParams { free_speed_factor: 1.0, time_gap_factor: 1.0, decel_factor: 1.0 },
        }
    }
}

impl Params {
    pub fn from_json(text: &str) -> Result<Params, serde_json::Error> {
        let p: Params = serde_json::from_str(text)?;
        Ok(p)
    }

    pub fn to_json(&self) -> String {
        serde_json::to_string_pretty(self).expect("params serialise")
    }

    /// Check value ranges that the models need. Returns a list of problems.
    pub fn validate(&self) -> Vec<String> {
        let mut e = Vec::new();
        let check_normal = |e: &mut Vec<String>, name: &str, n: &Normal, positive: bool| {
            let lo_ok = if positive { n.min > 0.0 } else { n.min.is_finite() };
            if !(n.mean.is_finite() && n.sd.is_finite() && n.sd >= 0.0 && lo_ok && n.max.is_finite() && n.min <= n.max) {
                e.push(format!("{name}: invalid Normal distribution bounds"));
            }
        };
        let check_uniform = |e: &mut Vec<String>, name: &str, u: &Uniform, nonneg: bool| {
            let lo_ok = if nonneg { u.min >= 0.0 } else { u.min.is_finite() };
            if !(lo_ok && u.max.is_finite() && u.min <= u.max) {
                e.push(format!("{name}: invalid Uniform distribution bounds"));
            }
        };
        if !(self.sim.dt > 0.0 && self.sim.dt <= 0.5) {
            e.push(format!("sim.dt = {} must be in (0, 0.5] (pass 2 Section 2.4)", self.sim.dt));
        }
        let ss = &self.junction.stop_sign;
        if !(ss.full_stop_share >= 0.0
            && ss.roll_share >= 0.0
            && ss.full_stop_share.is_finite()
            && ss.roll_share.is_finite()
            && ss.full_stop_share + ss.roll_share <= 1.0)
        {
            e.push("junction.stop_sign: shares must be in [0, 1] and sum to at most 1".into());
        }
        check_uniform(&mut e, "junction.stop_sign.roll_speed", &ss.roll_speed, true);
        check_uniform(&mut e, "junction.stop_sign.fast_speed", &ss.fast_speed, true);
        check_normal(&mut e, "junction.tc_driver_factor", &self.junction.tc_driver_factor, true);
        for (name, c) in [
            ("car", &self.car),
            ("truck", &self.truck),
            ("bus", &self.bus),
            ("tram", &self.tram),
            ("bicycle", &self.bicycle),
            ("escooter", &self.escooter),
        ] {
            check_normal(&mut e, &format!("{name}.time_gap"), &c.time_gap, true);
            check_normal(&mut e, &format!("{name}.accel"), &c.accel, true);
            check_normal(&mut e, &format!("{name}.v0_factor"), &c.v0_factor, true);
            check_normal(&mut e, &format!("{name}.v_max"), &c.v_max, true);
            check_normal(&mut e, &format!("{name}.length"), &c.length, true);
            check_uniform(&mut e, &format!("{name}.politeness"), &c.politeness, false);
            if !(c.accel.min.is_finite() && self.mobil.a_thr.is_finite() && c.accel.min > self.mobil.a_thr) && name != "tram" {
                e.push(format!("{name}.accel.min must be above mobil.a_thr (baseline 3.2)"));
            }
            if !(c.decel > 0.0 && c.decel.is_finite() && c.max_decel.is_finite() && c.max_decel > c.decel) {
                e.push(format!("{name}.max_decel must exceed positive decel"));
            }
            if !(c.time_gap.min > 0.0 && c.min_gap >= 0.0 && c.min_gap.is_finite() && c.length.min > 0.0) {
                e.push(format!("{name}: time_gap, min_gap and length must be positive"));
            }
            if !(c.width > 0.0 && c.width.is_finite() && c.delta > 0.0 && c.delta.is_finite()) {
                e.push(format!("{name}: width and delta must be positive"));
            }
            if name == "tram" {
                if !(c.lane_change_duration >= 0.0 && c.lane_change_duration.is_finite()) {
                    e.push(format!("{name}: lane_change_duration must be non-negative"));
                }
            } else if !(c.lane_change_duration > 0.0 && c.lane_change_duration.is_finite()) {
                e.push(format!("{name}: lane_change_duration must be positive"));
            }
        }
        let dt = &self.driver_types;
        if !(dt.share_timid >= 0.0
            && dt.share_aggressive >= 0.0
            && dt.share_timid.is_finite()
            && dt.share_aggressive.is_finite()
            && dt.share_timid + dt.share_aggressive <= 1.0)
        {
            e.push("driver_types shares must be in [0, 1] and sum to at most 1".into());
        }
        let d = &self.time_gap_drift;
        if d.enabled
            && !(d.tau > 0.0 && d.tau.is_finite() && d.sd >= 0.0 && d.sd.is_finite() && d.min > 0.0 && d.max.is_finite() && d.max >= d.min)
        {
            e.push("time_gap_drift: tau > 0, sd >= 0, 0 < min <= max".into());
        }
        if !(self.mobil.b_safe > 0.0
            && self.mobil.b_safe.is_finite()
            && self.mobil.b_safe_aggressive > 0.0
            && self.mobil.b_safe_aggressive < self.car.max_decel)
        {
            e.push("mobil.b_safe must be positive and below the maximum deceleration (baseline 3.2)".into());
        }
        if !(self.weather.free_speed_factor > 0.0
            && self.weather.free_speed_factor.is_finite()
            && self.weather.time_gap_factor > 0.0
            && self.weather.time_gap_factor.is_finite()
            && self.weather.decel_factor > 0.0
            && self.weather.decel_factor.is_finite())
        {
            e.push("weather factors must be positive and finite".into());
        }
        let sig = &self.signal;
        check_uniform(&mut e, "signal.yellow_stop_decel", &sig.yellow_stop_decel, true);
        if !(sig.yellow_stop_decel.min > 0.0 && sig.yellow_stop_decel.min.is_finite()) {
            e.push("signal.yellow_stop_decel.min must be positive".into());
        }
        if !(sig.ite_decel > 0.0
            && sig.ite_decel.is_finite()
            && sig.ped_clearance_speed > 0.0
            && sig.ped_clearance_speed.is_finite()
            && sig.saturation_flow > 0.0
            && sig.saturation_flow.is_finite())
        {
            e.push("signal.ite_decel, ped_clearance_speed and saturation_flow must be positive".into());
        }
        let ped = &self.pedestrian;
        check_normal(&mut e, "pedestrian.speed", &ped.speed, true);
        if !(ped.relaxation_time > 0.0
            && ped.relaxation_time.is_finite()
            && ped.ttc_tau0 > 0.0
            && ped.ttc_tau0.is_finite()
            && ped.jam_density > 0.0
            && ped.jam_density.is_finite()
            && ped.group_row_width > 0.0
            && ped.group_row_width.is_finite()
            && ped.radius > 0.0
            && ped.radius.is_finite()
            && ped.max_accel > 0.0
            && ped.max_accel.is_finite())
        {
            e.push("pedestrian physical parameters must be positive and finite".into());
        }
        let tr = &self.transit;
        if !(tr.board_smart_card > 0.0
            && tr.board_smart_card.is_finite()
            && tr.board_cash > 0.0
            && tr.board_cash.is_finite()
            && tr.board_free > 0.0
            && tr.board_free.is_finite()
            && tr.alight > 0.0
            && tr.alight.is_finite())
        {
            e.push("transit boarding and alighting times must be positive and finite".into());
        }
        let rl = &self.rail;
        if !(rl.accel > 0.0 && rl.accel.is_finite() && rl.service_brake > 0.0 && rl.service_brake.is_finite()) {
            e.push("rail.accel and service_brake must be positive and finite".into());
        }
        let rt = &self.routing;
        if !(rt.ema_alpha > 0.0 && rt.ema_alpha <= 1.0 && rt.cost_noise >= 0.0 && rt.cost_noise < 1.0) {
            e.push("routing: ema_alpha must be in (0, 1] and cost_noise in [0, 1)".into());
        }
        e
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_are_valid() {
        let p = Params::default();
        assert!(p.validate().is_empty(), "{:?}", p.validate());
    }

    #[test]
    fn data_file_matches_defaults() {
        let text = include_str!("../data/params.json");
        let p = Params::from_json(text).expect("data/params.json parses");
        assert_eq!(
            p,
            Params::default(),
            "data/params.json differs from Params::default(); regenerate it with `cargo run --bin dump_params`"
        );
    }

    #[test]
    fn validate_rejects_nan_and_inverted_bounds() {
        let mut p = Params::default();
        p.car.decel = f64::NAN;
        assert!(!p.validate().is_empty());

        let mut p = Params::default();
        p.car.time_gap.min = 3.0;
        p.car.time_gap.max = 1.0;
        assert!(!p.validate().is_empty());

        let mut p = Params::default();
        p.weather.decel_factor = f64::NAN;
        assert!(!p.validate().is_empty());

        let mut p = Params::default();
        p.routing.cost_noise = 1.0;
        assert!(!p.validate().is_empty());
    }
}
