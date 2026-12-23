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

/// Truncated normal distribution: a normal N(mean, sd) restricted to
/// [min, max] by resampling (no point mass at the bounds).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Normal {
    pub mean: f64,
    pub sd: f64,
    pub min: f64,
    pub max: f64,
}

/// Resampling attempts before `Normal::sample_in` gives up and clamps the
/// mean (only for bounds far out in one tail).
const TRUNCATION_TRIES: usize = 256;

impl Normal {
    pub const fn fixed(v: f64) -> Self {
        Self { mean: v, sd: 0.0, min: v, max: v }
    }
    pub const fn new(mean: f64, sd: f64, min: f64, max: f64) -> Self {
        Self { mean, sd, min, max }
    }
    pub fn sample(&self, rng: &mut SplitMix64) -> f64 {
        self.sample_in(rng, f64::NEG_INFINITY, f64::INFINITY)
    }
    /// Sample restricted to [min, max] and also to [lo, hi].
    pub fn sample_in(&self, rng: &mut SplitMix64, lo: f64, hi: f64) -> f64 {
        let (lo, hi) = (self.min.max(lo), self.max.min(hi));
        if self.sd <= 0.0 || lo >= hi {
            return self.mean.clamp(lo.min(hi), hi);
        }
        for _ in 0..TRUNCATION_TRIES {
            let x = self.mean + self.sd * rng.normal();
            if (lo..=hi).contains(&x) {
                return x;
            }
        }
        self.mean.clamp(lo, hi)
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
/// Slow drift of each car driver's desired speed around the driver's own
/// value: nobody holds an exact speed, so free-flowing cars close up and
/// fall back a little. Ornstein-Uhlenbeck process on the v0 factor; the
/// process, tau and sd are [D] (no measured within-driver values in the
/// research docs). The deviation is relative to the driver's mean and stays
/// within three standard deviations.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpeedDriftParams {
    pub enabled: bool,
    /// Correlation time (s). [D]
    pub tau: f64,
    /// Stationary standard deviation of the v0 factor around the driver's
    /// own mean (fraction of the speed limit). [D] 0.03 = about 1 mph at
    /// 35 mph.
    pub sd: f64,
}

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
    /// Range of a car driver's T (s), after the driver-type factor, times
    /// the weather time-gap factor. Spawn sampling and the drift both keep T
    /// inside it. [V] 0.5-1.9.
    pub min: f64,
    pub max: f64,
}

// Defaults for parameters added after the first parameter files (old files
// still load).
fn default_speed_drift() -> SpeedDriftParams {
    SpeedDriftParams { enabled: true, tau: 60.0, sd: 0.03 }
}
fn default_minor_near_turn_multi() -> GapPair {
    GapPair { t_c: 6.9, t_f: 3.3 }
}
fn default_minor_far_turn_multi() -> GapPair {
    GapPair { t_c: 7.5, t_f: 3.5 }
}
fn default_three_leg_far_tc_add() -> f64 {
    -0.7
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
    /// Minor-road right turn across a major road with 2 or more lanes per
    /// direction [V-sec] HCM via TTI (pass 6 Section 5.4): t_c 6.9 s.
    #[serde(default = "default_minor_near_turn_multi")]
    pub minor_near_turn_multi: GapPair,
    /// Minor-road left turn, same: t_c 7.5 s [V-sec].
    #[serde(default = "default_minor_far_turn_multi")]
    pub minor_far_turn_multi: GapPair,
    /// t_c change for a minor-road left turn at a three-leg junction [V] -0.7 s.
    #[serde(default = "default_three_leg_far_tc_add")]
    pub three_leg_far_tc_add: f64,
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
    /// The same on the tightest turns (radius 5 m or less) for cars: drivers
    /// accept more at low speed. NACTO turn speeds, 9.1 mph at 15 ft and
    /// 15.0 mph at 45 ft, are 3.6 and 3.3 m/s^2 (FHWA-HRT-21-105, Table 6). [V]
    pub tight_turn_lateral_accel: f64,
    /// Speed below which a vehicle counts as stopped (m/s).
    pub stop_speed: f64,
    /// Stuck vehicles are removed after this time (s). 0 = never. [D]
    pub teleport_after: f64,
    /// Stop-sign behaviour when no conflicting road user is in sight
    /// (research pass 11 Section 1.1). With a conflicting road user in sight
    /// every driver stops fully.
    #[serde(default)]
    pub stop_sign: StopSignCompliance,
}

impl JunctionParams {
    /// Speed (m/s) of a car in a turn with radius `r` (m): between the
    /// lateral accelerations of a tight turn and of a wide one (from 20 m).
    pub fn turn_speed(&self, r: f64) -> f64 {
        let wide = ((r - 5.0) / 15.0).clamp(0.0, 1.0);
        ((self.tight_turn_lateral_accel + wide * (self.turn_lateral_accel - self.tight_turn_lateral_accel)) * r).sqrt()
    }
}

/// Shares of drivers who, with no conflict in sight, stop fully, roll
/// slowly through, or roll faster; the rest of the shares is "faster".
/// Region or enforcement parameter. The default shares are a design estimate
/// between two sources [D]: SHRP2 (49.7 % full stops over ALL crossings; with
/// no other traffic the median lowest speed is 4 mph) and town streets in
/// St. Cloud (35 % full, 52 % rolling, 13 % no stop).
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
            full_stop_share: 0.25,
            roll_share: 0.55,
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
    /// The signals give a green light to an emergency vehicle that comes
    /// (preemption, MUTCD Part 4).
    #[serde(default)]
    pub emergency_preemption: bool,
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
    /// MOBIL bias (m/s^2) of a rider for a cycle-only lane: added to a
    /// change into one, taken from a change out of one. A rider who swings
    /// out into the traffic lane to pass returns to the cycle lane after
    /// the pass (where a cycle lane exists, riders use it) [D].
    #[serde(default = "default_cycle_lane_bias")]
    pub cycle_lane_bias: f64,
    /// Largest deceleration (m/s^2) that a rider who leaves a cycle lane
    /// for a traffic lane makes a motor vehicle behind accept (MOBIL b_safe
    /// for that change): riders swing out only into a clear gap [D].
    #[serde(default = "default_cycle_lane_exit_b_safe")]
    pub cycle_lane_exit_b_safe: f64,
}

fn default_cycle_lane_bias() -> f64 {
    0.3
}

fn default_cycle_lane_exit_b_safe() -> f64 {
    1.0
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
    /// Operating margin added to the dwell (s) [V] 15-25 -> 20.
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
    /// Multiplier on the saturation flow of the meso (distant-area) model.
    /// Set it to the capacity change that the micro factors above give, so
    /// that both models agree (see `WeatherParams::rain`).
    #[serde(default = "one")]
    pub capacity_factor: f64,
}

fn one() -> f64 {
    1.0
}

impl WeatherParams {
    /// Errors for factors outside the range that the model supports.
    pub fn check(&self) -> Result<(), String> {
        let ok = (0.5..=1.0).contains(&self.free_speed_factor)
            && (1.0..=2.0).contains(&self.time_gap_factor)
            && (0.5..=1.0).contains(&self.decel_factor)
            && (0.4..=1.0).contains(&self.capacity_factor);
        if ok {
            Ok(())
        } else {
            Err("weather: free_speed 0.5-1, time_gap 1-2, decel 0.5-1, capacity 0.4-1".into())
        }
    }

    /// Dry road, good visibility.
    pub fn clear() -> Self {
        WeatherParams { free_speed_factor: 1.0, time_gap_factor: 1.0, decel_factor: 1.0, capacity_factor: 1.0 }
    }

    /// Rain (about 1.6 cm/h) [V] FHWA (pass 4 Section 2): free-flow speed
    /// -6 to -9 % (used: -7.5 %), capacity -10 to -11 % (used: -10.5 %).
    /// The time-gap factor 1.29 gives that capacity on a signalised lane:
    /// 1,843 -> 1,649 veh/h (examples/calibrate.rs method, 6 seeds).
    pub fn rain() -> Self {
        WeatherParams { free_speed_factor: 0.925, time_gap_factor: 1.29, decel_factor: 1.0, capacity_factor: 0.895 }
    }

    /// Snow [V] FHWA (pass 4 Section 2): free-flow speed -5 to -19 % (used:
    /// -12 %), capacity -12 to -20 % (used: -16 %). Comfortable decel 0.8
    /// [D] for lower friction. Time-gap factor 1.48 gives 1,843 -> about
    /// 1,545 veh/h on a signalised lane (same method).
    pub fn snow() -> Self {
        WeatherParams { free_speed_factor: 0.88, time_gap_factor: 1.48, decel_factor: 0.8, capacity_factor: 0.84 }
    }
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
    #[serde(default = "default_speed_drift")]
    pub speed_drift: SpeedDriftParams,
    pub mobil: MobilParams,
    pub junction: JunctionParams,
    pub signal: SignalParams,
    pub pedestrian: PedestrianParams,
    pub cyclist: CyclistParams,
    pub transit: TransitParams,
    pub rail: RailParams,
    pub routing: RoutingParams,
    pub weather: WeatherParams,
    /// Grades and tunnels (research pass 10, doc 09 Section 2).
    #[serde(default)]
    pub grade: GradeParams,
}

/// Climbing performance of one vehicle class. The power limit acts only on
/// an upgrade and only takes away what the grade costs, so that on level
/// road the calibrated IDM values stay as they are (doc 09 Section 2.2):
/// * motor vehicles: free acceleration a = min(a_IDM, max(A0, a_IDM) - g G),
///   A0 = P/(m max(v, 1)) - g c_r(v) - c_d v^2;
/// * riders: desired speed v0' = min(v0, v_c), with v_c the speed at which
///   max(P/m, power to hold v0 on the level) holds the grade G.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ClimbParams {
    /// Power at the wheels per unit mass (W/kg).
    pub power_per_mass: Normal,
    /// Rolling resistance coefficient at standstill.
    pub rolling: f64,
    /// Speed (m/s) at which rolling resistance has doubled: c_r(v) =
    /// rolling (1 + v / rolling_speed). 0: constant.
    pub rolling_speed: f64,
    /// Air drag per unit mass, rho Cd A / (2 m) (1/m).
    pub drag_per_mass: f64,
}

/// Grade and tunnel effects. Elevation data comes from the network
/// (`NetworkBuilder::set_node_z`, `LinkSpec::z`).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct GradeParams {
    pub car: ClimbParams,
    pub truck: ClimbParams,
    pub bus: ClimbParams,
    pub bicycle: ClimbParams,
    pub escooter: ClimbParams,
    /// Time gap factor of motor vehicles in a tunnel (doc 09 Section 2.3:
    /// T rises by about 5-15 % on upgrades and in tunnels) [D].
    pub tunnel_time_gap_factor: f64,
    /// Time gap rise per unit upgrade for motor vehicles (2.5: +10 % on a
    /// 4 % upgrade) [D].
    pub upgrade_time_gap_slope: f64,
    /// Largest total time gap factor from grade and tunnel [D].
    pub max_time_gap_factor: f64,
}

impl Default for GradeParams {
    fn default() -> Self {
        // Motor vehicles: engine power and weight from SwashSim (Washburn,
        // Univ. of Florida; method of Mannering and Washburn, Principles of
        // Highway Engineering and Traffic Analysis): passenger car 197 hp,
        // 3,060 lb (106 W/kg); single-unit truck 300 hp, 25,000 lb
        // (19.7 W/kg); interstate semi-trailer 485 hp, 53,000 lb (15.0 W/kg);
        // AASHTO design truck 200 lb/hp (8.2 W/kg, fully loaded). Transit
        // bus: Cummins L9 280-330 hp, New Flyer XD40 curb 27,750 lb plus
        // 40 passengers (13.4 W/kg at 280 hp). Times 0.9 driveline
        // efficiency [D]. Rolling resistance 0.01 (1 + v / 147 ft/s)
        // (SwashSim). Drag [D]: car Cd 0.30, A 2.2 m^2, 1,390 kg; truck Cd
        // 0.6, A 7.4 m^2, 24,000 kg; bus Cd 0.6, A 8.2 m^2, 15,600 kg; air
        // 1.2 kg/m^3. The spreads are a design choice [D].
        // Riders: Parkin and Rotheram (2010, Transport Policy 17): riders
        // are prepared to put out about 250 W uphill (95 kg rider and
        // bicycle, c_r 0.008, Cd 1.2, A 0.616 m^2, air 1.226 kg/m^3, 95 %
        // efficiency); mean speeds 6.0 m/s level, 4.8 m/s at 3 %, 3.2 m/s at
        // 7 %. E-scooter: 300 W motor x 0.8, 90 kg, c_r 0.012, CdA 0.6 m^2
        // (standing rider) [D].
        let motor = |w: f64, sd: f64, lo: f64, hi: f64, drag: f64| ClimbParams {
            power_per_mass: Normal::new(w, sd, lo, hi),
            rolling: 0.01,
            rolling_speed: 147.0 * 0.3048,
            drag_per_mass: drag,
        };
        GradeParams {
            car: motor(95.0, 20.0, 55.0, 150.0, 0.5 * 1.2 * 0.30 * 2.2 / 1390.0),
            truck: motor(12.0, 3.5, 7.4, 18.0, 0.5 * 1.2 * 0.6 * 7.4 / 24_000.0),
            bus: motor(12.0, 1.5, 9.0, 15.0, 0.5 * 1.2 * 0.6 * 8.2 / 15_600.0),
            bicycle: ClimbParams {
                power_per_mass: Normal::new(250.0 * 0.95 / 95.0, 0.5, 1.5, 4.0),
                rolling: 0.008,
                rolling_speed: 0.0,
                drag_per_mass: 0.5 * 1.226 * 1.2 * 0.616 / 95.0,
            },
            escooter: ClimbParams {
                power_per_mass: Normal::new(300.0 * 0.8 / 90.0, 0.4, 1.5, 4.0),
                rolling: 0.012,
                rolling_speed: 0.0,
                drag_per_mass: 0.5 * 1.2 * 0.6 / 90.0,
            },
            tunnel_time_gap_factor: 1.10,
            upgrade_time_gap_slope: 2.5,
            max_time_gap_factor: 1.15,
        }
    }
}

impl ClimbParams {
    /// Resistance per unit mass on the level at speed v (m/s^2).
    pub fn level_resistance(&self, v: f64) -> f64 {
        let cr = if self.rolling_speed > 0.0 { self.rolling * (1.0 + v / self.rolling_speed) } else { self.rolling };
        crate::params::G * cr + self.drag_per_mass * v * v
    }
}

/// Standard gravity (m/s^2).
pub const G: f64 = 9.81;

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
                // Free-flow speed spread between the drivers of ONE street
                // [V, fitted]: with the driver-type factors (x0.9 / x1.1 for
                // 15 % each) and the slow drift, the SD is 14 % of the mean:
                // 3.6 mph at 25 mph, 5.0 mph at 35 mph. MnDOT 2023-22 (city
                // streets, limits 20-35 mph) measured an SD of 3.2-6.4 mph
                // at a site, typically 4.7 mph. An earlier fit (SD 0.19) used
                // the NHTSA national surveys, which pool many streets, so
                // it also held the differences between streets.
                v0_factor: Normal::new(1.04, 0.135, 0.75, 1.4),
                v_max: Normal::fixed(180.0 * KMH),
                time_gap: Normal::new(1.0, 0.25, 0.5, 2.0),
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
                length: Normal::new(15.0, 2.0, 12.0, 18.0),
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
            speed_drift: default_speed_drift(),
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
                minor_near_turn_multi: default_minor_near_turn_multi(),
                minor_far_turn_multi: default_minor_far_turn_multi(),
                three_leg_far_tc_add: default_three_leg_far_tc_add(),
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
                tight_turn_lateral_accel: 3.4,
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
                emergency_preemption: true,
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
                cycle_lane_bias: default_cycle_lane_bias(),
                cycle_lane_exit_b_safe: default_cycle_lane_exit_b_safe(),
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
            weather: WeatherParams::clear(),
            grade: GradeParams::default(),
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
        if !(self.sim.dt > 0.0 && self.sim.dt <= 0.5) {
            e.push(format!("sim.dt = {} must be in (0, 0.5] (pass 2 Section 2.4)", self.sim.dt));
        }
        let ss = &self.junction.stop_sign;
        if ss.full_stop_share < 0.0 || ss.roll_share < 0.0 || ss.full_stop_share + ss.roll_share > 1.0 {
            e.push("junction.stop_sign: shares must be in [0, 1] and sum to at most 1".into());
        }
        for (name, c) in [
            ("car", &self.car),
            ("truck", &self.truck),
            ("bus", &self.bus),
            ("tram", &self.tram),
            ("bicycle", &self.bicycle),
            ("escooter", &self.escooter),
        ] {
            if c.accel.min <= self.mobil.a_thr && name != "tram" {
                e.push(format!("{name}.accel.min must be above mobil.a_thr (baseline 3.2)"));
            }
            if c.max_decel <= c.decel {
                e.push(format!("{name}.max_decel must exceed decel"));
            }
            if c.time_gap.min <= 0.0 || c.min_gap < 0.0 || c.length.min <= 0.0 {
                e.push(format!("{name}: time_gap, min_gap and length must be positive"));
            }
        }
        let dt = &self.driver_types;
        if dt.share_timid < 0.0 || dt.share_aggressive < 0.0 || dt.share_timid + dt.share_aggressive > 1.0 {
            e.push("driver_types shares must be in [0, 1] and sum to at most 1".into());
        }
        let d = &self.time_gap_drift;
        if d.enabled && (d.tau <= 0.0 || d.sd < 0.0 || d.min <= 0.0 || d.max < d.min) {
            e.push("time_gap_drift: tau > 0, sd >= 0, 0 < min <= max".into());
        }
        let s = &self.speed_drift;
        if s.enabled && (s.tau <= 0.0 || s.sd < 0.0) {
            e.push("speed_drift: tau > 0, sd >= 0".into());
        }
        let g = &self.grade;
        for (name, c) in [("car", &g.car), ("truck", &g.truck), ("bus", &g.bus), ("bicycle", &g.bicycle), ("escooter", &g.escooter)] {
            if !(c.power_per_mass.min > 0.0 && c.rolling >= 0.0 && c.rolling_speed >= 0.0 && c.drag_per_mass >= 0.0) {
                e.push(format!("grade.{name}: power_per_mass.min > 0; rolling, rolling_speed, drag_per_mass >= 0"));
            }
        }
        if !(g.tunnel_time_gap_factor >= 1.0 && g.upgrade_time_gap_slope >= 0.0 && g.max_time_gap_factor >= 1.0) {
            e.push("grade: time gap factors must be >= 1 and the slope >= 0".into());
        }
        if let Err(m) = self.weather.check() {
            e.push(m);
        }
        if self.mobil.b_safe_aggressive >= self.car.max_decel {
            e.push("mobil.b_safe must be below the maximum deceleration (baseline 3.2)".into());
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
}
