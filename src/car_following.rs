//! Longitudinal models: IIDM, constant-acceleration heuristic (CAH), the ACC
//! blend of both, and the ballistic time update.
//!
//! Sources (see `docs/research/01-pass2-verification.md`, Section 2):
//! * IIDM: Treiber & Kesting, *Traffic Flow Dynamics* (2013), Section 11.3.6.
//! * CAH and ACC blend: Kesting, Treiber, Helbing (2010), arXiv 0912.3613, Eq. 2.3-2.4.
//! * Ballistic update: Treiber & Kanagaraj (2015), arXiv 1403.4881, Eq. 14-15.

/// IDM parameters of one driver.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Idm {
    /// Desired time gap T (s).
    pub t_gap: f64,
    /// Minimum standstill gap s0 (m).
    pub s0: f64,
    /// Maximum acceleration a (m/s^2).
    pub a: f64,
    /// Comfortable deceleration b (m/s^2), positive.
    pub b: f64,
    /// Acceleration exponent delta.
    pub delta: f64,
    /// ACC coolness factor c in [0, 1].
    pub coolness: f64,
    /// Physical deceleration limit (m/s^2), positive.
    pub b_max: f64,
}

/// Smallest gap used in the formulas (m). Keeps divisions finite when two
/// vehicles touch. The result is then the maximum deceleration.
const MIN_GAP: f64 = 0.01;

/// Desired dynamic gap s* = s0 + max(0, v T + v dv / (2 sqrt(a b))).
#[inline]
pub fn desired_gap(p: &Idm, v: f64, dv: f64) -> f64 {
    p.s0 + (v * p.t_gap + v * dv / (2.0 * (p.a * p.b).sqrt())).max(0.0)
}

/// Free-road acceleration of the IIDM.
#[inline]
pub fn iidm_free(p: &Idm, v: f64, v0: f64) -> f64 {
    let v0 = v0.max(0.01);
    if v <= v0 {
        p.a * (1.0 - (v / v0).powf(p.delta))
    } else {
        -p.b * (1.0 - (v0 / v).powf(p.a * p.delta / p.b))
    }
}

/// IIDM acceleration.
///
/// * `v`: own speed, `v0`: desired speed (m/s).
/// * `gap`: bumper-to-bumper gap to the leader (m); `f64::INFINITY` for free road.
/// * `v_lead`: leader speed (m/s).
pub fn iidm(p: &Idm, v: f64, v0: f64, gap: f64, v_lead: f64) -> f64 {
    iidm_with_free(p, v, v0, iidm_free(p, v, v0), gap, v_lead)
}

/// IIDM acceleration with the free-road term `a_free = iidm_free(p, v, v0)`
/// given (the same for every leader and stop point of one vehicle in one
/// step, so a caller with several constraints computes it once).
#[inline]
pub fn iidm_with_free(p: &Idm, v: f64, v0: f64, a_free: f64, gap: f64, v_lead: f64) -> f64 {
    if !gap.is_finite() {
        return a_free;
    }
    // Extra rule (Treiber & Kesting 2026, pass 6 Section 1.3): a stopped
    // vehicle closer than s0 stays stopped. It wins over all other rules.
    if v <= 0.0 && gap < p.s0 {
        return 0.0;
    }
    let s = gap.max(MIN_GAP);
    let z = desired_gap(p, v, v - v_lead) / s;
    let v0 = v0.max(0.01);
    if v <= v0 {
        if z >= 1.0 {
            p.a * (1.0 - z * z)
        } else if a_free < 1e-3 {
            // Pass 2 Section 2.2 guard: the exponent 2a/a_free is very large,
            // so z^exponent is about 0 and the result is about a_free.
            a_free.max(0.0)
        } else {
            a_free * (1.0 - z.powf(2.0 * p.a / a_free))
        }
    } else if z >= 1.0 {
        a_free + p.a * (1.0 - z * z)
    } else {
        a_free
    }
}

/// Constant-acceleration heuristic (CAH). `a_lead` is the leader's current
/// acceleration; `a_max` is the follower's maximum acceleration.
pub fn cah(v: f64, v_lead: f64, a_lead: f64, gap: f64, a_max: f64) -> f64 {
    let s = gap.max(MIN_GAP);
    let al = a_lead.min(a_max);
    let denom = v_lead * v_lead - 2.0 * s * al;
    if v_lead * (v - v_lead) <= -2.0 * s * al && denom > 1e-9 {
        v * v * al / denom
    } else {
        let dv = v - v_lead;
        let h = if dv > 0.0 { dv * dv } else { 0.0 };
        al - h / (2.0 * s)
    }
}

/// ACC model: IIDM blended with CAH (coolness c). This is the default
/// longitudinal model (pass 4 Section 5: "Use ACC blend on IIDM").
/// The result is clamped to [-b_max, a].
pub fn acc(p: &Idm, v: f64, v0: f64, gap: f64, v_lead: f64, a_lead: f64) -> f64 {
    acc_with_free(p, v, v0, iidm_free(p, v, v0), gap, v_lead, a_lead)
}

/// [`acc`] with the free-road term `a_free = iidm_free(p, v, v0)` given.
#[inline]
pub fn acc_with_free(p: &Idm, v: f64, v0: f64, a_free: f64, gap: f64, v_lead: f64, a_lead: f64) -> f64 {
    let a_iidm = iidm_with_free(p, v, v0, a_free, gap, v_lead);
    if v <= 0.0 && gap.is_finite() && gap < p.s0 {
        return 0.0; // stopped-and-close rule wins (see `iidm`)
    }
    if !gap.is_finite() || p.coolness <= 0.0 {
        return a_iidm.clamp(-p.b_max, p.a);
    }
    let a_cah = cah(v, v_lead, a_lead, gap, p.a);
    let out = if a_iidm >= a_cah {
        a_iidm
    } else {
        let c = p.coolness;
        (1.0 - c) * a_iidm + c * (a_cah + p.b * ((a_iidm - a_cah) / p.b).tanh())
    };
    out.clamp(-p.b_max, p.a)
}

/// Equilibrium (steady-state) gap of the IIDM at speed v < v0: the gap is s*(v)
/// (IIDM property; plain IDM gives a larger gap).
pub fn iidm_equilibrium_gap(p: &Idm, v: f64) -> f64 {
    desired_gap(p, v, 0.0)
}

/// Result of one ballistic step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Step {
    /// Distance travelled in the step (m), never negative.
    pub ds: f64,
    /// New speed (m/s), never negative.
    pub v: f64,
}

/// Ballistic update with constant acceleration over the step, including the
/// stop-inside-the-step rule (pass 2 Section 2.4).
#[inline]
pub fn ballistic(v: f64, a: f64, dt: f64) -> Step {
    let v_new = v + a * dt;
    if v_new < 0.0 {
        // Stops inside the step. a < 0 here (v >= 0).
        let ds = if a < 0.0 { -v * v / (2.0 * a) } else { 0.0 };
        Step { ds: ds.max(0.0), v: 0.0 }
    } else {
        Step { ds: (v * dt + 0.5 * a * dt * dt).max(0.0), v: v_new }
    }
}

/// Time needed to cover distance `d` from speed `v` with constant
/// acceleration `a` up to speed `v_max` (then constant speed).
/// Used for arrival-time estimates at conflict areas.
pub fn time_to_cover(d: f64, v: f64, a: f64, v_max: f64) -> f64 {
    if d <= 0.0 {
        return 0.0;
    }
    let v = v.max(0.0);
    let v_max = v_max.max(v).max(0.1);
    if a <= 1e-9 {
        return if v > 1e-6 { d / v } else { f64::INFINITY };
    }
    // Distance needed to reach v_max.
    let d_acc = (v_max * v_max - v * v) / (2.0 * a);
    if d <= d_acc {
        // Solve d = v t + a t^2 / 2.
        (-v + (v * v + 2.0 * a * d).sqrt()) / a
    } else {
        (v_max - v) / a + (d - d_acc) / v_max
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn car() -> Idm {
        Idm { t_gap: 1.2, s0: 2.0, a: 1.2, b: 2.0, delta: 4.0, coolness: 0.99, b_max: 9.0 }
    }

    #[test]
    fn free_road_start_and_top_speed() {
        let p = car();
        assert!((iidm(&p, 0.0, 15.0, f64::INFINITY, 0.0) - 1.2).abs() < 1e-12);
        assert!(iidm(&p, 15.0, 15.0, f64::INFINITY, 0.0).abs() < 1e-12);
    }

    #[test]
    fn above_desired_speed_brakes_near_b_not_harder() {
        // Speed limit drop from 25 m/s to 14 m/s: IIDM decel must be bounded by b.
        let p = car();
        let a = iidm(&p, 25.0, 14.0, f64::INFINITY, 0.0);
        assert!(a < 0.0 && a >= -p.b, "a = {a}");
    }

    #[test]
    fn iidm_equilibrium_is_desired_gap() {
        let p = car();
        let v = 10.0;
        let v0 = 15.0;
        let s = iidm_equilibrium_gap(&p, v);
        let a = iidm(&p, v, v0, s, v);
        assert!(a.abs() < 1e-9, "a = {a}");
        // Slightly larger gap -> small positive accel; smaller gap -> negative.
        assert!(iidm(&p, v, v0, s * 1.2, v) > 0.0);
        assert!(iidm(&p, v, v0, s * 0.8, v) < 0.0);
    }

    #[test]
    fn small_afree_guard_is_continuous() {
        let p = car();
        let v0 = 15.0;
        let v = v0 * (1.0 - 1e-7);
        let a = iidm(&p, v, v0, 200.0, v);
        assert!(a.is_finite() && a.abs() < 1e-3);
    }

    #[test]
    fn cah_matches_paper_cases() {
        // Leader stopped, follower approaching, leader accel 0: second branch.
        let a = cah(10.0, 0.0, 0.0, 50.0, 1.2);
        assert!((a - (-100.0 / 100.0)).abs() < 1e-12);
        // Leader braking hard with low speed: first branch (leader stops first).
        let a = cah(10.0, 2.0, -3.0, 20.0, 1.2);
        let expect = 100.0 * -3.0 / (4.0 + 2.0 * 20.0 * 3.0);
        assert!((a - expect).abs() < 1e-12);
        // Zero leader speed and zero accel: denominator 0 must not divide by 0.
        assert!(cah(5.0, 0.0, 0.0, 10.0, 1.2).is_finite());
    }

    #[test]
    fn acc_softens_cut_in_reaction() {
        // A vehicle cuts in 8 m ahead at the same speed. IIDM brakes very hard;
        // ACC with c = 0.99 brakes much less (pass 2 Section 2.3).
        let p = car();
        let v = 14.0;
        let a_iidm = iidm(&p, v, 15.0, 8.0, v);
        let a_acc = acc(&p, v, 15.0, 8.0, v, 0.0);
        assert!(a_iidm < -3.0, "iidm {a_iidm}");
        assert!(a_acc > a_iidm && a_acc > -2.5, "acc {a_acc}");
    }

    #[test]
    fn acc_equals_iidm_when_iidm_higher() {
        let p = car();
        let a1 = acc(&p, 5.0, 15.0, 100.0, 10.0, 0.0);
        let a2 = iidm(&p, 5.0, 15.0, 100.0, 10.0);
        assert!((a1 - a2).abs() < 1e-12);
    }

    #[test]
    fn approach_to_stopped_obstacle_stops_without_contact() {
        // Integrate a single vehicle towards a fixed wall with the ballistic scheme.
        let p = car();
        let (mut x, mut v) = (0.0, 14.0);
        let wall = 120.0;
        let dt = 0.25;
        for _ in 0..2000 {
            let gap = wall - x;
            let a = acc(&p, v, 14.0, gap, 0.0, 0.0);
            let st = ballistic(v, a, dt);
            x += st.ds;
            v = st.v;
            assert!(x < wall, "hit the wall");
        }
        assert!(v < 0.05);
        assert!(wall - x > 1.0 && wall - x < 2.5, "final gap {}", wall - x);
    }

    #[test]
    fn ballistic_stop_rule() {
        let st = ballistic(2.0, -4.0, 1.0);
        assert_eq!(st.v, 0.0);
        assert!((st.ds - 0.5).abs() < 1e-12);
        let st = ballistic(2.0, 1.0, 0.5);
        assert!((st.v - 2.5).abs() < 1e-12);
        assert!((st.ds - (1.0 + 0.125)).abs() < 1e-12);
    }

    #[test]
    fn time_to_cover_cases() {
        assert!((time_to_cover(10.0, 10.0, 0.0, 10.0) - 1.0).abs() < 1e-12);
        // From rest with a = 2 to 8 m: t = sqrt(8) = 2.828.
        assert!((time_to_cover(8.0, 0.0, 2.0, 100.0) - 8f64.sqrt()).abs() < 1e-12);
        // Reaches v_max = 2 after 1 m (t = 1 s), then 9 m at 2 m/s.
        assert!((time_to_cover(10.0, 0.0, 2.0, 2.0) - 5.5).abs() < 1e-12);
    }

    #[test]
    fn stopped_and_close_stays_stopped() {
        let p = Idm { t_gap: 1.0, s0: 2.0, a: 1.5, b: 2.0, delta: 4.0, coolness: 0.99, b_max: 9.0 };
        // Leader moving away fast: without the rule CAH could give a positive value.
        assert_eq!(acc(&p, 0.0, 13.9, 1.0, 5.0, 1.5), 0.0);
        assert_eq!(iidm(&p, 0.0, 13.9, 1.0, 5.0), 0.0);
        // At s0 or more the vehicle may start.
        assert!(acc(&p, 0.0, 13.9, 6.0, 5.0, 1.5) > 0.0);
    }
}
