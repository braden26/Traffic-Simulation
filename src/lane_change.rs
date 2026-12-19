//! MOBIL lane-change decision (Kesting, Treiber, Helbing 2007).
//! See `docs/research/00-baseline.md` Section 3.

/// Accelerations needed by MOBIL. All values come from the longitudinal model.
#[derive(Clone, Copy, Debug, Default)]
pub struct MobilInput {
    /// Changing vehicle M: current acceleration and acceleration after the change.
    pub a_self: f64,
    pub a_self_new: f64,
    /// Old follower B (in the current lane): now and after M leaves.
    pub a_old_follower: f64,
    pub a_old_follower_new: f64,
    /// New follower B' (in the target lane): now and after M enters.
    pub a_new_follower: f64,
    pub a_new_follower_new: f64,
}

/// Which MOBIL incentive form applies (Kesting, Treiber, Helbing 2007;
/// pass 6 Section 1.4).
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub enum MobilRule {
    /// No keep-side law: both followers count.
    #[default]
    Symmetric,
    /// Keep-side law, change towards the kerb-side (slow) lane:
    /// (a~_c - a_c) + p (a~_o - a_o) > a_thr - a_bias.
    ToKerb { a_bias: f64 },
    /// Keep-side law, change towards the centre (fast) lane:
    /// (a~_c - a_c) + p (a~_n - a_n) > a_thr + a_bias.
    ToCentre { a_bias: f64 },
}

/// Decision parameters for one evaluation.
#[derive(Clone, Copy, Debug)]
pub struct MobilDecision {
    pub politeness: f64,
    pub b_safe: f64,
    pub a_thr: f64,
    /// Extra incentive for this direction (m/s^2), for example a route bias.
    /// Positive favours the change.
    pub bias: f64,
    pub rule: MobilRule,
}

/// Safety criterion: the new follower must not brake harder than b_safe, and
/// the changing vehicle itself must not need to brake harder than b_safe.
pub fn mobil_safe(i: &MobilInput, d: &MobilDecision) -> bool {
    i.a_new_follower_new > -d.b_safe && i.a_self_new > -d.b_safe
}

/// Incentive criterion (positive = change). Symmetric form:
/// a'(M) - a(M) + p [ (a'(B') - a(B')) + (a'(B) - a(B)) ] + bias - a_thr.
/// The keep-side forms are in [`MobilRule`].
pub fn mobil_incentive(i: &MobilInput, d: &MobilDecision) -> f64 {
    let own = i.a_self_new - i.a_self;
    let new_f = i.a_new_follower_new - i.a_new_follower;
    let old_f = i.a_old_follower_new - i.a_old_follower;
    match d.rule {
        MobilRule::Symmetric => own + d.politeness * (new_f + old_f) + d.bias - d.a_thr,
        MobilRule::ToKerb { a_bias } => own + d.politeness * old_f + d.bias - (d.a_thr - a_bias),
        MobilRule::ToCentre { a_bias } => own + d.politeness * new_f + d.bias - (d.a_thr + a_bias),
    }
}

/// Full MOBIL decision: safe and incentive above zero.
pub fn mobil(i: &MobilInput, d: &MobilDecision) -> bool {
    mobil_safe(i, d) && mobil_incentive(i, d) > 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d(p: f64) -> MobilDecision {
        MobilDecision { politeness: p, b_safe: 4.0, a_thr: 0.2, bias: 0.0, rule: MobilRule::Symmetric }
    }

    #[test]
    fn selfish_driver_changes_for_small_gain() {
        let i = MobilInput {
            a_self: -1.0,
            a_self_new: 0.5,
            a_old_follower: 0.0,
            a_old_follower_new: 0.0,
            a_new_follower: 0.5,
            a_new_follower_new: -1.0,
        };
        assert!(mobil(&i, &d(0.0)));
        // A polite driver weighs the new follower's loss: 1.5 - 1.0*1.5 - 0.2 < 0.
        assert!(!mobil(&i, &d(1.0)));
    }

    #[test]
    fn unsafe_change_rejected() {
        let i = MobilInput { a_self: -2.0, a_self_new: 1.0, a_new_follower_new: -5.0, ..Default::default() };
        assert!(!mobil(&i, &d(0.0)));
    }

    #[test]
    fn threshold_blocks_tiny_gain() {
        let i = MobilInput { a_self: 0.0, a_self_new: 0.1, ..Default::default() };
        assert!(!mobil(&i, &d(0.3)));
        let mut dd = d(0.3);
        dd.bias = 0.2;
        assert!(mobil(&i, &dd));
    }

    #[test]
    fn keep_side_rule_is_asymmetric() {
        // Same small gain for M: towards the kerb it is enough, towards the centre not.
        let i = MobilInput { a_self: 0.0, a_self_new: 0.15, ..Default::default() };
        let base = MobilDecision { politeness: 0.3, b_safe: 3.0, a_thr: 0.1, bias: 0.0, rule: MobilRule::Symmetric };
        let kerb = MobilDecision { rule: MobilRule::ToKerb { a_bias: 0.3 }, ..base };
        let centre = MobilDecision { rule: MobilRule::ToCentre { a_bias: 0.3 }, ..base };
        assert!(mobil(&i, &kerb));
        assert!(!mobil(&i, &centre));
        // A driver even goes back to the kerb lane with a small loss (< a_bias - a_thr).
        let loss = MobilInput { a_self: 0.0, a_self_new: -0.1, ..Default::default() };
        assert!(mobil(&loss, &kerb));
        // The old follower counts towards the kerb; the new follower towards the centre.
        let j = MobilInput { a_self: 0.0, a_self_new: 0.5, a_new_follower: 0.0, a_new_follower_new: -1.0, ..Default::default() };
        assert!(mobil(&j, &kerb));
        assert!(!mobil(&j, &centre));
    }
}
