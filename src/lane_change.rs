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

/// Decision parameters for one evaluation.
#[derive(Clone, Copy, Debug)]
pub struct MobilDecision {
    pub politeness: f64,
    pub b_safe: f64,
    pub a_thr: f64,
    /// Extra incentive for this direction (m/s^2): keep-kerb bias, route
    /// bias. Positive favours the change.
    pub bias: f64,
}

/// Safety criterion: the new follower must not brake harder than b_safe, and
/// the changing vehicle itself must not need to brake harder than b_safe.
pub fn mobil_safe(i: &MobilInput, d: &MobilDecision) -> bool {
    i.a_new_follower_new > -d.b_safe && i.a_self_new > -d.b_safe
}

/// Incentive criterion:
/// a'(M) - a(M) + p [ (a'(B') - a(B')) + (a'(B) - a(B)) ] > a_thr - bias
pub fn mobil_incentive(i: &MobilInput, d: &MobilDecision) -> f64 {
    let own = i.a_self_new - i.a_self;
    let others = (i.a_new_follower_new - i.a_new_follower) + (i.a_old_follower_new - i.a_old_follower);
    own + d.politeness * others + d.bias - d.a_thr
}

/// Full MOBIL decision: safe and incentive above zero.
pub fn mobil(i: &MobilInput, d: &MobilDecision) -> bool {
    mobil_safe(i, d) && mobil_incentive(i, d) > 0.0
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d(p: f64) -> MobilDecision {
        MobilDecision { politeness: p, b_safe: 4.0, a_thr: 0.2, bias: 0.0 }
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
}
