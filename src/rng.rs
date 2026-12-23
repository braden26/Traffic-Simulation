//! Deterministic random numbers.
//!
//! Research pass 3 (Section 1.2) asks for "one seeded random stream per agent
//! (counter-based RNG ... keyed by agent id and tick)" and no global RNG in
//! parallel code. This module gives:
//!
//! * [`SplitMix64`]: a small sequential generator, used to sample agent
//!   parameters at spawn time from a seed that is a hash of (world seed,
//!   agent kind, agent id).
//! * [`keyed_u01`]: a stateless, counter-based uniform number keyed by
//!   (seed, stream, agent id, tick). Use it for per-step decisions so that the
//!   result does not depend on the order in which agents are processed.
//!
//! We do not use `std` or external RNG crates. Their algorithms can change
//! between versions and break save/replay determinism.

/// SplitMix64 finaliser (Steele, Lea, Flood 2014). Bijective 64-bit mix.
#[inline]
pub fn mix64(mut z: u64) -> u64 {
    z = z.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Hash several 64-bit words into one.
#[inline]
pub fn hash_words(words: &[u64]) -> u64 {
    let mut h = 0x243F_6A88_85A3_08D3u64;
    for &w in words {
        h = mix64(h ^ w);
    }
    h
}

/// Fast hasher for small integer keys in hash maps that are only looked up
/// (never iterated, so the hash cannot change any result). Not for keys that
/// an adversary chooses.
#[derive(Default, Clone, Copy)]
pub struct FastHasher(u64);

impl std::hash::Hasher for FastHasher {
    #[inline]
    fn finish(&self) -> u64 {
        mix64(self.0)
    }
    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.0 = (self.0.rotate_left(5) ^ b as u64).wrapping_mul(0x517c_c1b7_2722_0a95);
        }
    }
    #[inline]
    fn write_u64(&mut self, i: u64) {
        self.0 = (self.0.rotate_left(5) ^ i).wrapping_mul(0x517c_c1b7_2722_0a95);
    }
    #[inline]
    fn write_i64(&mut self, i: i64) {
        self.write_u64(i as u64);
    }
    #[inline]
    fn write_usize(&mut self, i: usize) {
        self.write_u64(i as u64);
    }
}

/// Hash map with [`FastHasher`].
pub type FastMap<K, V> = std::collections::HashMap<K, V, std::hash::BuildHasherDefault<FastHasher>>;

/// Convert 64 random bits to a uniform number in [0, 1) with 53-bit precision.
#[inline]
pub fn u64_to_unit(x: u64) -> f64 {
    (x >> 11) as f64 * (1.0 / (1u64 << 53) as f64)
}

/// Stateless uniform number in [0, 1), keyed by its inputs.
#[inline]
pub fn keyed_u01(seed: u64, stream: u64, agent: u64, tick: u64) -> f64 {
    u64_to_unit(hash_words(&[seed, stream, agent, tick]))
}

/// Stateless standard normal number (Box-Muller on two keyed uniforms).
#[inline]
pub fn keyed_normal(seed: u64, stream: u64, agent: u64, tick: u64) -> f64 {
    let u1 = keyed_u01(seed, stream, agent, tick.wrapping_mul(2)).max(1e-300);
    let u2 = keyed_u01(seed, stream, agent, tick.wrapping_mul(2).wrapping_add(1));
    (-2.0 * u1.ln()).sqrt() * (2.0 * std::f64::consts::PI * u2).cos()
}

/// Streams for [`keyed_u01`]. Each kind of decision uses its own stream so that
/// two decisions in the same tick are independent.
pub mod stream {
    pub const SPAWN_PARAMS: u64 = 1;
    pub const PED_YIELD: u64 = 2;
    pub const PED_VIOLATION: u64 = 3;
    pub const REROUTE: u64 = 4;
    pub const ROUTE_NOISE: u64 = 5;
    pub const DEMAND: u64 = 6;
    pub const TRANSIT: u64 = 7;
    pub const YELLOW: u64 = 8;
    pub const PED_PARAMS: u64 = 9;
    pub const MODE_CHOICE: u64 = 10;
    pub const TIME_GAP_DRIFT: u64 = 11;
    pub const STOP_SIGN: u64 = 12;
    pub const SPEED_DRIFT: u64 = 13;
    pub const PED_SIDE: u64 = 14;
}

/// Small sequential generator (SplitMix64). Good statistical quality for
/// sampling a handful of parameters; fully specified, so results are stable.
#[derive(Clone, Debug)]
pub struct SplitMix64 {
    state: u64,
}

impl SplitMix64 {
    pub fn new(seed: u64) -> Self {
        Self { state: seed }
    }

    /// Generator keyed by several words (for example: world seed, stream, id).
    pub fn keyed(words: &[u64]) -> Self {
        Self { state: hash_words(words) }
    }

    #[inline]
    pub fn next_u64(&mut self) -> u64 {
        self.state = self.state.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.state;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }

    /// Uniform in [0, 1).
    #[inline]
    pub fn unit(&mut self) -> f64 {
        u64_to_unit(self.next_u64())
    }

    /// Uniform in [lo, hi).
    #[inline]
    pub fn uniform(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }

    /// Standard normal sample (Box-Muller, one value per call).
    ///
    /// Note: `ln`, `sqrt` and `cos` come from the platform maths library. The
    /// same binary gives the same result. Different platforms can differ in
    /// the last bit. For cross-platform lockstep, replace these with a
    /// software implementation.
    pub fn normal(&mut self) -> f64 {
        // u1 in (0, 1] so that ln(u1) is finite.
        let u1 = 1.0 - self.unit();
        let u2 = self.unit();
        (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
    }

    /// Poisson sample with mean `lambda` (Knuth's method for small lambda,
    /// normal approximation for large lambda).
    pub fn poisson(&mut self, lambda: f64) -> u32 {
        if lambda <= 0.0 {
            return 0;
        }
        if lambda > 30.0 {
            let x = lambda + lambda.sqrt() * self.normal();
            return x.round().max(0.0) as u32;
        }
        let mut p = self.unit();
        // Most often, for a small mean (1 - x <= e^-x): no exponential.
        if p <= 1.0 - lambda {
            return 0;
        }
        let l = (-lambda).exp();
        let mut k = 0u32;
        while p > l {
            p *= self.unit();
            k += 1;
        }
        k
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn splitmix_is_deterministic_and_uniform() {
        let mut a = SplitMix64::new(42);
        let mut b = SplitMix64::new(42);
        let mut sum = 0.0;
        for _ in 0..10_000 {
            let x = a.unit();
            assert_eq!(x.to_bits(), b.unit().to_bits());
            assert!((0.0..1.0).contains(&x));
            sum += x;
        }
        let mean = sum / 10_000.0;
        assert!((mean - 0.5).abs() < 0.02, "mean {mean}");
    }

    #[test]
    fn normal_has_unit_variance() {
        let mut r = SplitMix64::new(7);
        let n = 20_000;
        let xs: Vec<f64> = (0..n).map(|_| r.normal()).collect();
        let mean = xs.iter().sum::<f64>() / n as f64;
        let var = xs.iter().map(|x| (x - mean).powi(2)).sum::<f64>() / n as f64;
        assert!(mean.abs() < 0.03, "mean {mean}");
        assert!((var - 1.0).abs() < 0.05, "var {var}");
    }

    #[test]
    fn keyed_is_order_independent() {
        let a = keyed_u01(1, 2, 3, 4);
        let b = keyed_u01(1, 2, 3, 4);
        assert_eq!(a.to_bits(), b.to_bits());
        assert_ne!(a.to_bits(), keyed_u01(1, 2, 3, 5).to_bits());
    }

    #[test]
    fn poisson_mean() {
        let mut r = SplitMix64::new(3);
        let n = 20_000;
        let s: u64 = (0..n).map(|_| r.poisson(2.5) as u64).sum();
        let mean = s as f64 / n as f64;
        assert!((mean - 2.5).abs() < 0.05, "mean {mean}");
    }
}
