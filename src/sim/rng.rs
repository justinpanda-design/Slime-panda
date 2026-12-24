//! Small seeded generator (SplitMix64). Every stream is derived from the run
//! seed plus fixed tags, so results never depend on iteration order.

pub(super) struct Rng(u64);

impl Rng {
    #[cfg(test)]
    pub fn new(seed: u64) -> Self {
        Self(seed)
    }
    pub fn derive(seed: u64, tags: &[u64]) -> Self {
        let mut r = Self(seed ^ 0x9E37_79B9_7F4A_7C15);
        for &t in tags {
            r.0 ^= t.wrapping_mul(0xD6E8_FEB8_6659_FD93);
            r.next_u64();
        }
        r
    }
    pub fn next_u64(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }
    /// Standard normal (Box-Muller).
    pub fn normal(&mut self) -> f64 {
        let u = 1. - self.unit();
        (-2. * u.ln()).sqrt() * (std::f64::consts::TAU * self.unit()).cos()
    }
    /// Exponential with the given mean.
    pub fn exp(&mut self, mean: f64) -> f64 {
        -mean * (1. - self.unit()).ln()
    }
}

/// FNV-1a, to turn a clip name into a stable stream tag.
pub(super) fn tag(s: &str) -> u64 {
    s.bytes().fold(0xcbf2_9ce4_8422_2325, |h, b| {
        (h ^ u64::from(b)).wrapping_mul(0x100_0000_01b3)
    })
}
