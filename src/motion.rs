//! Per-sensor neutral alignment, adaptive filtering and bounded angular extrapolation.
use glam::{DQuat as Q, DVec3 as V};

pub(crate) const NEUTRAL_US: u64 = 500_000;
const END_WINDOW_US: u64 = 100_000;
const STILL_LIMIT: f64 = 3_f64.to_radians();

#[derive(Default)]
pub struct Motion {
    neutral: Option<Q>,
    initial_mean: Option<Q>,
    final_mean: Option<Q>,
    final_samples: u32,
    raw: Q,
    filtered: Q,
    velocity: V,
    mean_speed: f64,
    last: Option<u64>,
    samples: u32,
}

fn nearest(q: Q, reference: Q) -> Q {
    if reference.dot(q) < 0. { -q } else { q }
}

impl Motion {
    pub fn calibrate(&mut self, us: u64, q: Q, elapsed: u64) -> bool {
        if self.last == Some(us) {
            return true;
        }
        let mean = self.neutral.unwrap_or(q);
        // Test deviation from the updated mean. The first two noisy readings
        // can lie on opposite sides of the same stationary orientation.
        let next = mean
            .slerp(nearest(q, mean), 1. / (self.samples + 1) as f64)
            .normalize();
        if next.angle_between(q) > STILL_LIMIT {
            return false;
        }
        // A steady slow turn can stay inside the running mean's tolerance.
        // Compare separated windows so alternating jitter still averages out.
        if elapsed <= END_WINDOW_US {
            self.initial_mean = Some(next);
        }
        if elapsed >= NEUTRAL_US - END_WINDOW_US {
            let mean = self.final_mean.unwrap_or(q);
            self.final_samples += 1;
            let end = mean
                .slerp(nearest(q, mean), 1. / f64::from(self.final_samples))
                .normalize();
            self.final_mean = Some(end);
            if elapsed >= NEUTRAL_US
                && self
                    .initial_mean
                    .is_some_and(|first| first.angle_between(end) > STILL_LIMIT)
            {
                return false;
            }
        }
        self.samples += 1;
        self.neutral = Some(next);
        self.last = Some(us);
        true
    }
    pub fn ready(&self) -> bool {
        self.samples >= 5 && self.final_samples >= 2
    }
    pub fn calibration_gap(&self, us: u64) -> bool {
        self.last
            .is_some_and(|t| us < t || us - t >= crate::tracking::STALE)
    }
    // Alternating errors add to mean speed but cancel in the velocity vector.
    fn consistency(&self) -> f64 {
        (self.velocity.length() / self.mean_speed.max(1e-6)).min(1.)
    }
    fn directed_velocity(&self) -> V {
        self.velocity * self.consistency().powi(2)
    }
    pub fn update(&mut self, us: u64, q: Q, reliable_interval: bool) {
        if self.last.is_some_and(|t| us <= t) {
            return;
        }
        let raw = nearest(
            (q * self.neutral.unwrap_or(Q::IDENTITY).conjugate()).normalize(),
            self.raw,
        );
        let dt = self.last.map_or(1., |t| (us - t) as f64 / 1e6);
        if !reliable_interval || !(0.001..=0.05).contains(&dt) {
            self.filtered = raw;
            self.velocity = V::ZERO;
            self.mean_speed = 0.;
        } else {
            let change = (raw * self.raw.conjugate()).normalize().to_scaled_axis();
            let speed = (change / dt).clamp_length_max(12.);
            // Average noisy derivatives longer. With no recent motion,
            // respond to the first sample at the normal turn rate.
            let tau = if self.mean_speed < 1e-6 {
                0.014
            } else {
                0.025 - 0.011 * self.consistency()
            };
            let weight = 1. - (-dt / tau).exp();
            self.velocity = self.velocity.lerp(speed, weight);
            self.mean_speed += (speed.length() - self.mean_speed) * weight;
            // Lower the cutoff for incoherent jitter. On reversals the
            // velocity average briefly cancels; a growing orientation error
            // must still let the filter follow the new direction.
            let coherence = self.consistency();
            let speed = self.velocity.length() * coherence.powi(2);
            // Twice the vector norm is 2*sin(angle/2), sign invariant and
            // close to radians near the 0.011 rad (~0.63 degree) threshold.
            let residual = (raw * self.filtered.conjugate()).xyz().length() * 2.;
            let base = 2. + coherence;
            // Steady rotations already have a reliable velocity estimate.
            // Avoid accelerating them twice at lower sample rates.
            let catch_up = (residual - 0.011) * 1300. * ((1. - coherence) * 4.).min(1.);
            let frequency = (base + (speed * 14.).max(catch_up)).min(65.);
            let alpha = 1. - (-std::f64::consts::TAU * frequency * dt).exp();
            self.filtered = self
                .filtered
                .slerp(nearest(raw, self.filtered), alpha)
                .normalize();
        }
        self.last = Some(us);
        self.raw = raw;
    }
    pub fn predict(&self, now: u64, confidence: f64) -> Q {
        let age = now.saturating_sub(self.last.unwrap_or(now)) as f64 / 1e6;
        let horizon = (age + 0.004).min(0.020) * confidence.clamp(0., 1.);
        let velocity = self.directed_velocity();
        let advance = if velocity.length() > 0.10 {
            (velocity * horizon).clamp_length_max(8_f64.to_radians())
        } else {
            V::ZERO
        };
        (Q::from_scaled_axis(advance) * self.filtered).normalize()
    }
}

pub mod stillbias;

#[cfg(test)]
mod broad;
#[cfg(test)]
mod drift;

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn calibration_accepts_bounded_noise_and_rejects_turn() {
        let mut f = Motion::default();
        for i in 0..=50 {
            let deg: f64 = if i % 2 == 0 { 2. } else { -2. };
            assert!(f.calibrate(i * 10_000, Q::from_rotation_y(deg.to_radians()), i * 10_000));
        }
        assert!(f.ready());
        assert!(!f.calibrate(510_000, Q::from_rotation_y(0.3), 510_000));
    }
    #[test]
    fn mount_and_antipodes() {
        let mut f = Motion::default();
        let mount = Q::from_rotation_x(1.2);
        for i in 0..6 {
            assert!(f.calibrate(
                i * 10000,
                if i % 2 == 0 { mount } else { -mount },
                i * 10000
            ));
        }
        let turn = Q::from_rotation_y(0.7);
        f.update(200000, -turn * mount, true);
        assert!(turn.angle_between(f.predict(200000, 1.)) < 1e-6);
    }
    #[test]
    fn noise_and_lead() {
        let mut f = Motion::default();
        let mut error = 0.;
        for i in 0..500 {
            let q = Q::from_rotation_y(if i % 2 == 0 { 0.01 } else { -0.01 });
            f.update(i * 10000, q, true);
            if i >= 100 {
                error += f.predict(i * 10000, 1.).angle_between(Q::IDENTITY).powi(2);
            }
        }
        let rms = (error / 400.).sqrt();
        println!("stationary alternating 0.01 rad disturbance: RMS {rms:.6} rad");
        assert!(rms < 0.001);
        for i in 0..100 {
            f.update(
                6_000_000 + i * 10_000,
                Q::from_rotation_y(i as f64 * 0.02),
                true,
            );
        }
        let target = Q::from_rotation_y(2.0);
        let filtered = f.predict(7_000_000, 0.);
        let lead = f.predict(7_000_000, 1.);
        assert!(lead.angle_between(target) < filtered.angle_between(target));
        assert!(f.predict(8_000_000, 1.).angle_between(filtered) <= 8.001_f64.to_radians());
        f.update(8_000_000, Q::IDENTITY, true);
        assert_eq!(f.predict(8_000_000, 1.), Q::IDENTITY);
    }
    #[test]
    fn turn_reverse_and_stop() {
        // Synthetic 90 degree/s yaw with abrupt starts, reversal and stop.
        // Score at solver ticks, including the time between sensor updates.
        for (period, peak_limit, rms_limit) in [
            (20_000u64, 3.45, 0.43),
            (10_000, 1.65, 0.21),
            (5_000, 1.2, 0.17),
        ] {
            let mut motion = Motion::default();
            let mut peak = 0_f64;
            let mut rms = 0.;
            let mut count = 0;
            for us in (0..1_600_000).step_by(1000) {
                let angle = |t: u64| {
                    let t = t.saturating_sub(200_000).min(1_200_000);
                    (600_000 - t.abs_diff(600_000)) as f64 * std::f64::consts::FRAC_PI_2 / 1e6
                };
                let target = Q::from_rotation_y(angle(us));
                if us % period == 0 {
                    motion.update(us, target, true);
                }
                if us % 2000 == 0 {
                    let error = motion.predict(us, 1.).angle_between(target).to_degrees();
                    peak = peak.max(error);
                    rms += error * error;
                    count += 1;
                }
            }
            let rms = (rms / f64::from(count)).sqrt();
            println!("period {period} us: peak {peak:.4} deg, RMS {rms:.4} deg");
            assert!(peak < peak_limit && rms < rms_limit);
        }
    }
    #[test]
    fn burst_velocity_does_not_leak_into_first_quiet_sample() {
        let mut f = Motion::default();
        for i in 0..10 {
            f.update(i * 2000, Q::from_rotation_y(i as f64 * 0.1), false);
        }
        let stop = Q::from_rotation_y(0.9);
        f.update(28000, stop, true);
        assert!(f.predict(38000, 1.).angle_between(stop) < 1e-6);
    }
}
