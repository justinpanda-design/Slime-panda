//! Per-sensor neutral alignment, adaptive filtering and bounded angular extrapolation.
use glam::{DQuat as Q, DVec3 as V};

#[derive(Default)]
pub struct Motion {
    neutral: Option<Q>,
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
    pub fn calibrate(&mut self, us: u64, q: Q) -> bool {
        if self.last == Some(us) {
            return true;
        }
        let mean = self.neutral.unwrap_or(q);
        // Test deviation from the updated mean. The first two noisy readings
        // can lie on opposite sides of the same stationary orientation.
        let next = mean
            .slerp(nearest(q, mean), 1. / (self.samples + 1) as f64)
            .normalize();
        if next.angle_between(q) > 3_f64.to_radians() {
            return false;
        }
        self.samples += 1;
        self.neutral = Some(next);
        self.last = Some(us);
        true
    }
    pub fn ready(&self) -> bool {
        self.samples >= 5
    }
    // Alternating errors add to mean speed but cancel in the velocity vector.
    fn directed_velocity(&self) -> V {
        let consistency = (self.velocity.length() / self.mean_speed.max(1e-6)).min(1.);
        self.velocity * consistency.powi(2)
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
            let weight = 1. - (-dt / 0.014).exp();
            self.velocity = self.velocity.lerp(speed, weight);
            self.mean_speed += (speed.length() - self.mean_speed) * weight;
            // Smooth stationary noise, but shorten the time constant on intentional turns.
            let frequency = (3. + self.directed_velocity().length() * 14.).min(65.);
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

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn calibration_accepts_bounded_noise_and_rejects_turn() {
        let mut f = Motion::default();
        for i in 0..50 {
            let deg: f64 = if i % 2 == 0 { 2. } else { -2. };
            assert!(f.calibrate(i * 10_000, Q::from_rotation_y(deg.to_radians())));
        }
        assert!(f.ready());
        assert!(!f.calibrate(500_000, Q::from_rotation_y(0.3)));
    }
    #[test]
    fn mount_and_antipodes() {
        let mut f = Motion::default();
        let mount = Q::from_rotation_x(1.2);
        for i in 0..6 {
            assert!(f.calibrate(i * 10000, if i % 2 == 0 { mount } else { -mount }));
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
        assert!(rms < 0.004);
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
