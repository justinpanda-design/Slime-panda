//! Virtual IMU: the quaternion an on-device fusion filter would report.
//! `out = Ry(heading + drift) * segment(t - lag) * wobble * white * mount`.
//! Every term is an assumption (no measured ICM-45686 data); see docs/simulation.md.
use super::{clip::Clip, rng::Rng};
use glam::{DQuat as Q, DVec3 as V};

#[derive(Clone, Copy, Default, Debug)]
pub(super) struct ImuParams {
    /// White rotation-vector noise, degrees per axis (1 sigma).
    pub white_deg: f64,
    /// Soft-tissue wobble: Ornstein-Uhlenbeck rotation, degrees per axis (1 sigma).
    pub wobble_deg: f64,
    pub wobble_tau_s: f64,
    /// Initial gyro bias about world Y, degrees/second (1 sigma).
    pub bias_dps: f64,
    /// Bias random walk, degrees/second per sqrt(second).
    pub bias_walk: f64,
    /// Quaternion component quantization bits (0 = none beyond f32 on the wire).
    pub quant_bits: u32,
    /// Fixed body-frame mount rotation per sensor (1 sigma per axis, degrees).
    pub mount_deg: f64,
    /// Calibration-pose error: the wearer's true neutral differs from identity.
    pub neutral_deg: f64,
    /// Structured human standing posture (sim/posture.rs) replaces neutral_deg.
    pub posture: bool,
    /// Per-board world heading offset at start (degrees, 1 sigma).
    pub heading_deg: f64,
    /// Fusion output lag in microseconds.
    pub lag_us: u64,
    /// Sensors are not phase locked: start offset drawn from 0..this.
    pub stagger_us: u64,
}

pub(super) struct Imu {
    p: ImuParams,
    rng: Rng,
    pub neutral: Q,
    pub phase_us: u64,
    mount: Q,
    heading: f64,
    bias: f64,
    drift: f64,
    wobble: V,
    last_us: u64,
}

fn vector(rng: &mut Rng, sigma_deg: f64) -> V {
    V::new(rng.normal(), rng.normal(), rng.normal()) * sigma_deg.to_radians()
}

impl Imu {
    pub fn new(p: ImuParams, mut rng: Rng) -> Self {
        let neutral = Q::from_scaled_axis(vector(&mut rng, p.neutral_deg));
        let mount = Q::from_scaled_axis(vector(&mut rng, p.mount_deg));
        let heading = (rng.normal() * p.heading_deg).to_radians();
        let bias = (rng.normal() * p.bias_dps).to_radians();
        let phase_us = (rng.unit() * p.stagger_us as f64) as u64;
        Self {
            p,
            rng,
            neutral,
            phase_us,
            mount,
            heading,
            bias,
            drift: 0.,
            wobble: V::ZERO,
            last_us: 0,
        }
    }
    pub fn sample(&mut self, clip: &Clip, i: usize, us: u64) -> Q {
        let dt = (us - self.last_us) as f64 * 1e-6;
        self.last_us = us;
        let p = self.p;
        self.bias += (self.rng.normal() * p.bias_walk * dt.sqrt()).to_radians();
        self.drift += self.bias * dt;
        let src = us.saturating_sub(p.lag_us);
        let seg = clip.physical(i, self.neutral, src);
        if p.wobble_deg > 0. {
            // Soft tissue moves more when the segment does.
            let before = clip.physical(i, self.neutral, src.saturating_sub(10_000));
            let speed = seg.angle_between(before) / 0.01;
            let decay = (-dt / p.wobble_tau_s).exp();
            let sigma = p.wobble_deg.to_radians() * (1. + speed / 3.).min(3.);
            self.wobble = self.wobble * decay
                + V::new(self.rng.normal(), self.rng.normal(), self.rng.normal())
                    * sigma
                    * (1. - decay * decay).sqrt();
        }
        let white = vector(&mut self.rng, p.white_deg);
        let mut q = Q::from_rotation_y(self.heading + self.drift)
            * seg
            * Q::from_scaled_axis(self.wobble)
            * Q::from_scaled_axis(white)
            * self.mount;
        if p.quant_bits > 0 {
            let step = 1. / f64::from(1u32 << p.quant_bits);
            q = Q::from_array(q.to_array().map(|v| (v / step).round() * step)).normalize();
        }
        q.normalize()
    }
}
