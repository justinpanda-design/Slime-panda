//! Experimental calibration beyond the neutral pose (docs/calibration.md).
//! Opt-in only: `Calibration::Neutral` is the default and changes nothing.
use clap::ValueEnum;
use glam::{DQuat as Q, DVec3 as V};

/// Rotation (radians) below which a sample is not part of the swing.
const MOVING: f64 = 8. * std::f64::consts::PI / 180.;
/// Samples of real swing needed before an axis is trusted (2 ms ticks: 1 s).
const MIN_SAMPLES: u32 = 500;
/// Quiet time after the swing that ends the guided phase.
pub(crate) const QUIET_US: u64 = 500_000;
/// Give up on a guided phase that never finishes.
pub(crate) const TIMEOUT_US: u64 = 15_000_000;
/// The dominant axis must hold this share of the rotation energy.
const DOMINANCE: f64 = 0.9;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, ValueEnum)]
pub enum Calibration {
    /// Neutral pose only (default).
    #[default]
    Neutral,
    /// Neutral pose, then a guided leg swing: align each leg sensor's swing axis to the body's lateral axis.
    Swing,
    /// As `swing`, but only the heading (yaw) part of the axis is corrected.
    SwingYaw,
    /// The guided swing with no correction: a control that keeps the swing timeline and changes nothing else.
    Control,
}

/// Accumulates the rotation vectors of a swing; the dominant axis is its hinge.
#[derive(Default)]
pub(crate) struct Swing {
    m: [[f64; 3]; 3],
    samples: u32,
    last_moving: Option<u64>,
}

impl Swing {
    /// `rot` is the sensor's rotation since the neutral pose, in world axes.
    pub fn add(&mut self, us: u64, rot: Q) {
        let r = if rot.w < 0. { -rot } else { rot };
        let v = r.to_scaled_axis();
        if v.length() < MOVING {
            return;
        }
        let a = v.to_array();
        for (i, row) in self.m.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += a[i] * a[j];
            }
        }
        self.samples += 1;
        self.last_moving = Some(us);
    }
    /// True once enough swing was seen and it has stopped.
    pub fn finished(&self, us: u64) -> bool {
        self.samples >= MIN_SAMPLES && self.last_moving.is_some_and(|t| us - t >= QUIET_US)
    }
    /// Unit swing axis with a positive lateral (x) component, if it is a clean hinge.
    pub fn axis(&self) -> Option<V> {
        if self.samples < MIN_SAMPLES {
            return None;
        }
        let mul = |v: V| {
            let a = v.to_array();
            V::from_array(std::array::from_fn(|i| {
                (0..3).map(|j| self.m[i][j] * a[j]).sum()
            }))
        };
        let mut v = V::X;
        for _ in 0..60 {
            let n = mul(v);
            if n.length() < 1e-12 {
                return None;
            }
            v = n.normalize();
        }
        let trace = self.m[0][0] + self.m[1][1] + self.m[2][2];
        (mul(v).dot(v) / trace > DOMINANCE).then(|| if v.x < 0. { -v } else { v })
    }
}

/// Heading correction `h` such that `h^-1 * rot * h` puts the swing on the x axis.
pub(crate) fn alignment(mode: Calibration, axis: V) -> Q {
    match mode {
        Calibration::Neutral | Calibration::Control => Q::IDENTITY,
        Calibration::Swing => Q::from_rotation_arc(V::X, axis),
        Calibration::SwingYaw => {
            let flat = V::new(axis.x, 0., axis.z);
            if flat.length() < 1e-9 {
                Q::IDENTITY
            } else {
                Q::from_rotation_arc(V::X, flat.normalize())
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn swing_axis_recovers_the_heading_offset() {
        let h = Q::from_rotation_y(4_f64.to_radians());
        let mut s = Swing::default();
        for i in 0..2000u64 {
            let t = i as f64 * 0.002;
            let swing = Q::from_rotation_x(0.5 * (t * std::f64::consts::TAU).sin());
            s.add(i * 2000, h * swing * h.conjugate());
        }
        let axis = s.axis().unwrap();
        let est = alignment(Calibration::SwingYaw, axis);
        assert!(est.angle_between(h) < 1e-6);
        assert!(!s.finished(4_000_000));
        assert!(s.finished(4_000_000 + QUIET_US));
    }

    #[test]
    fn a_sloppy_swing_is_rejected() {
        let mut s = Swing::default();
        for i in 0..2000u64 {
            let t = i as f64 * 0.002;
            let a = 0.5 * (t * std::f64::consts::TAU).sin();
            let b = 0.5 * (t * 7.).cos();
            s.add(i * 2000, Q::from_rotation_x(a) * Q::from_rotation_z(b));
        }
        assert!(s.axis().is_none());
    }
}
