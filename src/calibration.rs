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
/// Quality gate of `AxisGated`: a hinge fit is trusted only with this energy share
/// and sample count. Fixed a priori from the development split's fit statistics,
/// never tuned on held-out clips. Noise and loss lower both, so a poor fit gives neutral.
const GATE_DOMINANCE: f64 = 0.95;
const GATE_SAMPLES: u32 = 300;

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
    /// No guided motion. Knee hinge axis from natural motion corrects each leg sensor's lateral and axial alignment.
    Axis,
    /// Axis, but each leg falls back to neutral unless both hinge fits are clean (quality gate).
    AxisGated,
    /// xis plus the prior that the knee nearly reaches full extension.
    Knee,
    /// knee plus slow background re-levelling of the legs whenever the wearer stands straight and still.
    Online,
}

impl Calibration {
    /// Needs the prompted leg swing after the neutral hold.
    pub fn guided(self) -> bool {
        matches!(self, Self::Swing | Self::SwingYaw | Self::Control)
    }
    fn online_level(self) -> u8 {
        match self {
            Self::Axis | Self::AxisGated => 1,
            Self::Knee => 2,
            Self::Online => 3,
            _ => 0,
        }
    }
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
        self.add_vec(v);
        self.last_moving = Some(us);
    }
    fn add_vec(&mut self, v: V) {
        let a = v.to_array();
        for (i, row) in self.m.iter_mut().enumerate() {
            for (j, cell) in row.iter_mut().enumerate() {
                *cell += a[i] * a[j];
            }
        }
        self.samples += 1;
    }
    /// True once enough swing was seen and it has stopped.
    pub fn finished(&self, us: u64) -> bool {
        self.samples >= MIN_SAMPLES && self.last_moving.is_some_and(|t| us - t >= QUIET_US)
    }
    /// Unit swing axis with a positive lateral (x) component, if it is a clean hinge.
    pub fn axis(&self) -> Option<V> {
        self.axis_with(MIN_SAMPLES, DOMINANCE)
    }
    fn axis_with(&self, min: u32, dominance: f64) -> Option<V> {
        if self.samples < min {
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
        (mul(v).dot(v) / trace > dominance).then(|| if v.x < 0. { -v } else { v })
    }
}

/// Heading correction `h` such that `h^-1 * rot * h` puts the swing on the x axis.
pub(crate) fn alignment(mode: Calibration, axis: V) -> Q {
    match mode {
        Calibration::Swing => Q::from_rotation_arc(V::X, axis),
        Calibration::SwingYaw => {
            let flat = V::new(axis.x, 0., axis.z);
            if flat.length() < 1e-9 {
                Q::IDENTITY
            } else {
                Q::from_rotation_arc(V::X, flat.normalize())
            }
        }
        _ => Q::IDENTITY,
    }
}

/// Online, pose-independent alignment of the four leg sensors (levels 1 to 3 of
/// `Calibration::{Axis, Knee, Online}`). Everything is open loop: statistics are
/// taken from the sensors' rotations since the neutral hold and corrections are
/// recomputed from them, so a wrong correction cannot feed back into itself.
/// Every correction is bounded and fades in with its confidence.
pub(crate) struct Online {
    level: u8,
    gated: bool,
    legs: [Leg; 2],
    settled: Option<(u64, u64, [Q; 2])>,
}

const STEP_US: u64 = 20_000;
const HISTORY: usize = 6; // 100 ms of 20 ms samples
const BINS: usize = 225; // knee angle -45..180 degrees, 1 degree each
const MAX_FIX: f64 = 12. * std::f64::consts::PI / 180.;
const MAX_LEVEL: f64 = 10. * std::f64::consts::PI / 180.;
/// A knee that is "straight" in walking still shows a few degrees of flexion.
const EXTENSION_DEG: f64 = 3.;

struct Leg {
    last: u64,
    ring: std::collections::VecDeque<(Q, Q)>,
    thigh: Swing,
    shin: Swing,
    hist: [u32; BINS],
    hist_n: u32,
    hist_sum: f64,
    stand_n: u32,
    stand: [V; 2],
}

impl Default for Leg {
    fn default() -> Self {
        Self {
            last: 0,
            ring: Default::default(),
            thigh: Swing::default(),
            shin: Swing::default(),
            hist: [0; BINS],
            hist_n: 0,
            hist_sum: 0.,
            stand_n: 0,
            stand: [V::ZERO; 2],
        }
    }
}

fn rv(q: Q) -> V {
    (if q.w < 0. { -q } else { q }).to_scaled_axis()
}

impl Online {
    pub fn new(mode: Calibration) -> Option<Self> {
        let level = mode.online_level();
        (level > 0).then(|| Self {
            level,
            gated: mode == Calibration::AxisGated,
            legs: Default::default(),
            settled: None,
        })
    }
    /// Time of the last correction change above 0.5 degree per second.
    pub fn settled_us(&self) -> Option<u64> {
        self.settled.map(|s| s.1)
    }
    /// Feed one tick of a leg (`side` 0 left, 1 right); returns the body-frame
    /// corrections to multiply onto the thigh and shin rotations.
    pub fn step(&mut self, side: usize, us: u64, thigh: Q, shin: Q) -> (Q, Q) {
        let leg = &mut self.legs[side];
        if us >= leg.last + STEP_US {
            leg.last = us;
            leg.sample(thigh, shin);
        }
        let (t, s) = leg.corrections(self.level, self.gated);
        if side == 0 {
            let now = [t, s];
            match &mut self.settled {
                None => self.settled = Some((us, 0, now)),
                Some((at, last_change, then)) if us - *at >= 1_000_000 => {
                    let tol = 0.5_f64.to_radians();
                    if now
                        .iter()
                        .zip(then.iter())
                        .any(|(a, b)| a.angle_between(*b) > tol)
                    {
                        *last_change = us;
                    }
                    *at = us;
                    *then = now;
                }
                _ => {}
            }
        }
        (t, s)
    }
}

impl Leg {
    fn sample(&mut self, thigh: Q, shin: Q) {
        let rel = thigh.conjugate() * shin;
        if let Some(&(pt, ps)) = self.ring.back() {
            let before = pt.conjugate() * ps;
            let w_thigh = rv(rel * before.conjugate());
            if w_thigh.length() > 1.5_f64.to_radians() {
                self.thigh.add_vec(w_thigh);
                self.shin.add_vec(rv(before.conjugate() * rel));
            }
        }
        let psi = rv(rel).x.to_degrees();
        self.hist[(psi + 45.).clamp(0., BINS as f64 - 1.) as usize] += 1;
        self.hist_n += 1;
        self.hist_sum += psi;
        if self.ring.len() == HISTORY {
            let (ot, os) = self.ring.pop_front().unwrap();
            let still = 1.5_f64.to_radians();
            if thigh.angle_between(ot) < still
                && shin.angle_between(os) < still
                && rv(rel).length() < 15_f64.to_radians()
                && rv(thigh).length() < 25_f64.to_radians()
            {
                self.stand_n += 1;
                self.stand[0] += rv(thigh);
                self.stand[1] += rv(shin);
            }
        }
        self.ring.push_back((thigh, shin));
    }
    /// 5th percentile of knee flexion (degrees) and the sign of the flexing direction.
    fn extension(&self) -> Option<(f64, f64)> {
        let negative = self.hist_sum < 0.;
        let target = (f64::from(self.hist_n) * 0.05) as u32;
        let mut seen = 0;
        for k in 0..BINS {
            let b = if negative { BINS - 1 - k } else { k };
            seen += self.hist[b];
            if seen > target {
                let psi = b as f64 - 45.;
                return Some(if negative { (-psi, -1.) } else { (psi, 1.) });
            }
        }
        None
    }
    fn corrections(&self, level: u8, gated: bool) -> (Q, Q) {
        let fade = |n: u32| (f64::from(n) / 150.).min(1.);
        let axis = |s: &Swing| {
            let (min, dom) = if gated {
                (GATE_SAMPLES, GATE_DOMINANCE)
            } else {
                (10, 0.8)
            };
            s.axis_with(min, dom).map_or(V::ZERO, |a| {
                Q::from_rotation_arc(V::X, a)
                    .to_scaled_axis()
                    .clamp_length_max(MAX_FIX)
                    * fade(s.samples)
            })
        };
        let (mut t, mut s) = (axis(&self.thigh), axis(&self.shin));
        // Both sensors must have found a hinge, or neither correction is trusted.
        if t == V::ZERO || s == V::ZERO {
            (t, s) = (V::ZERO, V::ZERO);
        }
        if level >= 2
            && t != V::ZERO
            && self.hist_n >= 150
            && let Some((bend_min, dir)) = self.extension().filter(|e| e.0.abs() < 25.)
        {
            let offset = (bend_min - EXTENSION_DEG).clamp(-12., 12.).to_radians();
            s.x -= dir * offset * fade(self.hist_n);
        }
        if level >= 3 && self.stand_n >= 20 {
            let c = fade(self.stand_n);
            for (v, sum) in [&mut t, &mut s].into_iter().zip(self.stand) {
                let mean = (-sum / f64::from(self.stand_n)).clamp_length_max(MAX_LEVEL);
                v.x += c * (mean.x - v.x);
                v.z += c * (mean.z - v.z);
            }
        }
        (Q::from_scaled_axis(t), Q::from_scaled_axis(s))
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
