//! Whole-body-stillness yaw bias correction (the "zupt_wb" rule of the drift
//! study, docs/drift.md). While every tracker and the head anchor are still,
//! each tracker's measured yaw rate minus the head's is drift; the bias is
//! integrated into a per-tracker yaw correction `Ry(c) * measured`.
//! Opt-in: `serve --still-bias` with a `head_yaw` anchor (see `skeleton::Solver`).
#![allow(dead_code)] // shortcut: unused until the server opts in; remove then.
use super::{Q, V, nearest};
use std::collections::VecDeque;

fn wrap(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

/// ZUPT-like: while a tracker's own orientation is still, its measured
/// yaw rate is drift. Bias is estimated per tracker and integrated through
/// motion. Stillness uses 0.5 s smoothed-orientation increments.
///
/// With `whole` set (experiment "zupt_wb"), a window only counts when every
/// body tracker AND the head anchor are still at once, and the head's own yaw
/// rate over the window is subtracted from each tracker's rate. A slow
/// deliberate twist moves the head too, so the window is rejected.
pub struct StillBias<const N: usize> {
    dt: f64,
    tick: u64,
    hop: u64,
    whole: bool,
    enabled: bool,
    smooth: [Q; N],
    snaps: VecDeque<[Q; N]>,
    head_smooth: f64,
    head_snaps: VecDeque<f64>,
    bias: [f64; N],
    seen: [u32; N],
    c: [f64; N],
}

/// Head-anchor yaw change per 0.5 s hop above which the whole body is not
/// still (0.08 deg/s). A 0.15 deg/s twist moves 0.075 deg per hop and is rejected.
const HEAD_STILL: f64 = 0.04;

impl<const N: usize> StillBias<N> {
    pub fn new(dt: f64) -> Self {
        Self {
            dt,
            tick: 0,
            hop: (0.5 / dt).round().max(1.) as u64,
            whole: false,
            enabled: true,
            smooth: [Q::IDENTITY; N],
            snaps: VecDeque::new(),
            head_smooth: 0.,
            head_snaps: VecDeque::new(),
            bias: [0.; N],
            seen: [0; N],
            c: [0.; N],
        }
    }
    pub fn whole_body(dt: f64) -> Self {
        Self {
            whole: true,
            ..Self::new(dt)
        }
    }
    /// Production entry: the whole-body rule, active only when `on` (default off).
    pub fn opt_in(dt: f64, on: bool) -> Self {
        Self {
            enabled: on,
            ..Self::whole_body(dt)
        }
    }

    /// Per-tracker yaw correction in radians; all zeros while disabled.
    pub fn step(&mut self, m: &[Q; N], head: f64) -> [f64; N] {
        if !self.enabled {
            return [0.; N];
        }
        let alpha = 1. - (-self.dt / 0.5).exp();
        for i in 0..N {
            self.smooth[i] = if self.tick == 0 {
                m[i]
            } else {
                self.smooth[i]
                    .slerp(nearest(m[i], self.smooth[i]), alpha)
                    .normalize()
            };
        }
        if self.tick == 0 {
            self.head_smooth = head;
        } else {
            self.head_smooth += alpha * wrap(head - self.head_smooth);
        }
        if self.tick.is_multiple_of(self.hop) {
            self.snaps.push_back(self.smooth);
            self.head_snaps.push_back(self.head_smooth);
            if self.snaps.len() > 5 {
                self.snaps.pop_front();
                self.head_snaps.pop_front();
            }
            if self.snaps.len() == 5 {
                let span = 4. * self.hop as f64 * self.dt;
                let mut still = [true; N];
                let mut rate = [0.; N];
                for i in 0..N {
                    let mut total = 0.;
                    for k in 1..5 {
                        let (a, b) = (self.snaps[k - 1][i], self.snaps[k][i]);
                        let w = (nearest(b, a) * a.conjugate()).to_scaled_axis();
                        still[i] &= V::new(w.x, 0., w.z).length() <= 0.10_f64.to_radians()
                            && w.y.abs() <= 0.15_f64.to_radians();
                        total += w.y;
                    }
                    rate[i] = total / span;
                }
                let mut head_rate = 0.;
                if self.whole {
                    let mut all = still.iter().all(|&s| s);
                    for k in 1..5 {
                        let d = wrap(self.head_snaps[k] - self.head_snaps[k - 1]);
                        all &= d.abs() <= HEAD_STILL.to_radians();
                        head_rate += d / span;
                    }
                    still = [all; N];
                }
                for i in 0..N {
                    if still[i] {
                        self.seen[i] += 1;
                        let gain = (1. / f64::from(self.seen[i])).max(0.05);
                        self.bias[i] += gain * (rate[i] - head_rate - self.bias[i]);
                    }
                }
            }
        }
        for i in 0..N {
            if self.seen[i] >= 4 {
                self.c[i] -= self.bias[i] * self.dt;
            }
        }
        self.tick += 1;
        self.c
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.01;
    const DRIFT: f64 = 0.05 * std::f64::consts::PI / 180.; // rad/s, below the still limit

    fn run(sb: &mut StillBias<2>, secs: f64, head_rate: f64, drift: [f64; 2]) -> [f64; 2] {
        let mut c = [0.; 2];
        for k in 0..(secs / DT) as u32 {
            let t = f64::from(k) * DT;
            let m = [
                Q::from_rotation_y(drift[0] * t),
                Q::from_rotation_y(drift[1] * t),
            ];
            c = sb.step(&m, head_rate * t);
        }
        c
    }

    #[test]
    fn off_is_identity() {
        let mut sb = StillBias::<2>::opt_in(DT, false);
        assert_eq!(run(&mut sb, 60., 0., [DRIFT, DRIFT]), [0.; 2]);
    }

    #[test]
    fn needs_every_tracker_and_head_still() {
        // One tracker turning fast: no window is whole-body still.
        let mut sb = StillBias::<2>::opt_in(DT, true);
        let fast = 5_f64.to_radians();
        assert_eq!(run(&mut sb, 60., 0., [DRIFT, fast]), [0.; 2]);
        // Head turning while the trackers sit still: also rejected.
        let mut sb = StillBias::<2>::opt_in(DT, true);
        let head = 1_f64.to_radians();
        assert_eq!(run(&mut sb, 60., head, [DRIFT, DRIFT]), [0.; 2]);
    }

    #[test]
    fn correction_opposes_drift_and_is_bounded() {
        let mut sb = StillBias::<2>::opt_in(DT, true);
        let c = run(&mut sb, 60., 0., [DRIFT, -DRIFT]);
        assert!(c[0] < 0. && c[1] > 0., "{c:?}");
        // Cannot exceed the drift actually accumulated.
        assert!(
            c[0].abs() <= DRIFT * 60. && c[1].abs() <= DRIFT * 60.,
            "{c:?}"
        );
    }
}
