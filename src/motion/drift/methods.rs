//! Yaw-drift estimators. Each sees only measured quaternions (no truth, no
//! drift model) and returns a per-tracker yaw correction in radians, applied
//! as `Ry(c) * measured`. Parameters were fixed before the scenarios ran.
use super::{N, Pose, Q, V, nearest, wrap, yaw};
use std::collections::VecDeque;

pub(super) const PELVIS: usize = 0;
pub(super) const THIGH: [usize; 2] = [1, 2];
pub(super) const SHIN: [usize; 2] = [3, 4];

pub(super) trait Method {
    fn step(&mut self, meas: &Pose, head: f64) -> [f64; N];
}

/// Current behaviour: no yaw correction.
pub(super) struct NoCorrection;
impl Method for NoCorrection {
    fn step(&mut self, _: &Pose, _: f64) -> [f64; N] {
        [0.; N]
    }
}

fn hop(seconds: f64, dt: f64) -> u64 {
    (seconds / dt).round().max(1.) as u64
}

/// Constant-velocity Kalman filter over a slowly changing yaw offset.
#[derive(Default)]
pub(super) struct Kf {
    pub b: f64,
    r: f64,
    p: [[f64; 2]; 2],
    updates: u32,
}

impl Kf {
    pub fn new() -> Self {
        Kf {
            p: [
                [8_f64.to_radians().powi(2), 0.],
                [0., 0.1_f64.to_radians().powi(2)],
            ],
            ..Default::default()
        }
    }
    pub fn predict(&mut self, dt: f64) {
        // Rate random walk of 0.005 deg/s per root second.
        let q = 0.005_f64.to_radians().powi(2);
        self.b += self.r * dt;
        let [[a, b], [_, d]] = self.p;
        self.p = [
            [
                a + 2. * dt * b + dt * dt * d + q * dt.powi(3) / 3.,
                b + dt * d + q * dt * dt / 2.,
            ],
            [b + dt * d + q * dt * dt / 2., d + q * dt],
        ];
    }
    pub fn update(&mut self, z: f64, variance: f64) {
        let s = self.p[0][0] + variance;
        let k = [self.p[0][0] / s, self.p[1][0] / s];
        let y = z - self.b;
        self.b += k[0] * y;
        self.r += k[1] * y;
        let [[a, b], [c, d]] = self.p;
        self.p = [
            [(1. - k[0]) * a, (1. - k[0]) * b],
            [c - k[1] * a, d - k[1] * b],
        ];
        self.updates += 1;
    }
}

/// Heading offset of the shin hinge axis from the thigh hinge axis, when the
/// knee is flexed enough and the shin is not vertical (yaw.rs guard).
fn hinge_offset(thigh: Q, shin: Q) -> Option<f64> {
    let flexion = thigh.angle_between(shin).to_degrees();
    if !(20.0..=140.).contains(&flexion) {
        return None;
    }
    let (a, b) = (thigh * V::X, shin * V::X);
    let down = shin * V::NEG_Y;
    if a.dot(V::Y.cross(down)).abs() < 0.2 {
        return None;
    }
    let flat = |v: V| V::new(v.x, 0., v.z);
    if flat(a).length_squared() < 0.25 || flat(b).length_squared() < 0.25 {
        return None;
    }
    Some(wrap(yaw(b) - yaw(a)))
}

/// (a) Kinematic-chain constraint: the thigh and shin hinge axes must share a
/// heading except for tibial twist. A Kalman filter tracks the offset per leg
/// and the shin is corrected; the thigh anchors the chain.
pub(super) struct HingeKalman {
    dt: f64,
    tick: u64,
    hop: u64,
    kf: [Kf; 2],
}

impl HingeKalman {
    pub fn new(dt: f64) -> Self {
        Self {
            dt,
            tick: 0,
            hop: hop(0.2, dt),
            kf: [Kf::new(), Kf::new()],
        }
    }
}

impl Method for HingeKalman {
    fn step(&mut self, m: &Pose, _: f64) -> [f64; N] {
        let mut c = [0.; N];
        for s in 0..2 {
            self.kf[s].predict(self.dt);
            if self.tick.is_multiple_of(self.hop) {
                let z = hinge_offset(m[THIGH[s]], m[SHIN[s]]);
                if let Some(z) = z
                    && (self.kf[s].updates == 0
                        || wrap(z - self.kf[s].b).abs() < 12_f64.to_radians())
                {
                    // Tibial twist is unmodelled noise: 5 degrees.
                    self.kf[s].update(z, 5_f64.to_radians().powi(2));
                }
            }
            if self.kf[s].updates > 0 {
                c[SHIN[s]] = -self.kf[s].b;
            }
        }
        self.tick += 1;
        c
    }
}

/// (b) ZUPT-like: while a tracker's own orientation is still, its measured
/// yaw rate is drift. Bias is estimated per tracker and integrated through
/// motion. Stillness uses 0.5 s smoothed-orientation increments.
///
/// With `whole` set (experiment "zupt_wb"), a window only counts when every
/// body tracker AND the head anchor are still at once, and the head's own yaw
/// rate over the window is subtracted from each tracker's rate. A slow
/// deliberate twist moves the head too, so the window is rejected.
pub(super) struct StillBias {
    dt: f64,
    tick: u64,
    hop: u64,
    whole: bool,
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

impl StillBias {
    pub fn new(dt: f64) -> Self {
        Self {
            dt,
            tick: 0,
            hop: hop(0.5, dt),
            whole: false,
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
}

impl Method for StillBias {
    fn step(&mut self, m: &Pose, head: f64) -> [f64; N] {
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

/// (c) Gait-cycle heading consensus: over a stride window the swing plane of
/// each leg segment must match the pelvis heading. The median offset of the
/// pelvis and the swinging segments is the consensus; each tracker's
/// smoothed deviation from it is removed.
pub(super) struct GaitConsensus {
    window: usize,
    hop: u64,
    tick: u64,
    legs: VecDeque<[(f64, f64); 4]>,
    pelvis: VecDeque<f64>,
    offset: [f64; N],
    seen: [u32; N],
}

impl GaitConsensus {
    pub fn new(dt: f64) -> Self {
        Self {
            window: (2. / dt).round() as usize,
            hop: hop(1., dt),
            tick: 0,
            legs: VecDeque::new(),
            pelvis: VecDeque::new(),
            offset: [0.; N],
            seen: [0; N],
        }
    }
    fn evaluate(&mut self) {
        let (first, last) = (self.pelvis[0], self.pelvis[self.pelvis.len() - 1]);
        if wrap(last - first).abs() > 8_f64.to_radians() {
            return; // pelvis is turning: the swing plane is not stationary
        }
        let (s, c) = self
            .pelvis
            .iter()
            .fold((0., 0.), |a, y| (a.0 + y.sin(), a.1 + y.cos()));
        let heading = s.atan2(c);
        let n = self.legs.len() as f64;
        let mut found: Vec<(usize, f64)> = Vec::new();
        for leg in 0..4 {
            let (mx, mz) = self
                .legs
                .iter()
                .fold((0., 0.), |a, v| (a.0 + v[leg].0, a.1 + v[leg].1));
            let (mx, mz) = (mx / n, mz / n);
            let (mut xx, mut zz, mut xz) = (0., 0., 0.);
            for v in &self.legs {
                let (dx, dz) = (v[leg].0 - mx, v[leg].1 - mz);
                xx += dx * dx / n;
                zz += dz * dz / n;
                xz += dx * dz / n;
            }
            let spread = ((xx - zz) / 2.).hypot(xz);
            let (l1, l2) = ((xx + zz) / 2. + spread, (xx + zz) / 2. - spread);
            if l1.sqrt() < 0.10 || l1 < 6. * l2.max(1e-12) {
                continue;
            }
            let axis = 0.5 * (2. * xz).atan2(xx - zz);
            let o = (axis - heading + std::f64::consts::FRAC_PI_2).rem_euclid(std::f64::consts::PI)
                - std::f64::consts::FRAC_PI_2;
            if o.abs() <= 25_f64.to_radians() {
                found.push((1 + leg, o));
            }
        }
        if found.len() < 2 {
            return;
        }
        let mut values: Vec<f64> = found.iter().map(|f| f.1).chain([0.]).collect();
        values.sort_unstable_by(f64::total_cmp);
        let median = values[values.len() / 2];
        let mut update = |i: usize, deviation: f64| {
            self.seen[i] += 1;
            let gain = (1. / f64::from(self.seen[i])).max(0.1);
            self.offset[i] += gain * (deviation - self.offset[i]);
        };
        update(PELVIS, -median);
        for (i, o) in found {
            update(i, o - median);
        }
    }
}

impl Method for GaitConsensus {
    fn step(&mut self, m: &Pose, _: f64) -> [f64; N] {
        let mut v = [(0., 0.); 4];
        for (k, i) in [1usize, 2, 3, 4].into_iter().enumerate() {
            let d = m[i] * V::NEG_Y;
            v[k] = (d.x, -d.z);
        }
        self.legs.push_back(v);
        self.pelvis.push_back(yaw(m[PELVIS] * V::NEG_Z));
        if self.legs.len() > self.window {
            self.legs.pop_front();
            self.pelvis.pop_front();
        }
        if self.legs.len() == self.window && self.tick.is_multiple_of(self.hop) {
            self.evaluate();
        }
        self.tick += 1;
        self.offset.map(|o| -o)
    }
}

/// (d) Rate-domain hinge constraint after Seel et al. 2014 / Laidig et al.
/// 2017: segment angular velocities must agree perpendicular to the hinge
/// axis. For each leg, search the shin heading offset that minimises that
/// residual over 5 s of 0.1 s increments. A static tibial twist leaves the
/// residual untouched, unlike (a). Skipped unless the leg is moving fast and
/// the residual has a clear minimum.
pub(super) struct HingeRate {
    dt: f64,
    tick: u64,
    hop: u64,
    prev: [Q; N],
    rows: [VecDeque<(V, V, V)>; 2],
    kf: [Kf; 2],
}

impl HingeRate {
    pub fn new(dt: f64) -> Self {
        Self {
            dt,
            tick: 0,
            hop: hop(0.1, dt),
            prev: [Q::IDENTITY; N],
            rows: [VecDeque::new(), VecDeque::new()],
            kf: [Kf::new(), Kf::new()],
        }
    }
}

fn residual(rows: &VecDeque<(V, V, V)>, offset: f64) -> f64 {
    let turn = Q::from_rotation_y(-offset);
    rows.iter()
        .map(|&(wt, ws, j)| {
            let e = turn * ws - wt;
            (e - j * e.dot(j)).length_squared()
        })
        .sum()
}

impl Method for HingeRate {
    fn step(&mut self, m: &Pose, _: f64) -> [f64; N] {
        let span = self.hop as f64 * self.dt;
        for s in 0..2 {
            self.kf[s].predict(self.dt);
        }
        if self.tick.is_multiple_of(self.hop) {
            if self.tick > 0 {
                for s in 0..2 {
                    let rate = |i: usize| {
                        (nearest(m[i], self.prev[i]) * self.prev[i].conjugate()).to_scaled_axis()
                            / span
                    };
                    let row = (
                        rate(THIGH[s]),
                        rate(SHIN[s]),
                        (m[THIGH[s]] * V::X).normalize(),
                    );
                    self.rows[s].push_back(row);
                    if self.rows[s].len() > 50 {
                        self.rows[s].pop_front();
                    }
                    if self.rows[s].len() == 50 && (self.tick / self.hop).is_multiple_of(10) {
                        self.evaluate(s);
                    }
                }
            }
            self.prev = *m;
        }
        let mut c = [0.; N];
        for s in 0..2 {
            if self.kf[s].updates > 0 {
                c[SHIN[s]] = -self.kf[s].b;
            }
        }
        self.tick += 1;
        c
    }
}

impl HingeRate {
    fn evaluate(&mut self, s: usize) {
        let rows = &self.rows[s];
        let energy: f64 = rows
            .iter()
            .map(|r| r.0.length_squared() + r.1.length_squared())
            .sum();
        if energy / (rows.len() as f64) < (2. * 40_f64.to_radians().powi(2)) {
            return;
        }
        let step = 0.5_f64.to_radians();
        let (mut best, mut cost) = (0., f64::MAX);
        for k in -40..=40 {
            let o = f64::from(k) * step;
            let c = residual(rows, o);
            if c < cost {
                (best, cost) = (o, c);
            }
        }
        let edge = 4_f64.to_radians();
        let curvature = residual(rows, best - edge).min(residual(rows, best + edge)) - cost;
        if curvature < 0.002 * energy || best.abs() >= 19.9_f64.to_radians() {
            return;
        }
        let kf = &mut self.kf[s];
        if kf.updates == 0 || (best - kf.b).abs() < 10_f64.to_radians() {
            kf.update(best, 2.5_f64.to_radians().powi(2));
        }
    }
}

/// Knee-only correction limits (experiment "knee_cap"): at most 2 deg/s of
/// change in the applied correction and 10 deg in total.
const KNEE_SLEW: f64 = 2.;
const KNEE_CAP: f64 = 10.;

/// Move `applied` toward `target` by at most `KNEE_SLEW` deg/s, within the cap.
pub(super) fn limit(applied: f64, target: f64, dt: f64) -> f64 {
    let cap = KNEE_CAP.to_radians();
    let step = KNEE_SLEW.to_radians() * dt;
    (applied + (target - applied).clamp(-step, step)).clamp(-cap, cap)
}

/// (e) Rate-domain hinge correction for the knee-relative angle only: the
/// shin is moved, scaled by a confidence in [0, 1] that grows as the filter's
/// offset variance shrinks, slew-limited and capped.
pub(super) struct KneeCap {
    inner: HingeRate,
    applied: [f64; 2],
    dt: f64,
}

impl KneeCap {
    pub fn new(dt: f64) -> Self {
        Self {
            inner: HingeRate::new(dt),
            applied: [0.; 2],
            dt,
        }
    }
    /// 1 / (1 + (sigma / 2 deg)^2) of the Kalman offset; 0 before any update.
    pub fn confidence(&self, leg: usize) -> f64 {
        let kf = &self.inner.kf[leg];
        if kf.updates == 0 {
            return 0.;
        }
        1. / (1. + kf.p[0][0] / 2_f64.to_radians().powi(2))
    }
}

impl Method for KneeCap {
    fn step(&mut self, m: &Pose, head: f64) -> [f64; N] {
        let raw = self.inner.step(m, head);
        let mut c = [0.; N];
        for s in 0..2 {
            let target = self.confidence(s) * raw[SHIN[s]];
            self.applied[s] = limit(self.applied[s], target, self.dt);
            c[SHIN[s]] = self.applied[s];
        }
        c
    }
}

/// (f) Whole-body zupt plus capped knee correction, summed.
pub(super) struct Combo(StillBias, KneeCap);

impl Method for Combo {
    fn step(&mut self, m: &Pose, head: f64) -> [f64; N] {
        let (a, b) = (self.0.step(m, head), self.1.step(m, head));
        std::array::from_fn(|i| a[i] + b[i])
    }
}

pub(super) const NAMES: [&str; 8] = [
    "none", "hinge", "zupt", "gait", "rate", "zupt_wb", "knee_cap", "combo",
];

pub(super) fn make(name: &str, dt: f64) -> Box<dyn Method> {
    match name {
        "none" => Box::new(NoCorrection),
        "hinge" => Box::new(HingeKalman::new(dt)),
        "zupt" => Box::new(StillBias::new(dt)),
        "gait" => Box::new(GaitConsensus::new(dt)),
        "rate" => Box::new(HingeRate::new(dt)),
        "zupt_wb" => Box::new(StillBias::whole_body(dt)),
        "knee_cap" => Box::new(KneeCap::new(dt)),
        "combo" => Box::new(Combo(StillBias::whole_body(dt), KneeCap::new(dt))),
        _ => panic!("unknown method {name}"),
    }
}
