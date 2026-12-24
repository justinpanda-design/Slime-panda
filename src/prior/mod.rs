//! Experimental, opt-in pose prior: fills a lost leg board's orientation from the
//! other trackers. Off by default; the production solver never calls it. It is
//! reached from the mocap-sim gap study only (docs/prior.md).
//!
//! Everything is expressed hip-relative: for each board the rotation vector of
//! `hip^-1 * board` in the calibrated frame. Slots: chest, left thigh, right thigh,
//! left shin, right shin (board index - 1). Three fills are compared: `Hold`
//! (last value), `Ridge` (linear model on the residual from the last value) and
//! `Knn` (nearest poses in a small database).
#![allow(dead_code)] // test-only until promoted
use crate::tracking::Snapshot;
use anyhow::{Result, bail, ensure};
use glam::{DQuat as Q, DVec3 as V};

#[cfg(test)]
pub(crate) mod train;

pub(crate) const NF: usize = 28;
pub(crate) type X = [f64; 15];
const MAGIC: &[u8; 6] = b"SPPRI1";
/// Rotation vectors are stored as i16 at 1e-4 rad.
const Q_SCALE: f64 = 1e4;
/// The fill stops this long after the last live sample (the study's longest gap
/// is 1 s, plus recovery).
pub(crate) const MAX_FILL_US: u64 = 1_500_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Kind {
    /// No fill: the solver's own behaviour.
    Off,
    Hold,
    Ridge,
    Knn,
}

impl Kind {
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "native",
            Self::Hold => "hold",
            Self::Ridge => "ridge",
            Self::Knn => "knn",
        }
    }
}

/// Stillness gate for the learned fills: blend weight `w` in 0..=1 between the
/// last live rotation (0) and the prediction (1). `Off` is the ungated fill (w = 1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Gate {
    Off,
    /// Other trackers' displacement since the loss, or the lost board's last angular rate.
    Motion,
    /// Size of the predicted change from the last value.
    Change,
    /// Motion gate times kNN nearest-neighbour distance confidence.
    Conf,
}

impl Gate {
    pub fn name(self) -> &'static str {
        match self {
            Self::Off => "",
            Self::Motion => "+motion",
            Self::Change => "+change",
            Self::Conf => "+conf",
        }
    }
}

/// Smooth 0 below `lo`, 1 above `hi`.
fn ramp(x: f64, lo: f64, hi: f64) -> f64 {
    let t = ((x - lo) / (hi - lo)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Gate thresholds in radians, chosen on the development split only.
const MOTION: (f64, f64) = (0.05, 0.20);
const CHANGE: (f64, f64) = (0.10, 0.35);
/// RMS distance (rad per descriptor value) to the nearest database pose.
const CONF: (f64, f64) = (0.10, 0.30);
/// Rate window for the lost board's last angular rate.
const RATE_WIN_US: u64 = 100_000;

pub(crate) fn rotvec(q: Q) -> V {
    let q = if q.w < 0. { -q } else { q };
    q.normalize().to_scaled_axis()
}

/// Hip-relative descriptor of the six segment orientations
/// `[hip, chest, left thigh, right thigh, left shin, right shin]`.
pub(crate) fn pose_x(rot: &[Q; 6]) -> X {
    let hip = rot[0].conjugate();
    let mut x = [0.; 15];
    for s in 0..5 {
        x[3 * s..3 * s + 3].copy_from_slice(&rotvec(hip * rot[s + 1]).to_array());
    }
    x
}

/// Left/right mirror: swap the legs, `(x, y, z)` becomes `(x, -y, -z)`.
pub(crate) fn mirror(x: &X) -> X {
    const PERM: [usize; 5] = [0, 2, 1, 4, 3];
    let mut m = [0.; 15];
    for (s, &p) in PERM.iter().enumerate() {
        m[3 * s] = x[3 * p];
        m[3 * s + 1] = -x[3 * p + 1];
        m[3 * s + 2] = -x[3 * p + 2];
    }
    m
}

/// Model input for the lost board `b` (2..=5): the other four slots now and at
/// the last live tick, the lost board's own last value, and the gap length.
pub(crate) fn features(b: usize, xt: &X, x0: &X, tau_s: f64) -> [f64; NF] {
    let sb = b - 1;
    let mut f = [0.; NF];
    let mut n = 0;
    for s in (0..5).filter(|&s| s != sb) {
        for k in 0..3 {
            f[n] = xt[3 * s + k];
            f[12 + n] = xt[3 * s + k] - x0[3 * s + k];
            n += 1;
        }
    }
    f[24..27].copy_from_slice(&x0[3 * sb..3 * sb + 3]);
    f[27] = tau_s;
    f
}

pub(crate) struct Model {
    /// Per lost board (2..=5), per output axis: weights then bias.
    pub ridge: [[[f32; NF + 1]; 3]; 4],
    pub k: usize,
    /// Weight of the lost board's last value in the neighbour distance.
    pub w_last: f32,
    pub db: Vec<i16>,
}

impl Model {
    pub fn len(&self) -> usize {
        self.db.len() / 15
    }
    pub fn to_bytes(&self) -> Vec<u8> {
        let mut o = MAGIC.to_vec();
        o.push(self.k as u8);
        o.extend((self.w_last).to_le_bytes());
        o.extend((self.len() as u32).to_le_bytes());
        for r in self.ridge.iter().flatten().flatten() {
            o.extend(r.to_le_bytes());
        }
        for v in &self.db {
            o.extend(v.to_le_bytes());
        }
        o
    }
    pub fn from_bytes(b: &[u8]) -> Result<Self> {
        let head = MAGIC.len() + 1 + 4 + 4;
        ensure!(b.len() >= head && &b[..6] == MAGIC, "not a prior model");
        let (k, w_last) = (
            b[6] as usize,
            f32::from_le_bytes(b[7..11].try_into().unwrap()),
        );
        let n = u32::from_le_bytes(b[11..15].try_into().unwrap()) as usize;
        let ridge_len = 4 * 3 * (NF + 1) * 4;
        if b.len() != head + ridge_len + n * 15 * 2 || k == 0 || k > 64 {
            bail!("prior model has the wrong size or parameters");
        }
        let mut ridge = [[[0f32; NF + 1]; 3]; 4];
        let mut at = head;
        for r in ridge.iter_mut().flatten().flatten() {
            *r = f32::from_le_bytes(b[at..at + 4].try_into().unwrap());
            at += 4;
        }
        let db = b[at..]
            .as_chunks::<2>()
            .0
            .iter()
            .map(|c| i16::from_le_bytes(*c))
            .collect();
        Ok(Self {
            ridge,
            k,
            w_last,
            db,
        })
    }
    pub fn quantize(x: f64) -> i16 {
        (x * Q_SCALE).round().clamp(-32767., 32767.) as i16
    }
    pub fn ridge_delta(&self, b: usize, f: &[f64; NF]) -> V {
        let w = &self.ridge[b - 2];
        let mut o = [0.; 3];
        for (k, row) in w.iter().enumerate() {
            o[k] = f64::from(row[NF]) + (0..NF).map(|j| f64::from(row[j]) * f[j]).sum::<f64>();
        }
        V::from_array(o)
    }
    pub fn ridge(&self, b: usize, xt: &X, x0: &X, tau_s: f64) -> V {
        let last = V::from_slice(&x0[3 * (b - 1)..3 * b]);
        last + self.ridge_delta(b, &features(b, xt, x0, tau_s))
    }
    /// Inverse-distance mean of the `k` nearest database poses, comparing the
    /// four other slots now and the lost slot against its last value.
    pub fn knn(&self, b: usize, xt: &X, x0: &X) -> V {
        self.knn_d(b, xt, x0).0
    }
    /// As `knn`, with the nearest neighbour's squared distance.
    pub fn knn_d(&self, b: usize, xt: &X, x0: &X) -> (V, f64) {
        let sb = b - 1;
        let mut q = [0.; 15];
        for (i, v) in q.iter_mut().enumerate() {
            *v = if i / 3 == sb { x0[i] } else { xt[i] };
        }
        let w = f64::from(self.w_last);
        let mut best: Vec<(f64, usize)> = Vec::with_capacity(self.k + 1);
        for (i, e) in self.db.as_chunks::<15>().0.iter().enumerate() {
            let mut d = 0.;
            for s in 0..5 {
                let wt = if s == sb { w } else { 1. };
                for c in 3 * s..3 * s + 3 {
                    let t = q[c] - f64::from(e[c]) / Q_SCALE;
                    d += wt * t * t;
                }
            }
            if best.len() == self.k && d >= best[self.k - 1].0 {
                continue;
            }
            let at = best.partition_point(|&(bd, _)| bd <= d);
            best.insert(at, (d, i));
            best.truncate(self.k);
        }
        let (mut sum, mut wsum) = (V::ZERO, 0.);
        for &(d, i) in &best {
            let e = &self.db[15 * i + 3 * sb..15 * i + 3 * sb + 3];
            let wt = 1. / (d + 1e-4);
            sum += wt * V::new(e[0].into(), e[1].into(), e[2].into()) / Q_SCALE;
            wsum += wt;
        }
        (sum / wsum, best.first().map_or(f64::MAX, |e| e.0))
    }
}

/// The fill state machine. Call `apply` on the snapshots before the solver step
/// and `after` with the solver's status after it.
pub(crate) struct Fill<'a> {
    kind: Kind,
    gate: Gate,
    rate: [f64; 6],
    rate_ref: [Option<(u64, V)>; 6],
    model: Option<&'a Model>,
    q0: Option<[Q; 6]>,
    raw: [Option<Q>; 6],
    seen_us: [u64; 6],
    x: X,
    anchor: [Option<(u64, X)>; 6],
    pub filled_ticks: u64,
    pub predict_ns: u128,
}

impl<'a> Fill<'a> {
    pub fn new(kind: Kind, model: Option<&'a Model>) -> Self {
        assert!(matches!(kind, Kind::Off | Kind::Hold) || model.is_some());
        Self {
            kind,
            gate: Gate::Off,
            rate: [0.; 6],
            rate_ref: [None; 6],
            model,
            q0: None,
            raw: [None; 6],
            seen_us: [0; 6],
            x: [0.; 15],
            anchor: [None; 6],
            filled_ticks: 0,
            predict_ns: 0,
        }
    }
    pub fn gated(mut self, gate: Gate) -> Self {
        self.gate = gate;
        self
    }
    fn live(s: &mut Snapshot) -> Option<(&mut crate::tracking::Pose, Q)> {
        let p = s.poses.iter_mut().find(|p| p.sensor == 0)?;
        let q = (p.status == "live").then_some(p.xyzw)??;
        Some((p, Q::from_array(q)))
    }
    pub fn apply(&mut self, us: u64, snaps: &mut [Snapshot]) {
        let mut live = [false; 6];
        for (b, s) in snaps.iter_mut().enumerate().take(6) {
            if let Some((_, q)) = Self::live(s) {
                self.raw[b] = Some(q);
                self.seen_us[b] = us;
                live[b] = true;
            }
        }
        let (Some(q0), true) = (self.q0, self.kind != Kind::Off) else {
            return;
        };
        // Calibrated world rotation of every live board, then the descriptor.
        let hip = live[0].then(|| self.raw[0].unwrap() * q0[0].conjugate());
        if let Some(h) = hip {
            for s in 0..5 {
                if live[s + 1] {
                    let r = self.raw[s + 1].unwrap() * q0[s + 1].conjugate();
                    self.x[3 * s..3 * s + 3].copy_from_slice(&rotvec(h.conjugate() * r).to_array());
                }
            }
            for b in 2..6 {
                if live[b] {
                    let v = V::from_slice(&self.x[3 * (b - 1)..3 * b]);
                    match self.rate_ref[b] {
                        Some((t, r)) if us - t >= RATE_WIN_US => {
                            self.rate[b] = (v - r).length() / ((us - t) as f64 * 1e-6);
                            self.rate_ref[b] = Some((us, v));
                        }
                        None => self.rate_ref[b] = Some((us, v)),
                        _ => {}
                    }
                    self.anchor[b] = Some((us, self.x));
                }
            }
        }
        for b in 2..6 {
            let Some(snap) = snaps.get_mut(b) else {
                continue;
            };
            let Some(p) = snap.poses.iter_mut().find(|p| p.sensor == 0) else {
                continue;
            };
            if live[b]
                || p.xyzw.is_some()
                || p.status == "sensor_error"
                || us.saturating_sub(self.seen_us[b]) > MAX_FILL_US
            {
                continue;
            }
            let (Some(last), Some((t0, x0))) = (self.raw[b], self.anchor[b]) else {
                continue;
            };
            let q = match (self.kind, self.model, hip) {
                (Kind::Ridge | Kind::Knn, Some(m), Some(h)) => {
                    let start = std::time::Instant::now();
                    let tau = (us - t0) as f64 * 1e-6;
                    let (mut v, dist) = if self.kind == Kind::Ridge {
                        (m.ridge(b, &self.x, &x0, tau), f64::NAN)
                    } else {
                        m.knn_d(b, &self.x, &x0)
                    };
                    let pred = (h * Q::from_scaled_axis(v) * q0[b]).normalize();
                    let w = self.weight(b, v, dist, tau, &x0);
                    self.predict_ns += start.elapsed().as_nanos();
                    if w < 1. {
                        v = V::from_slice(&x0[3 * (b - 1)..3 * b]).lerp(v, w);
                    }
                    self.x[3 * (b - 1)..3 * b].copy_from_slice(&v.to_array());
                    if w >= 1. {
                        pred
                    } else {
                        last.slerp(pred, w).normalize()
                    }
                }
                _ => last,
            };
            p.xyzw = Some(q.to_array());
            p.age_us = Some(0);
            p.confidence = 1.;
            p.status = "live";
            self.filled_ticks += 1;
        }
    }
    /// Blend weight of the prediction for lost board `b` (see `Gate`).
    fn weight(&self, b: usize, v: V, dist: f64, tau: f64, x0: &X) -> f64 {
        let sb = b - 1;
        let at = |x: &X, s: usize| V::from_slice(&x[3 * s..3 * s + 3]);
        let motion = || {
            let others = (0..5)
                .filter(|&s| s != sb)
                .map(|s| (at(&self.x, s) - at(x0, s)).length())
                .fold(0., f64::max);
            ramp(others.max(0.5 * self.rate[b] * tau), MOTION.0, MOTION.1)
        };
        match self.gate {
            Gate::Off => 1.,
            Gate::Motion => motion(),
            Gate::Change => ramp((v - at(x0, sb)).length(), CHANGE.0, CHANGE.1),
            Gate::Conf if dist.is_nan() => motion(),
            Gate::Conf => motion() * (1. - ramp((dist / 15.).sqrt(), CONF.0, CONF.1)),
        }
    }
    /// The solver's neutral pose is the raw reading when it first tracks.
    pub fn after(&mut self, status: &str) {
        if self.q0.is_none() && status == "tracking" && self.raw.iter().all(Option::is_some) {
            self.q0 = Some(std::array::from_fn(|i| self.raw[i].unwrap()));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> X {
        std::array::from_fn(|i| 0.1 * i as f64 - 0.7)
    }

    #[test]
    fn gates_fall_back_to_hold_when_still_and_blend_smoothly() {
        let f = Fill::new(Kind::Hold, None).gated(Gate::Motion);
        let x0 = [0.; 15];
        assert_eq!(f.weight(3, V::ZERO, f64::NAN, 0.5, &x0), 0.);
        assert_eq!(ramp(0.0, 0.1, 0.3), 0.);
        assert_eq!(ramp(0.5, 0.1, 0.3), 1.);
        let w: Vec<f64> = (0..=20)
            .map(|i| ramp(0.01 * i as f64, 0.05, 0.15))
            .collect();
        assert!(w.windows(2).all(|p| p[1] >= p[0] && p[1] - p[0] < 0.2));
        let mut moved = Fill::new(Kind::Hold, None).gated(Gate::Motion);
        moved.x[0] = 0.3; // chest moved well past the upper threshold
        assert_eq!(moved.weight(3, V::ZERO, f64::NAN, 0.5, &x0), 1.);
        let change = Fill::new(Kind::Hold, None).gated(Gate::Change);
        assert_eq!(
            change.weight(3, V::new(0.01, 0., 0.), f64::NAN, 0.5, &x0),
            0.
        );
    }

    #[test]
    fn mirror_is_an_involution_and_swaps_legs() {
        let x = sample();
        assert_eq!(mirror(&mirror(&x)), x);
        let m = mirror(&x);
        assert_eq!(m[3], x[6]);
        assert_eq!(m[4], -x[7]);
        assert_eq!(m[0], x[0]);
    }

    #[test]
    fn pose_x_of_the_neutral_pose_is_zero_and_hip_relative() {
        assert_eq!(pose_x(&[Q::IDENTITY; 6]), [0.; 15]);
        let turned = [Q::from_rotation_y(1.); 6];
        assert!(pose_x(&turned).iter().all(|v| v.abs() < 1e-12));
    }

    #[test]
    fn model_round_trips_and_rejects_damage() {
        let mut ridge = [[[0f32; NF + 1]; 3]; 4];
        ridge[1][2][5] = 0.25;
        let m = Model {
            ridge,
            k: 3,
            w_last: 0.5,
            db: (0..45).map(|i| i as i16 - 20).collect(),
        };
        let b = m.to_bytes();
        let back = Model::from_bytes(&b).unwrap();
        assert_eq!((back.k, back.w_last, back.db.len()), (3, 0.5, 45));
        assert_eq!(back.ridge[1][2][5], 0.25);
        assert!(Model::from_bytes(&b[..b.len() - 2]).is_err());
        assert!(Model::from_bytes(b"nope").is_err());
    }

    #[test]
    fn knn_returns_a_database_neighbour() {
        let mut db = vec![0i16; 30];
        db[3 * 3 + 2] = 5000; // entry 0, slot 3 (left shin) z = 0.5
        db[15 + 9] = 1000; // entry 1, left shin x = 0.1, others differ more
        db[15 + 3] = 20000;
        let m = Model {
            ridge: [[[0.; NF + 1]; 3]; 4],
            k: 1,
            w_last: 0.,
            db,
        };
        let v = m.knn(4, &[0.; 15], &[0.; 15]);
        assert!((v.z - 0.5).abs() < 1e-9 && v.x == 0.);
    }

    #[test]
    fn committed_model_is_small_and_parses() {
        let path = concat!(env!("CARGO_MANIFEST_DIR"), "/src/prior/model.bin");
        let bytes = std::fs::read(path).unwrap();
        assert!(bytes.len() < 1_000_000, "{}", bytes.len());
        let m = Model::from_bytes(&bytes).unwrap();
        assert!(m.len() > 1000);
    }
}
