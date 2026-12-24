//! True motion (synthetic kinematics and CMU BVH) and injected yaw drift.
use super::{N, Pose, Q, V};
use anyhow::{Context, Result, bail, ensure};
use glam::EulerRot;
use std::f64::consts::{PI, TAU};
use std::path::Path;

pub(super) struct Rng(u64);

impl Rng {
    pub fn new(seed: u64) -> Self {
        Rng(seed.wrapping_mul(0x9E37_79B9_7F4A_7C15) | 1)
    }
    pub fn unit(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1_u64 << 53) as f64
    }
    pub fn range(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.unit()
    }
    pub fn gauss(&mut self) -> f64 {
        let (u, v) = (self.unit().max(1e-12), self.unit());
        (-2. * u.ln()).sqrt() * (TAU * v).cos()
    }
}

/// True motion sampled at a fixed step, plus the injected drift per tracker
/// (radians about world vertical, positive turns the tracker counter-clockwise
/// seen from above like `Q::from_rotation_y`).
pub(super) struct Run {
    pub dt: f64,
    pub truth: Vec<Pose>,
    pub drift: Vec<[f64; N]>,
    /// Simulated HMD yaw drift (radians), independent of the trackers.
    pub head: Vec<f64>,
}

/// Simulated HMD yaw drift. Assumption: inside-out headset tracking is far
/// better than IMU fusion, so 0.005 deg/s (random sign) with a 0.0005
/// deg/s/sqrt(s) rate walk, from its own seeded stream (tracker baselines
/// are unchanged). Head truth is the pelvis heading (the person turns as one).
pub(super) fn head_drift(seed: u64, ticks: usize, dt: f64) -> Vec<f64> {
    let mut rng = Rng::new(seed ^ 0x4EAD_0000);
    let sign = if rng.unit() < 0.5 { -1. } else { 1. };
    let (mut rate, mut angle) = (sign * 0.005, 0.);
    (0..ticks)
        .map(|_| {
            rate += rng.gauss() * 0.0005 * dt.sqrt();
            angle += rate.to_radians() * dt;
            angle
        })
        .collect()
}
pub(super) fn measure(truth: &Pose, drift: &[f64; N], rng: &mut Rng) -> Pose {
    let mut out = *truth;
    for (i, q) in out.iter_mut().enumerate() {
        let noise = V::new(rng.gauss(), rng.gauss(), rng.gauss()) * 0.15_f64.to_radians();
        *q = (Q::from_rotation_y(drift[i]) * *q * Q::from_scaled_axis(noise)).normalize();
    }
    out
}
/// Per-tracker rate (deg/s, random sign) with a slowly wandering rate.
pub(super) fn synthetic_drift(rng: &mut Rng, ticks: usize, dt: f64, scale: f64) -> Vec<[f64; N]> {
    let mut rate: [f64; N] = std::array::from_fn(|_| {
        let sign = if rng.unit() < 0.5 { -1. } else { 1. };
        sign * rng.range(0.04, 0.10) * scale
    });
    let mut angle = [0.; N];
    (0..ticks)
        .map(|_| {
            for i in 0..N {
                rate[i] += rng.gauss() * 0.002 * scale * dt.sqrt();
                angle[i] += rate[i].to_radians() * dt;
            }
            angle
        })
        .collect()
}

/// Recorded BROAD gyro-only heading error (see docs/drift.md), one trace per trial.
pub(super) struct Traces(pub Vec<Vec<(f64, f64)>>);

impl Traces {
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path).with_context(|| path.display().to_string())?;
        let mut lines = text.lines();
        ensure!(lines.next() == Some("BROADYAWv1"), "wrong trace version");
        let mut trials: Vec<(String, Vec<(f64, f64)>)> = Vec::new();
        for line in lines {
            let mut f = line.split_whitespace();
            let (id, t, e) = (
                f.next().context("id")?,
                f.next().context("t")?,
                f.next().context("e")?,
            );
            let point = (t.parse()?, e.parse::<f64>()?.to_radians());
            match trials.last_mut() {
                Some((last, v)) if last == id => v.push(point),
                _ => trials.push((id.to_string(), vec![point])),
            }
        }
        ensure!(
            trials.len() == 3,
            "expected BROAD trials 01, 21 and 39, found {}",
            trials.len()
        );
        ensure!(
            trials.iter().all(|(_, v)| v.len() > 1000),
            "truncated trace"
        );
        Ok(Traces(trials.into_iter().map(|t| t.1).collect()))
    }
    fn at(&self, trial: usize, t: f64) -> f64 {
        let v = &self.0[trial];
        let i = v.partition_point(|p| p.0 <= t);
        match (i.checked_sub(1).map(|j| v[j]), v.get(i)) {
            (Some(a), Some(b)) => a.1 + (b.1 - a.1) * (t - a.0) / (b.0 - a.0),
            (Some(a), None) => a.1,
            _ => v[0].1,
        }
    }
    /// Each tracker replays one trial (rotated by seed) at the given scale.
    pub fn drift(&self, seed: u64, ticks: usize, dt: f64, scale: f64) -> Vec<[f64; N]> {
        (0..ticks)
            .map(|k| {
                std::array::from_fn(|i| {
                    let pick = (i + seed as usize) % 3;
                    let sign = if (i + seed as usize).is_multiple_of(2) {
                        1.
                    } else {
                        -1.
                    };
                    sign * scale * self.at(pick, k as f64 * dt)
                })
            })
            .collect()
    }
}

#[derive(Clone, Copy, Default)]
pub(super) struct Body {
    pub psi: f64,
    /// Extra pelvis-only yaw.
    pub sway: f64,
    pub leg_yaw: [f64; 2],
    pub thigh: [f64; 2],
    pub shin: [f64; 2],
    pub twist: [f64; 2],
}

impl Body {
    pub fn pose(&self) -> Pose {
        let mut p = [Q::IDENTITY; N];
        p[0] = Q::from_rotation_y(self.psi + self.sway);
        for s in 0..2 {
            let heading = Q::from_rotation_y(self.psi + self.leg_yaw[s]);
            p[1 + s] = heading * Q::from_rotation_x(self.thigh[s]);
            p[3 + s] =
                heading * Q::from_rotation_x(self.shin[s]) * Q::from_rotation_y(self.twist[s]);
        }
        p
    }
}

pub(super) fn smooth(x: f64) -> f64 {
    0.5 - 0.5 * (PI * x.clamp(0., 1.)).cos()
}

pub(super) fn stand() -> Body {
    Body {
        thigh: [2_f64.to_radians(); 2],
        shin: [0.; 2],
        ..Default::default()
    }
}

/// One stride per second, +-25 degree hip swing, knee flexion 5-35 degrees,\r
/// tibial rotation screw radians per radian of flexion beyond 5 degrees.
pub(super) fn walk(t: f64, psi: f64, screw: f64) -> Body {
    let p = TAU * t;
    let mut b = Body {
        psi,
        sway: 3_f64.to_radians() * p.sin(),
        ..Default::default()
    };
    for s in 0..2 {
        let phase = p + PI * s as f64;
        b.thigh[s] = 25_f64.to_radians() * phase.sin();
        let knee = 5_f64.to_radians() + 30_f64.to_radians() * (1. - (phase - 1.).cos()) / 2.;
        b.shin[s] = b.thigh[s] - knee;
        // Screw-home: tibial rotation grows with flexion; zero at the standing\r
        // calibration pose so the neutral alignment cannot absorb it.\r
        b.twist[s] = screw * (knee - 5_f64.to_radians()) * if s == 0 { 1. } else { -1. };
    }
    b
}

/// Smooth heading that adds `deg` degrees over `span` s at each (start, deg).
pub(super) fn turns(t: f64, list: &[(f64, f64, f64)]) -> f64 {
    list.iter()
        .map(|&(t0, deg, span)| deg.to_radians() * smooth((t - t0) / span))
        .sum()
}

pub(super) fn series(dt: f64, seconds: f64, f: impl Fn(f64) -> Body) -> Vec<Pose> {
    (0..(seconds / dt) as usize)
        .map(|k| f(k as f64 * dt).pose())
        .collect()
}

/// Seated: thighs horizontal, shins 30 degrees forward of vertical, slow hip
/// rotation (both bones) and slow tibial rotation about the shin axis.
pub(super) fn seated(t: f64) -> Body {
    let mut b = Body::default();
    for s in 0..2 {
        let ph = s as f64;
        b.thigh[s] = 85_f64.to_radians();
        b.shin[s] = 30_f64.to_radians();
        b.leg_yaw[s] = 15_f64.to_radians() * (TAU * 0.05 * t + ph).sin();
        b.twist[s] = 20_f64.to_radians() * (TAU * 0.07 * t + 2. * ph).sin();
    }
    b
}

/// Standing pivots: the pelvis turns 150 degrees in 2 s; each foot follows late.
pub(super) fn pivot(t: f64) -> Body {
    let starts = [30., 70., 110.];
    let angle = |t: f64| {
        starts
            .iter()
            .map(|&s| 150_f64.to_radians() * smooth((t - s) / 2.))
            .sum::<f64>()
    };
    let mut b = stand();
    b.psi = angle(t);
    for (s, lag) in [0.5, 0.9].into_iter().enumerate() {
        b.leg_yaw[s] = angle(t - lag) - b.psi;
        let active = starts.iter().any(|&s0| (s0..s0 + 2. + lag).contains(&t));
        if active {
            let u = starts
                .iter()
                .find(|&&s0| (s0..s0 + 2. + lag).contains(&t))
                .map_or(0., |s0| (t - s0) / (2. + lag));
            let bend = (PI * u).sin().powi(2);
            b.thigh[s] = 15_f64.to_radians() * bend;
            b.shin[s] = b.thigh[s] - 25_f64.to_radians() * bend;
        }
    }
    b
}

/// Parse a converted CMU BVH into truth poses at 120 Hz (see cmu.rs).
pub(super) fn bvh(path: &Path) -> Result<Vec<Pose>> {
    let text = std::fs::read_to_string(path).with_context(|| path.display().to_string())?;
    ensure!(text.len() < 32 << 20, "BVH exceeds 32 MiB");
    let (header, data) = text.split_once("MOTION").context("missing MOTION")?;
    let mut offsets: Vec<[f64; 3]> = Vec::new();
    let mut tokens = header.split_whitespace();
    while let Some(t) = tokens.next() {
        if t == "OFFSET" {
            let mut o = [0.; 3];
            for v in &mut o {
                *v = tokens.next().context("offset")?.parse()?;
            }
            offsets.push(o);
        }
    }
    ensure!(offsets.len() > 12, "short hierarchy");
    // Joints 0..5 are Hips, LHipJoint, LeftUpLeg, LeftLeg, LeftFoot, LeftToeBase;
    // an End Site follows before RHipJoint (joint 6).
    let joint = |i: usize| V::from_array(offsets[if i < 6 { i } else { i + 1 }]);
    let mut lines = data.trim().lines();
    let frames: usize = lines
        .next()
        .and_then(|s| s.strip_prefix("Frames:"))
        .context("frames")?
        .trim()
        .parse()?;
    let period: f64 = lines
        .next()
        .and_then(|s| s.strip_prefix("Frame Time:"))
        .context("period")?
        .trim()
        .parse()?;
    ensure!((period - 1. / 120.).abs() < 1e-5, "expected 120 Hz");
    ensure!((3..=100_000).contains(&frames), "frame count");
    let basis = Q::from_rotation_y(PI);
    let dir = |v: V| -> Result<V> {
        if !(v.is_finite() && (0.1..100.).contains(&v.length()) && v.y < 0.) {
            bail!("bad leg offset");
        }
        Ok(v.normalize())
    };
    let mut out = Vec::with_capacity(frames);
    for n in 0..frames {
        let mut row = [0_f64; 96];
        let mut values = lines.next().context("missing frame")?.split_whitespace();
        for v in &mut row {
            *v = values.next().context("short frame")?.parse()?;
            ensure!(v.is_finite() && v.abs() < 1e6, "invalid value");
        }
        if n == 0 {
            continue; // converter's T-pose
        }
        let rot = |i: usize| {
            let j = 3 + 3 * i;
            Q::from_euler(
                EulerRot::ZYX,
                row[j].to_radians(),
                row[j + 1].to_radians(),
                row[j + 2].to_radians(),
            )
        };
        let mut p = [basis * rot(0) * basis.conjugate(); N];
        for (side, i) in [1usize, 6].into_iter().enumerate() {
            let upper = basis * rot(0) * rot(i) * rot(i + 1);
            let lower = upper * rot(i + 2);
            p[1 + side] =
                upper * Q::from_rotation_arc(V::NEG_Y, dir(joint(i + 2))?) * basis.conjugate();
            p[3 + side] =
                lower * Q::from_rotation_arc(V::NEG_Y, dir(joint(i + 3))?) * basis.conjugate();
        }
        out.push(p);
    }
    Ok(out)
}

/// Concatenate clips: each is yawed so its first pelvis heading continues the
/// previous clip's last, and a 2 s slerp joins the poses (legitimate motion).
pub(super) fn join(clips: &[Vec<Pose>]) -> Vec<Pose> {
    let mut out: Vec<Pose> = Vec::new();
    for clip in clips {
        let forward = |p: &Pose| {
            let f = p[0] * V::NEG_Z;
            (-f.z).atan2(f.x)
        };
        let turn = out.last().map_or(0., |l| forward(l) - forward(&clip[0]));
        let yawed: Vec<Pose> = clip
            .iter()
            .map(|p| p.map(|q| (Q::from_rotation_y(turn) * q).normalize()))
            .collect();
        if let Some(last) = out.last().copied() {
            for k in 1..=240 {
                let u = smooth(k as f64 / 240.);
                out.push(std::array::from_fn(|i| {
                    let b = yawed[0][i];
                    last[i]
                        .slerp(if last[i].dot(b) < 0. { -b } else { b }, u)
                        .normalize()
                }));
            }
        }
        out.extend(yawed);
    }
    out
}
