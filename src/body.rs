//! Right-handed world coordinates, metres, Y up, facing -Z.
use anyhow::{Result, ensure};
use glam::{DQuat as Q, DVec3 as V};
use serde::{Deserialize, Serialize};
use std::collections::BTreeMap;

pub const ROLES: [&str; 13] = [
    "hip",
    "chest",
    "left_thigh",
    "right_thigh",
    "left_shin",
    "right_shin",
    "left_foot",
    "right_foot",
    "left_upper_arm",
    "right_upper_arm",
    "left_forearm",
    "right_forearm",
    "head",
];

#[derive(Deserialize, Clone, Copy)]
#[serde(default, deny_unknown_fields)]
pub struct Dimensions {
    hips: f64,
    shoulders: f64,
    spine: f64,
    neck: f64,
    thigh: f64,
    shin: f64,
    upper_arm: f64,
    forearm: f64,
    ankle: f64,
    foot: f64,
}
impl Default for Dimensions {
    fn default() -> Self {
        Self {
            hips: 0.26,
            shoulders: 0.38,
            spine: 0.52,
            neck: 0.21,
            thigh: 0.44,
            shin: 0.44,
            upper_arm: 0.30,
            forearm: 0.27,
            ankle: 0.08,
            foot: 0.18,
        }
    }
}
impl Dimensions {
    pub fn validate(&self) -> Result<()> {
        for length in [
            self.hips,
            self.shoulders,
            self.spine,
            self.neck,
            self.thigh,
            self.shin,
            self.upper_arm,
            self.forearm,
            self.ankle,
            self.foot,
        ] {
            ensure!(
                (0.02..=1.).contains(&length),
                "body dimensions must be 0.02–1 metre"
            );
        }
        Ok(())
    }
}

#[derive(Default, Deserialize, Clone, Copy)]
#[serde(deny_unknown_fields, default)]
pub struct Anchors {
    pub head: Option<[f64; 3]>,
    pub left_hand: Option<[f64; 3]>,
    pub right_hand: Option<[f64; 3]>,
    pub reset: bool,
}
impl Anchors {
    pub fn valid(&self) -> bool {
        [self.head, self.left_hand, self.right_hand]
            .into_iter()
            .flatten()
            .flatten()
            .all(|v| v.abs() <= 100.)
    }
}
#[derive(Serialize)]
pub struct Frame {
    pub us: u64,
    pub status: &'static str,
    pub progress: f64,
    pub inputs: BTreeMap<&'static str, f64>,
    pub joints: BTreeMap<&'static str, [f64; 3]>,
    pub knee_deg: [f64; 2],
    pub anchored: bool,
    pub hand_ik: [bool; 2],
}
impl Frame {
    pub fn new(us: u64) -> Self {
        Self {
            us,
            status: "calibrating",
            progress: 0.,
            inputs: BTreeMap::new(),
            joints: BTreeMap::new(),
            knee_deg: [0.; 2],
            anchored: false,
            hand_ik: [false; 2],
        }
    }
}

fn limit(base: Q, q: Q, max: f64) -> Q {
    let angle = base.angle_between(q);
    if angle > max {
        base.slerp(q, max / angle).normalize()
    } else {
        q
    }
}

// Analytic two-link arm. Clamp reach before constructing the elbow circle.
fn arm(start: V, goal: V, pole: V, a: f64, b: f64) -> (V, V) {
    let delta = goal - start;
    let axis = delta.try_normalize().unwrap_or(V::NEG_Y);
    let min = (a * a + b * b + 2. * a * b * 155_f64.to_radians().cos()).sqrt();
    let d = delta.length().clamp(min, a + b);
    let x = (a * a - b * b + d * d) / (2. * d);
    let normal = (pole - axis * pole.dot(axis))
        .try_normalize()
        .unwrap_or_else(|| axis.any_orthonormal_vector());
    let elbow = start + axis * x + normal * (a * a - x * x).max(0.).sqrt();
    (elbow, start + axis * d)
}

pub fn solve(frame: &mut Frame, rot: &[Option<Q>; 13], d: Dimensions, anchors: Anchors) {
    let hip = rot[0].or(rot[1]).unwrap_or(Q::IDENTITY);
    let chest = limit(hip, rot[1].unwrap_or(hip), 85_f64.to_radians());
    let head = limit(chest, rot[12].unwrap_or(chest), 90_f64.to_radians());
    let spine = hip.slerp(chest, 0.5).normalize() * V::Y * (d.spine * 0.5);
    let collar = spine + chest * V::Y * (d.spine * 0.5);
    let skull = collar + head * V::Y * d.neck;
    let mut floor = f64::INFINITY;
    let mut points = BTreeMap::from([
        ("pelvis", V::ZERO),
        ("spine", spine),
        ("chest", collar),
        ("head", skull),
    ]);
    for side in 0..2 {
        let sign = if side == 0 { -1. } else { 1. };
        let thigh = limit(hip, rot[2 + side].unwrap_or(hip), 145_f64.to_radians());
        let shin = rot[4 + side].unwrap_or(thigh);
        // Project lower leg onto the thigh's sagittal plane. Forward thigh pitch is positive.
        let down = thigh.conjugate() * (shin * V::NEG_Y);
        let bend = down.z.atan2(-down.y).clamp(0., 155_f64.to_radians());
        frame.knee_deg[side] = bend.to_degrees();
        let joint = hip * V::X * (sign * d.hips / 2.);
        let knee = joint + thigh * V::NEG_Y * d.thigh;
        let ankle = knee + (thigh * Q::from_rotation_x(-bend)) * V::NEG_Y * d.shin;
        let foot = rot[6 + side].unwrap_or(hip);
        let toe = ankle + foot * V::new(0., -d.ankle, -d.foot);
        floor = floor.min(ankle.y - d.ankle).min(toe.y);
        for (names, p) in [
            (["left_hip", "right_hip"], joint),
            (["left_knee", "right_knee"], knee),
            (["left_ankle", "right_ankle"], ankle),
            (["left_toe", "right_toe"], toe),
        ] {
            points.insert(names[side], p);
        }
    }
    let root = anchors
        .head
        .map_or(V::Y * (-floor), |v| V::from_array(v) - skull);
    frame.anchored = anchors.head.is_some();
    for p in points.values_mut() {
        *p += root;
    }
    for side in 0..2 {
        let sign = if side == 0 { -1. } else { 1. };
        let shoulder = root + collar + chest * V::X * (sign * d.shoulders / 2.);
        let upper = rot[8 + side].unwrap_or(chest);
        let lower = limit(upper, rot[10 + side].unwrap_or(upper), 155_f64.to_radians());
        let target = [anchors.left_hand, anchors.right_hand][side];
        frame.hand_ik[side] = target.is_some();
        let (elbow, hand) = if let Some(goal) = target {
            let pole = if rot[8 + side].is_some() {
                upper * V::NEG_Y
            } else {
                chest * V::new(sign * 0.35, -1., 0.45)
            };
            arm(shoulder, V::from_array(goal), pole, d.upper_arm, d.forearm)
        } else {
            let elbow = shoulder + upper * V::NEG_Y * d.upper_arm;
            (elbow, elbow + lower * V::NEG_Y * d.forearm)
        };
        points.insert(["left_shoulder", "right_shoulder"][side], shoulder);
        points.insert(["left_elbow", "right_elbow"][side], elbow);
        points.insert(["left_hand", "right_hand"][side], hand);
    }
    frame.joints = points
        .into_iter()
        .map(|(name, p)| (name, p.to_array()))
        .collect();
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn reachable_and_unreachable_targets() {
        for goal in [V::ZERO, V::Y * 0.4, V::new(0.25, 0.1, -0.2), V::X * 10.] {
            let (elbow, end) = arm(V::ZERO, goal, V::Y, 0.30, 0.27);
            assert!((elbow.length() - 0.30).abs() < 1e-9);
            assert!((elbow.distance(end) - 0.27).abs() < 1e-9);
            if (0.2..0.57).contains(&goal.length()) {
                assert!(end.distance(goal) < 1e-8);
            }
        }
    }
    #[test]
    fn squat_and_anchor() {
        let mut f = Frame::new(0);
        let mut q = [Some(Q::IDENTITY); 13];
        for i in 0..2 {
            q[2 + i] = Some(Q::from_rotation_x(std::f64::consts::FRAC_PI_4));
            q[4 + i] = Some(Q::from_rotation_x(-std::f64::consts::FRAC_PI_4));
        }
        solve(&mut f, &q, Dimensions::default(), Anchors::default());
        assert!((f.knee_deg[0] - 90.).abs() < 1e-8);
        assert!((f.joints["pelvis"][1] - (0.08 + 0.88 / 2_f64.sqrt())).abs() < 1e-8);
        assert!(f.joints["left_toe"][1].abs() < 1e-8);
        solve(
            &mut f,
            &q,
            Dimensions::default(),
            Anchors {
                head: Some([1., 1.5, 0.]),
                ..Default::default()
            },
        );
        assert_eq!(f.joints["head"], [1., 1.5, 0.]);
    }
}
