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

#[derive(Deserialize, Serialize, Clone, Copy)]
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
    /// Optional headset heading in radians about +Y. Needed by `--still-bias`.
    pub head_yaw: Option<f64>,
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
// Parent indices in ROLES order. The hip is relative to the solver world.
const PARENTS: [Option<usize>; 13] = [
    None,
    Some(0),
    Some(0),
    Some(0),
    Some(2),
    Some(3),
    Some(4),
    Some(5),
    Some(1),
    Some(1),
    Some(8),
    Some(9),
    Some(1),
];

#[derive(Serialize)]
pub struct Segment {
    parent: Option<&'static str>,
    pub(crate) world_xyzw: [f64; 4],
    local_xyzw: [f64; 4],
    source: &'static str,
}

#[derive(Serialize)]
pub struct Frame {
    pub us: u64,
    pub status: &'static str,
    pub progress: f64,
    pub inputs: BTreeMap<&'static str, f64>,
    #[serde(skip_serializing_if = "BTreeMap::is_empty")]
    pub input_issues: BTreeMap<&'static str, &'static str>,
    pub joints: BTreeMap<&'static str, [f64; 3]>,
    pub segments: BTreeMap<&'static str, Segment>,
    pub input_age_us: BTreeMap<&'static str, u64>,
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
            input_issues: BTreeMap::new(),
            joints: BTreeMap::new(),
            segments: BTreeMap::new(),
            input_age_us: BTreeMap::new(),
            knee_deg: [0.; 2],
            anchored: false,
            hand_ik: [false; 2],
        }
    }
}

// A point target cannot determine twist. Retain the prior twist and swing
// the segment's down axis onto the solved limb, including opposite directions.
fn aim(prior: Q, limb: V) -> Q {
    let from = prior * V::NEG_Y;
    let to = limb.normalize();
    let axis = from.cross(to);
    let swing = if axis.length_squared() > 1e-24 {
        Q::from_axis_angle(axis.normalize(), axis.length().atan2(from.dot(to)))
    } else if from.dot(to) < 0. {
        Q::from_axis_angle(prior * V::X, std::f64::consts::PI)
    } else {
        Q::IDENTITY
    };
    (swing * prior).normalize()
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

// Project onto the closest point of the permitted circular arc. Clamping
// signed atan2 directly sends -179° to extension, while +179° folds the leg.
pub(crate) fn knee_bend(down: V) -> f64 {
    const MAX: f64 = 155_f64.to_radians();
    if down.y.hypot(down.z) < 1e-8 {
        return 0.;
    }
    let angle = down.z.atan2(-down.y);
    if angle < MAX * 0.5 - std::f64::consts::PI {
        MAX
    } else {
        angle.clamp(0., MAX)
    }
}

// Without a foot IMU, retain pelvis heading but keep the sole level.
// The twist about Y is undefined for a fully inverted pelvis; use its
// projected forward direction in that case.
fn level_foot(hip: Q) -> Q {
    let norm = hip.y.hypot(hip.w);
    if norm > 1e-6 {
        Q::from_xyzw(0., hip.y / norm, 0., hip.w / norm)
    } else {
        let forward = hip * V::NEG_Z;
        Q::from_rotation_y((-forward.x).atan2(-forward.z))
    }
}

pub fn solve(frame: &mut Frame, rot: &[Option<Q>; 13], d: Dimensions, anchors: Anchors) {
    let hip = rot[0].or(rot[1]).unwrap_or(Q::IDENTITY);
    let chest = limit(hip, rot[1].unwrap_or(hip), 85_f64.to_radians());
    let head = limit(chest, rot[12].unwrap_or(chest), 90_f64.to_radians());
    let mut world = [Q::IDENTITY; 13];
    world[0] = hip;
    world[1] = chest;
    world[12] = head;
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
        let bend = knee_bend(down);
        frame.knee_deg[side] = bend.to_degrees();
        let joint = hip * V::X * (sign * d.hips / 2.);
        let knee = joint + thigh * V::NEG_Y * d.thigh;
        let constrained = (thigh * Q::from_rotation_x(-bend)).normalize();
        let ankle = knee + constrained * V::NEG_Y * d.shin;
        let foot = rot[6 + side].unwrap_or_else(|| level_foot(hip));
        world[2 + side] = thigh;
        world[4 + side] = constrained;
        world[6 + side] = foot;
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
        world[8 + side] = if target.is_some() {
            aim(upper, elbow - shoulder)
        } else {
            upper
        };
        world[10 + side] = if target.is_some() {
            aim(lower, hand - elbow)
        } else {
            lower
        };
    }
    for (i, &name) in ROLES.iter().enumerate() {
        let parent = PARENTS[i];
        let local = parent.map_or(world[i], |p| world[p].conjugate() * world[i]);
        let source = if (8..12).contains(&i) && frame.hand_ik[i % 2] {
            "ik"
        } else if rot[i].is_some() {
            "sensor"
        } else {
            "inferred"
        };
        frame.segments.insert(
            name,
            Segment {
                parent: parent.map(|p| ROLES[p]),
                world_xyzw: world[i].to_array(),
                local_xyzw: local.normalize().to_array(),
                source,
            },
        );
    }
    frame.joints = points
        .into_iter()
        .map(|(name, p)| (name, p.to_array()))
        .collect();
}

#[cfg(test)]
mod pose_validation;

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn knee_projection_uses_nearest_arc_endpoint() {
        assert_eq!(knee_bend(V::X), 0.);
        for degrees in -1800i32..=1800 {
            let down = Q::from_rotation_x(-(degrees as f64 / 10.).to_radians()) * V::NEG_Y;
            let bend = knee_bend(down);
            let max = 155_f64.to_radians();
            assert!((0.0..=max).contains(&bend));
            let cost = |a: f64| down.distance(Q::from_rotation_x(-a) * V::NEG_Y);
            assert!(cost(bend) <= cost(0.).min(cost(max)) + 1e-10);
            if degrees.abs() >= 1790 {
                assert_eq!(bend, max);
            }
        }
    }
    #[test]
    fn pelvic_lean_does_not_move_the_floor_in_sitting_and_crouching() {
        for (thigh, shin, lean) in [(90., 0., -20.), (65., -45., -30.), (0., 0., 15.)] {
            for yaw in [-3.1, 0., 1.8] {
                let heading = Q::from_rotation_y(yaw);
                let pitch = |degrees: f64| heading * Q::from_rotation_x(degrees.to_radians());
                let mut rot = [None; 13];
                rot[0] = Some(-pitch(lean));
                rot[1] = Some(pitch(lean));
                rot[2..4].fill(Some(pitch(thigh)));
                rot[4..6].fill(Some(pitch(shin)));
                let mut f = Frame::new(0);
                let d = Dimensions::default();
                solve(&mut f, &rot, d, Anchors::default());
                let expected =
                    d.ankle + d.thigh * thigh.to_radians().cos() + d.shin * shin.to_radians().cos();
                assert!((f.joints["pelvis"][1] - expected).abs() < 1e-9);
                for side in ["left", "right"] {
                    assert!(f.joints[format!("{side}_toe").as_str()][1].abs() < 1e-9);
                    let foot = &f.segments[format!("{side}_foot").as_str()];
                    assert_eq!(foot.source, "inferred");
                    assert!(Q::from_array(foot.world_xyzw).angle_between(heading) < 1e-6);
                }
                rot[6] = Some(pitch(25.));
                solve(&mut f, &rot, d, Anchors::default());
                assert_eq!(f.segments["left_foot"].source, "sensor");
                assert!(
                    Q::from_array(f.segments["left_foot"].world_xyzw).angle_between(pitch(25.))
                        < 1e-6
                );
            }
        }
        assert!(level_foot(Q::from_rotation_x(std::f64::consts::PI)).is_normalized());
    }
    #[test]
    fn segment_rotations_reconstruct_constrained_pose() {
        let d = Dimensions::default();
        use std::f64::consts::{FRAC_PI_2, PI};
        for yaw in [0., FRAC_PI_2, -FRAC_PI_2, PI] {
            let mut frame = Frame::new(0);
            let mut q = [None; 13];
            let hip = Q::from_rotation_y(yaw);
            q[0] = Some(-hip);
            q[1] = Some(hip * Q::from_rotation_z(0.3));
            q[2] = Some(hip * Q::from_rotation_x(0.8));
            q[4] = Some(hip * Q::from_rotation_x(-0.7) * Q::from_rotation_z(0.2));
            let targets = Anchors {
                left_hand: Some([-0.2, 1.35, -0.3]),
                right_hand: Some([0., 3., 0.]),
                ..Default::default()
            };
            solve(&mut frame, &q, d, targets);
            assert_eq!(frame.segments.len(), 13);
            let world = |role: &str| Q::from_array(frame.segments[role].world_xyzw);
            for (role, s) in &frame.segments {
                let parent = s.parent.map_or(Q::IDENTITY, world);
                assert!(world(role).is_normalized());
                assert!((parent * Q::from_array(s.local_xyzw)).angle_between(world(role)) < 1e-6);
            }
            assert_eq!(frame.segments["left_foot"].source, "inferred");
            assert_eq!(frame.segments["left_shin"].source, "sensor");
            assert_eq!(frame.segments["right_forearm"].source, "ik");
            let point = |name: &str| V::from_array(frame.joints[name]);
            for (role, a, b, length) in [
                ("left_shin", "left_knee", "left_ankle", d.shin),
                ("left_upper_arm", "left_shoulder", "left_elbow", d.upper_arm),
                ("left_forearm", "left_elbow", "left_hand", d.forearm),
                ("right_forearm", "right_elbow", "right_hand", d.forearm),
            ] {
                let predicted = point(a) + world(role) * V::NEG_Y * length;
                assert!(predicted.distance(point(b)) < 1e-8);
            }
        }
        assert!((aim(Q::IDENTITY, V::Y) * V::NEG_Y).distance(V::Y) < 1e-9);
    }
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
