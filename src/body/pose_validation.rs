//! Fixed synthetic holdouts. Only the sensor inputs use quaternion arithmetic.
use super::*;

#[derive(Clone, Copy)]
struct Pose {
    name: &'static str,
    // Per side: outward heading offset, roll, thigh pitch, shin pitch, foot pitch.
    legs: [[f64; 5]; 2],
    // Known ground contact: side and whether the toe bears weight.
    support: (usize, bool),
    lean: [f64; 3], // pelvis, chest, head
}

const POSES: [Pose; 3] = [
    Pose {
        name: "high step",
        legs: [[24., -18., 106., -27., 19.], [-9., 6., 18., -13., 11.]],
        support: (1, false),
        lean: [-12., -31., 5.],
    },
    Pose {
        name: "toe supported lunge",
        legs: [[31., -13., 41., -18., -26.], [-18., 23., 91., -51., 7.]],
        support: (0, true),
        lean: [-20., -54., -6.],
    },
    Pose {
        name: "deep crouch",
        legs: [[42., -28., 89., -65., 12.], [-34., 21., 68., -54., -17.]],
        support: (1, true),
        lean: [-35., -63., -14.],
    },
];

const BODIES: [Dimensions; 3] = [
    Dimensions {
        hips: 0.22,
        shoulders: 0.34,
        spine: 0.56,
        neck: 0.18,
        thigh: 0.35,
        shin: 0.39,
        upper_arm: 0.26,
        forearm: 0.23,
        ankle: 0.065,
        foot: 0.15,
    },
    Dimensions {
        hips: 0.32,
        shoulders: 0.46,
        spine: 0.48,
        neck: 0.24,
        thigh: 0.54,
        shin: 0.47,
        upper_arm: 0.36,
        forearm: 0.31,
        ankle: 0.10,
        foot: 0.22,
    },
    Dimensions {
        hips: 0.29,
        shoulders: 0.41,
        spine: 0.61,
        neck: 0.20,
        thigh: 0.43,
        shin: 0.49,
        upper_arm: 0.32,
        forearm: 0.29,
        ankle: 0.085,
        foot: 0.19,
    },
];

// Cartesian rotation of a local (0, -down, -forward) displacement:
// pitch in YZ, roll in XY, then heading in XZ.
fn offset(yaw: f64, roll: f64, pitch: f64, down: f64, forward: f64) -> V {
    let (s, c) = pitch.to_radians().sin_cos();
    let y = forward * s - down * c;
    let z = -down * s - forward * c;
    let (s, c) = roll.to_radians().sin_cos();
    let (x, y) = (-y * s, y * c);
    let (s, c) = yaw.to_radians().sin_cos();
    V::new(x * c + z * s, y, z * c - x * s)
}

fn sensor(yaw: f64, roll: f64, pitch: f64) -> Q {
    Q::from_rotation_y(yaw.to_radians())
        * Q::from_rotation_z(roll.to_radians())
        * Q::from_rotation_x(pitch.to_radians())
}

struct Fixture {
    inputs: [Option<Q>; 13],
    points: BTreeMap<&'static str, V>,
}

fn fixture(pose: Pose, d: Dimensions, yaw: f64) -> Fixture {
    let [hip, chest, head] = pose.lean;
    let mut inputs = [None; 13];
    inputs[0] = Some(-sensor(yaw, 0., hip));
    inputs[1] = Some(sensor(yaw, 0., chest));
    inputs[12] = Some(sensor(yaw, 0., head));

    // The torso pitches share a heading, so their midpoint is an arithmetic mean.
    let spine = offset(yaw, 0., (hip + chest) / 2., -d.spine / 2., 0.);
    let collar = spine + offset(yaw, 0., chest, -d.spine / 2., 0.);
    let mut points = BTreeMap::from([
        ("pelvis", V::ZERO),
        ("spine", spine),
        ("chest", collar),
        ("head", collar + offset(yaw, 0., head, -d.neck, 0.)),
    ]);
    let (s, c) = yaw.to_radians().sin_cos();
    for i in 0..2 {
        let half_width = V::new(c, 0., -s) * [-0.5, 0.5][i];
        let [turn, roll, thigh, shin, foot] = pose.legs[i];
        let heading = yaw + turn;
        inputs[2 + i] = Some(sensor(heading, roll, thigh));
        inputs[4 + i] = Some(-sensor(heading, roll, shin));
        inputs[6 + i] = Some(sensor(heading, 0., foot));
        let socket = half_width * d.hips;
        let knee = socket + offset(heading, roll, thigh, d.thigh, 0.);
        let ankle = knee + offset(heading, roll, shin, d.shin, 0.);
        let toe = ankle + offset(heading, 0., foot, d.ankle, d.foot);
        let [spread, upper, lower] = [[-38., -21., 87.], [27., 64., 131.]][i];
        inputs[8 + i] = Some(sensor(yaw, spread, upper));
        inputs[10 + i] = Some(sensor(yaw, spread, lower));
        let shoulder = collar + half_width * d.shoulders;
        let elbow = shoulder + offset(yaw, spread, upper, d.upper_arm, 0.);
        let hand = elbow + offset(yaw, spread, lower, d.forearm, 0.);
        points.extend([
            (["left_hip", "right_hip"][i], socket),
            (["left_knee", "right_knee"][i], knee),
            (["left_ankle", "right_ankle"][i], ankle),
            (["left_toe", "right_toe"][i], toe),
            (["left_shoulder", "right_shoulder"][i], shoulder),
            (["left_elbow", "right_elbow"][i], elbow),
            (["left_hand", "right_hand"][i], hand),
        ]);
    }
    let (side, toe_contact) = pose.support;
    let ground = if toe_contact {
        points[["left_toe", "right_toe"][side]].y
    } else {
        points[["left_ankle", "right_ankle"][side]].y - d.ankle
    };
    for p in points.values_mut() {
        p.y -= ground;
    }
    Fixture { inputs, points }
}

#[test]
fn asymmetric_floor_and_tracked_targets() {
    for pose in POSES {
        for (body, d) in BODIES.into_iter().enumerate() {
            d.validate().unwrap();
            for yaw in [-179., 37., 183.] {
                let Fixture { inputs, points } = fixture(pose, d, yaw);
                for anchored in [false, true] {
                    let shift = if anchored {
                        V::new(1.2, 0.23, -0.7)
                    } else {
                        V::ZERO
                    };
                    let target = |name: &str| anchored.then(|| (points[name] + shift).to_array());
                    let anchors = Anchors {
                        head: target("head"),
                        left_hand: target("left_hand"),
                        right_hand: target("right_hand"),
                        ..Default::default()
                    };
                    let mut f = Frame::new(0);
                    solve(&mut f, &inputs, d, anchors);
                    let case = format!("{} body={body} yaw={yaw} anchored={anchored}", pose.name);
                    assert_eq!(f.anchored, anchored);
                    assert_eq!(f.hand_ik, [anchored; 2]);
                    assert_eq!(f.joints.len(), 18);
                    for (&name, &p) in &points {
                        let error = V::from_array(f.joints[name]).distance(p + shift);
                        assert!(error < 1e-9, "{case} {name}: {error} m");
                    }
                    for (i, [_, _, thigh, shin, _]) in pose.legs.into_iter().enumerate() {
                        let error = (f.knee_deg[i] - (thigh - shin)).abs();
                        assert!(error < 1e-8, "{case} knee {i}: {error} degrees");
                        let ankle = f.joints[["left_ankle", "right_ankle"][i]][1];
                        let toe = f.joints[["left_toe", "right_toe"][i]][1];
                        assert!(
                            ankle - d.ankle >= shift.y - 1e-9 && toe >= shift.y - 1e-9,
                            "{case}"
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn accurate_head_anchor_cannot_correct_short_shins() {
    let mut d = BODIES[1];
    let Fixture { inputs, points } = fixture(POSES[0], d, -179.);
    let anchors = Anchors {
        head: Some(points["head"].to_array()),
        ..Default::default()
    };
    d.shin -= 0.04;
    let mut f = Frame::new(0);
    solve(&mut f, &inputs, d, anchors);
    for name in ["head", "pelvis", "left_knee", "right_knee"] {
        assert!(V::from_array(f.joints[name]).distance(points[name]) < 1e-9);
    }
    for name in ["left_ankle", "right_ankle", "left_toe", "right_toe"] {
        let error = V::from_array(f.joints[name]).distance(points[name]);
        assert!((error - 0.04).abs() < 1e-9, "{name}: {error} m");
    }
    assert!(f.joints["right_ankle"][1] - d.ankle > 0.035);
}

#[test]
fn missing_foot_pitch_and_low_head_anchor_bias_floor_height() {
    let d = BODIES[0];
    let Fixture { mut inputs, points } = fixture(POSES[1], d, 37.);
    inputs[6..].fill(None);
    let mut f = Frame::new(0);
    solve(&mut f, &inputs, d, Anchors::default());
    // Without foot data the solver places the ankle at nominal height.
    let missing_lift = points["left_ankle"].y - d.ankle;
    assert!(missing_lift > 0.05);
    assert!((points["pelvis"].y - f.joints["pelvis"][1] - missing_lift).abs() < 1e-9);
    assert_eq!(f.segments["left_foot"].source, "inferred");

    // Supply head orientation to isolate the effect of position bias.
    inputs[12] = Some(sensor(37., 0., POSES[1].lean[2]));
    let bias = V::new(-0.4, -0.12, 0.9);
    let anchors = Anchors {
        head: Some((points["head"] + bias).to_array()),
        ..Default::default()
    };
    solve(&mut f, &inputs, d, anchors);
    for name in ["head", "pelvis", "left_ankle", "right_ankle"] {
        assert!(V::from_array(f.joints[name]).distance(points[name] + bias) < 1e-9);
    }
    assert!(f.joints["left_toe"][1] < -0.05);
}
