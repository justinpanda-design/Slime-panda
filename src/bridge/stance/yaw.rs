//! Offline comparison only. A knee hinge can reveal disagreement between
//! IMUs, but common heading drift and the source of an error are ambiguous.
use super::{Q, V, noise};
use crate::body::{self, Anchors, Dimensions, Frame};
use serde::Serialize;

#[derive(Debug, Default, PartialEq, Serialize)]
pub(super) struct Comparison {
    opposite: Errors,
    noisy_opposite: Errors,
    thigh_only: Errors,
    turned_leg: Errors,
    shin_only: Errors,
    common: Errors,
    twist: Errors,
    vertical_shin: Errors,
}

#[derive(Debug, Default, PartialEq, Serialize)]
struct Errors {
    ticks: u32,
    accepted: u32,
    current_rms_mm: f64,
    midpoint_rms_mm: f64,
    guarded_rms_mm: f64,
    guarded_peak_mm: f64,
    preserve_thigh_rms_mm: f64,
}

// Signed horizontal heading from the thigh hinge axis to its shin counterpart.
fn difference(thigh: Q, shin: Q) -> Option<f64> {
    let horizontal = |q: Q| {
        let axis = q * V::X;
        V::new(axis.x, 0., axis.z)
    };
    let a = horizontal(thigh);
    let b = horizontal(shin);
    if a.length_squared() < 0.25 || b.length_squared() < 0.25 {
        return None;
    }
    Some(a.cross(b).y.atan2(a.dot(b)))
}

fn split(thigh: Q, shin: Q, angle: f64) -> (Q, Q) {
    let turn = Q::from_rotation_y(angle * 0.5);
    (turn * thigh, turn.conjugate() * shin)
}

// Confirm a heading discrepancy independently using the longitudinal
// direction of the shin. Twisting about the bone leaves that direction intact.
fn guarded(thigh: Q, shin: Q) -> Option<f64> {
    let angle = difference(thigh, shin)?;
    if !(1.0..=12.).contains(&angle.abs().to_degrees()) {
        return None;
    }
    let axis = thigh * V::X;
    let down = shin * V::NEG_Y;
    // A vertical shin gives no independent heading information.
    if axis.dot(V::Y.cross(down)).abs() < 0.2 {
        return None;
    }
    let before = axis.dot(down).abs();
    let after = axis.dot(Q::from_rotation_y(-angle) * down).abs();
    if before < 0.005 || after > before * 0.35 {
        return None;
    }
    Some(angle)
}

// Run the actual constrained leg solve and score relative to the hip,
// excluding torso translation, floor estimation and device offsets.
fn ankle(heading: Q, leg: (Q, Q)) -> V {
    let mut frame = Frame::new(0);
    let mut rot = [None; 13];
    rot[0] = Some(heading);
    rot[2] = Some(leg.0);
    rot[4] = Some(leg.1);
    body::solve(&mut frame, &rot, Dimensions::default(), Anchors::default());
    V::from_array(frame.joints["left_ankle"]) - V::from_array(frame.joints["left_hip"])
}

#[derive(Clone, Copy, Default)]
struct Trial {
    drift: [f64; 2],
    turn: f64,
    noisy: bool,
    twist: bool,
    vertical: bool,
}

fn trial(input: Trial) -> Errors {
    let mut report = Errors::default();
    for tick in 0..1000 {
        let t = tick as f64 / 999.;
        // Cross the ±180 degree heading boundary. The reference is analytic
        // forward kinematics and is unavailable to the corrections.
        let heading = Q::from_rotation_y((150. + 90. * t).to_radians());
        let leg = Q::from_rotation_y((input.turn * t).to_radians()) * heading;
        let bend = (5. * std::f64::consts::PI * t).sin().powi(2);
        let thigh = leg * Q::from_rotation_x((15. + 45. * bend).to_radians());
        let shin = leg
            * Q::from_rotation_x(if input.vertical {
                0.
            } else {
                (-15. - 20. * bend).to_radians()
            });
        let expected = (thigh * V::NEG_Y + shin * V::NEG_Y) * 0.44;
        let mut measured = [thigh, shin];
        if input.twist {
            measured[1] *= Q::from_rotation_y((8. * bend).to_radians());
        }
        for (i, q) in measured.iter_mut().enumerate() {
            *q = Q::from_rotation_y((input.drift[i] * t).to_radians()) * *q;
            if input.noisy {
                *q *= noise(18_000 + tick, i);
            }
        }
        let [a, b] = measured;
        let raw = (a, b);
        let mid = split(a, b, difference(a, b).unwrap_or(0.));
        let candidate = guarded(a, b);
        let error = |leg| ankle(heading, leg).distance(expected) * 1000.;
        let guarded_error = error(candidate.map_or(raw, |angle| split(a, b, angle)));
        let preserve = candidate.map_or(raw, |angle| (a, Q::from_rotation_y(-angle) * b));
        report.preserve_thigh_rms_mm += error(preserve).powi(2);
        report.current_rms_mm += error(raw).powi(2);
        report.midpoint_rms_mm += error(mid).powi(2);
        report.guarded_rms_mm += guarded_error.powi(2);
        report.guarded_peak_mm = report.guarded_peak_mm.max(guarded_error);
        report.accepted += u32::from(candidate.is_some());
        report.ticks += 1;
    }
    for sum in [
        &mut report.current_rms_mm,
        &mut report.midpoint_rms_mm,
        &mut report.guarded_rms_mm,
        &mut report.preserve_thigh_rms_mm,
    ] {
        *sum = (*sum / f64::from(report.ticks)).sqrt();
    }
    report
}

pub(super) fn compare() -> Comparison {
    let opposite = Trial {
        drift: [5., -3.],
        ..Default::default()
    };
    Comparison {
        opposite: trial(opposite),
        noisy_opposite: trial(Trial {
            noisy: true,
            ..opposite
        }),
        thigh_only: trial(Trial {
            drift: [6., 0.],
            ..Default::default()
        }),
        // Same observed orientations as thigh_only. Here the leg really
        // turns 6 degrees and a shin bias cancels the entire turn.
        turned_leg: trial(Trial {
            turn: 6.,
            drift: [0., -6.],
            ..Default::default()
        }),
        shin_only: trial(Trial {
            drift: [0., 6.],
            ..Default::default()
        }),
        common: trial(Trial {
            drift: [5., 5.],
            ..Default::default()
        }),
        twist: trial(Trial {
            twist: true,
            ..Default::default()
        }),
        vertical_shin: trial(Trial {
            vertical: true,
            ..opposite
        }),
    }
}

#[test]
fn distinguish_twist_and_report_ambiguous_cases() {
    let r = compare();
    println!("{r:#?}");
    for case in [&r.twist, &r.vertical_shin, &r.common] {
        assert_eq!(case.accepted, 0);
        assert_eq!(case.guarded_rms_mm, case.current_rms_mm);
    }
    assert!(r.twist.midpoint_rms_mm > 1.);
    for case in [&r.opposite, &r.noisy_opposite, &r.thigh_only] {
        assert!(case.guarded_rms_mm < case.current_rms_mm);
    }
    // Equal splitting is a hypothesis, not a safe automatic calibration.
    for case in [&r.shin_only, &r.turned_leg] {
        assert!(case.guarded_rms_mm > case.current_rms_mm);
        assert!(case.preserve_thigh_rms_mm < case.current_rms_mm);
    }
    assert_eq!(r.thigh_only.accepted, r.turned_leg.accepted);
    assert!(r.thigh_only.preserve_thigh_rms_mm > r.thigh_only.guarded_rms_mm);
}

#[test]
fn heading_wrap_and_singular_axes() {
    let a = Q::from_rotation_y(179_f64.to_radians());
    let b = Q::from_rotation_y(-179_f64.to_radians());
    assert!((difference(a, -b).unwrap().to_degrees() - 2.).abs() < 1e-8);
    assert!(difference(Q::from_rotation_z(std::f64::consts::FRAC_PI_2), b).is_none());
}
