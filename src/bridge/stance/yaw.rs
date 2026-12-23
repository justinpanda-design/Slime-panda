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
    biased_reference: Errors,
    shifted_reference: Errors,
    reference_outage: Errors,
    held_out: HeldOut,
}

#[derive(Debug, Default, PartialEq, Serialize)]
struct HeldOut {
    true_turn: Errors,
    shifted_during_turn: Errors,
    slow_slip: Errors,
    imu_step: Errors,
    drift_across_gap: Errors,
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
    referenced_rms_mm: f64,
    aligned_reference_rms_mm: f64,
    gated_reference_rms_mm: f64,
    gated_peak_mm: f64,
    gated_rejections: u32,
    gated_fallback_ticks: u32,
    reference_updates: u32,
    reference_fallback_ticks: u32,
}

// Independent, time-matched observations of the thigh hinge axis, distinct
// from the headset. Synthetic only. Do not use the body turn as a substitute.
#[derive(Default)]
struct HeadingReference {
    last: Option<(u64, f64)>,
}

impl HeadingReference {
    fn correct(&mut self, tick: u64, thigh: Q, reference: Option<Q>) -> (Q, bool, bool) {
        if self
            .last
            .is_some_and(|(at, _)| tick < at || tick - at >= 30)
        {
            self.last = None;
        }
        let observation = reference
            .and_then(|axis| difference(thigh, axis))
            .filter(|delta| delta.abs() <= 12_f64.to_radians());
        if let Some(delta) = observation {
            let filtered = self
                .last
                .map_or(delta, |(_, prior)| prior + 0.25 * (delta - prior));
            self.last = Some((tick, filtered));
        }
        let corrected = self
            .last
            .map_or(thigh, |(_, angle)| Q::from_rotation_y(angle) * thigh);
        (corrected, observation.is_some(), self.last.is_none())
    }
}

// Preserve a consistency check even after the applied correction expires:
// a persistent step must not become trusted simply by waiting 30 ticks.
#[derive(Default)]
struct GatedReference {
    filter: HeadingReference,
    trusted: f64,
}

impl GatedReference {
    fn correct(&mut self, tick: u64, thigh: Q, cue: Option<Q>) -> (Q, bool, bool) {
        let consistent = cue.filter(|&axis| {
            difference(thigh, axis)
                .is_some_and(|delta| (delta - self.trusted).abs() <= 2_f64.to_radians())
        });
        let (corrected, updated, fallback) = self.filter.correct(tick, thigh, consistent);
        if let Some((_, filtered)) = self.filter.last {
            self.trusted = filtered;
        }
        (corrected, cue.is_some() && !updated, fallback)
    }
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
    reference_bias_deg: f64,
    shift_deg: f64,
    event_tick: Option<u64>,
    slip_ticks: u64,
    imu_step_deg: f64,
    pivot: bool,
    outage: bool,
}

fn trial(input: Trial) -> Errors {
    let mut report = Errors::default();
    let mut reference = HeadingReference::default();
    let mut aligned = HeadingReference::default();
    let mut gated = GatedReference::default();
    let event = input.event_tick.unwrap_or(500);
    let observe = |axis: Q, tick: f64| {
        let frequency = if input.pivot { 0.23 } else { 0.17 };
        let jitter = 0.4 * (tick * frequency).sin();
        let progress = ((tick - event as f64 + 1.) / input.slip_ticks.max(1) as f64).clamp(0., 1.);
        let shift = input.shift_deg * progress;
        Q::from_rotation_y((input.reference_bias_deg + shift + jitter).to_radians()) * axis
    };
    // Ten paired neutral samples preceding the trial. Assume that the IMU
    // has already been aligned and has not yet accumulated heading drift.
    let neutral = Q::from_rotation_y(150_f64.to_radians());
    let offset = (1..=10)
        .map(|i| difference(neutral, observe(neutral, -10. * f64::from(i))).unwrap())
        .sum::<f64>()
        / 10.;
    for tick in 0..1000 {
        let t = tick as f64 / 999.;
        // Cross the ±180 degree heading boundary. The reference is analytic
        // forward kinematics and is unavailable to the corrections.
        let heading = Q::from_rotation_y((150. + 90. * t).to_radians());
        // A genuine turn relative to the hip, shared by both bones and cue.
        let pivot = if input.pivot {
            35. * (std::f64::consts::PI * ((t - 0.25) / 0.4).clamp(0., 1.))
                .sin()
                .powi(2)
        } else {
            0.
        };
        let leg = Q::from_rotation_y((input.turn * t + pivot).to_radians()) * heading;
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
            let step = if tick >= event {
                input.imu_step_deg
            } else {
                0.
            };
            *q = Q::from_rotation_y((input.drift[i] * t + step).to_radians()) * *q;
            if input.noisy {
                let start = if input.pivot { 27_000 } else { 18_000 };
                *q *= noise(start + tick, i);
            }
        }
        let [a, b] = measured;
        let raw = (a, b);
        let mid = split(a, b, difference(a, b).unwrap_or(0.));
        let candidate = guarded(a, b);
        let error = |leg| ankle(heading, leg).distance(expected) * 1000.;
        // One observation every ten ticks. The sensor is assumed to measure
        // world heading independently, with bounded error and no known drift.
        let cue = (tick % 10 == 0 && !(input.outage && (400..600).contains(&tick)))
            .then(|| observe(leg, tick as f64));
        let paired = cue.map(|q| Q::from_rotation_y(-offset) * q);
        let (adjusted, _, _) = aligned.correct(tick, a, paired);
        report.aligned_reference_rms_mm += error((adjusted, b)).powi(2);
        let (checked, rejected, expired) = gated.correct(tick, a, paired);
        let checked_error = error((checked, b));
        report.gated_reference_rms_mm += checked_error.powi(2);
        report.gated_peak_mm = report.gated_peak_mm.max(checked_error);
        report.gated_rejections += u32::from(rejected);
        report.gated_fallback_ticks += u32::from(expired);
        let (corrected, updated, fallback) = reference.correct(tick, a, cue);
        report.reference_updates += u32::from(updated);
        report.reference_fallback_ticks += u32::from(fallback);
        report.referenced_rms_mm += error((corrected, b)).powi(2);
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
        &mut report.referenced_rms_mm,
        &mut report.aligned_reference_rms_mm,
        &mut report.gated_reference_rms_mm,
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
    let pivot = Trial {
        pivot: true,
        noisy: true,
        reference_bias_deg: -3.,
        event_tick: Some(367),
        ..Default::default()
    };
    Comparison {
        held_out: HeldOut {
            true_turn: trial(pivot),
            shifted_during_turn: trial(Trial {
                shift_deg: -5.,
                ..pivot
            }),
            slow_slip: trial(Trial {
                shift_deg: -5.,
                slip_ticks: 400,
                ..pivot
            }),
            imu_step: trial(Trial {
                imu_step_deg: 5.,
                ..pivot
            }),
            drift_across_gap: trial(Trial {
                drift: [10., 10.],
                outage: true,
                ..pivot
            }),
        },
        shifted_reference: trial(Trial {
            shift_deg: 4.,
            ..Default::default()
        }),
        biased_reference: trial(Trial {
            reference_bias_deg: 4.,
            ..Default::default()
        }),
        reference_outage: trial(Trial {
            outage: true,
            ..opposite
        }),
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
    for case in [&r.opposite, &r.thigh_only, &r.common, &r.vertical_shin] {
        assert_eq!(case.reference_updates, 100);
        assert!(case.referenced_rms_mm < case.current_rms_mm * 0.25);
    }
    assert!(r.turned_leg.referenced_rms_mm < r.turned_leg.guarded_rms_mm);
    assert_eq!(r.reference_outage.reference_fallback_ticks, 180);
    assert!(r.biased_reference.aligned_reference_rms_mm < 0.2);
    assert!(r.shifted_reference.aligned_reference_rms_mm > 3.);
    assert!(r.shifted_reference.gated_peak_mm < 0.2);
    assert_eq!(r.shifted_reference.gated_rejections, 50);
    assert_eq!(r.shifted_reference.gated_fallback_ticks, 480);
    for case in [
        &r.common,
        &r.noisy_opposite,
        &r.reference_outage,
        &r.biased_reference,
    ] {
        assert_eq!(case.gated_rejections, 0);
        assert_eq!(case.gated_reference_rms_mm, case.aligned_reference_rms_mm);
    }
    assert!(r.biased_reference.referenced_rms_mm > r.biased_reference.current_rms_mm + 1.);
}

#[test]
fn held_out_motion_and_gate_failures() {
    let h = compare().held_out;
    let turn = h.true_turn;
    assert_eq!(turn.gated_rejections, 0);
    assert!(turn.gated_reference_rms_mm < turn.current_rms_mm + 0.1);
    let shifted = h.shifted_during_turn;
    assert_eq!(shifted.gated_rejections, 63);
    assert_eq!(shifted.gated_fallback_ticks, 610);
    assert!(shifted.gated_reference_rms_mm < shifted.aligned_reference_rms_mm * 0.6);
    assert!(shifted.gated_reference_rms_mm < shifted.current_rms_mm + 0.1);

    // Opposite steps in the cue and IMUs give the same relative discrepancy.
    assert_eq!(h.imu_step.gated_rejections, shifted.gated_rejections);
    for case in [h.imu_step, h.drift_across_gap] {
        assert!(case.gated_fallback_ticks > 500);
        assert!(case.gated_reference_rms_mm > case.aligned_reference_rms_mm + 2.);
    }
    assert_eq!(h.slow_slip.gated_rejections, 0);
    assert!(h.slow_slip.gated_reference_rms_mm > h.slow_slip.current_rms_mm + 1.);
}

#[test]
fn gate_recovers_only_when_consistent_after_expiry() {
    let mut gate = GatedReference::default();
    let q = Q::IDENTITY;
    let good = Some(Q::from_rotation_y(0.02));
    let bad = Some(Q::from_rotation_y(0.1));
    let first = gate.correct(0, q, good);
    assert_eq!(gate.correct(20, q, bad), (first.0, true, false));
    assert_eq!(gate.correct(30, q, bad), (q, true, true));
    assert_eq!(gate.correct(40, q, None), (q, false, true));
    assert_eq!(gate.correct(50, q, good), first);
}

#[test]
fn reference_rejects_outliers_and_expires() {
    let mut reference = HeadingReference::default();
    let q = Q::IDENTITY;
    let first = reference.correct(0, q, Some(Q::from_rotation_y(0.1)));
    assert!(first.1 && !first.2);
    let rejected = reference.correct(10, q, Some(Q::from_rotation_y(1.)));
    assert!(!rejected.1 && !rejected.2);
    assert_eq!(first.0, rejected.0);
    assert_eq!(reference.correct(30, q, None), (q, false, true));
}

#[test]
fn heading_wrap_and_singular_axes() {
    let a = Q::from_rotation_y(179_f64.to_radians());
    let b = Q::from_rotation_y(-179_f64.to_radians());
    assert!((difference(a, -b).unwrap().to_degrees() - 2.).abs() < 1e-8);
    assert!(difference(Q::from_rotation_z(std::f64::consts::FRAC_PI_2), b).is_none());
}
