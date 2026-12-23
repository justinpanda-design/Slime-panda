//! Compare two externally marked holds, independently of the motion scores.
use super::*;

mod trials;

const SAMPLES: usize = (NEUTRAL_US / 10_000) as usize + 1;
const LIMIT_DEG: f64 = 5.;

struct Hold {
    confirmed: bool,
    frames: [[Option<Q>; 6]; SAMPLES],
}

impl Hold {
    fn usable(&self) -> bool {
        if !self.confirmed {
            return false;
        }
        let mut sensors: [Motion; 6] = std::array::from_fn(|_| Motion::default());
        for (n, frame) in self.frames.iter().enumerate() {
            let us = n as u64 * 10_000;
            for (sensor, sample) in sensors.iter_mut().zip(frame) {
                if !sample.is_some_and(|q| q.is_normalized() && sensor.calibrate(us, q, us)) {
                    return false;
                }
            }
        }
        sensors.iter().all(Motion::ready)
    }
}

// Median angular change for each pair of boards.
// A shared world rotation cancels within each frame.
struct Changes([[f64; 6]; 6]);

impl Changes {
    fn hip(&self) -> [f64; 5] {
        std::array::from_fn(|i| self.0[0][i + 1])
    }

    fn peers(&self) -> [f64; 6] {
        self.0.map(|mut row| {
            row.sort_unstable_by(f64::total_cmp);
            row[3] // Skip the zero self-distance, then take the third of five.
        })
    }
}

fn changes(first: &Hold, second: &Hold) -> Option<Changes> {
    if !first.usable() || !second.usable() {
        return None;
    }
    let mut pairs = [[0.; 6]; 6];
    for i in 0..6 {
        for j in i + 1..6 {
            let relative =
                |frame: &[Option<Q>; 6]| frame[i].unwrap().conjugate() * frame[j].unwrap();
            let mut angles: [f64; SAMPLES] = std::array::from_fn(|n| {
                relative(&first.frames[n])
                    .angle_between(relative(&second.frames[n]))
                    .to_degrees()
            });
            angles.sort_unstable_by(f64::total_cmp);
            pairs[i][j] = angles[SAMPLES / 2];
            pairs[j][i] = pairs[i][j];
        }
    }
    Some(Changes(pairs))
}

fn compare(first: &Hold, second: &Hold) -> Option<[f64; 5]> {
    changes(first, second).map(|c| c.hip())
}

fn hold(case: Case, start: u64, pose: [Q; 6]) -> Hold {
    Hold {
        confirmed: true,
        frames: std::array::from_fn(|n| {
            std::array::from_fn(|i| Some(reading(case, i, start + n as u64, pose[i])))
        }),
    }
}

const REST: [Q; 6] = [Q::IDENTITY; 6];
const RETURN: u64 = 260;

#[test]
fn repeat_exposes_bent_calibration_and_persistent_slip() {
    for (case, expected) in [
        (Case::Mounted, [0.; 5]),
        (Case::Heading, [0.; 5]),
        (Case::BriefRoll, [0.; 5]),
        (Case::BentNeutral, [0., 10., 0., 0., 0.]),
        (Case::GradualSlip, [0., 0., 0., 15., 0.]),
    ] {
        let result = compare(&hold(case, 0, REST), &hold(case, RETURN, REST)).unwrap();
        println!("{case:?} repeat (deg): {result:?}");
        for (actual, target) in result.into_iter().zip(expected) {
            assert!((actual - target).abs() < 1e-4, "{case:?}");
            assert_eq!(actual > LIMIT_DEG, target > LIMIT_DEG);
        }
    }
}

#[test]
fn incorrect_confirmation_can_mimic_or_hide_error() {
    let first = hold(Case::Mounted, 0, REST);
    let mut bent = REST;
    bent[4] = x(-15.);
    let mut wrong = hold(Case::Mounted, RETURN, bent);
    wrong.confirmed = false;
    assert_eq!(compare(&first, &wrong), None);
    wrong.confirmed = true;
    let slipped = hold(Case::GradualSlip, RETURN, REST);
    assert_eq!(wrong.frames, slipped.frames);
    assert!(compare(&first, &wrong).unwrap()[3] > LIMIT_DEG);

    // Repeating the same bad calibration posture also looks consistent.
    bent = REST;
    bent[2] = x(10.);
    let bad = hold(Case::BentNeutral, 0, REST);
    let repeated = hold(Case::BentNeutral, RETURN, bent);
    assert!(compare(&bad, &repeated).unwrap()[1] < LIMIT_DEG);
}

#[test]
fn full_rotation_sees_axial_twist_but_ignores_shared_turn_and_small_noise() {
    let first = hold(Case::Mounted, 0, REST);
    let mut pose = [y(60.); 6];
    let turned = hold(Case::Mounted, RETURN, pose);
    assert!(compare(&first, &turned).unwrap().iter().all(|&a| a < 1e-4));
    pose[4] *= y(12.);
    assert!(pose[4].mul_vec3(V::NEG_Y).distance(V::NEG_Y) < 1e-8);
    let twisted = hold(Case::Mounted, RETURN, pose);
    assert!((compare(&first, &twisted).unwrap()[3] - 12.).abs() < 1e-4);

    let noisy = hold(Case::Jitter, 0, REST);
    let mut repeat = hold(Case::Jitter, RETURN, [y(60.); 6]);
    for frame in repeat.frames.iter_mut().step_by(2) {
        frame[4] = frame[4].map(|q| -q);
    }
    let angles = compare(&noisy, &repeat).unwrap();
    assert!(angles.iter().all(|&a| a < LIMIT_DEG));
    let shifted = hold(Case::Jitter, RETURN, pose);
    assert!(compare(&noisy, &shifted).unwrap()[3] > LIMIT_DEG);
}

#[test]
fn incomplete_or_moving_holds_have_no_verdict() {
    let good = hold(Case::Mounted, 0, REST);
    let moving = hold(Case::GradualSlip, CHANGE, REST);
    assert_eq!(compare(&good, &moving), None);
    for i in 0..6 {
        let mut missing = hold(Case::Mounted, RETURN, REST);
        missing.frames[SAMPLES / 2][i] = None;
        assert_eq!(compare(&good, &missing), None);
        assert_eq!(compare(&missing, &good), None);
    }
}
