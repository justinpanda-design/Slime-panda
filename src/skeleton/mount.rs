//! Offline mounting experiment. Nothing here feeds back into the solver.
use super::*;
use glam::DVec3 as V;

mod repeat;

#[derive(Debug, Clone, Copy, PartialEq)]
enum Case {
    Aligned,
    Mounted,
    BentNeutral,
    Heading,
    ThighRoll,
    ShinPitch,
    Jitter,
    BriefRoll,
    FastBend,
    GradualSlip,
}

const CHANGE: u64 = 110;

fn x(deg: f64) -> Q {
    Q::from_rotation_x(deg.to_radians())
}
fn y(deg: f64) -> Q {
    Q::from_rotation_y(deg.to_radians())
}
fn z(deg: f64) -> Q {
    Q::from_rotation_z(deg.to_radians())
}

fn reading(case: Case, i: usize, tick: u64, pose: Q) -> Q {
    let mount = if case == Case::Aligned {
        Q::IDENTITY
    } else {
        y([30., -60., 90., -90., 180., 45.][i]) * z(12. * (i + 1) as f64)
    };
    let error = match (case, i) {
        (Case::BentNeutral, 2) => x(10. * (60. - tick as f64).clamp(0., 10.) / 10.),
        (Case::ThighRoll, 2) if tick >= CHANGE => z(18.),
        (Case::ShinPitch, 4) if tick >= CHANGE => x(-15.),
        (Case::GradualSlip, 4) => x(-15. * (tick.saturating_sub(CHANGE) as f64 / 30.).min(1.)),
        (Case::BriefRoll, 2) if (CHANGE..CHANGE + 3).contains(&tick) => z(18.),
        (Case::Jitter, _) => z(0.8 * (tick as f64 * 2.3 + i as f64).sin()),
        _ => Q::IDENTITY,
    };
    // A reference heading bias acts in world space; a strap acts in bone space.
    let heading = if case == Case::Heading && i == 2 {
        y(20.)
    } else {
        Q::IDENTITY
    };
    heading * pose * error * mount
}

#[derive(Default, Debug)]
struct Score {
    ankle_mm: f64,
    knee_deg: f64,
    first: Option<u64>,
    sustained: Option<u64>,
    jump: Option<u64>,
}

fn run(case: Case) -> Score {
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true).unwrap();
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut rest = [Q::IDENTITY; 6];
    let mut streak = [0; 2];
    let mut score = Score::default();
    let mut previous: Option<[Q; 6]> = None;
    let mut count = 0;
    for tick in 0u64..=260 {
        let us = tick * 10_000;
        let phase = (tick as f64 - 60.).max(0.) * std::f64::consts::PI / 200.;
        let bend = phase.sin().powi(2);
        let hip = y(65. * bend);
        let left = hip * z(12. * bend) * x(55. * bend);
        let right = hip * x(25. * bend);
        // A real knee turn and a strap rotation along the hinge can give
        // identical observations. Keep the prescribed motion separate.
        let extra = if case == Case::FastBend {
            (tick.saturating_sub(CHANGE) as f64 * 3.).min(15.)
        } else {
            0.
        };
        let flexion = 80. * bend + extra;
        let shin = left * x(-flexion);
        let pose = [
            hip,
            hip * x(-20. * bend),
            left,
            right,
            shin,
            right * x(-40. * bend),
        ];
        let raw: [Q; 6] = std::array::from_fn(|i| reading(case, i, tick, pose[i]));
        let snapshots: [_; 6] = std::array::from_fn(|i| {
            let board = i as u16 + 1;
            let p = Packet {
                us,
                board,
                seq: tick,
                kind: 17,
                metadata: Default::default(),
                rssi: None,
                rotations: vec![(0, raw[i].to_array())],
            };
            boards[i].ingest(&p, &p.metadata);
            boards[i].snapshot(board, us)
        });
        let f = solver.step(us, &snapshots, Anchors::default());
        if us < NEUTRAL_US {
            continue;
        }
        assert_eq!(f.status, "tracking", "{case:?} at {tick}");
        assert_eq!(f.inputs.len(), 6);
        assert!(f.input_issues.is_empty());
        if us == NEUTRAL_US {
            rest = raw;
        }
        // Before hinge projection, compare the two measured hinge axes.
        let axis = |i: usize| raw[i] * rest[i].conjugate() * V::X;
        if let Some(last) = previous {
            // Observe discontinuities before filtering. Angular separation
            // is independent of the fixed mounting rotations on the right.
            for i in 0..6 {
                if last[i].angle_between(raw[i]) > 10_f64.to_radians() {
                    score.jump.get_or_insert(tick);
                }
            }
        }
        previous = Some(raw);
        for (side, n) in streak.iter_mut().enumerate() {
            if axis(2 + side).angle_between(axis(4 + side)).to_degrees() > 10. {
                assert_eq!(side, 0, "right control: {case:?}");
                score.first.get_or_insert(tick);
                *n += 1;
                if *n == 10 {
                    score.sustained.get_or_insert(tick);
                }
            } else {
                *n = 0;
            }
        }
        if tick >= CHANGE {
            let actual = V::from(f.joints["left_ankle"]) - V::from(f.joints["left_hip"]);
            let expected = (left * V::NEG_Y + shin * V::NEG_Y) * 0.44;
            score.ankle_mm += actual.distance_squared(expected);
            score.knee_deg = score.knee_deg.max((f.knee_deg[0] - flexion).abs());
            count += 1;
        }
    }
    score.ankle_mm = 1000. * (score.ankle_mm / f64::from(count)).sqrt();
    println!("{case:?}: {score:?}");
    score
}

#[test]
fn fixed_mounts_cancel_but_pose_and_heading_errors_remain() {
    let baseline = run(Case::Aligned);
    let mounted = run(Case::Mounted);
    assert!(baseline.ankle_mm < 6. && baseline.knee_deg < 1.);
    assert!((mounted.ankle_mm - baseline.ankle_mm).abs() < 1e-5);
    assert!((mounted.knee_deg - baseline.knee_deg).abs() < 1e-5);
    assert_eq!(baseline.first, None);
    assert_eq!(mounted.first, None);
    let bent = run(Case::BentNeutral);
    assert!(bent.ankle_mm > 50. && bent.knee_deg > 9.);
    assert_eq!(bent.first, None);
    let heading = run(Case::Heading);
    assert!(heading.ankle_mm > 30.);
    // The mismatch can also arise without any change in the strap.
    assert_eq!(heading.first, Some(112));
    assert_eq!(heading.sustained, Some(121));
    assert_eq!(heading.jump, None);
}

#[test]
fn sustained_axis_mismatch_rejects_transients_but_misses_hinge_slip() {
    let roll = run(Case::ThighRoll);
    assert!(roll.ankle_mm > 100.);
    assert_eq!(roll.first, Some(CHANGE));
    assert_eq!(roll.sustained, Some(CHANGE + 9));
    assert_eq!(roll.jump, Some(CHANGE));
    let pitch = run(Case::ShinPitch);
    assert!(pitch.knee_deg > 14. && pitch.ankle_mm > 90.);
    assert_eq!(pitch.first, None);
    assert_eq!(pitch.jump, Some(CHANGE));
    assert_eq!(run(Case::Jitter).first, None);
    let brief = run(Case::BriefRoll);
    assert_eq!(brief.first, Some(CHANGE));
    assert_eq!(brief.sustained, None);
    assert_eq!(brief.jump, Some(CHANGE));
}

#[test]
fn gradual_hinge_slip_is_indistinguishable_from_flexion() {
    let slip = run(Case::GradualSlip);
    assert_eq!((slip.first, slip.jump), (None, None));
    assert!(slip.ankle_mm > 80.);
    let fast = run(Case::FastBend);
    assert_eq!((fast.first, fast.jump), (None, None));
    for tick in CHANGE..=CHANGE + 30 {
        let q = y(0.2 * tick as f64) * x(-30.);
        let slipped = reading(Case::GradualSlip, 4, tick, q);
        let actual = reading(Case::Mounted, 4, tick, q * x(-0.5 * (tick - CHANGE) as f64));
        assert!(slipped.angle_between(actual) < 1e-6);
    }
}
