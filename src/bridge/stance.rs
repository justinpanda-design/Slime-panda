//! Six synthetic IMUs and a headset moving over two planted ankles.
use super::*;

#[derive(Debug, Default, Serialize, PartialEq)]
pub(crate) struct Stance {
    squat_ticks: u32,
    rms_horizontal_error_mm: f64,
    max_horizontal_error_mm: f64,
    max_height_error_mm: f64,
    max_knee_error_deg: f64,
    left_unavailable_ms: u64,
    left_recovery_ms: u64,
}

// Invert the reference leg geometry independently of the solver. Different
// thigh and shin excursions force horizontal pelvis motion during the squat.
fn reference(ms: u64) -> (f64, f64, V) {
    let phase = ms.saturating_sub(600).min(2000) as f64 / 2000.;
    let depth = (std::f64::consts::PI * phase).sin().powi(2);
    let thigh = 45_f64.to_radians() * depth;
    let shin = -25_f64.to_radians() * depth;
    let height = 0.08 + 0.44 * (thigh.cos() + shin.cos()) + 0.73;
    let back = 0.44 * (thigh.sin() + shin.sin());
    (thigh, shin, V::new(0., height, back))
}

pub(crate) fn check() -> Result<Stance> {
    let mut session = Session::default();
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(6);
    let mut report = Stance::default();
    let mut bytes = Vec::with_capacity(128);
    for us in (0..3_200_000u64).step_by(TICK as usize) {
        let ms = us / 1000;
        let (thigh, shin, head) = reference(ms);
        if ms.is_multiple_of(10) {
            bytes.clear();
            if ms == 0 {
                send(&mut bytes, Event::Version(Version { protocol: VERSION }))?;
                send(
                    &mut bytes,
                    Event::Added(Device {
                        role: INPUTS[0].0,
                        serial: INPUTS[0].1.into(),
                        ..Default::default()
                    }),
                )?;
                send(&mut bytes, Event::Status(Status { id: 0, state: OK }))?;
            }
            send(
                &mut bytes,
                Event::Position(position(0, Pose::new(head, Q::IDENTITY)?, Some(FULL))),
            )?;
            session.input(us, &bytes)?;
        }
        sample_boards(us, &mut boards, &mut snapshots, |i| match i {
            2 | 3 => Some(Q::from_rotation_x(thigh)),
            4 if (2800..3000).contains(&ms) => None,
            4 | 5 => Some(Q::from_rotation_x(shin)),
            _ => Some(Q::IDENTITY),
        });
        let solved = session.step(us, &snapshots, &mut solver)?;
        if ms < 600 {
            continue;
        }
        ensure!(
            session.candidate(us, &solved, 0).is_some(),
            "waist unavailable at {ms} ms"
        );
        for side in 0..2 {
            let index = side + 1;
            ensure!(
                session.candidate(us, &solved, index).is_none(),
                "inferred foot eligible for publication"
            );
            let ankle = session.joint(us, &solved, index);
            // Last left shin at 2790 ms expires at 2890. The first packet
            // after a gap has zero confidence until the next timed sample.
            let missing = side == 0 && (2890..3010).contains(&ms);
            ensure!(
                ankle.is_none() == missing,
                "unexpected ankle availability on side {side} at {ms} ms"
            );
            let Some(point) = ankle else {
                report.left_unavailable_ms += TICK / 1000;
                if ms >= 3000 {
                    report.left_recovery_ms += TICK / 1000;
                }
                continue;
            };
            if ms >= 2600 {
                continue;
            }
            let horizontal = (point.x - [-0.13, 0.13][side]).hypot(point.z) * 1000.;
            let height = (point.y - 0.08).abs() * 1000.;
            let knee = (solved.frame.knee_deg[side] - (thigh - shin).to_degrees()).abs();
            ensure!(knee.is_finite(), "non-finite knee angle");
            report.rms_horizontal_error_mm += horizontal * horizontal;
            report.max_horizontal_error_mm = report.max_horizontal_error_mm.max(horizontal);
            report.max_height_error_mm = report.max_height_error_mm.max(height);
            report.max_knee_error_deg = report.max_knee_error_deg.max(knee);
        }
        if ms < 2600 {
            report.squat_ticks += 1;
        }
    }
    report.rms_horizontal_error_mm =
        (report.rms_horizontal_error_mm / (2. * f64::from(report.squat_ticks))).sqrt();
    Ok(report)
}

#[test]
fn planted_squat_and_one_sided_recovery() -> Result<()> {
    let report = check()?;
    println!("{report:?}");
    assert_eq!(report, check()?);
    assert_eq!(report.squat_ticks, 1000);
    assert_eq!(report.left_unavailable_ms, 120);
    assert_eq!(report.left_recovery_ms, 10);
    assert!(report.rms_horizontal_error_mm < 2.);
    assert!(report.max_horizontal_error_mm < 4.);
    assert!(report.max_height_error_mm < 3.);
    assert!(report.max_knee_error_deg < 0.7);
    Ok(())
}
