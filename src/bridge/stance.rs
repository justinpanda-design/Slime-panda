//! Six synthetic IMUs and a headset during a squat or alternating leg lifts.
use super::*;
mod contact;
mod yaw;
use contact::Contact;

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

pub(super) fn headset(session: &mut Session, us: u64, head: V, bytes: &mut Vec<u8>) -> Result<()> {
    if !us.is_multiple_of(10_000) {
        return Ok(());
    }
    bytes.clear();
    if us == 0 {
        send(bytes, Event::Version(Version { protocol: VERSION }))?;
        send(
            bytes,
            Event::Added(Device {
                role: INPUTS[0].0,
                serial: INPUTS[0].1.into(),
                ..Default::default()
            }),
        )?;
        send(bytes, Event::Status(Status { id: 0, state: OK }))?;
    }
    send(
        bytes,
        Event::Position(position(0, Pose::new(head, Q::IDENTITY)?, Some(FULL))),
    )?;
    session.input(us, bytes)?;
    Ok(())
}

pub(crate) fn check() -> Result<Stance> {
    let mut session = Session::default();
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(6);
    let mut report = Stance::default();
    let mut contacts = [Contact::default(); 2];
    let mut bytes = Vec::with_capacity(128);
    for us in (0..3_200_000u64).step_by(TICK as usize) {
        let ms = us / 1000;
        let (thigh, shin, head) = reference(ms);
        headset(&mut session, us, head, &mut bytes)?;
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
            let planted = contacts[side].update(us, ankle, 0.08);
            if side == 0 && (2890..3090).contains(&ms) {
                ensure!(
                    !planted,
                    "contact survived a stale shin or resumed prematurely"
                );
            }
            if ms >= 3100 {
                ensure!(planted, "failed to reacquire stationary ankle");
            }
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

const START: u64 = 1_600_000;
const DURATION: u64 = 20_000_000;
const NOISE_DEG: f64 = 0.35;
const YAW_DEG: [f64; 6] = [2., -1., 5., -5., -3., 3.];

#[derive(Debug, Default, Serialize, PartialEq)]
struct Lift {
    ticks: u32,
    support_contact_ticks: u32,
    raised_ticks: u32,
    raised_contact_ticks: u32,
    max_lift_while_contact_mm: f64,
    preview_planted_horizontal_rms_mm: f64,
    preview_lifted_ankle_3d_rms_mm: f64,
    adaptive_planted_horizontal_rms_mm: f64,
    adaptive_lifted_ankle_3d_rms_mm: f64,
    adaptive_peak_correction_mm: f64,
    planted_horizontal_rms_mm: f64,
    planted_horizontal_peak_mm: f64,
    lifted_ankle_3d_rms_mm: f64,
    lifted_ankle_3d_peak_mm: f64,
    lifted_knee_peak_error_deg: f64,
}

#[derive(Debug, Serialize, PartialEq)]
pub(crate) struct Stress {
    noise_bound_deg_per_axis: f64,
    final_yaw_deg_by_board: [f64; 6],
    clean: Lift,
    noise: Lift,
    drift: Lift,
    combined: Lift,
    floor_motion: contact::FloorMotion,
    relative_yaw: yaw::Comparison,
}

// Key each perturbation by board, sample and axis so the two noisy runs
// see identical errors regardless of solver tick rate or iteration order.
fn noise(sample: u64, board: usize) -> Q {
    let mut state = sample * 6 + board as u64;
    let mut axis = || {
        state = state.wrapping_add(0x9e3779b97f4a7c15);
        let mut x = state;
        x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
        let unit = ((x ^ (x >> 31)) >> 11) as f64 / (1u64 << 53) as f64;
        (2. * unit - 1.) * NOISE_DEG.to_radians()
    };
    Q::from_scaled_axis(V::new(axis(), axis(), axis()))
}

fn lifts(noise_offset: Option<u64>, drifting: bool) -> Result<Lift> {
    let mut session = Session::default();
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(6);
    let mut bytes = Vec::with_capacity(128);
    let mut report = Lift::default();
    let mut contacts = [Contact::default(); 2];
    for us in (0..START + DURATION).step_by(TICK as usize) {
        let elapsed = us.saturating_sub(START);
        let moving = ((elapsed / 2_000_000) % 2) as usize;
        let phase = (elapsed % 2_000_000) as f64 / 2_000_000.;
        let lift = (std::f64::consts::PI * phase).sin().powi(2);
        let base = 15_f64.to_radians() * us.saturating_sub(600_000).min(1_000_000) as f64 / 1e6;
        let thigh = base + 40_f64.to_radians() * lift;
        let shin = -base - 15_f64.to_radians() * lift;
        let pelvis = 0.08 + 0.88 * base.cos();
        headset(&mut session, us, V::Y * (pelvis + 0.73), &mut bytes)?;
        sample_boards(us, &mut boards, &mut snapshots, |i| {
            let pitch = match i {
                0 | 1 => 0.,
                2 | 3 => {
                    if i - 2 == moving {
                        thigh
                    } else {
                        base
                    }
                }
                _ => {
                    if i - 4 == moving {
                        shin
                    } else {
                        -base
                    }
                }
            };
            let mut q = Q::from_rotation_x(pitch);
            if drifting {
                q = Q::from_rotation_y(YAW_DEG[i].to_radians() * elapsed as f64 / DURATION as f64)
                    * q;
            }
            if let Some(offset) = noise_offset {
                q *= noise(offset + us / 10_000, i);
            }
            Some(q)
        });
        let solved = session.step(us, &snapshots, &mut solver)?;
        if us < START {
            continue;
        }
        let ankle = |side: usize| {
            session
                .joint(us, &solved, side + 1)
                .ok_or_else(|| anyhow::anyhow!("missing ankle {side} at {us} us"))
        };
        let x = [-0.13, 0.13];
        let support = ankle(1 - moving)?;
        let horizontal = (support.x - x[1 - moving]).hypot(support.z) * 1000.;
        let expected = V::new(
            x[moving],
            pelvis - 0.44 * (thigh.cos() + shin.cos()),
            -0.44 * (thigh.sin() + shin.sin()),
        );
        let swing = ankle(moving)?;
        if contacts[1 - moving].update(us, Some(support), 0.08) {
            report.support_contact_ticks += 1;
        }
        let contact = contacts[moving].update(us, Some(swing), 0.08);
        let preview = contacts[1 - moving].preview(support, 0.08);
        let preview_error = (preview.x - x[1 - moving]).hypot(preview.z) * 1000.;
        report.preview_planted_horizontal_rms_mm += preview_error.powi(2);
        let preview = contacts[moving].preview(swing, 0.08);
        report.preview_lifted_ankle_3d_rms_mm += (preview.distance(expected) * 1000.).powi(2);
        let adaptive = contacts[1 - moving].adaptive(support, 0.08);
        let error = (adaptive.x - x[1 - moving]).hypot(adaptive.z) * 1000.;
        report.adaptive_planted_horizontal_rms_mm += error.powi(2);
        let lifted = contacts[moving].adaptive(swing, 0.08);
        report.adaptive_lifted_ankle_3d_rms_mm += (lifted.distance(expected) * 1000.).powi(2);
        report.adaptive_peak_correction_mm = report
            .adaptive_peak_correction_mm
            .max(1000. * adaptive.distance(support).max(lifted.distance(swing)));
        let height = (expected.y - 0.08) * 1000.;
        if contact {
            report.max_lift_while_contact_mm = report.max_lift_while_contact_mm.max(height);
        }
        if height >= 20. {
            report.raised_ticks += 1;
            report.raised_contact_ticks += u32::from(contact);
        }
        let distance = swing.distance(expected) * 1000.;
        let knee = (solved.frame.knee_deg[moving] - (thigh - shin).to_degrees()).abs();
        ensure!(knee.is_finite(), "non-finite knee angle");
        report.planted_horizontal_rms_mm += horizontal * horizontal;
        report.planted_horizontal_peak_mm = report.planted_horizontal_peak_mm.max(horizontal);
        report.lifted_ankle_3d_rms_mm += distance * distance;
        report.lifted_ankle_3d_peak_mm = report.lifted_ankle_3d_peak_mm.max(distance);
        report.lifted_knee_peak_error_deg = report.lifted_knee_peak_error_deg.max(knee);
        report.ticks += 1;
    }
    let n = f64::from(report.ticks);
    report.adaptive_planted_horizontal_rms_mm =
        (report.adaptive_planted_horizontal_rms_mm / n).sqrt();
    report.adaptive_lifted_ankle_3d_rms_mm = (report.adaptive_lifted_ankle_3d_rms_mm / n).sqrt();
    report.preview_planted_horizontal_rms_mm =
        (report.preview_planted_horizontal_rms_mm / n).sqrt();
    report.preview_lifted_ankle_3d_rms_mm = (report.preview_lifted_ankle_3d_rms_mm / n).sqrt();
    report.planted_horizontal_rms_mm = (report.planted_horizontal_rms_mm / n).sqrt();
    report.lifted_ankle_3d_rms_mm = (report.lifted_ankle_3d_rms_mm / n).sqrt();
    Ok(report)
}

pub(crate) fn stress() -> Result<Stress> {
    Ok(Stress {
        noise_bound_deg_per_axis: NOISE_DEG,
        final_yaw_deg_by_board: YAW_DEG,
        clean: lifts(None, false)?,
        noise: lifts(Some(0), false)?,
        drift: lifts(None, true)?,
        combined: lifts(Some(0), true)?,
        floor_motion: contact::floor_motion(),
        relative_yaw: yaw::compare(),
    })
}

#[test]
fn independent_noise_sequences() -> Result<()> {
    // Each trial uses 2160 sample indices, including neutral calibration.
    for offset in [3000, 6000, 9000, 12000] {
        let r = lifts(Some(offset), false)?;
        println!("noise offset {offset}: {r:?}");
        assert!(r.planted_horizontal_rms_mm < 2.5);
        assert!(r.lifted_ankle_3d_rms_mm < 5.5);
        assert!(r.preview_planted_horizontal_rms_mm < r.planted_horizontal_rms_mm);
        assert!(r.preview_lifted_ankle_3d_rms_mm < r.lifted_ankle_3d_rms_mm + 0.1);
        assert!(r.adaptive_planted_horizontal_rms_mm < r.planted_horizontal_rms_mm * 0.92);
        assert!(r.adaptive_lifted_ankle_3d_rms_mm < r.lifted_ankle_3d_rms_mm + 0.01);
    }
    Ok(())
}

#[test]
fn alternating_lifts_are_repeatable() -> Result<()> {
    let r = stress()?;
    println!("{r:#?}");
    assert_eq!(r, stress()?);
    for (case, planted_rms, planted_peak, lifted_rms, lifted_peak, knee) in [
        (&r.clean, 0.1, 0.6, 2., 3., 0.7),
        (&r.noise, 2.5, 8., 5.5, 13., 2.5),
        (&r.drift, 3.2, 6., 7., 16., 0.8),
        (&r.combined, 3.6, 10., 8., 21., 2.5),
    ] {
        assert_eq!(case.ticks, 10_000);
        assert!(case.support_contact_ticks >= 9000);
        assert!(case.raised_ticks > 5000);
        assert_eq!(case.raised_contact_ticks, 0);
        assert!(case.max_lift_while_contact_mm < 15.);
        assert!(case.preview_lifted_ankle_3d_rms_mm < case.lifted_ankle_3d_rms_mm + 0.1);
        assert!(case.adaptive_peak_correction_mm <= 2.000001);
        assert!(case.adaptive_lifted_ankle_3d_rms_mm <= case.lifted_ankle_3d_rms_mm + 0.01);
        assert!(case.planted_horizontal_rms_mm < planted_rms);
        assert!(case.planted_horizontal_peak_mm < planted_peak);
        assert!(case.lifted_ankle_3d_rms_mm < lifted_rms);
        assert!(case.lifted_ankle_3d_peak_mm < lifted_peak);
        assert!(case.lifted_knee_peak_error_deg < knee);
    }
    assert_ne!(r.noise, r.clean);
    assert_eq!(r.clean.adaptive_peak_correction_mm, 0.);
    assert_eq!(r.drift.adaptive_peak_correction_mm, 0.);
    assert!(r.noise.adaptive_planted_horizontal_rms_mm < r.noise.planted_horizontal_rms_mm * 0.9);
    assert!(r.combined.adaptive_planted_horizontal_rms_mm < r.combined.planted_horizontal_rms_mm);
    assert_ne!(r.drift, r.clean);
    assert_ne!(r.combined, r.noise);
    assert_ne!(r.combined, r.drift);
    Ok(())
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
