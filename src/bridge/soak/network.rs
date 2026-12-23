//! Receiver timestamps exclude transit time. Keep source times in the
//! simulator only, so we can quantify that blind spot without leaking truth.
use super::*;

#[derive(Debug, Serialize, PartialEq)]
pub(crate) struct Matrix {
    seed: u64,
    cycles: u32,
    profiles: Vec<Profile>,
}

#[derive(Debug, Default, Serialize, PartialEq)]
struct Profile {
    loss_percent: u64,
    delay_max_ms: u64,
    blackout: bool,
    random_drops: u64,
    blackout_drops: u64,
    rejected_late: u64,
    rejected_duplicate: u64,
    scored_ankles: u64,
    available_ankles: u64,
    available_fraction: f64,
    rms_mm: f64,
    peak_mm: f64,
    max_source_age_ms: u64,
    source_age_at_least_100ms: u64,
    strict_available_fraction: f64,
    strict_rms_mm: f64,
    strict_peak_mm: f64,
    worst_recovery_ms: u64,
}

// SplitMix64. Draw the same three values per transmission in every profile.
fn draw(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9e3779b97f4a7c15);
    let mut x = *state;
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    x ^ (x >> 31)
}

pub(crate) fn run(seed: u64, cycles: u32) -> Result<Matrix> {
    let profiles = [
        (0, 0, false),
        (0, 0, true),
        (0, 40, false),
        (30, 0, false),
        (0, 40, true),
        (1, 40, true),
        (5, 40, true),
        (15, 40, true),
        (30, 40, true),
    ]
    .into_iter()
    .map(|(loss, delay, blackout)| trial(seed, cycles, loss, delay, blackout))
    .collect::<Result<_>>()?;
    Ok(Matrix {
        seed,
        cycles,
        profiles,
    })
}

fn trial(mut state: u64, cycles: u32, loss: u64, delay: u64, blackout: bool) -> Result<Profile> {
    let mut strict_count = 0u64;
    let mut report = Profile {
        blackout,
        loss_percent: loss,
        delay_max_ms: delay,
        ..Default::default()
    };
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(6);
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut session = Session::default();
    let mut bytes = Vec::with_capacity(256);
    let mut sources = [0; 6];
    let mut pending = false;
    // 21 slots cover 0..=40 ms at 2 ms per tick. At most five
    // transmissions per board can arrive in the same slot.
    let mut slots: [Vec<_>; 21] = std::array::from_fn(|_| Vec::with_capacity(30));
    let mut packet = Packet {
        board: 0,
        us: 0,
        seq: 0,
        kind: 17,
        rssi: None,
        rotations: vec![(0, Q::IDENTITY.to_array())],
        metadata: Default::default(),
    };
    for tick in 0..u64::from(cycles) * 5000 {
        let us = tick * TICK;
        let ms = us / 1000 % 10_000;
        let motion = reference(ms, (tick / 5000 % 2) as usize);
        stance::headset(&mut session, us, motion.head, &mut bytes)?;
        let slot = (tick % 21) as usize;
        if tick % 5 == 0 {
            for (i, pitch) in motion.pitch.into_iter().enumerate() {
                let drop = draw(&mut state) % 100;
                let lag = draw(&mut state) % (1 + delay / 2);
                let duplicate = draw(&mut state).is_multiple_of(100) && blackout && delay > 0;
                let stress = (700..9000).contains(&ms);
                if blackout && (3500..3800).contains(&ms) {
                    report.blackout_drops += 1;
                } else if stress && drop < loss {
                    report.random_drops += 1;
                } else {
                    let target = if stress {
                        (slot + lag as usize) % 21
                    } else {
                        slot
                    };
                    slots[target].push((i, us, pitch, stress && duplicate));
                }
            }
        }
        for (i, sent, pitch, duplicate) in slots[slot].drain(..) {
            packet.board = i as u16 + 1;
            packet.us = us;
            packet.seq = sent / 10_000 + 1;
            packet.rotations[0].1 = Q::from_rotation_x(pitch).to_array();
            let accepted = boards[i].ingest(&packet, &packet.metadata);
            ensure!(
                accepted == (sent == 0 || sent > sources[i]),
                "unexpected ordering at {us}"
            );
            if accepted {
                sources[i] = sent;
            }
            if duplicate {
                ensure!(
                    !boards[i].ingest(&packet, &packet.metadata),
                    "duplicate accepted"
                );
            }
        }
        for (i, b) in boards.iter_mut().enumerate() {
            b.snapshot_at(i as u16 + 1, us, &mut snapshots, i);
        }
        let solved = session.step(us, &snapshots, &mut solver)?;
        if ms < 700 {
            continue;
        }
        if ms == 3800 && blackout {
            pending = true;
        }
        let mut both = true;
        for (side, expected) in motion.ankles.iter().enumerate() {
            let point = session.joint(us, &solved, side + 1);
            let chain = [0, 1, 2 + side, 4 + side];
            let ready = chain.iter().all(|&i| snapshots[i].poses[0].confidence > 0.);
            ensure!(
                point.is_some() == ready,
                "eligibility mismatch at {us} side {side}"
            );
            ensure!(
                session.candidate(us, &solved, side + 1).is_none(),
                "inferred foot escaped"
            );
            if blackout && (3640..3800).contains(&ms) {
                ensure!(point.is_none(), "stale leg during outage");
            }
            if ms >= 9000 {
                if ms >= 9100 {
                    ensure!(ready, "failed to recover at {us}");
                }
            } else {
                report.scored_ankles += 1;
                if let Some(p) = point {
                    let age = (us - chain.into_iter().map(|i| sources[i]).min().unwrap()) / 1000;
                    report.max_source_age_ms = report.max_source_age_ms.max(age);
                    report.source_age_at_least_100ms += u64::from(age >= 100);
                    let error = p.distance(*expected) * 1000.;
                    if chain
                        .iter()
                        .all(|&i| snapshots[i].poses[0].age_us.is_some_and(|v| v < 60_000))
                    {
                        ensure!(age < 100, "source exceeded assumed transit bound");
                        strict_count += 1;
                        report.strict_rms_mm += error * error;
                        report.strict_peak_mm = report.strict_peak_mm.max(error);
                    }
                    ensure!(error.is_finite(), "nonfinite ankle");
                    report.rms_mm += error * error;
                    report.peak_mm = report.peak_mm.max(error);
                    report.available_ankles += 1;
                }
            }
            both &= ready;
        }
        if pending && both {
            report.worst_recovery_ms = report.worst_recovery_ms.max(ms - 3800);
            pending = false;
        }
    }
    ensure!(!pending && strict_count > 0, "missing recovery or score");
    for board in boards {
        report.rejected_late += board.stats.late;
        report.rejected_duplicate += board.stats.duplicate;
    }
    report.available_fraction = report.available_ankles as f64 / report.scored_ankles as f64;
    report.rms_mm = (report.rms_mm / report.available_ankles as f64).sqrt();
    report.strict_available_fraction = strict_count as f64 / report.scored_ankles as f64;
    report.strict_rms_mm = (report.strict_rms_mm / strict_count as f64).sqrt();
    Ok(report)
}

#[test]
fn seeded_loss_is_repeatable_and_exposes_transit_age() -> Result<()> {
    let a = run(42, 2)?;
    assert_eq!(a, run(42, 2)?);
    let clean = &a.profiles[0];
    assert_eq!(clean.available_fraction, 1.);
    assert_eq!(clean.max_source_age_ms, 8);
    assert!(clean.peak_mm < 14.);
    assert_eq!(a.profiles[1].worst_recovery_ms, 10);
    assert_eq!(a.profiles[2].random_drops, 0);
    assert_eq!(a.profiles[3].rejected_late, 0);
    for profile in &a.profiles[4..] {
        assert_eq!(profile.blackout_drops, 360);
        assert!(profile.rejected_late > 0 && profile.rejected_duplicate > 0);
        assert!(profile.available_fraction > 0.8 && profile.available_fraction < 1.);
        assert!(profile.rms_mm > clean.rms_mm);
        assert!(profile.max_source_age_ms <= 138);
    }
    let severe = a.profiles.last().unwrap();
    assert!(severe.source_age_at_least_100ms > 0);
    assert!(severe.strict_available_fraction < severe.available_fraction);
    assert!(severe.strict_peak_mm < severe.peak_mm);
    Ok(())
}
