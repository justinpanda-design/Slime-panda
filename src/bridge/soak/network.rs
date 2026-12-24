//! Receiver timestamps exclude transit time. Keep source times in the
//! simulator only, so we can quantify that blind spot without leaking truth.
use super::*;
mod damping;
pub(crate) mod hold;
mod lead;
pub(crate) mod silence;
#[cfg(test)]
mod uncertainty;
pub(crate) use silence::Gap;

#[derive(Debug, Serialize, PartialEq)]
pub(crate) struct Matrix {
    seed: u64,
    cycles: u32,
    profiles: Vec<Profile>,
    sharp_reversals: Vec<Profile>,
    silence_trials: Vec<(Gap, Profile)>,
}

#[derive(Debug, Default, Serialize, PartialEq)]
pub(crate) struct Profile {
    loss_percent: u64,
    delay_max_ms: u64,
    blackout: bool,
    pub(crate) random_drops: u64,
    pub(crate) blackout_drops: u64,
    pub(crate) suppressed: u64,
    pub(crate) rejected_late: u64,
    pub(crate) rejected_duplicate: u64,
    pub(crate) scored_ankles: u64,
    pub(crate) available_ankles: u64,
    available_fraction: f64,
    rms_mm: f64,
    peak_mm: f64,
    max_source_age_ms: u64,
    source_age_at_least_100ms: u64,
    strict_available_fraction: f64,
    strict_rms_mm: f64,
    strict_peak_mm: f64,
    pub(crate) worst_recovery_ms: u64,
    lead_rms_mm: f64,
    lead_peak_mm: f64,
    damped_receipts: u64,
    damped_rms_mm: f64,
    damped_peak_mm: f64,
    held_rms_mm: f64,
    held_peak_mm: f64,
    shared_rms_mm: f64,
    shared_peak_mm: f64,
    pub(crate) outage: hold::Window,
    pub(crate) after_outage: hold::Window,
    pub(crate) reversal: Comparison,
    alternatives: silence::Scores,
}

#[derive(Debug, Default, Serialize, PartialEq)]
pub(crate) struct Comparison {
    alternatives: silence::Scores,
    pub(crate) strict_pairs: u64,
    strict_peak_mm: Option<f64>,
    strict_rms_mm: Option<f64>,
    pub(crate) paired_ankles: u64,
    rms_mm: f64,
    peak_mm: f64,
    lead_rms_mm: f64,
    lead_peak_mm: f64,
    damped_rms_mm: f64,
    damped_peak_mm: f64,
    held_rms_mm: f64,
    held_peak_mm: f64,
    shared_rms_mm: f64,
    shared_peak_mm: f64,
}

// SplitMix64. Draw the same three values per transmission in every profile.
pub(crate) fn draw(state: &mut u64) -> u64 {
    *state = state.wrapping_add(0x9e3779b97f4a7c15);
    let mut x = *state;
    x = (x ^ (x >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
    x = (x ^ (x >> 27)).wrapping_mul(0x94d049bb133111eb);
    x ^ (x >> 31)
}

pub(crate) fn run(seed: u64, cycles: u32) -> Result<Matrix> {
    let profiles: Vec<Profile> = [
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
    .map(|(loss, delay, blackout)| trial(seed, cycles, loss, delay, blackout, false))
    .collect::<Result<_>>()?;
    let sharp_reversals = [0, 2, 3, 8]
        .into_iter()
        .map(|i| {
            let p = &profiles[i];
            trial(
                seed,
                cycles,
                p.loss_percent,
                p.delay_max_ms,
                p.blackout,
                true,
            )
        })
        .collect::<Result<_>>()?;
    let silence_trials = silence::schedules()
        .map(|gap| Ok((gap, trial_at(seed, cycles, 0, 0, Some(gap), true)?)))
        .collect::<Result<_>>()?;
    Ok(Matrix {
        seed,
        cycles,
        profiles,
        sharp_reversals,
        silence_trials,
    })
}

// Replace the step with a triangular thigh swing. Keep the head, pelvis
// and opposite leg stationary; the velocity changes sign at 5,800 ms.
pub(crate) fn sharp_step(ms: u64, side: usize) -> Motion {
    let mut m = reference(0, side);
    let angle = 45_f64.to_radians() * (1. - ms.abs_diff(5800) as f64 / 300.).max(0.);
    m.pitch[2 + side] = angle;
    m.ankles[side] += V::new(0., 1. - angle.cos(), -angle.sin()) * 0.44;
    m
}

fn trial(
    state: u64,
    cycles: u32,
    loss: u64,
    delay: u64,
    blackout: bool,
    sharp: bool,
) -> Result<Profile> {
    trial_at(
        state,
        cycles,
        loss,
        delay,
        blackout.then_some(Gap::all(3500)),
        sharp,
    )
}

pub(crate) fn trial_at(
    mut state: u64,
    cycles: u32,
    loss: u64,
    delay: u64,
    gap: Option<Gap>,
    sharp: bool,
) -> Result<Profile> {
    let scheduled = gap.is_some();
    let Gap { begin, policy } = gap.unwrap_or(Gap::all(0));
    let end = begin + 300 + policy.offset(1);
    let mut tracks = [silence::Track::default(); 2];
    let mut last_sent = [(0, 0.); 6];
    let mut sequences = [0u64; 6];
    let mut strict_count = 0u64;
    let mut report = Profile {
        blackout: scheduled && !policy.stationary(),
        loss_percent: loss,
        delay_max_ms: delay,
        ..Default::default()
    };
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(6);
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut session = Session::default();
    let mut lead_session = Session::default();
    let mut lead_solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut history = [const { lead::History::new() }; 6];
    let mut damped_session = Session::default();
    let mut damped_solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut damping: [damping::History; 6] = Default::default();
    let mut held_session = Session::default();
    let mut held_solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut weights: [hold::Weight; 6] = Default::default();
    let mut shared_session = Session::default();
    let mut shared_solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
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
        let moving = (tick / 5000 % 2) as usize;
        let motion = if sharp && (4800..6800).contains(&ms) {
            sharp_step(ms, moving)
        } else {
            reference(ms, moving)
        };
        stance::headset(&mut session, us, motion.head, &mut bytes)?;
        stance::headset(&mut lead_session, us, motion.head, &mut bytes)?;
        stance::headset(&mut damped_session, us, motion.head, &mut bytes)?;
        stance::headset(&mut held_session, us, motion.head, &mut bytes)?;
        stance::headset(&mut shared_session, us, motion.head, &mut bytes)?;
        let slot = (tick % 21) as usize;
        if tick % 5 == 0 {
            for (i, pitch) in motion.pitch.into_iter().enumerate() {
                let drop = draw(&mut state) % 100;
                let lag = draw(&mut state) % (1 + delay / 2);
                let duplicate =
                    draw(&mut state).is_multiple_of(100) && report.blackout && delay > 0;
                let stress = (700..9000).contains(&ms);
                let in_gap = scheduled && (begin..end).contains(&ms);
                if in_gap && policy.suppress(us, pitch, last_sent[i]) {
                    report.suppressed += 1;
                    continue;
                }
                last_sent[i] = (us, pitch);
                sequences[i] += 1;
                if in_gap && policy.drops(i, moving, ms - begin) {
                    report.blackout_drops += 1;
                } else if stress && drop < loss {
                    report.random_drops += 1;
                } else {
                    let target = if stress {
                        (slot + lag as usize) % 21
                    } else {
                        slot
                    };
                    slots[target].push((i, us, sequences[i], pitch, stress && duplicate));
                }
            }
        }
        for (i, sent, seq, pitch, duplicate) in slots[slot].drain(..) {
            packet.board = i as u16 + 1;
            packet.us = us;
            packet.seq = seq;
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
        // All competitors must start from the same unmodified rotations.
        let raw: [_; 6] = std::array::from_fn(|i| snapshots[i].poses[0].xyzw);
        for (h, snapshot) in history.iter_mut().zip(&mut snapshots) {
            h.apply(us, &mut snapshot.poses[0]);
        }
        let advanced = lead_session.step(us, &snapshots, &mut lead_solver)?;
        for ((h, snapshot), original) in damping.iter_mut().zip(&mut snapshots).zip(raw) {
            snapshot.poses[0].xyzw = original;
            h.apply(us, &mut snapshot.poses[0]);
            let pose = &snapshot.poses[0];
            if (700..9000).contains(&ms) && pose.age_us == Some(0) && pose.xyzw != original {
                report.damped_receipts += 1;
            }
        }
        let damped = damped_session.step(us, &snapshots, &mut damped_solver)?;
        let confidence: [_; 6] = std::array::from_fn(|i| snapshots[i].poses[0].confidence);
        for ((weight, snapshot), original) in weights.iter_mut().zip(&mut snapshots).zip(raw) {
            snapshot.poses[0].xyzw = original;
            weight.apply(us, &mut snapshot.poses[0]);
        }
        let held = held_session.step(us, &snapshots, &mut held_solver)?;
        let fraction = hold::shared_fraction(std::array::from_fn(|i| snapshots[i].poses[0].age_us));
        for (snapshot, original) in snapshots.iter_mut().zip(confidence) {
            let weight = &mut snapshot.poses[0].confidence;
            *weight = original * (1. - fraction) + *weight * fraction;
        }
        let shared = shared_session.step(us, &snapshots, &mut shared_solver)?;
        for (snapshot, original) in snapshots.iter_mut().zip(confidence) {
            snapshot.poses[0].confidence = original;
        }
        if ms < 700 {
            continue;
        }
        if ms == end && scheduled {
            pending = true;
        }
        let mut both = true;
        for (side, expected) in motion.ankles.iter().enumerate() {
            let point = session.joint(us, &solved, side + 1);
            let alternatives =
                tracks[side].estimate(us, snapshots[2 + side].poses[0].age_us, point);
            ensure!(
                alternatives.is_some() == point.is_some(),
                "silence changed eligibility"
            );
            let predicted = lead_session.joint(us, &advanced, side + 1);
            let conservative = damped_session.joint(us, &damped, side + 1);
            let frozen = held_session.joint(us, &held, side + 1);
            let gated = shared_session.joint(us, &shared, side + 1);
            ensure!(
                point.is_some() == gated.is_some(),
                "shared hold changed eligibility at {us}"
            );
            ensure!(
                point.is_some() == frozen.is_some(),
                "held weight changed eligibility at {us}"
            );
            ensure!(
                point.is_some() == conservative.is_some(),
                "damping changed eligibility at {us}"
            );
            ensure!(
                point.is_some() == predicted.is_some(),
                "lead changed eligibility at {us}"
            );
            let chain = [0, 1, 2 + side, 4 + side];
            let ready = chain.iter().all(|&i| snapshots[i].poses[0].confidence > 0.);
            ensure!(
                point.is_some() == ready,
                "eligibility mismatch at {us} side {side}"
            );
            ensure!(
                session.candidate(us, &solved, side + 1).is_none()
                    && lead_session.candidate(us, &advanced, side + 1).is_none()
                    && damped_session.candidate(us, &damped, side + 1).is_none()
                    && held_session.candidate(us, &held, side + 1).is_none()
                    && shared_session.candidate(us, &shared, side + 1).is_none(),
                "inferred foot escaped"
            );
            let onset = begin + policy.offset(side);
            if scheduled
                && (onset + 140..onset + 300).contains(&ms)
                && policy.drops(2 + side, moving, ms - begin)
            {
                ensure!(point.is_none(), "stale leg during outage");
            }
            if ms >= 9000 {
                if ms >= 9100 {
                    ensure!(ready, "failed to recover at {us}");
                }
            } else {
                report.scored_ankles += 1;
                let mut pair = None;
                if let (Some(p), Some(q), Some(d), Some(h), Some(g)) =
                    (point, predicted, conservative, frozen, gated)
                {
                    let age = (us - chain.into_iter().map(|i| sources[i]).min().unwrap()) / 1000;
                    report.max_source_age_ms = report.max_source_age_ms.max(age);
                    report.source_age_at_least_100ms += u64::from(age >= 100);
                    let error = p.distance(*expected) * 1000.;
                    let errors = alternatives.unwrap().map(|v| v.distance(*expected) * 1000.);
                    ensure!(
                        errors.iter().all(|e| e.is_finite()),
                        "nonfinite alternative"
                    );
                    report.alternatives.add(errors);
                    let held_error = h.distance(*expected) * 1000.;
                    ensure!(held_error.is_finite(), "nonfinite held ankle");
                    let shared_error = g.distance(*expected) * 1000.;
                    ensure!(shared_error.is_finite(), "nonfinite shared ankle");
                    pair = Some((error, held_error, shared_error, errors));
                    report.shared_rms_mm += shared_error * shared_error;
                    report.shared_peak_mm = report.shared_peak_mm.max(shared_error);
                    report.held_rms_mm += held_error * held_error;
                    report.held_peak_mm = report.held_peak_mm.max(held_error);
                    let lead_error = q.distance(*expected) * 1000.;
                    let damped_error = d.distance(*expected) * 1000.;
                    ensure!(damped_error.is_finite(), "nonfinite damped ankle");
                    report.damped_rms_mm += damped_error * damped_error;
                    report.damped_peak_mm = report.damped_peak_mm.max(damped_error);
                    ensure!(lead_error.is_finite(), "nonfinite lead ankle");
                    report.lead_rms_mm += lead_error * lead_error;
                    report.lead_peak_mm = report.lead_peak_mm.max(lead_error);
                    let strict = chain
                        .iter()
                        .all(|&i| snapshots[i].poses[0].age_us.is_some_and(|v| v < 60_000));
                    if side == moving && (5800..5900).contains(&ms) {
                        let r = &mut report.reversal;
                        if strict {
                            r.strict_pairs += 1;
                            r.strict_peak_mm =
                                Some(r.strict_peak_mm.unwrap_or_default().max(error));
                            *r.strict_rms_mm.get_or_insert(0.) += error * error;
                        }
                        r.alternatives.add(errors);
                        r.paired_ankles += 1;
                        r.shared_rms_mm += shared_error * shared_error;
                        r.shared_peak_mm = r.shared_peak_mm.max(shared_error);
                        r.held_rms_mm += held_error * held_error;
                        r.held_peak_mm = r.held_peak_mm.max(held_error);
                        r.rms_mm += error * error;
                        r.peak_mm = r.peak_mm.max(error);
                        r.lead_rms_mm += lead_error * lead_error;
                        r.lead_peak_mm = r.lead_peak_mm.max(lead_error);
                        r.damped_rms_mm += damped_error * damped_error;
                        r.damped_peak_mm = r.damped_peak_mm.max(damped_error);
                    }
                    if strict {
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
                if scheduled {
                    if (begin..end).contains(&ms) {
                        report.outage.score(pair, side == moving);
                    } else if (end..end + 100).contains(&ms) {
                        report.after_outage.score(pair, side == moving);
                    }
                }
            }
            both &= ready;
        }
        if pending && both {
            report.worst_recovery_ms = report.worst_recovery_ms.max(ms - end);
            pending = false;
        }
    }
    ensure!(!pending && strict_count > 0, "missing recovery or score");
    for board in boards {
        report.rejected_late += board.stats.late;
        report.rejected_duplicate += board.stats.duplicate;
    }
    report.available_fraction = report.available_ankles as f64 / report.scored_ankles as f64;
    report.alternatives.finish(report.available_ankles);
    report.outage.finish();
    report.after_outage.finish();
    report.rms_mm = (report.rms_mm / report.available_ankles as f64).sqrt();
    report.held_rms_mm = (report.held_rms_mm / report.available_ankles as f64).sqrt();
    report.shared_rms_mm = (report.shared_rms_mm / report.available_ankles as f64).sqrt();
    report.lead_rms_mm = (report.lead_rms_mm / report.available_ankles as f64).sqrt();
    report.damped_rms_mm = (report.damped_rms_mm / report.available_ankles as f64).sqrt();
    let r = &mut report.reversal;
    if let Some(sum) = &mut r.strict_rms_mm {
        *sum = (*sum / r.strict_pairs as f64).sqrt();
    }
    r.alternatives.finish(r.paired_ankles);
    if r.paired_ankles > 0 {
        r.rms_mm = (r.rms_mm / r.paired_ankles as f64).sqrt();
        r.held_rms_mm = (r.held_rms_mm / r.paired_ankles as f64).sqrt();
        r.shared_rms_mm = (r.shared_rms_mm / r.paired_ankles as f64).sqrt();
        r.lead_rms_mm = (r.lead_rms_mm / r.paired_ankles as f64).sqrt();
        r.damped_rms_mm = (r.damped_rms_mm / r.paired_ankles as f64).sqrt();
    }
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
    assert_eq!(clean.held_rms_mm, clean.rms_mm);
    assert!(a.profiles[1].held_peak_mm < a.profiles[1].peak_mm);
    assert!(clean.peak_mm < 14.);
    assert!(clean.lead_rms_mm > clean.rms_mm);
    assert!(clean.reversal.lead_rms_mm < clean.reversal.rms_mm);
    let sharp = &a.sharp_reversals[0].reversal;
    assert!(sharp.lead_rms_mm > sharp.rms_mm);
    assert!(sharp.lead_peak_mm > sharp.peak_mm);
    assert!(sharp.damped_rms_mm < sharp.rms_mm);
    assert!(sharp.damped_peak_mm < sharp.peak_mm);
    assert!(clean.damped_receipts > 0 && clean.damped_rms_mm < clean.rms_mm);
    // A smaller RMS can conceal a worse outage peak.
    assert!(a.profiles[1].damped_peak_mm > a.profiles[1].peak_mm);
    assert_eq!(a.profiles[1].worst_recovery_ms, 10);
    assert_eq!(a.profiles[2].random_drops, 0);
    assert_eq!(a.sharp_reversals.len(), 4);
    for (i, sharp) in [0, 2, 3, 8].into_iter().zip(&a.sharp_reversals) {
        let regular = &a.profiles[i];
        assert_eq!(regular.delay_max_ms, sharp.delay_max_ms);
        assert_eq!(regular.loss_percent, sharp.loss_percent);
        assert_eq!(regular.blackout, sharp.blackout);
        assert_eq!(regular.random_drops, sharp.random_drops);
        assert_eq!(regular.blackout_drops, sharp.blackout_drops);
        assert_eq!(regular.rejected_duplicate, sharp.rejected_duplicate);
        assert_eq!(regular.rejected_late, sharp.rejected_late);
        assert_eq!(regular.available_ankles, sharp.available_ankles);
        assert_eq!(regular.outage, sharp.outage);
        assert_eq!(regular.after_outage, sharp.after_outage);
        assert_eq!(regular.reversal.paired_ankles, sharp.reversal.paired_ankles);
        assert!(sharp.reversal.paired_ankles > 0);
        if sharp.loss_percent == 0 {
            assert_eq!(sharp.reversal.paired_ankles, 100);
        }
        if sharp.delay_max_ms > 0 {
            assert_eq!(sharp.damped_receipts, 0);
            assert_eq!(sharp.damped_rms_mm, sharp.rms_mm);
            assert_eq!(sharp.reversal.damped_peak_mm, sharp.reversal.peak_mm);
        }
        assert!(sharp.reversal.peak_mm > regular.reversal.peak_mm);
    }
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

#[test]
#[ignore = "60-cycle comparison against the independent pitch-only calculation"]
fn pitch_reference_comparison() -> Result<()> {
    for (delay, sharp, expected) in [
        (0, false, [3.36, 4.84, 11.26, 15.16, 1.25, 1.02, 2.06, 1.59]),
        (
            40,
            false,
            [9.27, 10.44, 51.03, 69.83, 2.41, 2.02, 7.16, 7.20],
        ),
        (
            0,
            true,
            [3.45, 5.11, 25.57, 34.78, 6.31, 8.85, 22.00, 26.60],
        ),
        (
            40,
            true,
            [9.84, 11.06, 68.19, 95.88, 25.10, 30.07, 68.19, 95.88],
        ),
    ] {
        let p = trial(20261223, 60, 0, delay, false, sharp)?;
        let r = &p.reversal;
        assert_eq!((p.available_ankles, r.paired_ankles), (498_000, 3_000));
        let actual = [
            p.rms_mm,
            p.lead_rms_mm,
            p.peak_mm,
            p.lead_peak_mm,
            r.rms_mm,
            r.lead_rms_mm,
            r.peak_mm,
            r.lead_peak_mm,
        ];
        for (value, reference) in actual.into_iter().zip(expected) {
            assert!(
                (value - reference).abs() < 0.05,
                "{value} vs {reference}, delay={delay} sharp={sharp}"
            );
        }
    }
    Ok(())
}
