//! The fault schedules of `soak` and `soak::network`, replayed as SVN3 sessions.
//! The old paths score eligibility, board counters and recovery inline; here
//! the same quantities are measured from the SVN3 player and compared.
use super::faults::{self, Schedule, Truth};
use super::*;
use crate::bridge::soak::{
    self,
    network::{self, Gap, Profile, silence::Policy},
};
use crate::skeleton::{Config, Solver, synthetic_roles};

#[derive(Debug, Default, PartialEq)]
struct Outcome {
    random_drops: u64,
    blackout_drops: u64,
    suppressed: u64,
    rejected_late: u64,
    rejected_duplicate: u64,
    scored_ankles: u64,
    available_ankles: u64,
    worst_recovery_ms: u64,
    // Scored, paired and paired-moving ankles.
    outage: [u64; 3],
    after_outage: [u64; 3],
    turn_pairs: u64,
    strict_turn_pairs: u64,
}

impl From<&Profile> for Outcome {
    fn from(p: &Profile) -> Self {
        let window =
            |w: &network::hold::Window| [w.scored_ankles, w.paired_ankles, w.paired_moving_ankles];
        Self {
            random_drops: p.random_drops,
            blackout_drops: p.blackout_drops,
            suppressed: p.suppressed,
            rejected_late: p.rejected_late,
            rejected_duplicate: p.rejected_duplicate,
            scored_ankles: p.scored_ankles,
            available_ankles: p.available_ankles,
            worst_recovery_ms: p.worst_recovery_ms,
            outage: window(&p.outage),
            after_outage: window(&p.after_outage),
            turn_pairs: p.reversal.paired_ankles,
            strict_turn_pairs: p.reversal.strict_pairs,
        }
    }
}

struct Measured {
    outcome: Outcome,
    summary: Summary,
    truth: Truth,
    accepted: [u64; 6],
    // Per tick: waist candidate, left ankle, right ankle.
    eligible: Vec<[bool; 3]>,
    hand_ik: Vec<[bool; 2]>,
}

fn window(s: &Schedule) -> (u64, u64, bool, Policy) {
    let Gap { begin, policy } = s.gap.unwrap_or(Gap::all(0));
    (
        begin,
        begin + 300 + policy.offset(1),
        s.gap.is_some(),
        policy,
    )
}

/// Replay a generated stream and score it exactly as `trial_at` scores itself.
fn measure(s: &Schedule, extra: Vec<Record>) -> Result<Measured> {
    // A calibration reset removes eligibility that the boards alone would allow.
    let reset = extra.iter().any(|r| matches!(r, Record::Reset { .. }));
    let (records, truth) = faults::network(s);
    let data = faults::encode(&faults::splice(records, extra));
    let (begin, end, scheduled, policy) = window(s);
    let mut o = Outcome {
        random_drops: truth.random_drops,
        blackout_drops: truth.blackout_drops,
        suppressed: truth.suppressed,
        ..Default::default()
    };
    let mut pending = false;
    let mut eligible = Vec::new();
    let mut hand_ik = Vec::new();
    let (summary, player) = replay(
        &data[..],
        |f| {
            hand_ik.push(f.hand_ik);
            Ok(())
        },
        |us, p, solved| {
            let ms = us / 1000 % 10_000;
            let moving = (us / TICK / 5000 % 2) as usize;
            let points: [_; 3] = std::array::from_fn(|i| p.session.joint(us, solved, i));
            eligible.push([
                p.session.candidate(us, solved, 0).is_some(),
                points[1].is_some(),
                points[2].is_some(),
            ]);
            if ms < 700 {
                return;
            }
            if ms == end && scheduled {
                pending = true;
            }
            let mut both = true;
            for side in 0..2 {
                let point = points[side + 1];
                let chain = [0, 1, 2 + side, 4 + side];
                let ready = chain
                    .iter()
                    .all(|&i| p.snapshots[i].poses[0].confidence > 0.);
                if reset {
                    assert!(
                        ready || point.is_none(),
                        "eligible without ready boards at {us}"
                    );
                } else {
                    assert_eq!(
                        point.is_some(),
                        ready,
                        "eligibility mismatch at {us} side {side}"
                    );
                }
                assert!(p.session.candidate(us, solved, side + 1).is_none());
                let onset = begin + policy.offset(side);
                if scheduled
                    && (onset + 140..onset + 300).contains(&ms)
                    && policy.drops(2 + side, moving, ms - begin)
                {
                    assert!(point.is_none(), "stale leg during outage at {us}");
                }
                if ms >= 9000 {
                    assert!(ms < 9100 || ready, "failed to recover at {us}");
                } else {
                    o.scored_ankles += 1;
                    let mut pair = false;
                    if point.is_some() {
                        o.available_ankles += 1;
                        pair = true;
                        let strict = chain
                            .iter()
                            .all(|&i| p.snapshots[i].poses[0].age_us.is_some_and(|v| v < 60_000));
                        if side == moving && (5800..5900).contains(&ms) {
                            o.turn_pairs += 1;
                            o.strict_turn_pairs += u64::from(strict);
                        }
                    }
                    let score = |w: &mut [u64; 3]| {
                        w[0] += 1;
                        w[1] += u64::from(pair);
                        w[2] += u64::from(pair && side == moving);
                    };
                    if scheduled {
                        if (begin..end).contains(&ms) {
                            score(&mut o.outage);
                        } else if (end..end + 100).contains(&ms) {
                            score(&mut o.after_outage);
                        }
                    }
                }
                both &= ready;
            }
            if pending && both {
                o.worst_recovery_ms = o.worst_recovery_ms.max(ms - end);
                pending = false;
            }
        },
    )?;
    ensure!(!pending, "missing recovery");
    let mut accepted = [0; 6];
    for (i, board) in player.boards.values().enumerate() {
        o.rejected_late += board.stats.late;
        o.rejected_duplicate += board.stats.duplicate;
        accepted[i] = board.stats.accepted;
        let b = &board.stats;
        ensure!(
            b.rotations == b.published + b.coalesced + b.expired,
            "unaccounted rotation"
        );
    }
    ensure!(summary.ticks == s.ticks, "tick count");
    Ok(Measured {
        outcome: o,
        summary,
        truth,
        accepted,
        eligible,
        hand_ik,
    })
}

fn trial(s: &Schedule) -> Result<Outcome> {
    let p = network::trial_at(
        s.seed,
        (s.ticks / 5000) as u32,
        s.loss,
        s.delay,
        s.gap,
        s.sharp,
    )?;
    Ok(Outcome::from(&p))
}

fn schedule(loss: u64, delay: u64, gap: Option<Gap>, sharp: bool) -> Schedule {
    Schedule {
        loss,
        delay,
        gap,
        sharp,
        ..Schedule::new(42, 2)
    }
}

fn assert_matches(name: &str, s: &Schedule) -> Result<Measured> {
    let svn3 = measure(s, vec![])?;
    let old = trial(s)?;
    assert_eq!(svn3.outcome, old, "{name}");
    assert_eq!(
        svn3.accepted, svn3.truth.expected_accepted,
        "{name}: source order"
    );
    let [waist, left, right] = svn3.summary.registrations;
    assert_eq!(
        (waist, left, right),
        (1, 0, 0),
        "{name}: six boards publish no feet"
    );
    assert_eq!(svn3.summary.disconnects, svn3.summary.registrations);
    Ok(svn3)
}

#[test]
fn silence_schedules_match_the_soak_path() -> Result<()> {
    let mut gaps: Vec<_> = network::silence::schedules().collect();
    gaps.push(Gap::all(3500));
    for gap in gaps {
        let svn3 = assert_matches(&format!("{gap:?}"), &schedule(0, 0, Some(gap), true))?;
        let o = &svn3.outcome;
        // Figures from docs/network-validation.md, now reproduced by SVN3.
        match gap.policy {
            Policy::All if gap.begin != 3500 => {
                assert_eq!((o.outage[1], o.worst_recovery_ms), (180, 10));
            }
            Policy::MovingThigh => assert_eq!((o.blackout_drops, o.outage[1]), (60, 390)),
            Policy::StaggeredThighs => {
                assert_eq!(
                    (o.blackout_drops, o.outage[..2].to_vec()),
                    (120, vec![700, 270])
                );
            }
            Policy::Stationary { heartbeat_ms: 50 } => {
                assert_eq!((o.suppressed, o.outage[1], o.turn_pairs), (240, 600, 100));
            }
            Policy::Stationary { .. } => {
                assert_eq!((o.suppressed, o.outage[1], o.turn_pairs), (280, 180, 40));
                assert_eq!(o.after_outage[1], 200);
            }
            Policy::All => {}
        }
    }
    Ok(())
}
pub(super) type Rows = Vec<(u16, u8, &'static str, Option<u64>, u64)>;

pub(super) struct Tick {
    pub(super) rows: Rows,
    pub(super) rotations: Vec<[f64; 4]>,
    pub(super) joints: [Option<V>; 3],
}

fn tick(snapshots: &[Snapshot], joints: [Option<V>; 3]) -> Tick {
    let poses = snapshots
        .iter()
        .flat_map(|s| s.poses.iter().map(move |p| (s.board, p)));
    Tick {
        rows: poses
            .clone()
            .map(|(b, p)| (b, p.sensor, p.status, p.age_us, p.confidence.to_bits()))
            .collect(),
        rotations: poses.filter_map(|(_, p)| p.xyzw).collect(),
        joints,
    }
}

// The same events, driven the way `soak` drives them: no SVN3 text, no player.
pub(super) fn direct(records: &[Record], ticks: u64) -> Result<Vec<Tick>> {
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut session = Session::default();
    let (mut snapshots, mut bytes, mut out) = (Vec::new(), Vec::new(), Vec::new());
    let mut events = records.iter().peekable();
    for t in 0..ticks {
        let us = t * TICK;
        while let Some(event) = events.next_if(|r| r.us() <= us) {
            match event {
                Record::Anchor { position, .. } => {
                    stance::headset(&mut session, us, V::from_array(*position), &mut bytes)?
                }
                Record::Packet { packet } => {
                    boards[packet.board as usize - 1].ingest(packet, &packet.metadata);
                }
                _ => {}
            }
        }
        for (i, b) in boards.iter_mut().enumerate() {
            b.snapshot_at(i as u16 + 1, us, &mut snapshots, i);
        }
        let solved = session.step(us, &snapshots, &mut solver)?;
        let joints = std::array::from_fn(|i| session.joint(us, &solved, i));
        out.push(tick(&snapshots, joints));
    }
    Ok(out)
}

pub(super) fn replayed(records: &[Record]) -> Result<Vec<Tick>> {
    let data = faults::encode(records);
    let mut out = Vec::new();
    replay(
        &data[..],
        |_| Ok(()),
        |us, p, solved| {
            let joints = std::array::from_fn(|i| p.session.joint(us, solved, i));
            out.push(tick(&p.snapshots, joints));
        },
    )?;
    Ok(out)
}

#[test]
fn svn3_player_matches_a_direct_drive_tick_by_tick() -> Result<()> {
    let gaps: Vec<_> = network::silence::schedules().collect();
    let cases = [
        (30, 40, Some(Gap::all(3500)), true),
        (15, 40, Some(gaps[6]), true),
        (0, 0, Some(gaps[8]), true),
        (5, 40, None, false),
    ];
    for (loss, delay, gap, sharp) in cases {
        let s = schedule(loss, delay, gap, sharp);
        let (a, _) = faults::network(&s);
        let (b, _) = faults::network(&s);
        let (svn3, direct) = (replayed(&a)?, direct(&b, s.ticks)?);
        assert_eq!(svn3.len(), direct.len());
        let (mut eligible, mut joint_mm, mut rot) = (0, 0f64, 0f64);
        for (i, (x, y)) in svn3.iter().zip(&direct).enumerate() {
            assert_eq!(x.rows, y.rows, "board outcomes at tick {i}");
            for (p, q) in x.rotations.iter().zip(&y.rotations) {
                rot = rot.max(
                    p.iter()
                        .zip(q)
                        .map(|(a, b)| (a - b).abs())
                        .fold(0., f64::max),
                );
            }
            for (p, q) in x.joints.iter().zip(&y.joints) {
                assert_eq!(p.is_some(), q.is_some(), "eligibility at tick {i}");
                if let (Some(p), Some(q)) = (p, q) {
                    eligible += 1;
                    joint_mm = joint_mm.max(p.distance(*q) * 1000.);
                }
            }
        }
        println!(
            "{loss}% {delay} ms {gap:?}: {eligible} eligible joints, max joint delta {joint_mm:e} mm, max rotation delta {rot:e}"
        );
        assert!(eligible > 0 && joint_mm < 1e-3 && rot < 1e-12);
    }
    Ok(())
}

#[test]
fn loss_delay_duplication_and_reversal_profiles_match() -> Result<()> {
    for (loss, delay, blackout) in [
        (0, 0, false),
        (0, 0, true),
        (0, 40, false),
        (30, 0, false),
        (0, 40, true),
        (1, 40, true),
        (5, 40, true),
        (15, 40, true),
        (30, 40, true),
    ] {
        for sharp in [false, true] {
            let gap = blackout.then_some(Gap::all(3500));
            let name = format!("{loss}/{delay}/{blackout}/{sharp}");
            let svn3 = assert_matches(&name, &schedule(loss, delay, gap, sharp))?;
            let o = &svn3.outcome;
            println!("{loss}% {delay} ms blackout={blackout} sharp={sharp}: {o:?}");
            if delay > 0 && blackout {
                assert!(o.rejected_late > 0 && o.rejected_duplicate > 0);
            }
            assert_eq!(o.random_drops == 0, loss == 0);
        }
    }
    // Delay across the turn: every outage shape with loss, delay and duplication.
    for gap in network::silence::schedules().filter(|g| !g.policy.stationary()) {
        let name = format!("delayed {gap:?}");
        let svn3 = assert_matches(&name, &schedule(15, 40, Some(gap), true))?;
        assert!(svn3.outcome.rejected_late > 0 && svn3.outcome.rejected_duplicate > 0);
    }
    Ok(())
}

#[test]
fn soak_fault_script_matches_soak_run() -> Result<()> {
    let old = soak::run(2)?.counts;
    let data = faults::encode(&faults::soak_script(2));
    let mut checked = 0;
    let (summary, player) = replay(
        &data[..],
        |_| Ok(()),
        |us, p, solved| {
            let ms = us / 1000 % 10_000;
            let usable = us >= 500_000
                && !(7590..7710).contains(&ms)
                && !(8090..8200).contains(&ms)
                && !(9000..9510).contains(&ms);
            assert_eq!(
                p.session.candidate(us, solved, 0).is_some(),
                usable,
                "waist at {us}"
            );
            for i in 0..2 {
                let missing = if i == 0 {
                    (7090..7210).contains(&ms)
                } else {
                    (8500..8520).contains(&ms)
                };
                assert_eq!(
                    p.session.joint(us, solved, i + 1).is_some(),
                    usable && !missing,
                    "leg {i} at {us}"
                );
            }
            checked += 1;
        },
    )?;
    let sum = |f: fn(&crate::tracking::Stats) -> u64| {
        player.boards.values().map(|b| f(&b.stats)).sum::<u64>()
    };
    let new = (
        summary.ticks,
        sum(|s| s.reconnects),
        sum(|s| s.holes),
        sum(|s| s.duplicate),
        sum(|s| s.late),
        sum(|s| s.coalesced),
        sum(|s| s.expired),
    );
    assert_eq!(checked, 10_000);
    // The only divergence: `soak` stalls its writer for 25 ms per cycle
    // (`blocked_ticks` 50) and loses 4 position messages over two cycles. SVN3
    // has no transport stall, so it publishes all 1,784. Invalidations agree.
    assert_eq!(
        (old.positions, old.blocked_ticks, old.invalidations),
        (1780, 50, 6)
    );
    assert_eq!(
        (summary.positions, summary.invalidations),
        ([1784, 0, 0], [6, 0, 0])
    );
    assert_eq!(
        new,
        (
            old.ticks,
            old.board_reconnects,
            old.sequence_holes,
            old.duplicates,
            old.late,
            old.coalesced,
            old.expired
        )
    );
    Ok(())
}

// Hands follow the head. The left hand is lost explicitly at 4,000 ms (the same
// microsecond as other anchors), reappears at 4,200 ms, then goes silent from
// 5,800 ms until a delayed sample at 6,000 ms that was observed 120 ms earlier.
// The right hand falls silent at 5,000 ms and returns at 5,300 ms.
fn hands(records: &[Record]) -> Vec<Record> {
    let mut extra = vec![Record::Lost {
        us: 4_000_000,
        device: DeviceSlot::Left,
    }];
    for record in records {
        let Record::Anchor {
            us,
            position: [x, y, z],
            device: DeviceSlot::Head,
            ..
        } = *record
        else {
            continue;
        };
        let ms = us / 1000;
        for (device, dx, skip) in [
            (DeviceSlot::Left, -0.3, [4000..4200, 5800..6001]),
            (DeviceSlot::Right, 0.3, [5000..5300, 0..0]),
        ] {
            let observed_us = if matches!(device, DeviceSlot::Left) && ms == 6000 {
                us - 120_000
            } else {
                us
            };
            let delayed = observed_us != us;
            if !delayed && skip.iter().any(|r| r.contains(&ms)) {
                continue;
            }
            extra.push(Record::Anchor {
                us,
                observed_us,
                device,
                position: [x + dx, y - 0.35, z - 0.3],
                xyzw: Q::IDENTITY.to_array(),
            });
        }
    }
    extra
}

#[test]
fn hand_loss_does_not_change_board_outcomes_or_leg_eligibility() -> Result<()> {
    let gap = network::silence::schedules().nth(2);
    let s = schedule(15, 40, gap, true);
    let plain = measure(&s, vec![])?;
    let extra = hands(&faults::network(&s).0);
    let with_hands = measure(&s, extra)?;
    assert_eq!(plain.outcome, with_hands.outcome);
    assert_eq!(plain.accepted, with_hands.accepted);
    assert_eq!(plain.eligible, with_hands.eligible);
    assert_eq!(plain.summary.hand_ik_ticks, [0, 0]);
    let h = &with_hands.hand_ik;
    let at = |ms: u64| h[(ms * 1000 / TICK) as usize];
    // [left, right] inverse kinematics: explicit loss at 4,000 ms (equal
    // timestamps with other anchors), silent expiry of the right hand from
    // 5,000 ms, and an all-board gap (5,800-6,100 ms) that disables both.
    for (ms, expected) in [
        (3990, [true, true]),
        (4000, [false, true]),
        (4100, [false, true]),
        (4210, [true, true]),
        (5110, [true, false]),
        (5310, [true, true]),
        (5890, [false, true]),
        (6010, [false, false]),
        (6200, [true, true]),
    ] {
        assert_eq!(at(ms), expected, "{ms} ms");
    }
    assert_eq!(with_hands.summary.hand_ik_ticks, [9444, 9458]);
    assert_eq!(with_hands.summary.anchor_losses, 1);
    Ok(())
}

#[test]
fn reset_keeps_packet_sequence_and_restarts_calibration() -> Result<()> {
    let s = schedule(15, 40, None, false);
    let plain = measure(&s, vec![])?;
    let reset = measure(&s, vec![Record::Reset { us: 9_000_000 }])?;
    assert_eq!(plain.accepted, reset.accepted);
    assert_eq!(plain.outcome.rejected_late, reset.outcome.rejected_late);
    assert_eq!(
        plain.outcome.rejected_duplicate,
        reset.outcome.rejected_duplicate
    );
    let t = |ms: u64| (ms * 1000 / TICK) as usize;
    let off = (t(9000)..t(20_000))
        .filter(|&i| !reset.eligible[i][0])
        .count();
    let plain_off = (t(9000)..t(20_000))
        .filter(|&i| !plain.eligible[i][0])
        .count();
    // 576 ms of lost waist eligibility, against 66 ms from packet loss alone.
    assert_eq!((off, plain_off), (288, 33));
    assert_eq!(reset.summary.last_calibrated_at_us, Some(9_510_000));
    assert_eq!(plain.eligible[..t(9000)], reset.eligible[..t(9000)]);
    assert!(!reset.eligible[t(9000)][0]);
    assert_eq!(reset.summary.reset_events, 1);
    assert_eq!(reset.summary.calibration_completions, 2);
    Ok(())
}

#[test]
fn silence_after_eof_matches_an_in_stream_blackout() -> Result<()> {
    let ticks = 3800 * 1000 / TICK;
    let mut eof = schedule(0, 0, None, false);
    eof.ticks = ticks;
    eof.cut_us = Some(3_500_000);
    let mut gap = schedule(0, 0, Some(Gap::all(3500)), false);
    gap.ticks = ticks;
    let (a, b) = (measure(&eof, vec![])?, measure(&gap, vec![])?);
    assert_eq!(a.eligible, b.eligible);
    assert_eq!(a.summary.invalidations, b.summary.invalidations);
    assert_eq!(a.summary.positions, b.summary.positions);
    assert_eq!(a.accepted, b.accepted);
    let t = |ms: u64| (ms * 1000 / TICK) as usize;
    let (live, dead) = (a.eligible[t(3500)][0], a.eligible[t(3800) - 1][0]);
    assert!(live && !dead, "waist must expire during the silence");
    let first = (t(3500)..t(3800)).find(|&i| !a.eligible[i][0]).unwrap();
    assert_eq!(
        (first as u64 * TICK / 1000, a.summary.invalidations),
        (3590, [1, 0, 0])
    );
    assert_eq!(a.summary.disconnects, a.summary.registrations);
    Ok(())
}
