//! Long-running virtual clock. No listener, capture file or hardware.
use super::*;
use crate::Packet;
use std::time::Instant;
pub(crate) mod network;

#[derive(Default, Debug, PartialEq, Serialize)]
pub(crate) struct Counts {
    virtual_seconds: u64,
    pub(crate) ticks: u64,
    pub(crate) positions: u64,
    pub(crate) invalidations: u64,
    pub(crate) blocked_ticks: u32,
    pub(crate) board_reconnects: u64,
    pub(crate) sequence_holes: u64,
    pub(crate) duplicates: u64,
    pub(crate) late: u64,
    pub(crate) coalesced: u64,
    pub(crate) expired: u64,
    max_knee_error_deg: f64,
    max_ankle_error_mm: f64,
}

#[derive(Serialize)]
pub(crate) struct Report {
    #[serde(flatten)]
    pub(crate) counts: Counts,
    wall_ms: u128,
    tick_p99_upper_us: Option<usize>,
    tick_max_ns: u128,
    ticks_over_2ms: u64,
}

// Inverse geometry for a seated bend, deep crouch and unilateral step.
// Both feet remain planted except for the stepping leg.
pub(crate) struct Motion {
    pub(crate) pitch: [f64; 6],
    pub(crate) head: V,
    pub(crate) ankles: [V; 2],
}
pub(crate) fn reference(ms: u64, side: usize) -> Motion {
    let pulse = |start| {
        (std::f64::consts::PI * ms.saturating_sub(start).min(2000) as f64 / 2000.)
            .sin()
            .powi(2)
    };
    let sit = pulse(800);
    let squat = pulse(2800);
    let step = pulse(4800);
    let hip = (-20. * sit - 30. * squat).to_radians();
    let chest = (-25. * sit - 40. * squat).to_radians();
    let thigh = (90. * sit + 65. * squat).to_radians();
    let shin = (-45. * squat).to_radians();
    let mut pitch = [hip, chest, thigh, thigh, shin, shin];
    pitch[2 + side] += 50_f64.to_radians() * step;
    pitch[4 + side] -= 25_f64.to_radians() * step;
    let up = |angle: f64| V::new(0., angle.cos(), angle.sin());
    let pelvis = V::Y * 0.08 + (up(thigh) + up(shin)) * 0.44;
    let head = pelvis + up((hip + chest) * 0.5) * 0.26 + up(chest) * 0.47;
    let ankles = std::array::from_fn(|i| {
        pelvis + V::X * [-0.13, 0.13][i] - (up(pitch[i + 2]) + up(pitch[i + 4])) * 0.44
    });
    Motion {
        pitch,
        head,
        ankles,
    }
}

fn feed(board: &mut Board, id: u16, us: u64, ms: u64, pitch: f64) {
    if !ms.is_multiple_of(10) {
        return;
    }
    if (id == 5 && (7000..7200).contains(&ms)) || (id == 1 && (7500..7700).contains(&ms)) {
        return;
    }
    let mut packet = Packet {
        board: id,
        us,
        // The fault status consumes an extra sequence number each cycle.
        seq: us / 10_000
            + 1
            + if id == 4 {
                us / 10_000_000 + u64::from(ms > 8500)
            } else {
                0
            },
        kind: 17,
        rssi: None,
        rotations: vec![(0, Q::from_rotation_x(pitch).to_array())],
        metadata: Default::default(),
    };
    if id == 2 && ms == 9000 {
        // A pending rotation must be retired when the board restarts.
        board.ingest(&packet, &packet.metadata);
        packet.kind = 3;
        packet.rotations.clear();
    }
    if id == 5 && ms == 7200 {
        // Twenty queued arrivals before the current sample, all at one timestamp.
        packet.seq -= 20;
        for _ in 0..20 {
            board.ingest(&packet, &packet.metadata);
            packet.seq += 1;
        }
    }
    if id == 4 && ms == 8500 {
        board.ingest(&packet, &packet.metadata);
        packet.rotations.clear();
        packet.kind = 15;
        packet.metadata.sensors.push((0, 2));
        packet.seq += 1;
    }
    if id == 4 && ms == 8520 {
        packet.metadata.sensors.push((0, 1));
    }
    board.ingest(&packet, &packet.metadata);
    if id == 3 && ms == 7300 {
        packet.rotations[0].1 = Q::from_rotation_x(1.).to_array();
        board.ingest(&packet, &packet.metadata);
        packet.seq -= 1;
        board.ingest(&packet, &packet.metadata);
    }
}

pub(crate) fn run(cycles: u32) -> Result<Report> {
    let mut session = Session::default();
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(6);
    let mut bytes = Vec::with_capacity(256);
    let mut counts = Counts {
        virtual_seconds: u64::from(cycles) * 10,
        ..Default::default()
    };
    let mut histogram = [0u64; 2002];
    let mut tick_max_ns = 0;
    let mut ticks_over_2ms = 0;
    let mut valid = false;
    let mut registered = false;
    let start = Instant::now();
    for us in (0..counts.virtual_seconds * 1_000_000).step_by(TICK as usize) {
        let begin = Instant::now();
        let ms = us / 1000 % 10_000;
        let m = reference(ms, ((us / 10_000_000) % 2) as usize);
        let batch = ms.is_multiple_of(10) && !(8000..8200).contains(&ms);
        if batch {
            stance::headset(&mut session, us, m.head, &mut bytes)?;
        }
        for (i, b) in boards.iter_mut().enumerate() {
            let id = i as u16 + 1;
            feed(b, id, us, ms, m.pitch[i]);
            b.snapshot_at(id, us, &mut snapshots, i);
        }
        let solve = session.step(us, &snapshots, &mut solver)?;
        let usable = us >= 500_000
            && !(7590..7710).contains(&ms)
            && !(8090..8200).contains(&ms)
            && !(9000..9510).contains(&ms);
        ensure!(
            session.candidate(us, &solve, 0).is_some() == usable,
            "waist eligibility at {us} us"
        );
        for i in 0..2 {
            let point = session.joint(us, &solve, i + 1);
            let missing = if i == 0 {
                (7090..7210).contains(&ms)
            } else {
                (8500..8520).contains(&ms)
            };
            ensure!(
                point.is_some() == (usable && !missing),
                "leg {i} eligibility at {us} us"
            );
            if let Some(point) = point {
                let error = point.distance(m.ankles[i]) * 1000.;
                let knee = (solve.frame.knee_deg[i]
                    - (m.pitch[2 + i] - m.pitch[4 + i]).to_degrees())
                .abs();
                ensure!(
                    error.is_finite() && knee.is_finite(),
                    "invalid leg at {us} us"
                );
                counts.max_ankle_error_mm = counts.max_ankle_error_mm.max(error);
                counts.max_knee_error_deg = counts.max_knee_error_deg.max(knee);
            }
        }
        bytes.clear();
        session.publish(
            us,
            &solve,
            batch,
            &mut MockWriter {
                data: &mut bytes,
                blocked: (7570..7620).contains(&ms),
            },
        )?;
        let mut stream = bytes.as_slice();
        while let Some(msg) = receive(&mut stream)? {
            match msg.event {
                Some(Event::Added(d)) if d.id == 1 && !registered => registered = true,
                Some(Event::Position(p)) if p.id == 1 && registered && usable => {
                    let pose = decode_pose(&p).ok_or_else(|| anyhow::anyhow!("invalid waist"))?;
                    let expected = session.candidate(us, &solve, 0).unwrap();
                    ensure!(
                        pose.position.distance(expected.position) < 1e-5
                            && pose.rotation.angle_between(expected.rotation) < 1e-5,
                        "stale pose"
                    );
                    counts.positions += 1;
                    valid = true;
                }
                Some(Event::Status(s)) if s.id == 1 && registered && s.state == BUSY => {
                    counts.invalidations += u64::from(valid);
                    valid = false;
                }
                _ => anyhow::bail!("unexpected bridge message at {us} us"),
            }
        }
        ensure!(
            valid == (usable || (7590..7620).contains(&ms)),
            "remote validity at {us} us"
        );
        let ns = begin.elapsed().as_nanos();
        tick_max_ns = tick_max_ns.max(ns);
        ticks_over_2ms += u64::from(ns > 2_000_000);
        histogram[ns.div_ceil(1000).min(2001) as usize] += 1;
        counts.ticks += 1;
    }
    counts.blocked_ticks = session.writer.blocked_ticks;
    bytes.clear();
    session.close(&mut bytes)?;
    let mut stream = bytes.as_slice();
    ensure!(
        matches!(
            receive(&mut stream)?.and_then(|m| m.event),
            Some(Event::Status(Status { id: 1, state: 0 }))
        ) && stream.is_empty(),
        "missing disconnect"
    );
    for b in boards {
        let s = b.stats;
        ensure!(
            s.rotations == s.published + s.coalesced + s.expired,
            "unaccounted rotation"
        );
        counts.board_reconnects += s.reconnects;
        counts.sequence_holes += s.holes;
        counts.duplicates += s.duplicate;
        counts.late += s.late;
        counts.coalesced += s.coalesced;
        counts.expired += s.expired;
    }
    let mut cumulative = 0;
    let tick_p99_upper_us = histogram[..=2000].iter().position(|n| {
        cumulative += n;
        cumulative * 100 >= counts.ticks * 99
    });
    Ok(Report {
        counts,
        wall_ms: start.elapsed().as_millis(),
        tick_p99_upper_us,
        tick_max_ns,
        ticks_over_2ms,
    })
}

#[test]
fn repeated_faults_and_motion_are_deterministic() -> Result<()> {
    let c = run(2)?.counts;
    println!("{c:?}");
    assert_eq!(c, run(2)?.counts);
    assert_eq!(c.ticks, 10_000);
    assert_eq!(c.board_reconnects, 2);
    assert_eq!(c.invalidations, 6);
    assert_eq!(c.coalesced, 40);
    assert_eq!(c.expired, 4);
    assert_eq!(c.sequence_holes, 40);
    assert_eq!((c.duplicates, c.late), (2, 2));
    assert_eq!(c.positions, 1780);
    assert_eq!(c.blocked_ticks, 50);
    assert!(c.max_ankle_error_mm < 14.);
    assert!(c.max_knee_error_deg < 0.75);
    Ok(())
}
