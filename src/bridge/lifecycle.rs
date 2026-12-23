//! Offline regressions at the framed input and output boundaries.
use super::*;

fn rig() -> Result<Engine> {
    Engine::new(false)
}

fn solve(engine: &mut Engine, us: u64) -> Result<Solved> {
    mock_boards(us, &mut engine.boards, &mut engine.snapshots);
    engine
        .session
        .step(us, &engine.snapshots, &mut engine.solver)
}

fn warm(engine: &mut Engine) -> Result<Solved> {
    for ms in (0..=520).step_by(10) {
        let mut data = Vec::new();
        mock_input(ms, Q::IDENTITY, 0., &mut data)?;
        engine.tick(ms, &data, 3, &mut Vec::new())?;
    }
    assert!(engine.session.writer.has_devices());
    solve(engine, 530_000)
}

fn headset(rotation: Q, shift: f64) -> Result<Vec<u8>> {
    let mut data = Vec::new();
    let head = Pose::new(V::new(1. + shift, 1.69, -2.), rotation)?;
    send(&mut data, Event::Position(position(0, head, Some(FULL))))?;
    Ok(data)
}

#[test]
fn same_tick_resolve_supersedes_motion_and_partial_timeout_stops_writer() -> Result<()> {
    let mut engine = rig()?;
    let old = warm(&mut engine)?;
    let current = engine
        .session
        .step(530_000, &engine.snapshots, &mut engine.solver)?;
    assert!(engine.session.candidate(530_000, &old, 0).is_none());
    assert!(engine.session.candidate(530_000, &current, 0).is_some());
    engine.session.input(531_000, &[8, 0])?;
    let mut bytes = Vec::new();
    assert!(
        engine
            .session
            .publish(631_000, &current, false, &mut bytes)
            .is_err()
    );
    assert!(bytes.is_empty());
    assert!(!engine.session.writer.has_devices());
    assert!(!engine.session.decoder.pending());
    Ok(())
}

#[test]
fn version_must_finish_before_deadline_even_between_ticks() -> Result<()> {
    let mut version = Vec::new();
    send(&mut version, Event::Version(Version { protocol: VERSION }))?;
    for elapsed in [999_999, 1_000_000, 1_000_001] {
        let mut engine = rig()?;
        solve(&mut engine, 10)?;
        engine.session.input(990_010, &version[..1])?;
        let result = engine.session.input(10 + elapsed, &version[1..]);
        assert_eq!(result.is_ok(), elapsed < 1_000_000);
        assert_eq!(engine.session.negotiated, elapsed < 1_000_000);
        assert!(!engine.session.decoder.pending());
    }
    Ok(())
}

#[test]
fn abrupt_loss_and_corrupt_streams_cannot_replay_across_reconnect() -> Result<()> {
    for fault in [
        &[][..],                      // EOF in a partial frame
        &[4, 0, 0, 0],                // empty payload
        &[1, 4, 0, 0],                // oversized frame
        &[5, 0, 0, 0, 0xff],          // invalid protobuf
        &[8, 0, 0, 0, 0x32, 2, 8, 3], // incompatible version
        &[0; 4097],                   // read budget
    ] {
        let mut engine = rig()?;
        let old = warm(&mut engine)?;
        let mut bytes = Vec::new();
        engine.session.publish(
            530_000,
            &old,
            true,
            &mut MockWriter {
                data: &mut bytes,
                blocked: true,
            },
        )?;
        assert_eq!(engine.session.writer.blocked_ticks, 1);
        if fault.is_empty() {
            engine.session.input(531_000, &[8, 0])?;
        } else {
            bytes = headset(Q::IDENTITY, 2.)?;
            bytes.extend_from_slice(fault);
        }
        assert!(engine.session.input(532_000, &bytes).is_err());
        assert!(!engine.session.writer.has_devices());
        assert!(!engine.session.decoder.pending());
        assert!(engine.session.inputs.iter().all(|i| i.id.is_none()));

        let heading = Q::from_rotation_y(-1.2);
        let mut peer = Peer {
            expected_shift: 3.,
            ..Peer::default()
        };
        let mut report = Report::default();
        for ms in (0..=500).step_by(10) {
            let us = 540_000 + ms * 1000;
            bytes.clear();
            mock_input(ms, heading, 3., &mut bytes)?;
            if ms == 0 {
                send(&mut bytes, Event::Version(Version { protocol: VERSION }))?;
            }
            engine.session.input(us, &bytes)?;
            let current = solve(&mut engine, us)?;
            bytes.clear();
            if ms == 0 {
                engine.session.publish(us, &old, true, &mut bytes)?;
                assert!(
                    bytes.is_empty(),
                    "previous session registered during calibration"
                );
            }
            engine.session.publish(us, &current, true, &mut bytes)?;
            peer.inspect(&bytes, heading, &mut report)?;
            assert_eq!(peer.valid, [ms == 500; 3]);
        }
        assert_eq!((report.registrations, report.positions), (3, 3));
        assert!(report.max_position_error_m < 0.0001);
        assert!(report.max_orientation_error_deg < 0.01);
    }
    Ok(())
}

#[test]
fn recovered_head_does_not_revalidate_a_pre_loss_solve() -> Result<()> {
    let mut engine = rig()?;
    let old = warm(&mut engine)?;
    let mut bytes = Vec::new();
    for state in [BUSY, OK] {
        send(&mut bytes, Event::Status(Status { id: 0, state }))?;
    }
    bytes.extend(headset(Q::IDENTITY, 0.5)?);
    engine.session.input(530_000, &bytes)?;
    bytes.clear();
    engine.session.publish(530_000, &old, true, &mut bytes)?;
    let mut peer = Peer {
        added: [true; 3],
        valid: [true; 3],
        expected_shift: 0.5,
        ..Peer::default()
    };
    let mut report = Report::default();
    peer.inspect(&bytes, Q::IDENTITY, &mut report)?;
    assert_eq!((report.positions, report.invalidations), (0, 3));
    let current = solve(&mut engine, 532_000)?;
    bytes.clear();
    engine
        .session
        .publish(532_000, &current, true, &mut bytes)?;
    peer.inspect(&bytes, Q::IDENTITY, &mut report)?;
    assert_eq!(report.positions, 3);
    assert!(report.max_position_error_m < 0.0001);
    Ok(())
}

#[test]
fn vertical_neutral_defers_alignment_and_later_tilt_keeps_heading() -> Result<()> {
    let mut engine = rig()?;
    let vertical = Q::from_rotation_x(std::f64::consts::FRAC_PI_2);
    let yaw = Q::from_rotation_y(0.73);
    let mut peer = Peer::default();
    let mut report = Report::default();
    for ms in (0..=1110).step_by(10) {
        let mut data = Vec::new();
        if ms == 0 {
            mock_input(0, vertical, 0., &mut data)?;
            send(&mut data, Event::Version(Version { protocol: VERSION }))?;
        }
        let rotation = if (600..1110).contains(&ms) {
            -yaw * Q::from_rotation_x(0.4) * Q::from_rotation_z(-0.6)
        } else {
            vertical
        };
        data.extend(headset(rotation, 0.)?);
        let mut out = Vec::new();
        let us = ms * 1000;
        let mut batch = false;
        for chunk in data.chunks(1) {
            batch |= engine.session.input(us, chunk)?;
        }
        let current = solve(&mut engine, us)?;
        engine.session.publish(us, &current, batch, &mut out)?;
        peer.inspect(&out, yaw, &mut report)?;
        assert_eq!(peer.added, [ms >= 1100; 3]);
    }
    assert_eq!(report.positions, 6);
    assert!(report.max_position_error_m < 0.0001);
    assert!(report.max_orientation_error_deg < 0.01);
    Ok(())
}

#[test]
fn stalled_solve_expires_only_the_affected_chain_before_retry() -> Result<()> {
    for role in ["left_foot", "left_shin", "left_thigh", "chest", "hip"] {
        let mut engine = rig()?;
        warm(&mut engine)?;
        for us in (540_000..=620_000).step_by(10_000) {
            sample_boards(us, &mut engine.boards, &mut engine.snapshots, |i| {
                (crate::body::ROLES[i] != role).then_some(Q::IDENTITY)
            });
        }
        engine.session.input(620_000, &headset(Q::IDENTITY, 0.)?)?;
        let frame = engine
            .session
            .step(620_000, &engine.snapshots, &mut engine.solver)?;
        assert_eq!(frame.frame.input_age_us[role], 90_000);
        let mut bytes = Vec::new();
        assert!(engine.session.candidate(629_999, &frame, 1).is_some());
        engine.session.publish(
            629_999,
            &frame,
            true,
            &mut MockWriter {
                data: &mut bytes,
                blocked: true,
            },
        )?;
        engine.session.publish(630_000, &frame, false, &mut bytes)?;
        let mut peer = Peer {
            added: [true; 3],
            valid: [true; 3],
            ..Peer::default()
        };
        let mut report = Report::default();
        peer.inspect(&bytes, Q::IDENTITY, &mut report)?;
        let torso_ok = role.starts_with("left_");
        assert_eq!(peer.valid, [torso_ok, false, torso_ok], "{role}");
        assert_eq!(report.positions, if torso_ok { 2 } else { 0 });
        assert_eq!(report.invalidations + report.positions, 3);
    }
    Ok(())
}

#[test]
fn output_bounds_apply_after_transform_per_role() -> Result<()> {
    let mut engine = rig()?;
    warm(&mut engine)?;
    engine.session.input(540_000, &headset(Q::IDENTITY, 99.)?)?;
    let current = solve(&mut engine, 540_000)?;
    let mut bytes = Vec::new();
    engine
        .session
        .publish(540_000, &current, true, &mut bytes)?;
    let mut peer = Peer {
        added: [true; 3],
        valid: [true; 3],
        expected_shift: 99.,
        ..Peer::default()
    };
    let mut report = Report::default();
    peer.inspect(&bytes, Q::IDENTITY, &mut report)?;
    assert_eq!(peer.valid, [true, true, false]);
    assert_eq!(report.invalidations, 1);
    assert!(report.max_position_error_m < 0.0001);
    Ok(())
}
