use crate::{
    body::Frame,
    protocol,
    skeleton::{Config, Solver, replay_frames, synthetic_roles},
    tracking::{self, TICK},
};

// 100 Hz, initially upright. Turn 90 degrees about wire Z (world Y)
// while raising the left thigh 30 degrees and pitching its shin back 60.
fn datagram(kind: u32, board: u16, seq: u64, status: Option<u8>, progress: f64) -> Vec<u8> {
    let mut wire = kind.to_be_bytes().to_vec();
    wire.extend(seq.to_be_bytes());
    let mut append = |id: u8, payload: &[u8]| {
        match kind {
            100 => {
                wire.extend((payload.len() as u16 + 4).to_be_bytes());
                wire.extend(u32::from(id).to_be_bytes());
            }
            101 => wire.extend([payload.len() as u8 + 1, id]),
            _ => unreachable!(),
        }
        wire.extend_from_slice(payload);
    };
    if seq == 0 {
        append(12, &0.75_f32.to_be_bytes());
        append(19, &[0, (-62_i8) as u8]);
    }
    if let Some(status) = status {
        append(15, &[0, status]);
    }
    let pitch = match board {
        3 => 30.,
        5 => -60.,
        _ => 0.,
    };
    let (s, c) = (45. * progress).to_radians().sin_cos();
    let (x, w) = (pitch * progress / 2.).to_radians().sin_cos();
    let mut rotation = vec![0, 1];
    for component in [c * x, s * x, s * w, c * w] {
        rotation.extend((component as f32).to_be_bytes());
    }
    rotation.push(0);
    append(17, &rotation);
    wire
}

fn capture(kind: u32) -> Vec<u8> {
    let mut bytes = b"SVN2 live\n".to_vec();
    for seq in 0_u64..=150 {
        let us = seq * 10_000;
        let progress = (seq.saturating_sub(50) as f64 / 30.).min(1.);
        for board in 1..=6 {
            if board == 6 && (120..132).contains(&seq) {
                continue;
            }
            let status = match (board, seq) {
                (_, 0) | (5, 106) => Some(1),
                (5, 100) => Some(2),
                _ => None,
            };
            let wire = datagram(kind, board, seq, status, progress);
            super::write(&mut bytes, &protocol::decode(&wire, us, board).unwrap()).unwrap();
            if board == 5 && seq == 95 {
                // Rejected arrivals would otherwise disable the shin and undo the turn.
                for old in [95, 94] {
                    let wire = datagram(kind, board, old, Some(2), 0.);
                    let packet = protocol::decode(&wire, us, board).unwrap();
                    super::write(&mut bytes, &packet).unwrap();
                }
            }
        }
    }
    super::finish(&mut bytes, 0).unwrap();
    bytes
}

#[test]
fn wire_to_svn2_preserves_arrivals_and_tracking_counts() {
    let capture = super::parse(&capture(101)[..]).unwrap();
    assert!(!capture.sim);
    assert_eq!(capture.recorder_drops, Some(0));
    let packets = &capture.packets;
    assert_eq!(packets.len(), 151 * 6 - 12 + 2);
    for (i, p) in packets[..6].iter().enumerate() {
        assert_eq!((p.us, p.board, p.seq, p.kind), (0, i as u16 + 1, 0, 101));
        assert_eq!(p.metadata.battery_percent, Some(75.));
        assert_eq!(p.rssi, Some(-62));
        assert_eq!(p.metadata.sensors, [(0, 1)]);
        assert_eq!(p.rotations, [(0, [0., 0., 0., 1.])]);
    }
    let arrivals: Vec<_> = packets
        .iter()
        .filter(|p| p.us == 950_000 && p.board == 5)
        .map(|p| (p.seq, p.metadata.sensors.first().copied()))
        .collect();
    assert_eq!(
        arrivals,
        [(95, None), (95, Some((0, 2))), (94, Some((0, 2)))]
    );

    let stats = tracking::evaluate(packets);
    assert_eq!(stats.len(), 6);
    for id in 1..=6 {
        let s = &stats[&id];
        let accepted = if id == 6 { 139 } else { 151 };
        let valid = if id == 5 { 145 } else { accepted };
        assert_eq!(s.accepted, accepted, "board {id}");
        assert_eq!((s.rotations, s.published), (valid, valid), "board {id}");
        assert_eq!((s.coalesced, s.expired, s.reconnects), (0, 0, 0));
        assert_eq!((s.duplicate, s.late), if id == 5 { (1, 1) } else { (0, 0) });
        assert_eq!((s.holes, s.gaps), if id == 6 { (12, 1) } else { (0, 0) });
    }
}

fn check_turn(frame: &Frame) {
    // The straight right leg sets pelvis height. Facing -X, left is +Z.
    let diagonal = 0.44 * 3_f64.sqrt() / 2.;
    for (joint, expected) in [
        ("pelvis", [0., 0.96, 0.]),
        ("head", [0., 1.69, 0.]),
        ("right_ankle", [0., 0.08, -0.13]),
        ("right_toe", [-0.18, 0., -0.13]),
        ("left_knee", [-0.22, 0.96 - diagonal, 0.13]),
        ("left_ankle", [diagonal - 0.22, 0.74 - diagonal, 0.13]),
    ] {
        let actual = frame.joints[joint];
        for (a, b) in actual.into_iter().zip(expected) {
            assert!((a - b).abs() < 0.002, "{} {joint}: {actual:?}", frame.us);
        }
    }
    assert!((frame.knee_deg[0] - 90.).abs() < 0.2);
    assert!(frame.knee_deg[1].abs() < 0.2);
}

#[test]
fn replay_tracks_turn_sensor_failure_stall_and_recovery() {
    // Protocol 23 declares the full format. The compact format should
    // produce exactly the same frames, including all confidence fields.
    let full = solve_capture(100);
    let compact = solve_capture(101);
    assert_eq!(full.len(), compact.len());
    assert_eq!(
        full.iter().zip(&compact).position(|(a, b)| a != b),
        None,
        "first differing byte"
    );
}

fn solve_capture(kind: u32) -> Vec<u8> {
    let data = capture(kind);
    let mut frames = Vec::new();
    let mut input = super::Reader::new(std::io::BufReader::with_capacity(7, &data[..])).unwrap();
    let solver = Solver::build(&Config::default(), &synthetic_roles(6), input.sim).unwrap();
    let mut tick = 0;
    replay_frames(
        solver,
        || input.next_packet(),
        0,
        1_500_000,
        |frame| {
            let us = frame.us;
            serde_json::to_writer(&mut frames, frame).unwrap();
            assert_eq!(us, tick * TICK);
            tick += 1;
            if us < 500_000 {
                assert_eq!(frame.status, "calibrating");
                assert!(frame.joints.is_empty());
                return Ok(());
            }
            let missing = match us {
                1_000_000..1_060_000 => Some(("left_shin", "sensor_error")),
                1_290_000..1_320_000 => Some(("right_shin", "stale")),
                1_320_000 => Some(("right_shin", "recovering")),
                _ => None,
            };
            if let Some((role, issue)) = missing {
                assert_eq!(frame.status, "partial", "{us}");
                assert_eq!(frame.inputs.len(), 5);
                assert!(!frame.inputs.contains_key(role));
                assert!(!frame.input_age_us.contains_key(role));
                assert_eq!(frame.input_issues[role], issue);
            } else {
                assert_eq!(frame.status, "tracking", "{us}");
                assert_eq!(frame.inputs.len(), 6);
                if (1_322_000..1_330_000).contains(&us) {
                    // The first quiet tick publishes raw pose before confidence returns.
                    assert_eq!(frame.inputs["right_shin"], 0.);
                    assert_eq!(frame.input_issues["right_shin"], "recovering");
                } else {
                    assert!(frame.input_issues.is_empty(), "{us}");
                    assert!(frame.inputs.values().all(|&v| v > 0.));
                }
            }
            if matches!(us, 950_000 | 1_060_000 | 1_330_000 | 1_500_000) {
                check_turn(frame);
            }
            Ok(())
        },
    )
    .unwrap();
    assert_eq!(tick, 753);
    assert_eq!(input.recorder_drops, Some(0));
    frames
}
