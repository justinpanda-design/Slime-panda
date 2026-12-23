//! Virtual time, no sockets. Hold consumers back without timing races or sleeps.
use super::*;
use crate::{body::ROLES, skeleton::Solver};

const BOARDS: usize = 6;

fn rotation(seq: u64, id: u16) -> protocol::Packet {
    let mut data = [0; 31];
    data[3] = 17;
    data[4..12].copy_from_slice(&seq.to_be_bytes());
    data[13] = 1;
    // Stand still through calibration, then turn at a steady rate.
    let (z, w) = (seq.saturating_sub(100) as f32 * 0.001).sin_cos();
    data[22..26].copy_from_slice(&z.to_be_bytes());
    data[26..30].copy_from_slice(&w.to_be_bytes());
    protocol::decode(&data, seq * 10_000, id).unwrap()
}

fn combined(stalled: bool) -> Result<Duration> {
    let roles = ROLES[..BOARDS]
        .iter()
        .enumerate()
        .map(|(i, role)| (format!("{}:0", i + 1), role.to_string()))
        .collect();
    let mut solver = Solver::build(&Default::default(), &roles, false)?;
    let shared = Mutex::new(Shared::default());
    let (tx, rx) = mpsc::sync_channel(CAPTURE_CAPACITY);
    let (dash, view) = mpsc::sync_channel(DASHBOARD_CAPACITY);
    let latest = Mutex::new(Vec::new());
    let mut capture = b"SVN2 live\n".to_vec();
    let ticks = if stalled { 5000 } else { 1500 };
    let mut frames = 0;
    let mut skipped = 0;
    let start = Instant::now();
    thread::scope(|scope| -> Result<()> {
        let (resume, gate) = mpsc::sync_channel(1);
        let sink = &mut capture;
        let counters = &shared;
        let disk = scope.spawn(move || {
            if stalled {
                gate.recv()?;
            }
            shutdown::drain(io::BufWriter::new(sink), rx, counters)
        });
        let mut snapshots = Vec::new();
        let mut next = 0;
        for tick in 1..=ticks {
            let us = tick * TICK;
            if tick % 5 == 0 {
                for id in 1..=BOARDS as u16 {
                    let p = rotation(tick / 5, id);
                    let mut state = shared.lock().unwrap();
                    let board = state.boards.entry(id).or_default();
                    assert!(board.ingest(&p, &p.metadata));
                    drop(state);
                    enqueue(&tx, p, &shared)?;
                }
            }
            let mut state = shared.lock().unwrap();
            for (i, (&id, board)) in state.boards.iter_mut().enumerate() {
                board.snapshot_at(id, us, &mut snapshots, i);
            }
            let dropped_records = state.dropped_records;
            drop(state);
            let frame = solver.step(us, &snapshots, Default::default());
            if us >= 1_000_000 {
                assert_eq!(frame.status, "tracking");
                assert_eq!(frame.inputs.len(), BOARDS);
                assert_eq!(frame.segments.len(), ROLES.len());
            }
            // Match viewer-only Live::update. No reader until shutdown.
            if us >= next {
                *latest.lock().unwrap() = serde_json::to_vec(&frame)?;
                frames += 1;
                next = us + 16_000;
            }
            if tick % 500 == 0 {
                assert!(snapshots.iter().all(|b| b.stats.published == tick / 5));
                let report = Dashboard {
                    profile: None,
                    elapsed_us: us,
                    tick_hz: 500.,
                    ingress_p99_us: None,
                    malformed: 0,
                    dropped_records,
                    send_errors: 0,
                    boards: std::mem::take(&mut snapshots),
                };
                match dash.try_send(report) {
                    Ok(()) => (),
                    Err(mpsc::TrySendError::Full(_)) => skipped += 1,
                    Err(mpsc::TrySendError::Disconnected(_)) => anyhow::bail!("dashboard closed"),
                }
            }
        }
        drop(tx);
        drop(dash);
        if stalled {
            resume.send(())?;
        }
        shutdown::join([("recording", disk)])
    })?;
    let elapsed = start.elapsed();
    assert_eq!(skipped, ticks / 500 - 1);
    assert_eq!(view.recv()?.elapsed_us, 1_000_000);
    assert!(view.recv().is_err());
    assert_eq!(frames, ticks.div_ceil(8));
    let frame: serde_json::Value = serde_json::from_slice(&latest.into_inner().unwrap())?;
    let last = (frames - 1) * 16_000 + TICK;
    assert_eq!(frame["us"], last);
    assert_eq!(frame["input_age_us"]["hip"], last % 10_000);
    assert_eq!(frame["status"], "tracking");
    assert!(
        frame["segments"]["hip"]["world_xyzw"][1]
            .as_f64()
            .unwrap()
            .abs()
            > 0.1
    );
    let total = ticks as usize / 5 * BOARDS;
    let accepted = total.min(CAPTURE_CAPACITY);
    let drops = (total - accepted) as u64;
    assert_eq!(shared.into_inner().unwrap().dropped_records, drops);
    let mut expected = b"SVN2 live\n".to_vec();
    for i in 0..accepted {
        crate::write(
            &mut expected,
            &rotation((i / BOARDS + 1) as u64, (i % BOARDS + 1) as u16),
        )?;
    }
    expected.extend_from_slice(format!("END {drops}\n").as_bytes());
    assert!(
        capture == expected,
        "capture order, contents or footer changed"
    );
    Ok(elapsed)
}

#[test]
fn concurrent_capture_and_motion_lab() -> Result<()> {
    combined(false)?;
    Ok(())
}

#[test]
fn paused_consumers_preserve_tracking_and_drain() -> Result<()> {
    combined(true)?;
    Ok(())
}

#[test]
fn recording_write_failure_disconnects_producer() -> Result<()> {
    let shared = Mutex::new(Shared::default());
    let (tx, rx) = mpsc::sync_channel(CAPTURE_CAPACITY);
    enqueue(&tx, rotation(1, 1), &shared)?;
    // A fixed-size slice fails mid-record and cannot accept a footer.
    let mut bytes = [0; 16];
    thread::scope(|scope| {
        let disk = scope.spawn(|| shutdown::drain(&mut bytes[..], rx, &shared));
        let error = shutdown::join([("recording", disk)]).unwrap_err();
        assert!(error.to_string().starts_with("recording worker:"));
    });
    assert_eq!(bytes[0], b'{');
    assert!(enqueue(&tx, rotation(2, 1), &shared).is_err());
    assert_eq!(shared.into_inner().unwrap().dropped_records, 0);
    Ok(())
}

#[test]
#[ignore = "release wall-clock measurement"]
fn combined_timing() -> Result<()> {
    for stalled in [false, true] {
        combined(stalled)?;
        let mut times = (0..11)
            .map(|_| combined(stalled))
            .collect::<Result<Vec<_>>>()?;
        times.sort_unstable();
        println!(
            "stalled={stalled}: median {:?}, range {:?}..{:?}",
            times[5], times[0], times[10]
        );
    }
    Ok(())
}
