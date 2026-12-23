use super::*;
use std::hint::black_box;

fn packet(seq: u64) -> protocol::Packet {
    let mut frame = [0; 31];
    frame[3] = 17;
    frame[13] = 1;
    frame[26..30].copy_from_slice(&1f32.to_be_bytes());
    frame[4..12].copy_from_slice(&seq.to_be_bytes());
    protocol::decode(&frame, seq * 10_000, 1).unwrap()
}

#[test]
fn stop_drains_full_queue_in_order_and_flushes_footer() -> Result<()> {
    let state = Mutex::new(Shared::default());
    let stop = AtomicBool::new(false);
    let (tx, rx) = mpsc::sync_channel(2);
    let mut bytes = Vec::new();
    thread::scope(|scope| {
        let guard = shutdown::StopOnDrop(&stop);
        let (ready, filled) = mpsc::channel();
        let (resume, wait) = mpsc::channel();
        let stopped = &stop;
        let shared = &state;
        let producer = scope.spawn(move || {
            for seq in 1..=3 {
                enqueue(&tx, packet(seq), shared)?;
            }
            ready.send(())?;
            wait.recv()?;
            assert!(stopped.load(Ordering::Relaxed));
            drop(tx);
            Ok(())
        });
        filled.recv()?;
        drop(guard);
        resume.send(())?;
        let consumer = scope.spawn(|| shutdown::drain(&mut bytes, rx, &state));
        shutdown::join([("producer", producer), ("consumer", consumer)])
    })?;
    let mut expected = Vec::new();
    for seq in 1..=2 {
        crate::write(&mut expected, &packet(seq))?;
    }
    expected.extend_from_slice(b"END 1\n");
    assert_eq!(bytes, expected);
    Ok(())
}

#[test]
fn disconnected_queue_and_worker_failures_are_reported() {
    struct BrokenFlush;
    impl io::Write for BrokenFlush {
        fn write(&mut self, data: &[u8]) -> io::Result<usize> {
            Ok(data.len())
        }
        fn flush(&mut self) -> io::Result<()> {
            Err(io::Error::other("flush failed"))
        }
    }
    let (tx, rx) = mpsc::sync_channel(1);
    drop(rx);
    let state = Mutex::new(Shared::default());
    assert!(enqueue(&tx, packet(1), &state).is_err());
    assert_eq!(state.lock().unwrap().dropped_records, 0);
    thread::scope(|scope| {
        let a = scope.spawn(|| anyhow::bail!("save failed"));
        let (_, empty) = mpsc::sync_channel(1);
        let b = scope.spawn(|| shutdown::drain(BrokenFlush, empty, &state));
        let error = shutdown::join([("registry", a), ("recording", b)]).unwrap_err();
        assert_eq!(
            error.to_string(),
            "registry worker: save failed; recording worker: flush failed"
        );
    });
}

#[test]
fn unwinding_signals_stop_and_worker_panic_is_named() {
    let stop = AtomicBool::new(false);
    thread::scope(|scope| {
        let worker = scope.spawn(|| {
            let _guard = shutdown::StopOnDrop(&stop);
            panic!("synthetic failure");
        });
        let error = shutdown::join([("synthetic", worker)]).unwrap_err();
        assert_eq!(error.to_string(), "synthetic worker panicked");
        assert!(stop.load(Ordering::Relaxed));
    });
}

#[test]
fn dashboard_profile_is_opt_in() -> Result<()> {
    let mut dashboard = Dashboard {
        profile: None,
        elapsed_us: TICK,
        tick_hz: 500.,
        ingress_p99_us: None,
        malformed: 0,
        dropped_records: 0,
        send_errors: 0,
        boards: vec![],
    };
    assert!(serde_json::to_value(&dashboard)?.get("profile").is_none());
    let mut window = profile::Window::default();
    window.record(3 * TICK, Duration::from_nanos(125));
    dashboard.profile = Some(window.report());
    let json = serde_json::to_value(&dashboard)?;
    assert_eq!(json["profile"]["skipped"], 3);
    assert_eq!(json["profile"]["work_p99_ns"], 125);
    Ok(())
}

#[test]
fn tick_profile_resets_after_each_window() {
    let mut window = profile::Window::default();
    for n in 1..=100 {
        window.record(if n == 100 { 2 * TICK } else { n }, Duration::from_nanos(n));
    }
    let r = window.report();
    assert_eq!(
        (
            r.ticks,
            r.work_p99_ns,
            r.work_max_ns,
            r.delay_p99_us,
            r.skipped
        ),
        (100, 99, 100, 99, 2)
    );
    window.record(0, Duration::from_nanos(1));
    let r = window.report();
    assert_eq!((r.ticks, r.work_p99_ns, r.skipped), (1, 1, 0));
}

#[test]
#[ignore = "offline wall-clock measurement; run alone with --ignored --nocapture"]
fn profile_overhead() {
    fn batch(enabled: bool) -> u128 {
        let mut boards = [(); 6].map(|_| Board::default());
        let mut snapshots = Vec::new();
        let mut profile = enabled.then(profile::Window::default);
        let start = Instant::now();
        for tick in 1..=5000 {
            if tick % 5 == 0 {
                let p = packet(tick / 5);
                for b in &mut boards {
                    assert!(b.ingest(&p, &p.metadata));
                }
            }
            let at = profile.as_ref().map(|_| Instant::now());
            for (i, b) in boards.iter_mut().enumerate() {
                b.snapshot_at(i as u16 + 1, tick * TICK, &mut snapshots, i);
            }
            black_box(&snapshots);
            if let (Some(window), Some(at)) = (&mut profile, at) {
                window.record(0, at.elapsed());
                if tick % 500 == 0 {
                    black_box(window.report());
                }
            }
        }
        start.elapsed().as_nanos()
    }
    let mut times = [Vec::new(), Vec::new()];
    for run in 0..24 {
        for index in [run % 2, 1 - run % 2] {
            let ns = batch(index == 1);
            if run >= 3 {
                times[index].push(ns);
            }
        }
    }
    let [off, on] = times.map(|mut v| *v.select_nth_unstable(10).1);
    println!(
        "5000 ticks median ns: off {off}, on {on}, delta {:.1} ns/tick",
        (on as f64 - off as f64) / 5000.
    );
}
