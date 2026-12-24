use super::*;

fn row(m: &Matrix, fault: &str, mitigation: &str) -> Option<u64> {
    m.get(fault, mitigation).unwrap()
}

// The numbers quoted in docs/steamvr.md. Tick resolution: add up to one tick
// (2 ms) for the sub-tick phase of an asynchronous fault.
#[test]
fn matrix_matches_documented_worst_cases() {
    let m = matrix().unwrap();
    assert_eq!((m.tick_ms, m.window_ms), (2, 1500));
    for (fault, mitigation, expected) in [
        ("fixture phase", "baseline", Some(10)),
        ("fixture phase", "every tick", Some(2)),
        ("worst phase", "baseline", Some(20)),
        ("worst phase", "every tick", Some(2)),
        ("worst phase", "starts activated", Some(0)),
        ("client valid", "baseline", Some(10)),
        ("client valid", "every tick", Some(2)),
        ("first pose", "baseline", Some(40)),
        ("first pose", "ordering: BUSY", Some(40)),
        ("30 ms (soak", "baseline", Some(30)),
        ("30 ms (soak", "holds on EOF", None),
        ("30 ms (soak", "clears on EOF", Some(20)),
        ("blocked invalidation 300", "driver holds on EOF", None),
        (
            "blocked invalidation 300",
            "baseline, driver clears",
            Some(100),
        ),
        ("blocked invalidation 300", "TTL 20", Some(18)),
        ("dropped by driver", "baseline", Some(40)),
        ("dropped by driver", "every tick", Some(30)),
        ("client death", "holds last pose", None),
        ("client death", "TTL 50", Some(48)),
        ("client death", "TTL 10", Some(8)),
        ("client death", "between frames", Some(8)),
        ("client death", "mid-frame", None),
        ("client death", "restart sweep", Some(500)),
        ("pipe closed", "EOF", Some(2)),
    ] {
        assert_eq!(
            row(&m, fault, mitigation),
            expected,
            "{fault} / {mitigation}"
        );
    }
    assert_eq!(row(&m, "TTL 8 ms", "batch"), Some(260));
    assert_eq!(row(&m, "TTL 8 ms", "every tick"), Some(0));
    // A hung driver is noticed only after the pipe buffer fills, then the
    // stall deadline: repeating poses fills it sooner.
    let slow = row(&m, "driver hung", "baseline").unwrap();
    let fast = row(&m, "driver hung", "20 ms + pose").unwrap();
    assert!(fast < slow / 4, "{fast} vs {slow}");
}

#[test]
fn stress_report_keeps_baseline_and_normal_report_has_no_matrix() -> Result<()> {
    let stress = super::super::check(true, false)?;
    assert_eq!(
        (
            stress.positions,
            stress.blocked_ticks,
            stress.coalesced_poses,
            stress.invalidations,
            stress.ignored_before_activation,
            stress.origin_exposure_ms
        ),
        (234, 78, 42, 12, 22, 10)
    );
    assert!(stress.safety.is_some());
    assert!(super::super::check(false, false)?.safety.is_none());
    Ok(())
}

#[test]
fn scenarios_are_deterministic_and_default_policy_is_the_baseline() -> Result<()> {
    let s = Scenario::default();
    let a = run(&s)?;
    let b = run(&Scenario {
        policy: Policy::default(),
        ..s
    })?;
    assert_eq!((a.exposure_ms, a.bytes), (b.exposure_ms, b.bytes));
    assert!(!a.unbounded);
    Ok(())
}
