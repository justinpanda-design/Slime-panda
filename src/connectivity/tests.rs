use super::channel::{CLEAN, Profile, profiles};
use super::sim::{Report, run};
use crate::tracking::Board;

const SEED: u64 = 20_261_223;

fn hostile() -> Profile {
    *profiles().last().unwrap()
}

#[test]
fn clean_channel_is_lossless_and_correct() {
    let r = run(CLEAN, 6, 30, SEED, Board::default);
    assert_eq!(
        (r.false_reject, r.false_accept, r.false_disc_ticks),
        (0, 0, 0)
    );
    assert_eq!((r.lost, r.reboots, r.unrecovered), (0, 0, 0));
    assert!(r.detect_stale_ms.is_empty() && r.recover_ms.is_empty());
    assert_eq!(r.board_ticks, 6 * 15_000);
    assert_eq!(r.old_live_ticks, 0);
}

#[test]
fn runs_are_deterministic_and_seeded() {
    let key = |r: &Report| {
        (
            r.arrivals,
            r.lost,
            r.false_reject,
            r.false_accept,
            r.old_live_ticks,
            r.recover_ms.iter().map(|v| *v as u64).sum::<u64>(),
        )
    };
    let a = run(hostile(), 8, 20, SEED, Board::default);
    let b = run(hostile(), 8, 20, SEED, Board::default);
    let c = run(hostile(), 8, 20, SEED + 1, Board::default);
    assert_eq!(key(&a), key(&b));
    assert_ne!(key(&a), key(&c));
}

#[test]
fn board_ticks_cover_the_requested_virtual_time_at_64_boards() {
    let r = run(profiles()[1], 64, 10, SEED, Board::default);
    assert_eq!(r.board_ticks, 64 * 5_000);
    assert!(r.arrivals > 0 && r.lost > 0);
}

#[test]
fn outages_are_detected_on_the_documented_thresholds() {
    // STALE is 100 ms and TIMEOUT 1 s; the board reports them within one tick, never early.
    let r = run(profiles()[5], 32, 120, SEED, Board::default);
    assert!(r.detect_stale_ms.len() > 50 && r.detect_off_ms.len() > 20);
    assert!(
        r.detect_stale_ms
            .iter()
            .all(|&v| (100.0..=103.0).contains(&v))
    );
    assert!(
        r.detect_off_ms
            .iter()
            .all(|&v| (1000.0..=1003.0).contains(&v))
    );
    assert_eq!(
        (r.false_reject, r.false_accept, r.false_disc_ticks),
        (0, 0, 0)
    );
}

#[test]
fn stale_acceptance_needs_a_reboot_window() {
    // Measured on the old rule (32 datagrams, a lone far-behind datagram resets the mark): that
    // window is the only way a late datagram gets accepted; without reboots it all but
    // disappears. This pins the old rule through `legacy`, so the comparison below stays honest.
    let with = run(hostile(), 32, 300, SEED, legacy);
    let without = run(
        Profile {
            reboot: Default::default(),
            ..hostile()
        },
        32,
        300,
        SEED,
        legacy,
    );
    assert!(with.false_accept > 50, "{}", with.false_accept);
    assert!(without.false_accept <= 5, "{}", without.false_accept);
    assert!(without.false_reject == 0 && without.false_disc_events == 0);
}

/// The pre-change sequence rule, for before/after runs.
fn legacy() -> Board {
    let mut b = Board::default();
    b.legacy_probe = true;
    b
}

#[test]
fn time_bounded_window_with_confirmation_beats_the_old_rule_on_hostile() {
    // The counts are not pinned: the old rule gave 216 stale acceptances and 5 refusals at
    // 32 boards (docs/connectivity.md). The new rule must remove most acceptances and lose nothing
    // else. Ratios, so a seed or channel change does not break the test for the wrong reason.
    for n in [6, 32] {
        let old = run(hostile(), n, 300, SEED, legacy);
        let new = run(hostile(), n, 300, SEED, Board::default);
        assert!(
            new.false_accept * 4 <= old.false_accept.max(4),
            "{n}: {} vs {}",
            new.false_accept,
            old.false_accept
        );
        assert!(new.false_reject <= old.false_reject, "{n}");
        assert!(new.false_disc_events <= old.false_disc_events, "{n}");
        assert!(new.false_disc_ticks <= old.false_disc_ticks, "{n}");
        assert!(new.unrecovered <= old.unrecovered + 1, "{n}");
        assert!(
            pct_of(&new.detect_stale_ms) <= pct_of(&old.detect_stale_ms),
            "{n}"
        );
    }
}

fn pct_of(v: &[f64]) -> f64 {
    v.iter().copied().fold(0., f64::max)
}

#[test]
fn sender_stamps_give_jitter_and_sample_age_on_a_clean_channel() {
    // Odd boards start 60 s before the 32-bit wrap, so this crosses it.
    let r = run(CLEAN, 6, 120, SEED, Board::default);
    assert!(r.age_err_ms.len() > 6 * 11_000);
    let worst = |v: &[f64]| v.iter().copied().fold(0., f64::max);
    assert!(worst(&r.age_err_ms) < 5., "{}", worst(&r.age_err_ms));
    assert!(worst(&r.jitter_transit_us) < 3_000.);
    assert_eq!((r.withheld_ticks, r.old_live_aware_ticks), (0, 0));
}

#[test]
fn sample_age_never_serves_more_stale_samples_as_live() {
    // Not pinned to a count: the stamps only add information, so the aware server must serve
    // no more old samples as live than the board does, and withhold almost nothing that was
    // young. Both bounds are unmeasured here (docs/timestamp.md), a regression guard only.
    for p in [profiles()[2], hostile()] {
        let r = run(p, 32, 300, SEED, Board::default);
        assert!(r.old_live_aware_ticks <= r.old_live_ticks, "{}", p.name);
        assert!(
            r.false_withheld_ticks * 100 <= r.live_ticks,
            "{}: {} of {}",
            p.name,
            r.false_withheld_ticks,
            r.live_ticks
        );
    }
}

#[test]
#[ignore = "prints what sender stamps add; run with --release -- --ignored --nocapture"]
fn report_timestamps() {
    println!("{}", Report::timing_header());
    for n in [6, 32, 64] {
        for p in profiles() {
            println!("{}", run(p, n, 300, SEED, Board::default).timing_row());
        }
    }
}

#[test]
#[ignore = "prints the before/after table; run with --release -- --ignored --nocapture"]
fn report_profiles() {
    println!("rule  {}", Report::header());
    for n in [6, 32, 64] {
        for p in profiles() {
            println!("old   {}", run(p, n, 300, SEED, legacy).row());
            println!("new   {}", run(p, n, 300, SEED, Board::default).row());
        }
    }
}
