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
    // Measured: the post-handshake window that treats a far-behind sequence as a new epoch is
    // the only way a late datagram gets accepted; without reboots it all but disappears.
    let with = run(hostile(), 32, 300, SEED, Board::default);
    let without = run(
        Profile {
            reboot: Default::default(),
            ..hostile()
        },
        32,
        300,
        SEED,
        Board::default,
    );
    assert!(with.false_accept > 50, "{}", with.false_accept);
    assert!(without.false_accept <= 5, "{}", without.false_accept);
    assert!(without.false_reject == 0 && without.false_disc_events == 0);
}

#[test]
#[ignore = "prints the per-profile table; run with --release -- --ignored --nocapture"]
fn report_profiles() {
    println!("{}", Report::header());
    for p in profiles() {
        println!("{}", run(p, 32, 300, SEED, Board::default).row());
    }
    for n in [6, 64] {
        println!("{}", run(hostile(), n, 300, SEED, Board::default).row());
    }
}
