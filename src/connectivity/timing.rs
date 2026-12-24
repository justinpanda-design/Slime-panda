//! What the server can measure once the sender stamps its samples (docs/timestamp.md).
//!
//! The sender clock is a free-running 32-bit microsecond counter with an unknown
//! offset to the server clock, so one stamp says nothing. Two things follow from
//! differences:
//! - transit jitter, RFC 3550 section 6.4.1: `D = (a_i - a_j) - (s_i - s_j)`,
//!   `J += (|D| - J) / 16`. The offset cancels, and so does the sender's own send
//!   spacing, which the arrival-interval jitter of `tracking::Board` cannot separate.
//! - sample age: transit `a - s` minus its running minimum. The minimum is the
//!   path with the least queuing, so the remainder is the extra delay this sample
//!   suffered. The minimum may rise by at most `DRIFT` of the elapsed time, so a
//!   clock that runs slow and a route change are followed, while a stall of a few
//!   hundred milliseconds is not absorbed.
//!
//! Test-only, like the rest of the study. Not wired into `Board`.
use crate::protocol::timestamp::delta_us;

/// Largest rate by which the minimum transit may rise, per elapsed microsecond.
/// 2.5% covers the study's +-2% sender skew; real crystals are 50 ppm.
const DRIFT: f64 = 0.025;
const RESYNC_US: i64 = 5_000_000;

#[derive(Default)]
pub struct Transit {
    /// Sender clock unwrapped to 64 bits, microseconds.
    unwrapped: i64,
    last: Option<(u64, u32)>,
    first_arrival: u64,
    floor: f64,
    pub jitter: f64,
}

impl Transit {
    /// Forget the clock: the sender rebooted and its counter restarted.
    pub fn reset(&mut self) {
        *self = Self {
            jitter: self.jitter,
            ..Default::default()
        };
    }
    /// One accepted datagram: arrival (server clock, us) and sender stamp.
    /// Returns its estimated extra delay in microseconds, 0 for the least delayed.
    pub fn observe(&mut self, arrival: u64, stamp: u32) -> f64 {
        // A stamp that disagrees with the arrival clock by over 5 s is another counter
        // (a reboot the handshake did not announce, or an old-epoch straggler).
        if let Some((a, s)) = self.last {
            let step = i64::from(delta_us(stamp, s)) - arrival.saturating_sub(a) as i64;
            if step.abs() > RESYNC_US {
                self.reset();
            }
        }
        let (jitter_d, elapsed) = match self.last {
            Some((a, s)) => {
                self.unwrapped += i64::from(delta_us(stamp, s));
                let d = (arrival as i64 - a as i64) - i64::from(delta_us(stamp, s));
                (Some(d), arrival.saturating_sub(a) as f64)
            }
            None => {
                self.first_arrival = arrival;
                (None, 0.)
            }
        };
        let transit = (arrival - self.first_arrival) as f64 - self.unwrapped as f64;
        self.floor = if jitter_d.is_none() {
            transit
        } else {
            transit.min(self.floor + DRIFT * elapsed)
        };
        if let Some(d) = jitter_d {
            self.jitter += (d.unsigned_abs() as f64 - self.jitter) / 16.;
        }
        // Arrivals come in order; a reordered stamp is a small negative step from the last one.
        self.last = Some((arrival, stamp));
        transit - self.floor
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn steady_stream_has_no_jitter_and_no_age_across_the_wrap() {
        let mut t = Transit::default();
        for i in 0..2_000u64 {
            let age = t.observe(
                5_000_000 + i * 10_000 + 3_000,
                (u32::MAX - 5_000_000).wrapping_add((i * 10_000) as u32),
            );
            assert!(age.abs() < 1e-6 && t.jitter < 1e-6, "{i}");
        }
    }

    #[test]
    fn a_released_stall_shows_its_age_and_the_jitter_but_the_floor_stays() {
        let mut t = Transit::default();
        let mut stamp = 0u32;
        let mut at = 1_000_000u64;
        for _ in 0..200 {
            t.observe(at + 3_000, stamp);
            stamp += 10_000;
            at += 10_000;
        }
        // A 500 ms stall: the first released sample is 500 ms late, the last one nearly on time.
        // The floor may rise by 2.5% of the 500 ms of silence, so the age reads 12 ms low.
        let first = t.observe(at + 503_000, stamp);
        assert!((480_000.0..=500_000.).contains(&first), "{first}");
        assert!(t.jitter > 25_000., "{}", t.jitter);
        let next = t.observe(at + 503_100, stamp + 10_000);
        assert!(next > 470_000., "{next}");
        // Back to normal: the age returns to 0 at once, as the floor was not raised.
        let later = t.observe(at + 600_000 + 3_000, stamp + 600_000);
        assert!(later.abs() < 1.0, "{later}");
    }

    #[test]
    fn a_slow_sender_clock_is_followed() {
        // The sender clock runs 2% slow: stamps advance 9.8 ms per 10 ms.
        let mut t = Transit::default();
        let mut worst = 0.0f64;
        for i in 0..6_000u64 {
            let age = t.observe(i * 10_000 + 3_000, (i * 9_800) as u32);
            if i > 100 {
                worst = worst.max(age);
            }
        }
        assert!(worst < 1.0, "{worst}");
    }

    #[test]
    fn reset_forgets_the_old_clock() {
        let mut t = Transit::default();
        for i in 0..50u64 {
            t.observe(i * 10_000, (i * 10_000 + 7_000_000) as u32);
        }
        t.reset();
        let j = t.jitter;
        assert!(t.observe(900_000, 0).abs() < 1e-9 && t.jitter == j);
        // An unannounced restart (the counter jumps back 7 s) is noticed by itself.
        let mut t = Transit::default();
        t.observe(1_000_000, 7_000_000);
        assert!(t.observe(1_010_000, 10_000).abs() < 1e-9);
    }
}
