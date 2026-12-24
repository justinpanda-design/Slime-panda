//! Leg-board gap schedule and probe for the pose-prior study (docs/prior.md).
//! Opt-in: a plain run has no `Gaps` and no `Probe`, and is unchanged.
#[cfg(test)]
mod eval;

use super::{clip::START_US, score::Acc};
use crate::prior::Fill;
use crate::tracking::Snapshot;

pub(super) const LEGS: [usize; 4] = [2, 3, 4, 5];
pub(super) const DUR_MS: [u64; 5] = [100, 200, 400, 700, 1000];
const RECOVERY_US: u64 = 500_000;

/// One leg board drops for 100 to 1000 ms every `PERIOD_US`, cycling over the
/// four leg boards and five durations.
#[derive(Clone, Copy, Debug)]
pub(super) struct Gaps;

impl Gaps {
    const FIRST_US: u64 = START_US + 500_000;
    const PERIOD_US: u64 = 2_000_000;
    pub fn nth(k: u64) -> (usize, u64, u64) {
        let from = Self::FIRST_US + k * Self::PERIOD_US;
        (
            LEGS[((k + k / 5) % 4) as usize],
            from,
            from + DUR_MS[(k % 5) as usize] * 1000,
        )
    }
    fn index(us: u64) -> Option<u64> {
        us.checked_sub(Self::FIRST_US).map(|d| d / Self::PERIOD_US)
    }
    pub fn covers(&self, board: usize, at: u64) -> bool {
        Self::index(at).is_some_and(|k| {
            let (b, from, to) = Self::nth(k);
            b == board && (from..to).contains(&at)
        })
    }
}

#[derive(Default)]
pub(super) struct Sink {
    pub ankle: Acc,
    pub knee: Acc,
    pub angle: Acc,
    pub floor: Acc,
    pub ticks: usize,
    pub ready: usize,
}

/// Per-gap results: `[gap window, recovery window]` for each gap index.
pub(super) struct Probe<'a> {
    pub fill: Fill<'a>,
    pub sinks: Vec<[Sink; 2]>,
}

impl<'a> Probe<'a> {
    #[cfg(test)]
    pub fn new(fill: Fill<'a>) -> Self {
        Self {
            fill,
            sinks: Vec::new(),
        }
    }
    pub fn apply(&mut self, us: u64, snaps: &mut [Snapshot]) {
        self.fill.apply(us, snaps);
    }
    pub fn after(&mut self, status: &str) {
        self.fill.after(status);
    }
    /// `score` writes one tick's error into the sink of the window `us` is in.
    pub fn scored(&mut self, us: u64, ready: bool, score: impl FnOnce(&mut Sink)) {
        let Some(k) = Gaps::index(us) else { return };
        let (_, from, to) = Gaps::nth(k);
        let phase = if us < from {
            return;
        } else if us < to {
            0
        } else if us < to + RECOVERY_US {
            1
        } else {
            return;
        };
        while self.sinks.len() <= k as usize {
            self.sinks.push(Default::default());
        }
        let s = &mut self.sinks[k as usize][phase];
        s.ticks += 1;
        if ready {
            s.ready += 1;
            score(s);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        prior::Kind,
        sim::{clip::Clip, profile::Profile, run::run_probed, study::Study},
    };
    use glam::DQuat as Q;

    fn walk() -> Clip {
        let frames = (0..1200)
            .map(|n| {
                let t = n as f64 / 120.;
                let mut s = [Q::IDENTITY; 6];
                for side in 0..2 {
                    let w = std::f64::consts::TAU * (t + 0.5 * side as f64);
                    s[2 + side] = Q::from_rotation_x(0.4 * w.sin());
                    s[4 + side] = Q::from_rotation_x(0.4 * w.sin() - 0.3 * (1. - w.cos()));
                }
                s
            })
            .collect();
        Clip::new(frames).unwrap()
    }

    #[test]
    fn schedule_cycles_boards_and_durations_without_overlap() {
        for k in 0..40 {
            let (b, from, to) = Gaps::nth(k);
            assert!(LEGS.contains(&b) && to - from == DUR_MS[(k % 5) as usize] * 1000);
            assert!(Gaps.covers(b, from) && !Gaps.covers(b, to) && !Gaps.covers(b ^ 1, from));
            assert!(to + RECOVERY_US <= Gaps::nth(k + 1).1);
        }
    }

    #[test]
    fn a_fill_keeps_the_solver_available_through_a_gap_and_native_does_not() {
        let study = Study {
            gaps: Some(Gaps),
            ..Default::default()
        };
        let ticks = |kind| {
            let mut p = Probe::new(Fill::new(kind, None));
            let run = run_probed(
                "w",
                &walk(),
                Profile::Clean,
                Profile::Clean.params(),
                1,
                &study,
                Some(&mut p),
            )
            .unwrap();
            let t: usize = p.sinks.iter().map(|s| s[0].ticks).sum();
            let r: usize = p.sinks.iter().map(|s| s[0].ready).sum();
            (t, r, run.report.availability, p.fill.filled_ticks)
        };
        let (nt, nr, _, nf) = ticks(Kind::Off);
        let (ht, hr, _, hf) = ticks(Kind::Hold);
        assert_eq!(nt, ht);
        assert!(nt > 500 && nr < nt / 2 && nf == 0, "{nt} {nr} {nf}");
        assert_eq!(hr, ht);
        assert!(hf > 0);
    }
}
