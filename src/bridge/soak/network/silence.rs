//! Offline ankle hypotheses. Only host time, thigh receipt age and the
//! currently eligible baseline ankle enter the estimator.
use super::{Serialize, V};

#[derive(Clone, Copy, Default)]
pub(super) struct Track {
    receipts: [Option<(u64, V)>; 7],
}

impl Track {
    pub(super) fn estimate(
        &mut self,
        now: u64,
        age: Option<u64>,
        point: Option<V>,
    ) -> Option<[V; 2]> {
        let (Some(age), Some(p)) = (age, point) else {
            *self = Self::default();
            return point.map(|v| [v; 2]);
        };
        if age == 0 {
            self.receipts.rotate_right(1);
            self.receipts[0] = Some((now, p));
        }
        let Some((at, last)) = self.receipts[0].filter(|(t, _)| now - t == age) else {
            return Some([p; 2]);
        };
        // Compare stopping at the last receipt with retracing up to three
        // receipt intervals. Limit displacement even after a noisy solve.
        let prior = self.receipts[3]
            .filter(|(t, _)| at - t <= 50_000)
            .map_or(last, |(_, v)| v);
        // If two successive displacements already oppose one another,
        // retracing would undo a turn we have actually observed.
        let turned = self.receipts[6].is_some_and(|(t, earlier)| {
            at - t <= 100_000 && (prior - earlier).dot(last - prior) < 0.
        });
        let blend = (age.saturating_sub(30_000) as f64 / 60_000.).min(1.);
        Some(
            [last, if turned { p } else { prior }]
                .map(|target| p + (target - p).clamp_length_max(0.04) * blend),
        )
    }
}

#[derive(Debug, Default, Serialize, PartialEq)]
pub(super) struct Scores {
    stop_rms_mm: f64,
    stop_peak_mm: f64,
    retrace_rms_mm: f64,
    retrace_peak_mm: f64,
}

impl Scores {
    pub(super) fn add(&mut self, [stop, retrace]: [f64; 2]) {
        self.stop_rms_mm += stop * stop;
        self.stop_peak_mm = self.stop_peak_mm.max(stop);
        self.retrace_rms_mm += retrace * retrace;
        self.retrace_peak_mm = self.retrace_peak_mm.max(retrace);
    }

    pub(super) fn finish(&mut self, count: u64) {
        if count > 0 {
            self.stop_rms_mm = (self.stop_rms_mm / count as f64).sqrt();
            self.retrace_rms_mm = (self.retrace_rms_mm / count as f64).sqrt();
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub(crate) struct Gap {
    pub(crate) begin: u64,
    pub(crate) policy: Policy,
}

impl Gap {
    pub(crate) fn all(begin: u64) -> Self {
        Self {
            begin,
            policy: Policy::All,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, PartialEq)]
pub(crate) enum Policy {
    All,
    MovingThigh,
    StaggeredThighs,
    Stationary { heartbeat_ms: u64 },
}

impl Policy {
    pub(crate) fn offset(self, side: usize) -> u64 {
        if matches!(self, Self::StaggeredThighs) && side == 1 {
            50
        } else {
            0
        }
    }

    pub(crate) fn drops(self, board: usize, moving: usize, elapsed: u64) -> bool {
        match self {
            Self::All => true,
            Self::MovingThigh => board == 2 + moving,
            Self::StaggeredThighs if matches!(board, 2 | 3) => {
                let offset = self.offset(board - 2);
                (offset..offset + 300).contains(&elapsed)
            }
            _ => false,
        }
    }

    pub(crate) fn stationary(self) -> bool {
        matches!(self, Self::Stationary { .. })
    }

    pub(crate) fn suppress(self, us: u64, pitch: f64, (last, previous): (u64, f64)) -> bool {
        matches!(self, Self::Stationary { heartbeat_ms }
            if pitch == previous && us - last < heartbeat_ms * 1000)
    }
}

pub(crate) fn schedules() -> impl Iterator<Item = Gap> {
    [5740, 5770, 5800, 5810, 5840]
        .into_iter()
        .map(Gap::all)
        .chain([
            Gap {
                begin: 5800,
                policy: Policy::MovingThigh,
            },
            Gap {
                begin: 5770,
                policy: Policy::StaggeredThighs,
            },
            Gap {
                begin: 5750,
                policy: Policy::Stationary { heartbeat_ms: 50 },
            },
            Gap {
                begin: 5750,
                policy: Policy::Stationary { heartbeat_ms: 150 },
            },
        ])
}

#[test]
fn silence_comparison() -> anyhow::Result<()> {
    for gap in schedules().chain([Gap::all(3500)]) {
        let p = super::trial_at(42, 2, 0, 0, Some(gap), true)?;
        let r = &p.reversal;
        let a = &r.alternatives;
        let w = &p.outage;
        println!(
            "{gap:?} lost {} suppressed {} available {} gap {}/{} peaks {:.2}/{:.2}/{:.2}/{:.2} turn {} RMS {:.2}/{:.2}/{:.2}/{:.2} peaks {:.2}/{:.2}/{:.2}/{:.2} recovery {} after {}",
            p.blackout_drops,
            p.suppressed,
            p.available_ankles,
            w.paired_ankles,
            w.scored_ankles,
            w.baseline_peak_mm,
            w.shared_peak_mm,
            w.alternatives.stop_peak_mm,
            w.alternatives.retrace_peak_mm,
            r.paired_ankles,
            r.rms_mm,
            r.shared_rms_mm,
            a.stop_rms_mm,
            a.retrace_rms_mm,
            r.peak_mm,
            r.shared_peak_mm,
            a.stop_peak_mm,
            a.retrace_peak_mm,
            p.worst_recovery_ms,
            p.after_outage.paired_ankles
        );
        assert!(r.paired_ankles > 0);
        assert!(r.strict_pairs <= r.paired_ankles);
        assert_eq!(r.strict_peak_mm.is_some(), r.strict_pairs > 0);
        assert_eq!(r.strict_rms_mm.is_some(), r.strict_pairs > 0);
        if gap.begin == 5740 {
            // The last receipt at 5730 ms has already expired under the
            // stricter rule when the turn starts. No score is not zero error.
            assert_eq!(r.strict_pairs, 0);
        }
        match gap.policy {
            Policy::All => {
                assert_eq!((w.paired_ankles, p.worst_recovery_ms), (180, 10));
                if matches!(gap.begin, 5800 | 5810) {
                    assert!(a.retrace_peak_mm < r.peak_mm.min(r.shared_peak_mm));
                    assert!(a.retrace_rms_mm < r.rms_mm.min(r.shared_rms_mm));
                }
                if gap.begin == 5740 {
                    assert!(a.retrace_peak_mm > r.peak_mm.max(r.shared_peak_mm));
                }
                if gap.begin == 5840 {
                    assert_eq!(a.retrace_peak_mm, r.peak_mm);
                    assert_eq!(w.alternatives.retrace_peak_mm, w.baseline_peak_mm);
                }
            }
            Policy::MovingThigh => {
                assert_eq!(
                    (p.blackout_drops, w.paired_moving_ankles, w.paired_ankles),
                    (60, 90, 390)
                );
                assert_eq!(r.shared_peak_mm, r.peak_mm);
                assert!(a.retrace_peak_mm < r.peak_mm);
            }
            Policy::StaggeredThighs => {
                assert_eq!(
                    (p.blackout_drops, w.scored_ankles, w.paired_ankles),
                    (120, 700, 270)
                );
                assert_eq!((r.paired_ankles, p.worst_recovery_ms), (80, 10));
            }
            Policy::Stationary { heartbeat_ms } => {
                assert_eq!((p.blackout_drops, p.random_drops), (0, 0));
                assert_eq!(
                    (p.suppressed, w.paired_ankles, r.paired_ankles),
                    if heartbeat_ms == 50 {
                        (240, 600, 100)
                    } else {
                        (280, 180, 40)
                    }
                );
                assert_eq!(p.after_outage.paired_ankles, 200);
            }
        }
    }
    Ok(())
}

#[test]
fn same_history_allows_two_opposite_continuations() {
    // The leg rises at 150 degrees/s until a blackout starting at 5800 ms.
    // Neither ankle position nor the head identifies the next thigh velocity.
    let mut history = Track::default();
    for ms in (5700..5800).step_by(10) {
        let p = super::sharp_step(ms, 0).ankles[0];
        history.estimate(ms * 1000, Some(0), Some(p));
    }
    let frozen = super::sharp_step(5790, 0).ankles[0];
    let reverse = super::sharp_step(5880, 0).ankles[0];
    let forward = super::sharp_step(5800, 0).ankles[0]
        + 0.44
            * (V::new(0., 45_f64.to_radians().cos(), 45_f64.to_radians().sin())
                - V::new(0., 57_f64.to_radians().cos(), 57_f64.to_radians().sin()));
    let lower_bound = forward.distance(reverse) / 2.;
    assert!((lower_bound - 0.09148).abs() < 0.00001);
    for guess in history
        .estimate(5_880_000, Some(90_000), Some(frozen))
        .unwrap()
    {
        assert!(guess.distance(reverse).max(guess.distance(forward)) >= lower_bound);
    }
}

#[test]
fn delayed_silence_comparison() -> anyhow::Result<()> {
    for gap in schedules().filter(|gap| !gap.policy.stationary()) {
        let p = super::trial_at(42, 6, 15, 40, Some(gap), true)?;
        let r = &p.reversal;
        assert!(p.rejected_late > 0 && p.rejected_duplicate > 0);
        assert!(r.paired_ankles > 0 && r.paired_ankles <= 300);
        assert!(p.after_outage.paired_ankles > 0);
        println!(
            "{gap:?}: {} turn pairs, peaks {:.2}/{:.2}/{:.2}/{:.2} mm; recovery {} ms",
            r.paired_ankles,
            r.peak_mm,
            r.shared_peak_mm,
            r.alternatives.stop_peak_mm,
            r.alternatives.retrace_peak_mm,
            p.worst_recovery_ms
        );
    }
    Ok(())
}

#[test]
fn retrace_is_bounded_and_forgets_expired_ankles() {
    let mut track = Track::default();
    for i in 0..7 {
        let p = V::X * i as f64;
        assert_eq!(track.estimate(i * 10_000, Some(0), Some(p)), Some([p; 2]));
    }
    let p = V::X * 6.;
    assert_eq!(track.estimate(90_000, Some(30_000), Some(p)), Some([p; 2]));
    assert_eq!(
        track.estimate(150_000, Some(90_000), Some(p)),
        Some([p, p - V::X * 0.04])
    );
    assert_eq!(track.estimate(160_000, Some(100_000), None), None);
    assert_eq!(track.estimate(170_000, Some(0), Some(p)), Some([p; 2]));
    assert_eq!(track.estimate(260_000, Some(90_000), Some(p)), Some([p; 2]));
}
