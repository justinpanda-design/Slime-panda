//! Freeze the prediction weight for one receipt. Eligibility still follows
//! the receiver: never carry a weight across expiry or a recovery barrier.
use crate::tracking::Pose;
use serde::Serialize;

// Require three missed 100 Hz intervals across the entire receiver.
// Use raw receipt ages only; any fresh board immediately ends the hold.
pub(super) fn shared_fraction(ages: [Option<u64>; 6]) -> f64 {
    let youngest = ages.into_iter().min().flatten().unwrap_or(0);
    (youngest.saturating_sub(30_000) as f64 / 20_000.).min(1.)
}

#[derive(Default)]
pub(super) struct Weight(Option<(u64, f64)>);

impl Weight {
    pub(super) fn apply(&mut self, now: u64, pose: &mut Pose) {
        let (Some(age), Some(_), true) = (pose.age_us, pose.xyzw, pose.confidence > 0.) else {
            self.0 = None;
            return;
        };
        let receipt = now - age;
        match self.0 {
            Some((at, weight)) if at == receipt => pose.confidence = weight,
            _ => self.0 = Some((receipt, pose.confidence)),
        }
    }
}

#[derive(Debug, Default, Serialize, PartialEq)]
pub(crate) struct Window {
    pub(crate) scored_ankles: u64,
    pub(crate) paired_ankles: u64,
    pub(crate) paired_moving_ankles: u64,
    pub(super) baseline_peak_mm: f64,
    held_peak_mm: f64,
    pub(super) shared_peak_mm: f64,
    pub(super) alternatives: super::silence::Scores,
}

impl Window {
    pub(super) fn finish(&mut self) {
        self.alternatives.finish(self.paired_ankles);
    }

    pub(super) fn score(&mut self, errors: Option<(f64, f64, f64, [f64; 2])>, moving: bool) {
        self.scored_ankles += 1;
        if let Some((baseline, held, shared, alternatives)) = errors {
            self.alternatives.add(alternatives);
            self.paired_ankles += 1;
            self.paired_moving_ankles += u64::from(moving);
            self.baseline_peak_mm = self.baseline_peak_mm.max(baseline);
            self.held_peak_mm = self.held_peak_mm.max(held);
            self.shared_peak_mm = self.shared_peak_mm.max(shared);
        }
    }
}

#[test]
fn weight_is_local_to_one_valid_receipt() {
    let mut weight = Weight::default();
    let mut sample = |now, age, confidence| {
        let mut pose = Pose {
            sensor: 0,
            status: "live",
            age_us: Some(age),
            xyzw: Some(super::Q::IDENTITY.to_array()),
            confidence,
            hz: 100.,
            jitter_us: 0.,
        };
        weight.apply(now, &mut pose);
        pose.confidence
    };
    assert_eq!(sample(0, 0, 0.8), 0.8);
    assert_eq!(sample(80_000, 80_000, 0.1), 0.8);
    assert_eq!(sample(90_000, 0, 0.5), 0.5);
    assert_eq!(sample(92_000, 2_000, 0.), 0.);
    assert_eq!(sample(94_000, 4_000, 0.3), 0.3);
}

#[test]
fn shared_hold_requires_silence_on_every_board() {
    let mut ages = [Some(80_000); 6];
    assert_eq!(shared_fraction(ages), 1.);
    for (age, expected) in [
        (Some(50_000), 1.),
        (Some(40_000), 0.5),
        (Some(30_000), 0.),
        (Some(0), 0.),
        (None, 0.),
    ] {
        ages[4] = age;
        assert_eq!(shared_fraction(ages), expected);
    }
}

#[test]
fn shared_hold_matches_sharp_turn_and_recovers_after_loss() -> anyhow::Result<()> {
    let p = super::trial(42, 5, 30, 40, true, true)?;
    let r = p.reversal;
    assert!(r.paired_ankles > 0 && r.held_peak_mm > r.peak_mm);
    assert_eq!(r.shared_peak_mm, r.peak_mm);
    assert_eq!(r.shared_rms_mm, r.rms_mm);
    assert!(p.outage.shared_peak_mm < p.outage.baseline_peak_mm);
    assert!(p.shared_rms_mm < p.rms_mm);
    assert!(p.after_outage.paired_ankles > 0);
    assert_eq!(
        p.after_outage.shared_peak_mm,
        p.after_outage.baseline_peak_mm
    );
    assert!(p.worst_recovery_ms > 0);
    Ok(())
}

#[test]
fn blackout_across_direction_change() -> anyhow::Result<()> {
    for start in [5740, 5770, 5800, 5810, 5840] {
        let p = super::trial_at(42, 2, 0, 0, Some(super::Gap::all(start)), true)?;
        let r = p.reversal;
        assert_eq!(p.outage.paired_ankles, 180);
        assert_eq!(p.worst_recovery_ms, 10);
        assert_eq!(r.paired_ankles, (start + 90 - 5800).min(100));
        // Preserve the counterexamples as well as the favorable phases.
        assert_eq!(
            r.shared_peak_mm > r.peak_mm,
            matches!(start, 5770 | 5800 | 5810)
        );
        println!(
            "start {start} available {} / 100 turn peaks baseline {:.2} held {:.2} shared {:.2} mm",
            r.paired_ankles, r.peak_mm, r.held_peak_mm, r.shared_peak_mm
        );
    }
    Ok(())
}

#[test]
fn blackout_counts_include_expired_ticks() -> anyhow::Result<()> {
    let p = super::trial(42, 1, 0, 0, true, false)?;
    // Last receipt at 3490 ms expires at 3590; recovery at 3810 ms.
    assert_eq!((p.outage.scored_ankles, p.outage.paired_ankles), (300, 90));
    assert_eq!(
        (p.after_outage.scored_ankles, p.after_outage.paired_ankles),
        (100, 90)
    );
    assert_eq!(p.outage.baseline_peak_mm, p.peak_mm);
    assert_eq!(p.outage.held_peak_mm, p.held_peak_mm);
    assert_eq!(p.outage.shared_peak_mm, p.held_peak_mm);
    assert_eq!(p.worst_recovery_ms, 10);
    assert_eq!(
        p.after_outage.shared_peak_mm,
        p.after_outage.baseline_peak_mm
    );
    Ok(())
}
