//! Freeze the prediction weight for one receipt. Eligibility still follows
//! the receiver: never carry a weight across expiry or a recovery barrier.
use crate::tracking::Pose;
use serde::Serialize;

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
pub(super) struct Window {
    scored_ankles: u64,
    paired_ankles: u64,
    baseline_peak_mm: f64,
    held_peak_mm: f64,
}

impl Window {
    pub(super) fn score(&mut self, errors: Option<(f64, f64)>) {
        self.scored_ankles += 1;
        if let Some((baseline, held)) = errors {
            self.paired_ankles += 1;
            self.baseline_peak_mm = self.baseline_peak_mm.max(baseline);
            self.held_peak_mm = self.held_peak_mm.max(held);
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
    Ok(())
}
