//! Isolated comparison with the production knee projection. All
//! candidates keep equal link lengths and zero minimum flexion.
use super::{Q, Serialize, V};

#[derive(Default, Serialize)]
pub(super) struct Comparison {
    pub adjusted: usize,
    pub shared: Score,
    pub bounded: Score,
    pub balanced: Score,
}

#[derive(Default, Serialize)]
pub(super) struct Score {
    pub ankle_rms_mm: f64,
    pub knee_rms_mm: f64,
    pub knee_peak_mm: f64,
    ankle_peak_mm: f64,
}

impl Score {
    fn record(&mut self, knee: V, ankle: V) {
        let a = ankle.length() * 1000.;
        let k = knee.length() * 1000.;
        self.ankle_rms_mm += a * a;
        self.knee_rms_mm += k * k;
        self.ankle_peak_mm = self.ankle_peak_mm.max(a);
        self.knee_peak_mm = self.knee_peak_mm.max(k);
    }
}

// Solve in the thigh's sagittal plane. For two equal links the direction
// of their sum bisects the observed bend. Taper near the domain boundary
// so severe disagreement doesn't force the knee onto a new branch.
pub(super) fn corrections(local: V) -> (f64, f64) {
    let excess = (-local.z).atan2(-local.y);
    let taper = |angle: f64, start: f64, end: f64| {
        ((end - angle.to_degrees()) / (end - start)).clamp(0., 1.)
    };
    let confidence = taper(excess, 12., 20.) * taper(local.x.abs().min(1.).asin(), 2., 6.);
    // Don't count round-off near either endpoint as an adjustment.
    if excess * confidence < 1e-5 {
        return (0., 0.);
    }
    // Minimize summed squared distances to the observed planar knee and
    // ankle: maximize dot(u, thigh + 2*(thigh+shin)) for unit u.
    let balanced = (2. * excess.sin()).atan2(3. + 2. * excess.cos());
    (excess * 0.5 * confidence, balanced * confidence)
}

impl Comparison {
    pub fn add(&mut self, thigh: Q, local: V, actual: V, expected: V) {
        let (full, balanced) = corrections(local);
        self.adjusted += usize::from(full > 0.);
        let reference_knee = thigh * V::NEG_Y * 0.44;
        for (score, angle) in [
            (&mut self.shared, full),
            (&mut self.bounded, full.min(2.5_f64.to_radians())),
            (&mut self.balanced, balanced),
        ] {
            if angle > 0. {
                let knee = thigh * Q::from_rotation_x(angle) * V::NEG_Y * 0.44;
                score.record(knee - reference_knee, 2. * knee - expected);
            } else {
                score.record(V::ZERO, actual - expected);
            }
        }
    }
    pub fn finish(&mut self, n: usize) {
        for score in [&mut self.shared, &mut self.bounded, &mut self.balanced] {
            score.knee_rms_mm = (score.knee_rms_mm / n as f64).sqrt();
            score.ankle_rms_mm = (score.ankle_rms_mm / n as f64).sqrt();
        }
    }
}

#[test]
fn equal_readings_different_truth() {
    let axis = Q::from_rotation_x(10_f64.to_radians()) * V::NEG_Y;
    let straight = V::NEG_Y * 0.88;
    let raw = (V::NEG_Y + axis) * 0.44;
    let mut motion = Comparison::default();
    motion.add(Q::IDENTITY, axis, straight, raw);
    motion.finish(1);
    // Only the link shortening remains when the ankle direction matches.
    let shortening = 880. * (1. - 5_f64.to_radians().cos());
    assert!((motion.shared.ankle_rms_mm - shortening).abs() < 1e-8);
    assert!(motion.shared.knee_peak_mm > 38.);
    assert!(motion.bounded.knee_peak_mm < 19.2);
    let combined = |s: &Score| s.ankle_rms_mm.hypot(s.knee_rms_mm);
    assert!(combined(&motion.balanced) < combined(&motion.shared));
    assert!(combined(&motion.balanced) < combined(&motion.bounded));
    let mut slip = Comparison::default();
    slip.add(Q::IDENTITY, axis, straight, straight);
    slip.finish(1);
    assert!(slip.shared.ankle_rms_mm > 76.);
    assert!(slip.bounded.ankle_rms_mm > 38.);
}

#[test]
fn reject_positive_bend_lateral_error_and_extreme_angles() {
    for a in [-175_f64, -80., -1., 0., 20., 80., 175.] {
        assert_eq!(
            corrections(Q::from_rotation_x(a.to_radians()) * V::NEG_Y),
            (0., 0.)
        );
    }
    let q = Q::from_rotation_z(0.2) * Q::from_rotation_x(0.15);
    assert_eq!(corrections(q * V::NEG_Y), (0., 0.));
}
