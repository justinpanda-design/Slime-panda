//! Diagnostic only. Estimate stationary support from a fresh ankle point in
//! a known floor frame. A positive estimate does not constrain the solver.
use super::V;
use serde::Serialize;

#[derive(Default, Clone, Copy)]
pub(super) struct Contact {
    candidate: Option<Candidate>,
}

#[derive(Clone, Copy)]
struct Candidate {
    start: u64,
    last: u64,
    anchor: V,
    mean: V,
    previous: V,
    decayed_travel: f64,
    planted: bool,
}

impl Contact {
    // An exponentially decayed path length over the same time scale as
    // the position mean. Their difference measures backtracking: a steady
    // slide has no excess travel even if the ankle is close to the floor.
    pub(super) fn adaptive(&self, point: V, ankle_height: f64) -> V {
        let Some(c) = self.candidate.filter(|c| c.planted) else {
            return point;
        };
        let lag = (point.x - c.mean.x).hypot(point.z - c.mean.z);
        let excess = (c.decayed_travel - lag).max(0.);
        // Near touchdown the ankle can reverse horizontally without being
        // still. Wait for sustained contact and taper as vertical motion starts.
        let settled = ((c.last - c.start) as f64 / 100_000. - 1.).clamp(0., 1.);
        let level = (1. - (point.y - c.mean.y).abs() / 0.002).clamp(0., 1.);
        let weight = ((excess - 0.0008) / 0.001).clamp(0., 1.) * settled * level;
        point.lerp(self.preview(point, ankle_height), weight)
    }

    // Counterfactual only: keep the raw ankle as the detector input. Fade
    // out near lift-off and limit a mistaken hold to 2 mm horizontally.
    pub(super) fn preview(&self, point: V, ankle_height: f64) -> V {
        let Some(c) = self.candidate.filter(|c| c.planted) else {
            return point;
        };
        let mut offset = c.mean - point;
        offset.y = 0.;
        let weight = (1. - (point.y - ankle_height).abs() / 0.006).clamp(0., 1.);
        point + offset.clamp_length_max(0.002) * weight
    }

    pub(super) fn update(&mut self, us: u64, point: Option<V>, ankle_height: f64) -> bool {
        let previous = self.candidate.take();
        let Some(point) = point.filter(|v| v.is_finite()) else {
            return false;
        };
        if !ankle_height.is_finite() || ankle_height <= 0. {
            return false;
        }
        let height = (point.y - ankle_height).abs();
        if let Some(mut c) = previous
            && us > c.last
            && us - c.last <= 20_000
        {
            // Compare against a fixed point so a slow slide cannot keep
            // moving the reference. Wider exit bands suppress chatter.
            let travel = (point.x - c.anchor.x).hypot(point.z - c.anchor.z);
            let (vertical, horizontal) = if c.planted {
                (0.012, 0.010)
            } else {
                (0.006, 0.006)
            };
            if height <= vertical && travel <= horizontal {
                let alpha = 1. - (-((us - c.last) as f64) / 40_000.).exp();
                let step = (point.x - c.previous.x).hypot(point.z - c.previous.z);
                c.decayed_travel = (1. - alpha) * (c.decayed_travel + step);
                c.previous = point;
                c.mean = c.mean.lerp(point, alpha);
                c.last = us;
                c.planted = us - c.start >= 80_000;
                self.candidate = Some(c);
                return c.planted;
            }
        }
        if height <= 0.006 {
            self.candidate = Some(Candidate {
                start: us,
                last: us,
                anchor: point,
                mean: point,
                previous: point,
                decayed_travel: 0.,
                planted: false,
            });
        }
        false
    }
}

// Separate point-level challenges: these exercise only the contact logic,
// without using joint angles or a reference label in the correction.
#[derive(Debug, Default, Serialize, PartialEq)]
pub(super) struct FloorMotion {
    slow_slide: Errors,
    shuffle: Errors,
    toe_pivot: Errors,
    low_step: Errors,
    noisy_shuffle: Errors,
}

#[derive(Debug, Default, Serialize, PartialEq)]
struct Errors {
    raw_rms_mm: f64,
    preview_rms_mm: f64,
    adaptive_rms_mm: f64,
    adaptive_peak_correction_mm: f64,
}

pub(super) fn floor_motion() -> FloorMotion {
    let shuffle = |t: f64| V::X * 0.004 * (t * std::f64::consts::TAU * 2.).sin();
    FloorMotion {
        slow_slide: challenge(|t| V::Z * t * 0.025, false),
        shuffle: challenge(shuffle, false),
        toe_pivot: challenge(
            |t| {
                let angle = 0.15 * (std::f64::consts::TAU * t).sin();
                V::new(angle.sin(), 0., angle.cos() - 1.) * 0.18
            },
            false,
        ),
        low_step: challenge(
            |t| V::new(0., 0.009, 0.035) * (std::f64::consts::PI * t).sin().powi(2),
            false,
        ),
        noisy_shuffle: challenge(shuffle, true),
    }
}

fn challenge(path: impl Fn(f64) -> V, noisy: bool) -> Errors {
    let mut contact = Contact::default();
    let mut errors = Errors::default();
    for tick in 0..2250 {
        let t = (tick as f64 * 0.002 - 0.5).max(0.);
        let target = V::Y * 0.08 + path(t);
        // A repeatable horizontal disturbance unrelated to the lift IMUs.
        let mut point = target;
        if noisy {
            let phase = tick as f64 * 0.002 * std::f64::consts::TAU;
            point += V::new((phase * 8.).sin(), 0., (phase * 13.).sin()) * 0.0015;
        }
        contact.update(tick * 2000, Some(point), 0.08);
        if tick < 250 {
            continue;
        }
        let adaptive = contact.adaptive(point, 0.08);
        errors.raw_rms_mm += point.distance_squared(target);
        errors.preview_rms_mm += contact.preview(point, 0.08).distance_squared(target);
        errors.adaptive_rms_mm += adaptive.distance_squared(target);
        errors.adaptive_peak_correction_mm = errors
            .adaptive_peak_correction_mm
            .max(1000. * adaptive.distance(point));
    }
    for sum in [
        &mut errors.raw_rms_mm,
        &mut errors.preview_rms_mm,
        &mut errors.adaptive_rms_mm,
    ] {
        *sum = (*sum / 2000.).sqrt() * 1000.;
    }
    errors
}

#[cfg(test)]
mod tests {
    use super::*;
    fn planted() -> Contact {
        let mut c = Contact::default();
        for us in (0..=80_000).step_by(2000) {
            assert_eq!(c.update(us, Some(V::Y * 0.08), 0.08), us == 80_000);
        }
        c
    }

    #[test]
    fn loss_invalid_points_and_time_discontinuities_clear_contact() {
        for (us, point) in [
            (82_000, None),
            (82_000, Some(V::NAN)),
            (82_000, Some(V::Y * 0.10)),
            (82_000, Some(V::Y * 0.06)),
            (79_000, Some(V::Y * 0.08)),
            (101_000, Some(V::Y * 0.08)),
        ] {
            let mut c = planted();
            assert!(!c.update(us, point, 0.08));
            assert!(!c.update(us + 2000, Some(V::Y * 0.08), 0.08));
        }
    }

    #[test]
    fn preview_preserves_height_and_releases_on_loss() {
        let mut c = planted();
        let point = V::new(0.008, 0.08, 0.);
        assert!(c.update(82_000, Some(point), 0.08));
        let preview = c.preview(point, 0.08);
        assert_eq!(preview.y, point.y);
        assert!((preview.distance(point) - 0.002).abs() < 1e-9);
        assert!(!c.update(84_000, None, 0.08));
        assert_eq!(c.preview(point, 0.08), point);
    }

    #[test]
    fn preserves_intentional_floor_motion() {
        let report = floor_motion();
        println!("{report:#?}");
        for case in [
            &report.slow_slide,
            &report.toe_pivot,
            &report.low_step,
            &report.shuffle,
        ] {
            assert!(case.adaptive_peak_correction_mm < 0.05);
        }
        assert!(report.noisy_shuffle.adaptive_rms_mm < report.noisy_shuffle.raw_rms_mm);
    }

    #[test]
    fn adaptive_tracks_slow_slides_below_contact_threshold() {
        for period in [2000, 5000, 10000, 20000] {
            for speed in [0.005, 0.025, 0.05, 0.2] {
                let mut c = planted();
                for us in (period..=1_000_000).step_by(period as usize) {
                    let point = V::new(0.6, 0., -0.8) * (speed * us as f64 / 1e6) + V::Y * 0.08;
                    c.update(80_000 + us, Some(point), 0.08);
                    assert_eq!(c.adaptive(point, 0.08), point);
                }
            }
        }
    }

    #[test]
    fn floor_level_slide_releases_and_does_not_reacquire_in_motion() {
        let mut c = planted();
        for tick in 1..=200 {
            let point = V::new(tick as f64 * 0.0004, 0.08, 0.);
            let contact = c.update(80_000 + tick * 2000, Some(point), 0.08);
            if tick >= 26 {
                assert!(!contact);
            }
        }
    }
}
