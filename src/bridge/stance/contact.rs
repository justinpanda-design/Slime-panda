//! Diagnostic only. Estimate stationary support from a fresh ankle point in
//! a known floor frame. A positive estimate does not constrain the solver.
use super::V;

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
    planted: bool,
}

impl Contact {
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
                planted: false,
            });
        }
        false
    }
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
