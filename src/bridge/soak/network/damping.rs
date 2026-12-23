//! Offline only: offset some of the solver's built-in lead at high speed.
use super::{Q, V};
use crate::tracking::Pose;

#[derive(Default)]
pub(super) struct History {
    previous: Option<(u64, Q)>,
    direction: V,
    last_turn: Option<u64>,
    output: Option<[f64; 4]>,
}

impl History {
    pub(super) fn apply(&mut self, now: u64, pose: &mut Pose) {
        let (Some(raw), Some(age), true) = (pose.xyzw, pose.age_us, pose.confidence > 0.) else {
            *self = Self::default();
            return;
        };
        let at = now - age;
        let q = Q::from_array(raw);
        if let Some((last, prior)) = self.previous {
            let dt = at - last;
            if dt == 0 {
                pose.xyzw = self.output;
                return;
            }
            if dt <= 50_000 {
                let near = if prior.dot(q) < 0. { -prior } else { prior };
                let back = (near * q.conjugate()).normalize().to_scaled_axis();
                if self.direction.dot(back) < 0. {
                    self.last_turn = Some(at);
                }
                self.direction = back;
                // Ramp from zero at 60 deg/s to 3 ms at 120 deg/s. Bound
                // bursty derivatives by both half a sample and half a degree.
                let speed = back.length().to_degrees() * 1e6 / dt as f64;
                let gain = (speed / 60. - 1.).clamp(0., 1.);
                let steady = self.last_turn.is_none_or(|t| at - t >= 50_000);
                if gain > 0. && steady && pose.jitter_us < 2_000. {
                    let offset = (back * (3000. * gain / dt as f64).min(0.5))
                        .clamp_length_max(0.5_f64.to_radians());
                    pose.xyzw = Some((Q::from_scaled_axis(offset) * q).normalize().to_array());
                }
            } else {
                self.direction = V::ZERO;
                self.last_turn = None;
            }
        }
        self.previous = Some((at, q));
        self.output = pose.xyzw;
    }
}

#[test]
fn damping_tracks_latest_direction_and_resets_after_gaps() {
    let mut h = History::default();
    let mut sample = |now, age, degrees: f64, confidence| {
        let q = Q::from_rotation_y(degrees.to_radians());
        let mut pose = Pose {
            sensor: 0,
            status: "live",
            age_us: Some(age),
            xyzw: Some(if now < 20000 { q } else { -q }.to_array()),
            confidence,
            hz: 100.,
            jitter_us: 0.,
        };
        h.apply(now, &mut pose);
        Q::from_array(pose.xyzw.unwrap())
            .angle_between(Q::IDENTITY)
            .to_degrees()
    };
    for (actual, expected) in [
        (sample(0, 0, 0., 1.), 0.),
        (sample(10000, 0, 0.3, 1.), 0.3),
        (sample(20000, 0, 1.8, 1.), 1.35),
        (sample(28000, 8000, 1.8, 1.), 1.35),
        (sample(30000, 0, 0.3, 1.), 0.3),
        (sample(32000, 0, 5., 1.), 5.),
        (sample(34000, 0, 5., 0.), 5.),
        (sample(40000, 0, 10., 1.), 10.),
        (sample(100000, 0, 20., 1.), 20.),
    ] {
        assert!((actual - expected).abs() < 1e-6, "{actual} vs {expected}");
    }
}
