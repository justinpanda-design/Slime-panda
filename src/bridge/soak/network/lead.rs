//! Offline competitor. Only host observations enter the estimator.
use super::Q;
use crate::tracking::Pose;
use std::collections::VecDeque;

pub(super) struct History(VecDeque<(u64, Q)>);

impl History {
    pub(super) const fn new() -> Self {
        Self(VecDeque::new())
    }

    pub(super) fn apply(&mut self, now: u64, pose: &mut Pose) {
        let (Some(raw), Some(age), true) = (pose.xyzw, pose.age_us, pose.confidence > 0.) else {
            self.0.clear();
            return;
        };
        let at = now - age;
        let q = Q::from_array(raw);
        while self.0.front().is_some_and(|&(t, _)| at - t > 50_000) {
            self.0.pop_front();
        }
        if self.0.back().is_none_or(|&(t, _)| t != at) {
            self.0.push_back((at, q));
        }
        // Use a chord across several arrivals to damp bursty derivatives.
        let (start, first) = self.0[0];
        let dt = at - start;
        if dt < 20_000 {
            return;
        }
        let nearest = if q.dot(first) < 0. { -q } else { q };
        let delta = (nearest * first.conjugate()).normalize().to_scaled_axis();
        let lead_us = (4_000. + 1.5 * pose.jitter_us).min(20_000.);
        let advance = (delta * (lead_us / dt as f64)).clamp_length_max(4_f64.to_radians());
        pose.xyzw = Some((Q::from_scaled_axis(advance) * q).normalize().to_array());
    }
}

#[test]
fn bounded_lead_ignores_sign_and_held_ticks_and_resets_on_recovery() {
    let mut history = History::new();
    let mut pose = Pose {
        sensor: 0,
        status: "live",
        age_us: Some(0),
        xyzw: Some(Q::IDENTITY.to_array()),
        confidence: 1.,
        hz: 100.,
        jitter_us: 0.,
    };
    history.apply(0, &mut pose);
    let raw = (-Q::from_rotation_y(0.1)).to_array();
    pose.xyzw = Some(raw);
    history.apply(20_000, &mut pose);
    let advanced = pose.xyzw;
    assert!(Q::from_array(advanced.unwrap()).angle_between(Q::from_rotation_y(0.12)) < 1e-6);
    pose.xyzw = Some(raw);
    pose.age_us = Some(8_000);
    history.apply(28_000, &mut pose);
    assert_eq!(advanced, pose.xyzw);
    pose.age_us = Some(0);
    pose.jitter_us = 100_000.;
    let turn = Q::from_rotation_y(1.);
    pose.xyzw = Some(turn.to_array());
    history.apply(30_000, &mut pose);
    assert!(
        (Q::from_array(pose.xyzw.unwrap())
            .angle_between(turn)
            .to_degrees()
            - 4.)
            .abs()
            < 1e-6
    );
    pose.confidence = 0.;
    history.apply(32_000, &mut pose);
    pose.confidence = 1.;
    pose.xyzw = Some(raw);
    history.apply(40_000, &mut pose);
    assert_eq!(pose.xyzw, Some(raw));
}
