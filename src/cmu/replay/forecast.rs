//! Causal alternatives for the identity-calibrated, synchronized fixture.
//! No information from the BVH interpolator enters the filter.
use super::*;

#[derive(Default)]
struct Filter {
    last: Option<(u64, Q)>,
    velocity: V,
    smooth: Q,
    trust: f64,
    fallback: crate::motion::Motion,
    steady: f64,
    confidence: f64,
}

impl Filter {
    fn observe(&mut self, at: u64, q: Q) {
        if let Some((last, prev)) = self.last {
            if at <= last {
                return;
            }
            if at - last <= 20_000 {
                let dt = (at - last) as f64 * 1e-6;
                let delta = (if q.dot(prev) < 0. { -q } else { q }) * prev.conjugate();
                let v = (delta.normalize().to_scaled_axis() / dt).clamp_length_max(12.);
                // Discount extrapolation when consecutive derivatives disagree.
                self.trust = (1. - v.distance(self.velocity) / (v.length() + 0.5)).clamp(0., 1.);
                // Require several consistent samples before relaxing smoothing.
                // A single abrupt change brings it back immediately.
                let evidence = ((self.trust - 0.65) / 0.25).clamp(0., 1.);
                self.steady = (self.steady + 0.25).min(evidence);
                self.fallback.update(at, q, true);
                self.velocity = v;
                // A slow board may be noisy. Follow large residuals immediately.
                let residual = self.smooth.angle_between(q).to_degrees();
                let alpha = (0.24 + residual * 0.4).min(1.);
                self.smooth = self.smooth.slerp(q, alpha).normalize();
                self.last = Some((at, q));
                return;
            }
        }
        *self = Self {
            last: Some((at, q)),
            smooth: q,
            ..Default::default()
        };
        self.fallback.update(at, q, false);
    }
    fn hybrid(&self, now: u64) -> Q {
        let (at, _) = self.last.unwrap();
        let recent = ((20_000. - (now - at) as f64) / 10_000.).clamp(0., 1.);
        self.fallback
            .predict(now, self.confidence)
            .slerp(
                self.estimate(now, false),
                recent * ((self.steady - 0.25) / 0.75).max(0.),
            )
            .normalize()
    }
    fn estimate(&self, now: u64, adaptive: bool) -> Q {
        let (at, q) = self.last.expect("score only valid snapshots");
        let age = (now - at) as f64 * 1e-6;
        let (base, seconds) = if adaptive {
            let speed = self.velocity.length();
            let gain = (speed / 1.5).min(1.) * self.trust;
            (self.smooth, age.min(0.025) * gain)
        } else {
            (q, age.min(0.02))
        };
        let lead = (self.velocity * seconds).clamp_length_max(8_f64.to_radians());
        (Q::from_scaled_axis(lead) * base).normalize()
    }
}

#[derive(Default)]
pub(super) struct Bank([Filter; 6]);
impl Bank {
    pub fn observe(&mut self, now: u64, boards: &[Snapshot]) {
        for (filter, board) in self.0.iter_mut().zip(boards) {
            let pose = &board.poses[0];
            if let (Some(raw), Some(age), true) = (pose.xyzw, pose.age_us, pose.confidence > 0.) {
                filter.observe(now - age, Q::from_array(raw));
                filter.confidence = pose.confidence;
            } else {
                *filter = Filter::default();
            }
        }
    }
    fn solve(&self, now: u64, predict: impl Fn(&Filter, u64) -> Q) -> Frame {
        let mut rot = [None; 13];
        for (slot, filter) in rot.iter_mut().zip(&self.0) {
            *slot = Some(predict(filter, now));
        }
        let mut frame = Frame::new(now);
        body::solve(&mut frame, &rot, Dimensions::default(), Anchors::default());
        frame
    }
    pub fn score(
        &self,
        now: u64,
        reference: &[Q; 6],
        linear: &mut Score,
        adaptive: &mut Score,
        hybrid: &mut Score,
    ) {
        linear.add(&self.solve(now, |f, t| f.estimate(t, false)), reference);
        adaptive.add(&self.solve(now, |f, t| f.estimate(t, true)), reference);
        hybrid.add(&self.solve(now, Filter::hybrid), reference);
    }
}

#[test]
fn repeated_samples_reversals_and_outages() {
    let mut f = Filter::default();
    for i in 0..=3 {
        let q = Q::from_rotation_x(i as f64 * 0.04);
        f.observe(i * 10_000, if i % 2 == 0 { q } else { -q });
    }
    let before = f.estimate(38_000, true);
    assert!(before.angle_between(Q::from_rotation_x(0.152)) < 1e-6);
    f.observe(30_000, Q::IDENTITY);
    assert_eq!(before, f.estimate(38_000, true));
    f.observe(40_000, Q::from_rotation_x(0.08));
    assert_eq!(f.trust, 0.);
    assert_eq!(f.steady, 0.);
    f.observe(160_000, Q::IDENTITY);
    assert_eq!(f.estimate(170_000, true), Q::IDENTITY);
}

#[test]
fn noise_and_stop_sweep() -> Result<()> {
    for moving in [false, true] {
        for noise in [0_f64, 0.15, 0.6, 1.5] {
            let mut scores: [Score; 4] = Default::default();
            let mut ticks = 0;
            for phase in 0..5 {
                let mut path = Path::new()?;
                let mut bank = Bank::default();
                let mut rng = 17u64 + phase;
                for tick in 0..1000 {
                    let now = tick * TICK;
                    let t = (tick as f64 - 400. - phase as f64) * 0.002;
                    // Abrupt stop after 240 ms, then an abrupt return.
                    let bend = if moving {
                        3. * (t.clamp(0., 0.24) - (t - 0.48).clamp(0., 0.24))
                    } else {
                        0.
                    };
                    let mut truth = [Q::IDENTITY; 6];
                    truth[2] = Q::from_rotation_x(bend);
                    truth[4] = Q::from_rotation_x(-0.4 * bend);
                    let mut input = truth;
                    if tick >= 350 && tick % 5 == 0 {
                        for q in &mut input {
                            let mut draw = || {
                                rng = rng.wrapping_mul(6364136223846793005).wrapping_add(1);
                                ((rng >> 32) as f64 / u32::MAX as f64 * 2. - 1.)
                                    * noise.to_radians()
                            };
                            *q *= Q::from_scaled_axis(V::new(draw(), draw(), draw()));
                        }
                    }
                    let baseline = path.step(now, input);
                    bank.observe(now, &path.snapshots);
                    if tick >= 400 {
                        let [original, linear, adaptive, hybrid] = &mut scores;
                        original.add(&baseline, &truth);
                        bank.score(now, &truth, linear, adaptive, hybrid);
                        ticks += 1;
                    }
                }
            }
            for s in &mut scores {
                s.finish(ticks);
            }
            println!(
                "stop {moving} {noise}: {:?}",
                scores
                    .each_ref()
                    .map(|s| (s.ankle_rms_mm, s.knee_rms_mm, s.ankle_peak_mm))
            );
            if !moving && noise > 0. {
                assert!(scores[1].ankle_rms_mm > scores[0].ankle_rms_mm);
                assert!(scores[3].ankle_rms_mm < scores[1].ankle_rms_mm);
                assert!(scores[3].ankle_rms_mm <= scores[0].ankle_rms_mm + 0.02);
            }
            if moving && noise == 0. {
                assert!(scores[3].ankle_rms_mm < scores[0].ankle_rms_mm);
                assert!(scores[3].knee_rms_mm < scores[0].knee_rms_mm);
            }
        }
    }
    Ok(())
}
