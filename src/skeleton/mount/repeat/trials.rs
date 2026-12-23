//! Paired synthetic returns. Only the scorer knows which mount changed.
use super::*;

struct Draws(u64);

impl Draws {
    fn signed(&mut self, limit: f64) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1);
        let unit = (self.0 >> 32) as f64 / u32::MAX as f64;
        (2. * unit - 1.) * limit
    }

    fn axis(&mut self) -> V {
        let height = self.signed(1.);
        let (s, c) = self.signed(std::f64::consts::PI).sin_cos();
        let radius = (1. - height * height).sqrt();
        V::new(radius * c, height, radius * s)
    }
}

fn sample(pose: [Q; 6], start: u64) -> Hold {
    Hold {
        confirmed: true,
        frames: std::array::from_fn(|n| {
            std::array::from_fn(|i| {
                let phase = (start + n as u64) as f64 * 2.3 + i as f64;
                Some(pose[i] * z(0.4 * phase.sin()))
            })
        }),
    }
}

#[derive(Default, Debug)]
struct Counts {
    false_boards: usize,
    false_trials: usize,
    misses: usize,
}

impl Counts {
    fn record(&mut self, scores: &[f64], target: Option<usize>) {
        let mut extra = 0;
        for (i, &score) in scores.iter().enumerate() {
            if Some(i) == target {
                self.misses += usize::from(score <= LIMIT_DEG);
            } else {
                extra += usize::from(score > LIMIT_DEG);
            }
        }
        self.false_boards += extra;
        self.false_trials += usize::from(extra > 0);
    }
}

#[test]
fn paired_returns() {
    for (drift, posture) in [(0., 0.), (2., 2.), (5., 4.)] {
        for slip in [0_f64, 6., 12.] {
            // Replay identical draws across all conditions and slip sizes.
            let mut rng = Draws(0x511e_2026);
            let mut hip = Counts::default();
            let mut peers = Counts::default();
            let mut hip_shift = Counts::default();
            let mut peers_shift = Counts::default();
            for trial in 0..240 {
                let target = (slip > 0.).then_some(trial % 6);
                let shift = Q::from_axis_angle(rng.axis(), slip.to_radians());
                let turn = y(rng.signed(180.));
                let mut initial = REST;
                let mut returned = REST;
                for i in 0..6 {
                    let mount = y(rng.signed(180.)) * x(rng.signed(90.)) * z(rng.signed(180.));
                    let bias = y(rng.signed(20.));
                    let heading = y(rng.signed(drift)) * bias;
                    let pose = Q::from_axis_angle(rng.axis(), rng.signed(posture).to_radians());
                    let strap = if target == Some(i) {
                        shift
                    } else {
                        Q::IDENTITY
                    };
                    initial[i] = bias * mount;
                    returned[i] = heading * turn * pose * strap * mount;
                }
                let result = changes(&sample(initial, 0), &sample(returned, RETURN))
                    .expect("every generated hold must pass the same gates");
                if target == Some(0) {
                    // The baseline cannot score the hip itself.
                    hip_shift.record(&result.hip(), None);
                    peers_shift.record(&result.peers(), target);
                } else {
                    hip.record(&result.hip(), target.map(|i| i - 1));
                    peers.record(&result.peers(), target);
                }
            }
            println!(
                "drift={drift} posture={posture} slip={slip}: hip={hip:?} peers={peers:?} \
                 hip target: hip={hip_shift:?} peers={peers_shift:?}"
            );
            if drift == 0. {
                assert_eq!(hip.false_boards + hip.misses, 0);
                assert_eq!(peers.false_boards + peers.misses, 0);
                assert_eq!(peers_shift.false_boards + peers_shift.misses, 0);
                assert_eq!(hip_shift.false_boards, if slip > 0. { 200 } else { 0 });
            }
            if drift == 5. && slip == 6. {
                assert!(hip.misses > 0 && peers.misses > 0);
                assert!(hip.false_trials > 0 && peers.false_trials > 0);
            }
        }
    }
}

#[test]
fn three_against_three_flags_both_groups() {
    let mut pose = REST;
    pose[..3].fill(x(12.));
    let split = changes(
        &hold(Case::Mounted, 0, REST),
        &hold(Case::Mounted, RETURN, pose),
    )
    .unwrap();
    assert!(split.peers().iter().all(|&angle| angle > LIMIT_DEG));
}
