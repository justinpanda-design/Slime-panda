//! Per-session standing posture during calibration. People never stand in the
//! assumed neutral. The ranges are assumptions of the order reported in
//! posture and gait literature (relaxed standing: pelvic tilt a few degrees,
//! knees 0 to 10 degrees flexed, feet turned out about 5 to 10 degrees); no
//! dataset informed them. Degrees, 1 sigma unless a range is given.
//!
//! - pelvis: tilt N(0,4) about the lateral axis, weight-shift roll N(0,2.5), yaw N(0,3)
//! - chest: pelvis plus spine flexion N(0,4), roll N(0,2), yaw N(0,3)
//! - thigh: flexion N(2,4), abduction +-N(2,2.5) plus half the weight-shift roll,
//!   axial rotation N(0,4)
//! - knee: flexion U(0,10), so the shin flexes thigh minus knee
//! - shin: thigh axial rotation plus foot turn-out +-N(8,4) (outward)
use super::rng::Rng;
use glam::DQuat as Q;

fn euler(flex: f64, yaw: f64, roll: f64) -> Q {
    Q::from_rotation_z(roll.to_radians())
        * Q::from_rotation_y(yaw.to_radians())
        * Q::from_rotation_x(flex.to_radians())
}

/// Hip, chest, left and right thigh, left and right shin.
pub(super) fn human(rng: &mut Rng) -> [Q; 6] {
    let knee_draw = [rng.unit(), rng.unit()];
    let mut n = |sigma: f64| rng.normal() * sigma;
    let (tilt, shift, twist) = (n(4.), n(2.5), n(3.));
    let hip = euler(tilt, twist, shift);
    let chest = euler(tilt + n(4.), twist + n(3.), shift + n(2.));
    let mut thigh = [Q::IDENTITY; 2];
    let mut shin = [Q::IDENTITY; 2];
    for side in 0..2 {
        let sign = if side == 0 { 1. } else { -1. };
        let flex = 2. + n(4.);
        let abduction = sign * (2. + n(2.5)) + 0.5 * shift;
        let rotation = n(4.);
        let knee = knee_draw[side] * 10.;
        let turnout = sign * (8. + n(4.));
        thigh[side] = euler(flex, rotation, abduction);
        shin[side] = euler(flex - knee, rotation + turnout, abduction);
    }
    [hip, chest, thigh[0], thigh[1], shin[0], shin[1]]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn postures_differ_and_stay_human() {
        let mut worst = 0_f64;
        let mut distinct = std::collections::HashSet::new();
        for seed in 0..200 {
            let q = human(&mut Rng::derive(seed, &[1, 2, 3, 4]));
            distinct.insert(q[2].x.to_bits());
            worst = worst.max(
                q.iter()
                    .map(|q| q.angle_between(Q::IDENTITY).to_degrees())
                    .fold(0., f64::max),
            );
        }
        assert!(distinct.len() > 150);
        assert!(worst > 8. && worst < 60., "{worst}");
    }
}
