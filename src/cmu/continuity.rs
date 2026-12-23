//! Offline BVH diagnostic. A simultaneous half-turn around both long
//! axes can reverse the sign of flexion without moving either bone.
use super::{Q, V, body};

#[derive(Default)]
pub(super) struct Continuity {
    previous: Option<[Q; 2]>,
    reversed: bool,
    deep: usize,
}

pub(super) struct Preview {
    pub switched: bool,
    pub reversed: bool,
    pub extended: bool,
    pub discontinuity: bool,
    pub constrained: V,
    pub adaptive: V,
}

impl Continuity {
    pub fn step(&mut self, thigh: Q, shin: Q) -> Preview {
        let pair = [thigh, shin];
        let flipped = Q::from_rotation_y(std::f64::consts::PI);
        let signed_bend = |[a, b]: [Q; 2]| {
            let axis = a.conjugate() * (b * V::NEG_Y);
            axis.z.atan2(-axis.y)
        };
        let switched = self.previous.is_some_and(|last| {
            // Straight legs cannot distinguish a body turn from paired
            // axial flips. Require a sign reversal with a similar bend.
            let before = signed_bend(last);
            let after = signed_bend(pair);
            before.abs().min(after.abs()) > 20_f64.to_radians()
                && (before + after).abs() < 15_f64.to_radians()
                && last
                    .into_iter()
                    .zip(pair)
                    .all(|(old, new)| old.angle_between(new * flipped) < 20_f64.to_radians())
        });
        // A large jump that also changes bone direction is not a paired
        // axis flip. Do not carry a previous reversal through that sample.
        let discontinuity = !switched
            && self.previous.is_some_and(|last| {
                last.into_iter()
                    .zip(pair)
                    .all(|(a, b)| a.angle_between(b) > 60_f64.to_radians())
            });
        if discontinuity {
            self.deep = 0;
            // Re-establish the convention only when a clear bend is
            // present. Still score the frame against the clip.
            let angle = signed_bend(pair);
            self.reversed = angle < (-20_f64).to_radians();
        }
        self.previous = Some(pair);
        self.reversed ^= switched;
        let thigh = if self.reversed {
            thigh * flipped
        } else {
            thigh
        };
        let down = thigh.conjugate() * (shin * V::NEG_Y);
        let bend = body::knee_bend(down);
        let direction = |flex: f64| thigh * Q::from_rotation_x(-flex) * V::NEG_Y;
        let angle = down.z.atan2(-down.y);
        // Require sustained, nearly planar deep flexion before admitting
        // extra range. Never extend a straight knee past zero.
        if (145_f64.to_radians()..=175_f64.to_radians()).contains(&angle)
            && down.x.abs() < 5_f64.to_radians().sin()
        {
            self.deep = (self.deep + 1).min(10);
        } else {
            self.deep = self.deep.saturating_sub(2);
        }
        let extra = if self.deep > 5
            && angle <= 175_f64.to_radians()
            && down.x.abs() < 5_f64.to_radians().sin()
        {
            (angle - bend).clamp(0., 2_f64.to_radians() * (self.deep - 5) as f64)
        } else {
            0.
        };
        Preview {
            discontinuity,
            switched,
            reversed: self.reversed,
            extended: extra > 0.,
            constrained: direction(bend),
            adaptive: direction(bend + extra),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn paired_flip_and_return_keep_direction() {
        let mut c = Continuity::default();
        for i in 0..120 {
            let q = Q::from_rotation_y(i as f64 * 0.04);
            let leg = q * Q::from_rotation_x(-2.5);
            let reversed = (30..90).contains(&i);
            let flip = if reversed {
                Q::from_rotation_y(std::f64::consts::PI)
            } else {
                Q::IDENTITY
            };
            let preview = c.step(-q * flip, leg * flip);
            assert_eq!(preview.reversed, reversed);
            assert_eq!(preview.switched, i == 30 || i == 90);
            assert!(preview.constrained.distance(leg * V::NEG_Y) < 1e-9);
        }
    }
    #[test]
    fn single_axis_flips_and_whole_leg_turns_do_not_switch() {
        let mut c = Continuity::default();
        let shin = Q::from_rotation_x(-1.8);
        let flip = Q::from_rotation_y(std::f64::consts::PI);
        c.step(Q::IDENTITY, shin);
        assert!(!c.step(flip, shin).switched);
        assert!(!c.step(Q::IDENTITY, shin).switched);
        assert!(!c.step(flip, flip * shin).switched);
        let mut straight = Continuity::default();
        straight.step(Q::IDENTITY, Q::IDENTITY);
        assert!(!straight.step(flip, flip).switched);
        let leg = flip * shin;
        assert!(!straight.step(flip, leg).reversed);
    }
    #[test]
    fn non_axial_break_does_not_keep_an_old_reversal() {
        let mut c = Continuity::default();
        let shin = Q::from_rotation_x(-2.4);
        let flip = Q::from_rotation_y(std::f64::consts::PI);
        c.step(Q::IDENTITY, shin);
        assert!(c.step(flip, shin * flip).reversed);
        let other = Q::from_rotation_z(1.7);
        let output = c.step(other, other * shin);
        assert!(output.discontinuity && !output.reversed);
        assert!(output.adaptive.distance(other * shin * V::NEG_Y) < 1e-9);
    }
    #[test]
    fn deep_flexion_requires_sustained_planar_evidence() {
        let mut c = Continuity::default();
        let shin = Q::from_rotation_x(-162_f64.to_radians());
        for i in 0..8 {
            let p = c.step(Q::IDENTITY, shin);
            assert_eq!(p.extended, i >= 5);
        }
        assert!(!c.step(Q::IDENTITY, Q::from_rotation_z(0.2) * shin).extended);
        assert!(!c.step(Q::IDENTITY, Q::IDENTITY).extended);
        assert!(!c.step(Q::IDENTITY, Q::IDENTITY).extended);
        assert!(!c.step(Q::IDENTITY, shin).extended);
    }
}
