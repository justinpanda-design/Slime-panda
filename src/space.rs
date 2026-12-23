//! Neutral solver space ↔ driver pipe space. The driver and SteamVR own room transforms.

use anyhow::{Result, ensure};
use glam::{DQuat, DVec3};

#[derive(Clone, Copy, Debug)]
pub struct Pose {
    pub position: DVec3,
    pub rotation: DQuat,
}

impl Pose {
    pub fn new(position: DVec3, rotation: DQuat) -> Result<Self> {
        ensure!(position.is_finite(), "non-finite pose position");
        // Allow float wire rounding, then restore a unit rotation for vector transforms.
        ensure!(
            (rotation.length() - 1.0).abs() <= 1e-4,
            "pose rotation must be finite and near unit length"
        );
        Ok(Self {
            position,
            rotation: rotation.normalize(),
        })
    }
}

/// Fixed for one neutral calibration, including while the head turns.
#[derive(Clone, Copy, Debug)]
pub struct Alignment {
    origin: DVec3,
    yaw: DQuat,
}

impl Alignment {
    pub fn from_head(head: Pose) -> Result<Self> {
        let head = Pose::new(head.position, head.rotation)?;
        let forward = head.rotation * DVec3::NEG_Z;
        ensure!(
            forward.x.hypot(forward.z) >= 0.01,
            "head too close to vertical to determine heading"
        );
        // atan2 needs only the direction of the horizontal projection.
        Ok(Self {
            origin: DVec3::new(head.position.x, 0.0, head.position.z),
            yaw: DQuat::from_rotation_y((-forward.x).atan2(-forward.z)),
        })
    }

    /// Map a device-local anatomical target into solver space.
    pub fn anchor(&self, device: Pose, offset: DVec3) -> DVec3 {
        self.yaw.conjugate() * (device.position + device.rotation * offset - self.origin)
    }

    /// Both the offset and the tracker-to-segment mount are segment-local.
    pub fn tracker(&self, segment: Pose, offset: DVec3, mount: DQuat) -> Pose {
        Pose {
            position: self.origin + self.yaw * (segment.position + segment.rotation * offset),
            rotation: (self.yaw * segment.rotation * mount).normalize(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DQuat as Q, DVec3 as V};
    use std::f64::consts::FRAC_PI_2;

    fn pose(p: V, q: Q) -> Pose {
        Pose::new(p, q).unwrap()
    }

    fn close(actual: V, expected: V) {
        assert!(
            actual.distance(expected) < 1e-10,
            "{actual:?} != {expected:?}"
        );
    }

    #[test]
    fn neutral_projects_heading_and_preserves_height() {
        let origin = V::new(2., 0., -3.);
        for (yaw, forward) in [(0., V::NEG_Z), (FRAC_PI_2, V::NEG_X), (-FRAC_PI_2, V::X)] {
            let q = Q::from_rotation_y(yaw) * Q::from_rotation_x(0.4) * Q::from_rotation_z(-0.7);
            for rotation in [q, -q] {
                let head = pose(origin + V::Y * 1.7, rotation);
                let a = Alignment::from_head(head).unwrap();
                close(a.anchor(head, V::ZERO), V::Y * 1.7);
                let out = a.tracker(pose(V::NEG_Z, Q::IDENTITY), V::ZERO, Q::IDENTITY);
                close(out.position, origin + forward);
                close(out.rotation * V::NEG_Z, forward);
                close(out.rotation * V::Y, V::Y);
            }
        }
    }

    #[test]
    fn only_recalibration_changes_body_heading() {
        let head = pose(V::new(1., 1.6, 2.), Q::IDENTITY);
        let a = Alignment::from_head(head).unwrap();
        let turned = pose(head.position + V::X, Q::from_rotation_y(FRAC_PI_2));
        close(a.anchor(turned, V::NEG_Z * 0.1), V::new(0.9, 1.6, 0.));
        let foot = pose(V::new(-0.2, 0.1, -0.3), Q::IDENTITY);
        let out = a.tracker(foot, V::ZERO, Q::IDENTITY);
        close(out.position, V::new(0.8, 0.1, 1.7));
        close(out.rotation * V::X, V::X);

        let reset = Alignment::from_head(turned).unwrap();
        close(reset.anchor(turned, V::ZERO), V::Y * 1.6);
        let out = reset.tracker(foot, V::ZERO, Q::IDENTITY);
        close(out.position, V::new(1.7, 0.1, 2.2));
        close(out.rotation * V::X, V::NEG_Z);
    }

    #[test]
    fn offsets_use_device_and_segment_axes_before_mount() {
        let a = Alignment::from_head(pose(V::Y, Q::from_rotation_y(FRAC_PI_2))).unwrap();
        let hand = pose(V::new(-0.4, 1., -0.2), Q::from_rotation_z(FRAC_PI_2));
        close(a.anchor(hand, V::X * 0.1), V::new(0.2, 1.1, -0.4));
        let segment = pose(V::new(-0.1, 0.2, -0.3), Q::from_rotation_x(FRAC_PI_2));
        let out = a.tracker(segment, V::Y * 0.05, Q::from_rotation_z(FRAC_PI_2));
        close(out.position, V::new(-0.25, 0.2, 0.1));
        close(out.rotation * V::X, V::X);
        close(out.rotation * V::Y, V::Z);
    }

    #[test]
    fn asymmetric_trackers_round_trip_through_wire_floats() {
        let yaw = Q::from_rotation_y(-1.2);
        let a = Alignment::from_head(pose(V::new(3., 1.8, -5.), yaw)).unwrap();
        let mount = Q::from_rotation_z(0.7);
        let offset = V::new(0.03, -0.04, 0.01);
        for segment in [
            pose(V::new(-0.2, 0.1, -0.3), Q::from_rotation_x(0.8)),
            pose(V::new(0.1, 0.4, 0.2), -Q::from_rotation_z(-0.3)),
        ] {
            let out = a.tracker(segment, offset, mount);
            let wire = pose(
                out.position.as_vec3().as_dvec3(),
                out.rotation.as_quat().as_dquat(),
            );
            let joint = a.anchor(wire, mount.conjugate() * -offset);
            let rotation = yaw.conjugate() * wire.rotation * mount.conjugate();
            assert!(joint.distance(segment.position) < 0.0001);
            assert!(rotation.angle_between(segment.rotation).to_degrees() < 0.01);
        }
    }

    #[test]
    fn invalid_poses_and_nearly_vertical_head_are_rejected() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(Pose::new(V::new(0., bad, 0.), Q::IDENTITY).is_err());
            assert!(Pose::new(V::ZERO, Q::from_xyzw(bad, 0., 0., 1.)).is_err());
        }
        for w in [0., 0.9, 1.1, f64::MAX] {
            let rotation = Q::from_xyzw(0., 0., 0., w);
            assert!(Pose::new(V::ZERO, rotation).is_err());
            assert!(
                Alignment::from_head(Pose {
                    position: V::ZERO,
                    rotation
                })
                .is_err()
            );
        }
        for pitch in [FRAC_PI_2, -FRAC_PI_2 + 0.001] {
            let head = pose(V::Y, Q::from_rotation_x(pitch));
            assert!(Alignment::from_head(head).is_err());
        }
        let rounded = pose(V::ZERO, Q::from_xyzw(0., 0., 0., 1.000001));
        assert!(rounded.rotation.is_normalized());
    }

    #[test]
    fn play_space_drag_and_turn_apply_once_outside_the_pipe() {
        let raw_head = V::Y;
        let room = Q::from_rotation_y(FRAC_PI_2);
        let translation = V::X;
        let head = pose(
            room.conjugate() * (raw_head + translation),
            room.conjugate(),
        );
        close(head.position, V::new(0., 1., 1.));
        let a = Alignment::from_head(head).unwrap();
        let relative = V::new(0.1, -0.5, -0.2);
        let waist = pose(a.anchor(head, V::ZERO) + relative, Q::from_rotation_x(0.3));
        let out = a.tracker(waist, V::ZERO, Q::IDENTITY);
        for turn in [0., 30_f64.to_radians()] {
            let overlay = Q::from_rotation_y(turn);
            let drag = V::X * 0.25;
            let app = |p: V| drag + overlay * (room * p - translation);
            close(app(out.position), drag + overlay * (raw_head + relative));
            close(
                overlay.conjugate() * (app(out.position) - app(head.position)),
                relative,
            );
            let app_head = overlay * room * head.rotation;
            let app_waist = overlay * room * out.rotation;
            close(
                app_head.conjugate() * app_waist * V::Y,
                waist.rotation * V::Y,
            );
        }
    }
}
