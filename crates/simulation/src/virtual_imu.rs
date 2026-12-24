//! Ideal finite-difference accelerometer and gyro on a simulated rigid body.
//! No bias, noise, filter, fused orientation, device or hardware interface.
use crate::{
    assembly_3d::{Frame, GRAVITY_M_S2},
    native_3d::STEP_S,
};
use rapier3d_f64::na::{Quaternion, UnitQuaternion, Vector3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuMount {
    pub body_index: usize,
    /// Position relative to the actual solver centre of mass, expressed
    /// in body-local axes (metres), not relative to the CAD origin.
    pub offset_from_com_body_m: [f64; 3],
    /// Sensor-to-body orientation, XYZW.
    pub sensor_to_body_xyzw: [f64; 4],
}

impl ImuMount {
    pub fn from_euler_degrees(
        body_index: usize,
        offset: [f64; 3],
        xyz_deg: [f64; 3],
    ) -> Result<Self, &'static str> {
        if xyz_deg.iter().any(|a| !(-180.0..=180.0).contains(a)) {
            return Err("invalid sensor orientation");
        }
        let [x, y, z] = xyz_deg.map(f64::to_radians);
        let rotation = UnitQuaternion::from_euler_angles(x, y, z);
        let q = rotation.quaternion();
        let mount = Self {
            body_index,
            offset_from_com_body_m: offset,
            sensor_to_body_xyzw: [q.i, q.j, q.k, q.w],
        };
        mount.validate()?;
        Ok(mount)
    }

    /// Display/edit representation only; preserve the exact saved quaternion
    /// when restoring a mount, including at Euler singularities.
    pub fn euler_degrees(self) -> Result<[f64; 3], &'static str> {
        self.validate()?;
        let (x, y, z) = rotation(self.sensor_to_body_xyzw)?.euler_angles();
        Ok([x, y, z].map(|v| v.to_degrees().clamp(-180., 180.)))
    }

    fn validate(self) -> Result<(), &'static str> {
        if self
            .offset_from_com_body_m
            .iter()
            .any(|v| !(-2.0..=2.0).contains(v))
        {
            return Err("sensor offset must be finite and within ±2 m per axis");
        }
        rotation(self.sensor_to_body_xyzw)?;
        Ok(())
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImuSample {
    pub tick: u32,
    /// Sensor-axis specific force, R^-1(a_point - g). Initial or gapped
    /// samples have no consecutive velocity history and return None.
    pub specific_force_sensor_m_s2: Option<[f64; 3]>,
    pub gyro_sensor_rad_s: [f64; 3],
}

pub struct IdealImu {
    mount: ImuMount,
    previous: Option<(u32, Vector3<f64>)>,
}

fn rotation(xyzw: [f64; 4]) -> Result<UnitQuaternion<f64>, &'static str> {
    let [x, y, z, w] = xyzw;
    let q = Quaternion::new(w, x, y, z);
    if !(1. - 1e-6..=1. + 1e-6).contains(&q.norm_squared()) {
        return Err("sensor or body quaternion must be finite and normalized");
    }
    Ok(UnitQuaternion::new_normalize(q))
}

impl IdealImu {
    pub fn new(mount: ImuMount) -> Result<Self, &'static str> {
        mount.validate()?;
        Ok(Self {
            mount,
            previous: None,
        })
    }

    pub fn mount(&self) -> ImuMount {
        self.mount
    }

    pub fn observe(&mut self, frame: &Frame) -> Result<ImuSample, &'static str> {
        let body = frame
            .bodies
            .get(self.mount.body_index)
            .ok_or("sensor body missing")?;
        let motion = frame
            .body_velocity
            .get(self.mount.body_index)
            .ok_or("sensor body velocity missing")?;
        let world_from_body = rotation(body.rotation_xyzw)?;
        let body_from_sensor = rotation(self.mount.sensor_to_body_xyzw)?;
        let world_from_sensor = world_from_body * body_from_sensor;
        let omega = Vector3::from(motion.angular_rad_s);
        let com_velocity = Vector3::from(motion.linear_com_m_s);
        let r = world_from_body * Vector3::from(self.mount.offset_from_com_body_m);
        let point_velocity = com_velocity + omega.cross(&r);
        let gyro = world_from_sensor.inverse_transform_vector(&omega);
        if point_velocity
            .iter()
            .chain(gyro.iter())
            .any(|v| !v.is_finite())
        {
            return Err("sensor kinematics are nonfinite");
        }
        let acceleration = self.previous.and_then(|(tick, velocity)| {
            if tick.checked_add(1) == Some(frame.ticks) {
                Some(world_from_sensor.inverse_transform_vector(
                    &((point_velocity - velocity) / STEP_S - Vector3::from(GRAVITY_M_S2)),
                ))
            } else {
                None
            }
        });
        if acceleration.is_some_and(|a| a.iter().any(|v| !v.is_finite())) {
            return Err("sensor acceleration is nonfinite");
        }
        self.previous = Some((frame.ticks, point_velocity));
        Ok(ImuSample {
            tick: frame.ticks,
            specific_force_sensor_m_s2: acceleration.map(Into::into),
            gyro_sensor_rad_s: gyro.into(),
        })
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn euler_display_preserves_rotation_including_near_singularity() {
        for angles in [[37., -25., 91.], [180., 90., -80.], [-30., -90., 10.]] {
            let mut mount = ImuMount::from_euler_degrees(1, [0.01, 0., 0.], angles).unwrap();
            mount.sensor_to_body_xyzw = mount.sensor_to_body_xyzw.map(|v| -v);
            let restored = ImuMount::from_euler_degrees(
                mount.body_index,
                mount.offset_from_com_body_m,
                mount.euler_degrees().unwrap(),
            )
            .unwrap();
            let dot = mount
                .sensor_to_body_xyzw
                .iter()
                .zip(restored.sensor_to_body_xyzw)
                .map(|(a, b)| a * b)
                .sum::<f64>();
            assert!((dot.abs() - 1.).abs() < 1e-10);
        }
    }

    use super::*;
    use crate::{
        assembly_3d::{AssemblyWorld, Body, BodyVelocity, BoxProxy},
        native_3d::Pose,
    };
    fn sample(tick: u32, q: [f64; 4], v: [f64; 3], w: [f64; 3]) -> Frame {
        Frame {
            drive: None,
            position_drives: vec![],
            ticks: tick,
            bodies: vec![Pose {
                position_m: [0.; 3],
                rotation_xyzw: q,
            }],
            body_velocity: vec![BodyVelocity {
                linear_com_m_s: v,
                angular_rad_s: w,
            }],
            joint_coordinate: vec![],
            active_contacts: 0,
            closed_loop: None,
        }
    }
    fn qz(a: f64) -> [f64; 4] {
        [0., 0., (a / 2.).sin(), (a / 2.).cos()]
    }
    fn close(a: [f64; 3], b: [f64; 3], tol: f64) {
        for (a, b) in a.into_iter().zip(b) {
            assert!((a - b).abs() < tol, "{a} != {b}");
        }
    }

    #[test]
    fn ideal_rest_fall_rotated_sensor_and_history() {
        let mut imu =
            IdealImu::new(ImuMount::from_euler_degrees(0, [0.; 3], [0.; 3]).unwrap()).unwrap();
        assert_eq!(
            imu.observe(&sample(0, qz(0.), [0.; 3], [0.; 3]))
                .unwrap()
                .specific_force_sensor_m_s2,
            None
        );
        close(
            imu.observe(&sample(1, qz(0.), [0.; 3], [0.; 3]))
                .unwrap()
                .specific_force_sensor_m_s2
                .unwrap(),
            [0., 0., 9.81],
            1e-12,
        );
        close(
            imu.observe(&sample(2, qz(0.), [0., 0., -9.81 * STEP_S], [0.; 3]))
                .unwrap()
                .specific_force_sensor_m_s2
                .unwrap(),
            [0.; 3],
            1e-12,
        );
        assert!(
            imu.observe(&sample(4, qz(0.), [0.; 3], [0.; 3]))
                .unwrap()
                .specific_force_sensor_m_s2
                .is_none()
        );
        let mut rotated =
            IdealImu::new(ImuMount::from_euler_degrees(0, [0.; 3], [90., 0., 0.]).unwrap())
                .unwrap();
        rotated
            .observe(&sample(0, qz(0.), [0.; 3], [0., 0., 2.]))
            .unwrap();
        let r = rotated
            .observe(&sample(1, qz(0.), [0.; 3], [0., 0., 2.]))
            .unwrap();
        close(r.specific_force_sensor_m_s2.unwrap(), [0., 9.81, 0.], 1e-12);
        close(r.gyro_sensor_rad_s, [0., 2., 0.], 1e-12);
    }
    #[test]
    fn offset_spin_has_centripetal_specific_force_in_sensor_axes() {
        let mut imu =
            IdealImu::new(ImuMount::from_euler_degrees(0, [0.1, 0., 0.], [0.; 3]).unwrap())
                .unwrap();
        imu.observe(&sample(0, qz(0.), [0.; 3], [0., 0., 2.]))
            .unwrap();
        let r = imu
            .observe(&sample(1, qz(2. * STEP_S), [0.; 3], [0., 0., 2.]))
            .unwrap();
        // Backward difference expressed in end-of-interval axes; the
        // small tangential residual is the expected discretization error.
        close(
            r.specific_force_sensor_m_s2.unwrap(),
            [-0.4, 0., 9.81],
            0.002,
        );
        close(r.gyro_sensor_rad_s, [0., 0., 2.], 1e-12);
    }
    #[test]
    fn native_supported_body_reads_gravity_after_settling() {
        let parts = [
            Body {
                pose: Pose {
                    position_m: [0.; 3],
                    rotation_xyzw: qz(0.),
                },
                mass_kg: None,
                collider: None,
            },
            Body {
                pose: Pose {
                    position_m: [0., 0., 0.2],
                    rotation_xyzw: qz(0.),
                },
                mass_kg: Some(1.),
                collider: Some(BoxProxy {
                    center_m: [0.; 3],
                    half_m: [0.05; 3],
                }),
            },
        ];
        let mut world = AssemblyWorld::new(&parts, &[], true, 0.6).unwrap();
        let mut imu =
            IdealImu::new(ImuMount::from_euler_degrees(1, [0.; 3], [0.; 3]).unwrap()).unwrap();
        imu.observe(&world.frame()).unwrap();
        let mut last = None;
        for _ in 0..480 {
            world.step().unwrap();
            last = Some(imu.observe(&world.frame()).unwrap());
        }
        assert!(world.frame().active_contacts > 0);
        close(
            last.unwrap().specific_force_sensor_m_s2.unwrap(),
            [0., 0., 9.81],
            0.05,
        );
    }

    #[test]
    fn native_world_grounded_reference_and_free_fall() {
        let parts = [
            Body {
                pose: Pose {
                    position_m: [0.; 3],
                    rotation_xyzw: qz(0.),
                },
                mass_kg: None,
                collider: None,
            },
            Body {
                pose: Pose {
                    position_m: [0., 0., 2.],
                    rotation_xyzw: qz(0.),
                },
                mass_kg: Some(1.),
                collider: Some(BoxProxy {
                    center_m: [0.; 3],
                    half_m: [0.05; 3],
                }),
            },
        ];
        let mut world = AssemblyWorld::new(&parts, &[], false, 0.6).unwrap();
        let mut fixed =
            IdealImu::new(ImuMount::from_euler_degrees(0, [0.; 3], [0.; 3]).unwrap()).unwrap();
        let mut falling =
            IdealImu::new(ImuMount::from_euler_degrees(1, [0.; 3], [0.; 3]).unwrap()).unwrap();
        fixed.observe(&world.frame()).unwrap();
        falling.observe(&world.frame()).unwrap();
        for _ in 0..24 {
            world.step().unwrap();
            let frame = world.frame();
            close(
                fixed
                    .observe(&frame)
                    .unwrap()
                    .specific_force_sensor_m_s2
                    .unwrap(),
                [0., 0., 9.81],
                1e-10,
            );
            close(
                falling
                    .observe(&frame)
                    .unwrap()
                    .specific_force_sensor_m_s2
                    .unwrap(),
                [0.; 3],
                1e-9,
            );
        }
    }
}
