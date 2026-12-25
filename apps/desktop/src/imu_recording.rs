//! A separate, bounded sensor trace. Ground-truth pose is deliberately absent.
use super::recording_binding::{SENSOR_HEADER, SampleBinding};
use mecha_application::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    assembly_3d::Frame,
    native_3d::STEP_S,
    virtual_imu::{IdealImu, ImuMount, ImuSample},
};
use std::{fmt::Write as _, io::Write as _, path::Path};

pub struct ImuRecording {
    sensor: IdealImu,
    csv: String,
    identity_csv: String,
    binding: Option<SampleBinding>,
    pub latest: ImuSample,
    pub samples: usize,
    pub error: Option<String>,
}

impl ImuRecording {
    pub fn new(
        input: &AssemblySnapshot,
        mount: ImuMount,
        frame: &Frame,
        floor: bool,
        friction: f64,
    ) -> Result<Self, String> {
        Self::new_bound(input, mount, frame, floor, friction, None)
    }

    pub(crate) fn new_bound(
        input: &AssemblySnapshot,
        mount: ImuMount,
        frame: &Frame,
        floor: bool,
        friction: f64,
        binding: Option<&SampleBinding>,
    ) -> Result<Self, String> {
        if binding.is_some_and(|b| b.tick != Some(frame.ticks)) {
            return Err("IMU recording binding does not match the current tick.".into());
        }
        let body = input
            .bodies
            .get(mount.body_index)
            .ok_or("Select a saved body for the IMU.")?;
        let mut sensor = IdealImu::new(mount)?;
        let latest = sensor.observe(frame)?;
        let mut identity_csv = format!(
            ",{},{}",
            input.saved_sha256.as_deref().unwrap_or(""),
            mount.body_index + 1
        );
        identity_csv.push(',');
        if let Some(id) = body.id {
            let _ = write!(identity_csv, "{id}");
        }
        let _ = write!(
            identity_csv,
            ",{},{floor},{friction:.12},",
            input.collision_mode().csv_name()
        );
        if let Some(mass) = body.input.mass_kg {
            let _ = write!(identity_csv, "{mass:.12}");
        }
        for v in mount
            .offset_from_com_body_m
            .into_iter()
            .chain(mount.sensor_to_body_xyzw)
        {
            let _ = write!(identity_csv, ",{v:.12}");
        }
        let mut rec=Self{
            sensor,
            csv:"tick,time_s,source_sha256,body_index,body_uuid,collision_model,floor_enabled,friction,body_mass_kg,com_offset_body_x_m,com_offset_body_y_m,com_offset_body_z_m,sensor_to_body_qx,sensor_to_body_qy,sensor_to_body_qz,sensor_to_body_qw,specific_force_sensor_x_m_s2,specific_force_sensor_y_m_s2,specific_force_sensor_z_m_s2,gyro_sensor_x_rad_s,gyro_sensor_y_rad_s,gyro_sensor_z_rad_s\n".into(),
            identity_csv,
            binding: binding.cloned(),
            latest,samples:0,error:None,
        };
        if binding.is_some() {
            rec.csv.pop();
            rec.csv.push_str(SENSOR_HEADER);
            rec.csv.push('\n');
        }
        rec.append(latest, binding);
        Ok(rec)
    }

    pub fn mount(&self) -> ImuMount {
        self.sensor.mount()
    }
    pub fn observe(&mut self, frame: &Frame) {
        self.observe_bound(frame, None);
    }
    pub(crate) fn observe_bound(&mut self, frame: &Frame, binding: Option<&SampleBinding>) {
        if self.error.is_some() {
            return;
        }
        if self.binding.as_ref().is_some_and(|b| {
            !b.matches(binding, frame.ticks) || self.latest.tick.checked_add(1) != Some(frame.ticks)
        }) || (self.binding.is_none() && binding.is_some())
        {
            self.error = Some(
                "IMU observation does not match the bound simulation tick or settings.".into(),
            );
            return;
        }
        match self.sensor.observe(frame) {
            Ok(sample) => self.append(sample, binding),
            Err(error) => self.error = Some(error.into()),
        }
    }

    fn append(&mut self, sample: ImuSample, binding: Option<&SampleBinding>) {
        let _ = write!(
            self.csv,
            "{},{:.12}{}",
            sample.tick,
            f64::from(sample.tick) * STEP_S,
            self.identity_csv
        );
        if let Some(a) = sample.specific_force_sensor_m_s2 {
            for v in a {
                let _ = write!(self.csv, ",{v:.9}");
            }
        } else {
            self.csv.push_str(",,,");
        }
        for v in sample.gyro_sensor_rad_s {
            let _ = write!(self.csv, ",{v:.9}");
        }
        if let Some(b) = binding {
            self.csv.push_str(&b.sensor_suffix());
        }
        self.csv.push('\n');
        self.binding = binding.cloned();
        self.latest = sample;
        self.samples += 1;
    }

    pub fn save_new(&self, path: &Path) -> std::io::Result<()> {
        if self.binding.is_some() && self.error.is_some() {
            return Err(std::io::Error::other(
                "Bound recording stopped on a sensor error; reset and replay.",
            ));
        }
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(self.csv.as_bytes())
    }

    pub fn csv(&self) -> &str {
        &self.csv
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mecha_application::native_assembly::demo;
    #[test]
    fn sensor_csv_carries_mount_identity_and_unknown_first_acceleration() {
        let mut input = demo();
        input.saved_sha256 = Some("e".repeat(64));
        for (i, body) in input.bodies.iter_mut().enumerate() {
            body.id = Some(uuid::Uuid::from_u128(i as u128 + 1));
        }
        let mut world = input.start(true, 0.6).unwrap();
        let mount = ImuMount::from_euler_degrees(0, [0.01, 0.02, 0.03], [90., 0., 0.]).unwrap();
        let mut rec = ImuRecording::new(&input, mount, &world.frame(), true, 0.6).unwrap();
        world.step().unwrap();
        rec.observe(&world.frame());
        let mut lines = rec.csv().lines();
        let header = lines.next().unwrap().split(',').collect::<Vec<_>>();
        let first = lines.next().unwrap().split(',').collect::<Vec<_>>();
        let second = lines.next().unwrap().split(',').collect::<Vec<_>>();
        let index = |name| header.iter().position(|&h| h == name).unwrap();
        assert_eq!(first[index("source_sha256")], "e".repeat(64));
        assert_eq!(
            first[index("body_uuid")],
            uuid::Uuid::from_u128(1).to_string()
        );
        assert_eq!(first[index("specific_force_sensor_y_m_s2")], "");
        assert_eq!(second[index("specific_force_sensor_y_m_s2")], "9.810000000");
        assert_eq!(second.len(), header.len());
        assert!(
            !header
                .iter()
                .any(|h| h.contains("origin") || h.contains("world_pose"))
        );
        let path = std::env::temp_dir().join(format!("mecha-imu-{}.csv", uuid::Uuid::new_v4()));
        rec.save_new(&path).unwrap();
        assert!(rec.save_new(&path).is_err());
        assert_eq!(std::fs::read_to_string(&path).unwrap(), rec.csv());
        std::fs::remove_file(path).unwrap();
    }
}
