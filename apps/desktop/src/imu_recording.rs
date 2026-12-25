//! A separate, bounded sensor trace. Ground-truth pose is deliberately absent.
use super::{
    imu_noise::NoiseProfile,
    recording_binding::{SENSOR_HEADER, SampleBinding},
};
use mecha_application::native_assembly::AssemblySnapshot;
use mecha_simulation::{
    assembly_3d::Frame,
    native_3d::STEP_S,
    virtual_imu::{IdealImu, ImuMount, ImuSample},
};
use sha2::{Digest, Sha256};
use std::{fmt::Write as _, io::Write as _, path::Path};

pub struct ImuRecording {
    sensor: IdealImu,
    csv: String,
    identity_csv: String,
    binding: Option<SampleBinding>,
    pub latest: ImuSample,
    pub samples: usize,
    pub error: Option<String>,
    pub(crate) measured: Option<MeasuredImu>,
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
            latest,samples:0,error:None,measured:None,
        };
        if binding.is_some() {
            rec.csv.pop();
            rec.csv.push_str(SENSOR_HEADER);
            rec.csv.push('\n');
        }
        rec.append(latest, binding);
        Ok(rec)
    }

    /// Enable a distinct measurement stream before any post-reset tick.
    /// Never edit or relabel the authoritative ideal recording.
    pub(crate) fn configure_noise(&mut self, profile: Option<NoiseProfile>) -> Result<(), String> {
        if self.latest.tick != 0
            || self.samples != 1
            || self.error.is_some()
            || self.binding.is_none()
        {
            return Err(
                "Configure IMU measurement errors on a reset, bound articulated recording.".into(),
            );
        }
        let prepared = profile
            .map(|p| {
                MeasuredImu::new(
                    p,
                    self.latest,
                    &self.identity_csv,
                    self.binding.as_ref().unwrap(),
                )
            })
            .transpose()?;
        self.measured = prepared;
        Ok(())
    }
    pub(crate) fn noise_profile(&self) -> Option<NoiseProfile> {
        self.measured.as_ref().map(|m| m.profile.clone())
    }
    pub(crate) fn save_measured_new(&self, path: &Path) -> std::io::Result<()> {
        let m = self
            .measured
            .as_ref()
            .ok_or_else(|| std::io::Error::other("No configured measurement stream"))?;
        if self.error.is_some() || m.error.is_some() || m.samples != self.samples {
            return Err(std::io::Error::other(
                "Measured recording incomplete; reset and replay.",
            ));
        }
        std::fs::OpenOptions::new()
            .write(true)
            .create_new(true)
            .open(path)?
            .write_all(m.csv.as_bytes())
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
        if let Some(m) = &mut self.measured {
            if let Some(b) = binding {
                m.append(sample, &self.identity_csv, b);
            } else {
                m.error = Some("No bound measurement tick".into());
            }
        }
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

/// Measured-only CSV, explicitly separate from the ideal V2 IMU schema.
pub(crate) struct MeasuredImu {
    profile: NoiseProfile,
    metadata: String,
    pub(crate) csv: String,
    pub(crate) latest: ImuSample,
    pub(crate) samples: usize,
    pub(crate) error: Option<String>,
}
impl MeasuredImu {
    fn new(
        profile: NoiseProfile,
        initial: ImuSample,
        identity: &str,
        binding: &SampleBinding,
    ) -> Result<Self, String> {
        let hash = format!("{:x}", Sha256::digest(profile.canonical_bytes()?));
        let mut metadata = format!("1,{hash},{}", profile.seed);
        for v in profile
            .accel_bias_m_s2
            .into_iter()
            .chain(profile.accel_uniform_half_width_m_s2)
            .chain(profile.gyro_bias_rad_s)
            .chain(profile.gyro_uniform_half_width_rad_s)
        {
            let _ = write!(metadata, ",{v}");
        }
        let mut m=Self {
            profile,metadata,
            csv:concat!(
                "measurement_schema,imu_profile_sha256,seed,",
                "accel_bias_x_m_s2,accel_bias_y_m_s2,accel_bias_z_m_s2,",
                "accel_noise_half_width_x_m_s2,accel_noise_half_width_y_m_s2,accel_noise_half_width_z_m_s2,",
                "gyro_bias_x_rad_s,gyro_bias_y_rad_s,gyro_bias_z_rad_s,",
                "gyro_noise_half_width_x_rad_s,gyro_noise_half_width_y_rad_s,gyro_noise_half_width_z_rad_s,",
                "tick,time_s,source_sha256,body_index,body_uuid,collision_model,floor_enabled,friction,body_mass_kg,",
                "com_offset_body_x_m,com_offset_body_y_m,com_offset_body_z_m,sensor_to_body_qx,sensor_to_body_qy,sensor_to_body_qz,sensor_to_body_qw,",
                "measured_specific_force_sensor_x_m_s2,measured_specific_force_sensor_y_m_s2,measured_specific_force_sensor_z_m_s2,",
                "measured_gyro_sensor_x_rad_s,measured_gyro_sensor_y_rad_s,measured_gyro_sensor_z_rad_s,",
                "articulated_solver_profile,effective_solver_settings_sha256,simulation_sample_sha256\n").into(),
            latest:initial,samples:0,error:None,
        };
        m.append(initial, identity, binding);
        if let Some(err) = &m.error {
            return Err(err.clone());
        }
        Ok(m)
    }
    fn append(&mut self, ideal: ImuSample, identity: &str, binding: &SampleBinding) {
        if self.error.is_some() {
            return;
        }
        if self.samples >= 7201 {
            self.error = Some(
                "Measured IMU reached the 30-second recording limit; reset and replay.".into(),
            );
            return;
        }
        let result = self.profile.measure(ideal);
        match result {
            Ok(sample) => {
                let _ = write!(
                    self.csv,
                    "{},{},{:.12}{}",
                    self.metadata,
                    sample.tick,
                    f64::from(sample.tick) * STEP_S,
                    identity
                );
                if let Some(a) = sample.specific_force_sensor_m_s2 {
                    for v in a {
                        let _ = write!(self.csv, ",{v:.12}");
                    }
                } else {
                    self.csv.push_str(",,,");
                }
                for v in sample.gyro_sensor_rad_s {
                    let _ = write!(self.csv, ",{v:.12}");
                }
                let _ = writeln!(
                    self.csv,
                    ",{},{},{}",
                    binding.engine.engine(),
                    binding.settings_sha256,
                    binding.sample_sha256
                );
                self.latest = sample;
                self.samples += 1;
            }
            Err(e) => self.error = Some(e),
        }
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
