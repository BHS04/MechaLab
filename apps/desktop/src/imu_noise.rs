//! Deterministic sensor-frame measurement error shared by live and offline IMU paths.
use mecha_simulation::virtual_imu::ImuSample;
use serde::{Deserialize, Serialize};
use std::{io::Read, path::Path};

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct NoiseProfile {
    pub(crate) version: u32,
    pub(crate) seed: u64,
    pub(crate) accel_bias_m_s2: [f64; 3],
    pub(crate) accel_uniform_half_width_m_s2: [f64; 3],
    pub(crate) gyro_bias_rad_s: [f64; 3],
    pub(crate) gyro_uniform_half_width_rad_s: [f64; 3],
}

impl NoiseProfile {
    pub(crate) fn validate(&self) -> Result<(), String> {
        if self.version != 1 {
            return Err("Unsupported IMU robustness profile version".into());
        }
        for (bias, width, bound) in [
            (
                &self.accel_bias_m_s2,
                &self.accel_uniform_half_width_m_s2,
                100.,
            ),
            (
                &self.gyro_bias_rad_s,
                &self.gyro_uniform_half_width_rad_s,
                20.,
            ),
        ] {
            for (&b, &w) in bias.iter().zip(width) {
                if !b.is_finite() || !w.is_finite() || w < 0. || b.abs() + w > bound {
                    return Err(
                        "Invalid IMU bias/noise; combined bounds are 100 m/s² and 20 rad/s".into(),
                    );
                }
            }
        }
        Ok(())
    }
    // Stateless SplitMix64 finalizer; fixed unique channel/tick counter for a
    // given seed. Top 53 bits map to [0,1), then to [-1,1). No global RNG.
    pub(crate) fn unit(&self, tick: usize, channel: usize) -> f64 {
        let counter = (tick as u64) * 6 + channel as u64 + 1;
        let mut z = self
            .seed
            .wrapping_add(counter.wrapping_mul(0x9e3779b97f4a7c15));
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58476d1ce4e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d049bb133111eb);
        z ^= z >> 31;
        2. * ((z >> 11) as f64 / 9007199254740992.) - 1.
    }
    pub(crate) fn perturb_axis(&self, value: f64, tick: usize, i: usize) -> f64 {
        let (b, w) = if i < 3 {
            (
                self.accel_bias_m_s2[i],
                self.accel_uniform_half_width_m_s2[i],
            )
        } else {
            (
                self.gyro_bias_rad_s[i - 3],
                self.gyro_uniform_half_width_rad_s[i - 3],
            )
        };
        if b == 0. && w == 0. {
            value
        } else {
            value + (b + w * self.unit(tick, i))
        }
    }
    pub(crate) fn measure(&self, ideal: ImuSample) -> Result<ImuSample, String> {
        let tick = ideal.tick as usize;
        let acceleration = ideal
            .specific_force_sensor_m_s2
            .map(|a| std::array::from_fn(|i| self.perturb_axis(a[i], tick, i)));
        let gyro =
            std::array::from_fn(|i| self.perturb_axis(ideal.gyro_sensor_rad_s[i], tick, 3 + i));
        if acceleration.is_some_and(|a| a.iter().any(|v| !v.is_finite()))
            || gyro.iter().any(|v| !v.is_finite())
        {
            return Err("Nonfinite virtual IMU measurement".into());
        }
        Ok(ImuSample {
            tick: ideal.tick,
            specific_force_sensor_m_s2: acceleration,
            gyro_sensor_rad_s: gyro,
        })
    }
    pub(crate) fn load(path: &Path) -> Result<Self, String> {
        let mut data = Vec::new();
        std::fs::File::open(path)
            .map_err(|e| e.to_string())?
            .take(8193)
            .read_to_end(&mut data)
            .map_err(|e| e.to_string())?;
        if data.len() > 8192 {
            return Err("IMU noise profile exceeds 8 KiB".into());
        }
        let p: Self = serde_json::from_slice(&data).map_err(|e| e.to_string())?;
        p.validate()?;
        Ok(p)
    }
    pub(crate) fn canonical_bytes(&self) -> Result<Vec<u8>, String> {
        self.validate()?;
        serde_json::to_vec(self).map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn profile() -> NoiseProfile {
        NoiseProfile {
            version: 1,
            seed: 9,
            accel_bias_m_s2: [0.; 3],
            accel_uniform_half_width_m_s2: [0.; 3],
            gyro_bias_rad_s: [0.; 3],
            gyro_uniform_half_width_rad_s: [0.; 3],
        }
    }
    #[test]
    fn measurement_preserves_unknown_acceleration_and_zero_error_bits() {
        let mut p = profile();
        let a = ImuSample {
            tick: 0,
            specific_force_sensor_m_s2: None,
            gyro_sensor_rad_s: [-0., 0., 1.],
        };
        assert!(p.measure(a).unwrap().specific_force_sensor_m_s2.is_none());
        assert_eq!(
            p.measure(a).unwrap().gyro_sensor_rad_s.map(f64::to_bits),
            a.gyro_sensor_rad_s.map(f64::to_bits)
        );
        p.gyro_uniform_half_width_rad_s = [0.01; 3];
        p.accel_bias_m_s2 = [0.1; 3];
        assert!(p.measure(a).unwrap().specific_force_sensor_m_s2.is_none());
        assert_eq!(p.measure(a).unwrap(), p.measure(a).unwrap());
        let prior = p.measure(a).unwrap();
        p.seed += 1;
        assert_ne!(prior, p.measure(a).unwrap());
        p.accel_bias_m_s2[0] = f64::INFINITY;
        assert!(p.validate().is_err());
    }
}
