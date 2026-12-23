//! Deterministic SI simulation models, independent of CAD and the desktop.
pub mod dc_motor;

#[cfg(feature = "rover-bench")]
pub mod driven_rover;
#[cfg(feature = "rover-bench")]
pub mod rover_bench;

#[cfg(feature = "physics-3d")]
pub mod native_3d;

#[cfg(feature = "physics-3d")]
pub mod assembly_3d;
#[cfg(feature = "physics-3d")]
pub mod virtual_imu;
#[cfg(feature = "physics-3d")]
pub mod virtual_encoder;
