//! Driven four-bar motion in SI units. Differentiates loop closure analytically;
//! no numerical angle unwrapping or poses from the neighboring assembly branch.

use crate::{AssemblyBranch, FourBarError, FourBarSolution, FourBarSolver};
use thiserror::Error;

pub const MAX_TIMELINE_DURATION_S: f64 = 60.0;

/// Constant-acceleration input crank program.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FourBarDrive {
    pub start_angle_rad: f64,
    pub start_velocity_rad_s: f64,
    pub acceleration_rad_s2: f64,
    pub duration_s: f64,
}

#[derive(Clone, Debug, PartialEq)]
pub struct FourBarMotionSample {
    pub time_s: f64,
    pub pose: FourBarSolution,
    /// Ordered as input crank, coupler, output rocker.
    pub angular_velocity_rad_s: [f64; 3],
    pub angular_acceleration_rad_s2: [f64; 3],
    pub rocker_pin_velocity_m_s: [f64; 2],
    pub rocker_pin_acceleration_m_s2: [f64; 2],
}

#[derive(Debug, Error, Clone, Copy, PartialEq)]
pub enum FourBarMotionError {
    #[error("drive values must be finite and duration must be in (0, 60] seconds")]
    InvalidDrive,
    #[error("time must lie within the drive duration")]
    InvalidTime,
    #[error(transparent)]
    Position(#[from] FourBarError),
    #[error("linkage is at a toggle; angular rates and accelerations are indeterminate")]
    Singular,
    #[error("drive motion exceeded the numeric range")]
    NonFiniteMotion,
}

impl FourBarDrive {
    /// Evaluate the actual drive law at a requested in-range time, without stepping.
    pub fn input_at(self, time_s: f64) -> Result<(f64, f64), FourBarMotionError> {
        if ![
            self.start_angle_rad,
            self.start_velocity_rad_s,
            self.acceleration_rad_s2,
            self.duration_s,
        ]
        .into_iter()
        .all(f64::is_finite)
            || !(0.0 < self.duration_s && self.duration_s <= MAX_TIMELINE_DURATION_S)
        {
            return Err(FourBarMotionError::InvalidDrive);
        }
        if !(0.0..=self.duration_s).contains(&time_s) {
            return Err(FourBarMotionError::InvalidTime);
        }
        let velocity = self
            .acceleration_rad_s2
            .mul_add(time_s, self.start_velocity_rad_s);
        let angle = (0.5 * self.acceleration_rad_s2 * time_s + self.start_velocity_rad_s)
            .mul_add(time_s, self.start_angle_rad);
        if !angle.is_finite() || !velocity.is_finite() {
            return Err(FourBarMotionError::NonFiniteMotion);
        }
        Ok((angle, velocity))
    }

    pub fn sample(
        self,
        solver: &FourBarSolver,
        branch: AssemblyBranch,
        time_s: f64,
    ) -> Result<FourBarMotionSample, FourBarMotionError> {
        let (angle, omega) = self.input_at(time_s)?;
        let pose = solver.solve(angle, branch)?;
        if pose.is_singular {
            return Err(FourBarMotionError::Singular);
        }

        let lengths = solver.dimensions();
        let crank = pose.crank_pin_m;
        let coupler = [
            pose.rocker_pin_m[0] - crank[0],
            pose.rocker_pin_m[1] - crank[1],
        ];
        let rocker = [
            pose.rocker_pin_m[0] - lengths.ground_m,
            pose.rocker_pin_m[1],
        ];
        let u = perp(coupler.map(|x| x / lengths.coupler_m));
        let v = perp(rocker.map(|x| -x / lengths.rocker_m));
        let det = cross(u, v);
        if !det.is_finite() {
            return Err(FourBarMotionError::NonFiniteMotion);
        }
        if det.abs() <= 1.0e-10 {
            return Err(FourBarMotionError::Singular);
        }

        // Unknowns in the normalized matrix are signed tangential speeds.
        let velocity_rhs = perp(crank).map(|x| -omega * x);
        let coupler_omega = cross(velocity_rhs, v) / det / lengths.coupler_m;
        let rocker_omega = cross(u, velocity_rhs) / det / lengths.rocker_m;

        let crank_tangent = perp(crank);
        let alpha = self.acceleration_rad_s2;
        let acc_rhs = [0, 1].map(|i| {
            -alpha * crank_tangent[i]
                + omega * omega * crank[i]
                + coupler_omega * coupler_omega * coupler[i]
                - rocker_omega * rocker_omega * rocker[i]
        });
        let coupler_alpha = cross(acc_rhs, v) / det / lengths.coupler_m;
        let rocker_alpha = cross(u, acc_rhs) / det / lengths.rocker_m;

        let rocker_tangent = perp(rocker);
        let angular_velocity_rad_s = [omega, coupler_omega, rocker_omega];
        let angular_acceleration_rad_s2 = [alpha, coupler_alpha, rocker_alpha];
        let rocker_pin_velocity_m_s = rocker_tangent.map(|x| rocker_omega * x);
        let rocker_pin_acceleration_m_s2 = [0, 1]
            .map(|i| rocker_alpha * rocker_tangent[i] - rocker_omega * rocker_omega * rocker[i]);
        if !angular_velocity_rad_s
            .into_iter()
            .chain(angular_acceleration_rad_s2)
            .chain(rocker_pin_velocity_m_s)
            .chain(rocker_pin_acceleration_m_s2)
            .all(f64::is_finite)
        {
            return Err(FourBarMotionError::NonFiniteMotion);
        }
        Ok(FourBarMotionSample {
            time_s,
            pose,
            angular_velocity_rad_s,
            angular_acceleration_rad_s2,
            rocker_pin_velocity_m_s,
            rocker_pin_acceleration_m_s2,
        })
    }
}

fn perp(v: [f64; 2]) -> [f64; 2] {
    [-v[1], v[0]]
}

fn cross(a: [f64; 2], b: [f64; 2]) -> f64 {
    a[0] * b[1] - a[1] * b[0]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::FourBarDimensions;

    fn drive() -> FourBarDrive {
        FourBarDrive {
            start_angle_rad: 0.4,
            start_velocity_rad_s: 1.2,
            acceleration_rad_s2: -0.6,
            duration_s: 2.0,
        }
    }

    #[test]
    fn analytic_motion_matches_position_differences_on_both_branches() {
        let solver = FourBarSolver::new(FourBarDimensions::new(0.1, 0.035, 0.095, 0.08)).unwrap();
        let t = 0.8;
        let h = 1.0e-4;
        for branch in [
            AssemblyBranch::PositiveNormal,
            AssemblyBranch::NegativeNormal,
        ] {
            let pre = drive().sample(&solver, branch, t - h).unwrap();
            let at = drive().sample(&solver, branch, t).unwrap();
            let post = drive().sample(&solver, branch, t + h).unwrap();
            assert!((at.angular_velocity_rad_s[0] - 0.72).abs() < 1.0e-12);
            for axis in 0..2 {
                let p = |sample: &FourBarMotionSample| sample.pose.rocker_pin_m[axis];
                let expected_vel = (p(&post) - p(&pre)) / (2.0 * h);
                let expected_acc = (p(&post) + p(&pre) - 2.0 * p(&at)) / (h * h);
                assert!((at.rocker_pin_velocity_m_s[axis] - expected_vel).abs() < 1.0e-7);
                assert!((at.rocker_pin_acceleration_m_s2[axis] - expected_acc).abs() < 1.0e-6);
            }
            for i in 0..3 {
                let expected =
                    (post.angular_velocity_rad_s[i] - pre.angular_velocity_rad_s[i]) / (2.0 * h);
                assert!((at.angular_acceleration_rad_s2[i] - expected).abs() < 1.0e-6);
            }
        }
    }

    #[test]
    fn invalid_time_and_toggle_do_not_publish_derivatives() {
        let solver = FourBarSolver::new(FourBarDimensions::new(0.10, 0.04, 0.05, 0.06)).unwrap();
        let p = FourBarDrive {
            start_angle_rad: ((0.10_f64.powi(2) + 0.04_f64.powi(2) - 0.11_f64.powi(2))
                / (2.0 * 0.10 * 0.04))
                .acos(),
            ..drive()
        };
        assert_eq!(p.input_at(f64::NAN), Err(FourBarMotionError::InvalidTime));
        assert_eq!(p.input_at(2.0001), Err(FourBarMotionError::InvalidTime));
        assert_eq!(
            p.sample(&solver, AssemblyBranch::PositiveNormal, 0.0),
            Err(FourBarMotionError::Singular)
        );
        assert_eq!(
            p.sample(&solver, AssemblyBranch::PositiveNormal, 0.8),
            Err(FourBarMotionError::Position(
                FourBarError::NoAssemblyConfiguration
            ))
        );
        let invalid = FourBarDrive {
            duration_s: 61.0,
            ..p
        };
        assert_eq!(invalid.input_at(0.0), Err(FourBarMotionError::InvalidDrive));
    }
}
