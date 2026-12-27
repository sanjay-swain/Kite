//! Kinematic state and acceleration data for a rigid body.

use glam::{DQuat, DVec3};

/// Represents State of a body.
#[derive(Clone, Copy)]
pub struct State {
    /// World-frame position of the body's center of mass.
    pub position: DVec3,
    /// Velocity in cartisian co-ordinates with respect to world framef.
    pub velocity: DVec3,
    /// Orientation of with respect to world in quaternions.
    pub orientation: DQuat,
    /// Angular velocity with respect to body frame.
    pub angular_velocity: DVec3,
}

impl State {
    pub const ZERO: Self = Self {
        position: DVec3::ZERO,
        velocity: DVec3::ZERO,
        orientation: DQuat::IDENTITY,
        angular_velocity: DVec3::ZERO,
    };

    /// Returns `true` if all state components are finite.
    ///
    /// This does not check whether `orientation` is normalized.
    pub fn is_valid(&self) -> bool {
        self.position.is_finite()
            && self.velocity.is_finite()
            && self.orientation.is_finite()
            && self.angular_velocity.is_finite()
    }
}

use std::fmt;

impl fmt::Display for State {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        writeln!(
            f,
            "position:         ({:.6}, {:.6}, {:.6})",
            self.position.x, self.position.y, self.position.z
        )?;
        writeln!(
            f,
            "velocity:         ({:.6}, {:.6}, {:.6})",
            self.velocity.x, self.velocity.y, self.velocity.z
        )?;
        writeln!(
            f,
            "orientation:      ({:.6}, {:.6}, {:.6}, {:.6})  [x, y, z, w]",
            self.orientation.x, self.orientation.y, self.orientation.z, self.orientation.w
        )?;
        write!(
            f,
            "angular velocity: ({:.6}, {:.6}, {:.6})",
            self.angular_velocity.x, self.angular_velocity.y, self.angular_velocity.z
        )
    }
}

/// Accelerations used to advance a body's state.
#[derive(Clone, Copy)]
pub struct StateDerivative {
    /// Linear acceleration in world-frame axes.
    pub acceleration: DVec3,
    /// Angular acceleration in body-frame axes.
    pub angular_acceleration: DVec3,
}

impl StateDerivative {
    pub const ZERO: Self = Self {
        acceleration: DVec3::ZERO,
        angular_acceleration: DVec3::ZERO,
    };
}
