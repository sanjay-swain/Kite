//! Gravity sources using SI units.
//!
//! The sources apply world-frame forces at each body's center of mass.

use crate::{
    dynamics::sources::ForceSource,
    system::{
        loads::{Force, Frame, Load},
        properties::{BodyId, Properties},
        state::State,
    },
};
use glam::{DQuat, DVec3};

/// Applies the same gravitational acceleration to every body.
///
/// Force is calculated as mass times `acceleration` and applied at each
/// body's center of mass.
pub struct ConstantGravity {
    /// World-frame acceleration in metres per second squared (m/s²).
    pub acceleration: DVec3,
}

impl ConstantGravity {
    /// Creates a source with the given world-frame acceleration in m/s².
    pub fn new(acceleration: DVec3) -> Self {
        ConstantGravity { acceleration }
    }
}

impl ForceSource for ConstantGravity {
    fn compute_loads(
        &self,
        properties: &Properties,
        states: &[State],
        _t: f64,
        loads: &mut [Load],
    ) {
        for i in 0..states.len() {
            loads[i].add_force(
                Force {
                    vector: self.acceleration * properties.mass(BodyId::new(i)),
                    point: DVec3::ZERO,
                    frame: Frame::World,
                },
                DQuat::IDENTITY,
            )
        }
    }
}

/// Applies inverse-square attraction toward a fixed center at the world origin.
///
/// The implementation uses `3.986e14 m³/s²` as Earth's gravitational
/// parameter.
pub struct BasicEarthGravity {}

impl BasicEarthGravity {
    /// Creates an Earth-gravity source centered at the world origin.
    pub fn new() -> Self {
        BasicEarthGravity {}
    }
}

impl ForceSource for BasicEarthGravity {
    fn compute_loads(
        &self,
        properties: &Properties,
        states: &[State],
        _t: f64,
        loads: &mut [Load],
    ) {
        for i in 0..states.len() {
            let r = states[i].position.length();
            let constant = -3.986e14 * properties.mass(BodyId::new(i)) / (r * r * r);
            let f = DVec3::new(
                constant * states[i].position.x,
                constant * states[i].position.y,
                constant * states[i].position.z,
            );
            loads[i].add_force(
                Force {
                    vector: f,
                    point: DVec3::ZERO,
                    frame: Frame::World,
                },
                DQuat::IDENTITY,
            )
        }
    }
}
