//! Gravity sources using SI units.
//!
//! The sources apply world-frame forces at each body's center of mass.

use crate::{
    dynamics::sources::ForceSource,
    error::PhysicsError,
    system::{
        loads::{Force, Frame, Load},
        properties::Properties,
        state::State,
    },
};
use glam::{DQuat, DVec3};

const EARTH_GRAVITATIONAL_PARAMETER: f64 = 3.986e14;
const EARTH_RADIUS_M: f64 = 6_371_000.0;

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
    ) -> Result<(), PhysicsError> {
        for i in 0..states.len() {
            loads[i].add_force(
                Force {
                    vector: self.acceleration * properties.mass(i),
                    point: DVec3::ZERO,
                    frame: Frame::World,
                },
                DQuat::IDENTITY,
            )
        }

        Ok(())
    }
}

/// Applies inverse-square attraction toward a fixed center at the world origin.
///
/// The implementation uses `3.986e14 m³/s²` as Earth's gravitational
/// parameter and a mean Earth radius of `6_371_000 m`. Positions below that
/// radius and non-finite distances are outside the source's operating range.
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
    ) -> Result<(), PhysicsError> {
        for i in 0..states.len() {
            let r = states[i].position.length();
            if !r.is_finite() || r < EARTH_RADIUS_M {
                return Err(PhysicsError::OutsideOperatingRange);
            }
            let constant = -EARTH_GRAVITATIONAL_PARAMETER * properties.mass(i) / (r * r * r);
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

        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::{
        BasicEarthGravity, ConstantGravity, EARTH_GRAVITATIONAL_PARAMETER, EARTH_RADIUS_M,
    };
    use crate::{
        dynamics::sources::ForceSource,
        error::PhysicsError,
        system::{loads::Load, properties::Properties, state::State},
    };
    use glam::{DMat3, DQuat, DVec3};

    const EPS: f64 = 1e-9;

    fn props(masses: &[f64]) -> Properties {
        Properties::new(masses.to_vec(), vec![DMat3::IDENTITY; masses.len()]).unwrap()
    }

    fn state_at(position: DVec3) -> State {
        State {
            position,
            velocity: DVec3::ZERO,
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
        }
    }

    fn assert_vec_eq(actual: DVec3, expected: DVec3) {
        assert!(
            actual.abs_diff_eq(expected, EPS),
            "expected {expected:?}, got {actual:?}"
        );
    }

    #[test]
    fn constant_gravity_scales_force_with_mass() {
        let acceleration = DVec3::new(0.0, -9.81, 0.0);
        let source = ConstantGravity::new(acceleration);
        let properties = props(&[2.0, 4.0]);
        let states = [state_at(DVec3::ZERO), state_at(DVec3::Y)];
        let mut loads = vec![Load::default(); 2];

        source
            .compute_loads(&properties, &states, 0.0, &mut loads)
            .unwrap();

        for (load, mass) in loads.iter().zip([2.0, 4.0]) {
            assert_vec_eq(load.force(), acceleration * mass);
            assert_vec_eq(load.torque(), DVec3::ZERO);
        }
    }

    #[test]
    fn basic_earth_gravity_computes_inverse_square_attraction() {
        let mass = 2.0;
        let distance = 2.0 * EARTH_RADIUS_M;
        let source = BasicEarthGravity::new();
        let properties = props(&[mass]);
        let states = [state_at(DVec3::X * distance)];
        let mut loads = vec![Load::default()];

        source
            .compute_loads(&properties, &states, 0.0, &mut loads)
            .unwrap();

        let expected = DVec3::X * (-EARTH_GRAVITATIONAL_PARAMETER * mass / (distance * distance));
        assert_vec_eq(loads[0].force(), expected);
        assert_vec_eq(loads[0].torque(), DVec3::ZERO);
    }

    #[test]
    fn basic_earth_gravity_accepts_the_surface_boundary() {
        let source = BasicEarthGravity::new();
        let properties = props(&[1.0]);
        let states = [state_at(DVec3::X * EARTH_RADIUS_M)];
        let mut loads = vec![Load::default()];

        source
            .compute_loads(&properties, &states, 0.0, &mut loads)
            .unwrap();

        let expected = DVec3::X * (-EARTH_GRAVITATIONAL_PARAMETER / EARTH_RADIUS_M.powi(2));
        assert_vec_eq(loads[0].force(), expected);
    }

    #[test]
    fn basic_earth_gravity_rejects_invalid_distances() {
        let source = BasicEarthGravity::new();
        let properties = props(&[1.0]);
        let positions = [
            DVec3::ZERO,
            DVec3::X * (EARTH_RADIUS_M - 1.0),
            DVec3::new(f64::NAN, 0.0, 0.0),
            DVec3::new(f64::INFINITY, 0.0, 0.0),
        ];

        for position in positions {
            let states = [state_at(position)];
            let mut loads = vec![Load::default()];
            let result = source.compute_loads(&properties, &states, 0.0, &mut loads);

            assert!(
                matches!(result, Err(PhysicsError::OutsideOperatingRange)),
                "position {position:?}"
            );
            assert_vec_eq(loads[0].force(), DVec3::ZERO);
        }
    }
}
