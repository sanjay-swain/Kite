use crate::dynamics::Dynamics;
use crate::error::PhysicsError;
use crate::integrator::Integrator;
use crate::system::properties::Properties;
use crate::system::state::{State, StateDerivative};
use glam::DQuat;

/// Explicit Euler integration using derivatives evaluated at the start of each
/// step.
pub struct ExplicitEuler {}

impl ExplicitEuler {
    /// Creates an explicit Euler integrator.
    pub fn new() -> Self {
        Self {}
    }
}

impl Integrator for ExplicitEuler {
    fn step(
        &mut self,
        dynamics: &mut dyn Dynamics,
        properties: &Properties,
        states: &mut [State],
        state_derivatives: &mut [StateDerivative],
        t: f64,
        dt: f64,
    ) -> Result<(), PhysicsError> {
        // Update the state_derivatives
        dynamics.derivative(properties, &states, t, state_derivatives)?;

        for i in 0..states.len() {
            states[i].position += states[i].velocity * dt;
            states[i].velocity += state_derivatives[i].acceleration * dt;

            let q = states[i].orientation;
            let w = states[i].angular_velocity;
            let dq_dt = DQuat::from_xyzw(
                0.5 * (w.x * q.x + w.y * q.z - w.z * q.y),
                0.5 * (-w.x * q.z + w.y * q.w + w.z * q.x),
                0.5 * (w.x * q.y - w.y * q.x + w.z * q.w),
                0.5 * (-w.x * q.x - w.y * q.y - w.z * q.z),
            );

            states[i].orientation = (q + dq_dt * dt).normalize();
            states[i].angular_velocity += state_derivatives[i].angular_acceleration * dt;
        }

        Ok(())
    }
}

/// Semi-implicit Euler integration for linear motion, with a Lie-group-based
/// SO(3) orientation update. The rotational update is not semi-implicit or
/// phase-space preserving.
pub struct SemiImplicitEuler {}

impl SemiImplicitEuler {
    /// Creates a semi-implicit Euler integrator.
    pub fn new() -> Self {
        Self {}
    }
}

impl Integrator for SemiImplicitEuler {
    fn step(
        &mut self,
        dynamics: &mut dyn Dynamics,
        properties: &Properties,
        states: &mut [State],
        state_derivatives: &mut [StateDerivative],
        t: f64,
        dt: f64,
    ) -> Result<(), PhysicsError> {
        // Update the state_derivatives
        dynamics.derivative(properties, &states, t, state_derivatives)?;

        for i in 0..states.len() {
            states[i].velocity += state_derivatives[i].acceleration * dt;
            states[i].position += states[i].velocity * dt;

            states[i].angular_velocity += state_derivatives[i].angular_acceleration * dt;

            let angle = states[i].angular_velocity.length() * dt;
            if angle > 1e-6 {
                let axis = states[i].angular_velocity.normalize();
                let dq = DQuat::from_axis_angle(axis, angle);

                states[i].orientation = (states[i].orientation * dq).normalize();
            }
        }

        Ok(())
    }
}
