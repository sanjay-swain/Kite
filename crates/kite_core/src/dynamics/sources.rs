//! External load sources used during derivative evaluation.

use crate::{
    error::PhysicsError,
    system::{loads::Load, properties::Properties, state::State},
};

pub mod gravity_source;

/// Contributes forces and pure torques to per-body loads.
///
/// Implementations represent effects such as gravity or drag. They do not
/// advance states or compute derivatives.
pub trait ForceSource {
    /// Computes this source's contribution to `loads`.
    ///
    /// `properties` and `states` are immutable inputs, and `t` is elapsed
    /// simulation time in seconds. Loads use world-frame axes, with torque
    /// about the corresponding body's center of mass.
    ///
    /// # Errors
    ///
    /// Returns an error if this source cannot evaluate loads for the supplied states.
    fn compute_loads(
        &self,
        properties: &Properties,
        states: &[State],
        t: f64,
        loads: &mut [Load],
    ) -> Result<(), PhysicsError>;
}
