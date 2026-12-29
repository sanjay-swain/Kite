//! Computes state derivatives from body properties, current states, and
//! elapsed simulation time.

use crate::dynamics::newton_euler::NewtonEuler;
use crate::dynamics::sources::ForceSource;
use crate::error::PhysicsError;
use crate::system::properties::Properties;
use crate::system::state::{State, StateDerivative};

pub mod gauss_seidel;
pub mod newton_euler;
pub mod sources;

/// Evaluates accelerations for a collection of bodies.
///
/// Implementations use body properties, current states, and elapsed simulation
/// time to produce derivatives. Integrators are responsible for advancing the
/// states.
pub trait Dynamics {
    /// Replaces the sources used to contribute forces and torques to loads.
    ///
    /// The supplied vector is the complete new source collection. Passing an
    /// empty vector clears all sources.
    fn set_force_sources(&mut self, sources: Vec<Box<dyn ForceSource>>);

    /// Evaluates derivatives for the current states.
    ///
    /// `t` is the elapsed simulation time in seconds, allowing sources to vary
    /// their loads with time. The resulting accelerations are written to
    /// `state_derivatives`; this method does not advance `states`.
    ///
    /// # Errors
    ///
    /// Returns an error reported by a force source during derivative evaluation.
    fn derivative(
        &mut self,
        properties: &Properties,
        states: &[State],
        t: f64,
        state_derivatives: &mut [StateDerivative],
    ) -> Result<(), PhysicsError>;
}

/// Selects a dynamics implementation.
///
/// Newton-Euler is currently the only implementation and the default.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DynamicsKind {
    /// Newton-Euler rigid-body dynamics.
    #[default]
    NewtonEuler,
}

impl DynamicsKind {
    pub(crate) fn create(self, n: usize) -> Box<dyn Dynamics> {
        match self {
            DynamicsKind::NewtonEuler => Box::new(NewtonEuler::new(n)),
        }
    }
}
