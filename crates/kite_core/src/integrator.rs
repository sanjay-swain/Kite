use crate::dynamics::Dynamics;
use crate::error::PhysicsError;
use crate::integrator::euler::ExplicitEuler;
use crate::integrator::euler::SemiImplicitEuler;

use crate::system::properties::Properties;
use crate::system::state::State;
use crate::system::state::StateDerivative;

/// Euler integrator implementations.
pub mod euler;

/// Advances body states using a [`Dynamics`] implementation.
pub trait Integrator {
    /// Updates `states` in place for one time step.
    ///
    /// `t` is the elapsed simulation time at the start of the step and `dt` is
    /// the step duration, both in seconds. `dynamics` is mutably borrowed for
    /// derivative evaluation while the caller retains ownership; `properties`
    /// is immutable.
    ///
    /// # Errors
    ///
    /// Returns an error reported by dynamics or encountered during integration.
    fn step(
        &mut self,
        dynamics: &mut dyn Dynamics,
        properties: &Properties,
        states: &mut [State],
        state_derivatives: &mut [StateDerivative],
        t: f64,
        dt: f64,
    ) -> Result<(), PhysicsError>;
}

/// Identifies an integrator implementation for world construction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IntegratorKind {
    /// Explicit Euler integration.
    Euler,
    /// Semi-implicit Euler integration; the default.
    #[default]
    SemiImplicitEuler,
}

impl IntegratorKind {
    pub(crate) fn create(self) -> Box<dyn Integrator> {
        match self {
            Self::Euler => Box::new(ExplicitEuler::new()),
            Self::SemiImplicitEuler => Box::new(SemiImplicitEuler::new()),
        }
    }
}
