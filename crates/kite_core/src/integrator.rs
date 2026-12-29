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

#[cfg(test)]
mod tests {
    use super::IntegratorKind;
    use crate::{
        dynamics::{Dynamics, sources::ForceSource},
        error::PhysicsError,
        system::{
            properties::Properties,
            state::{State, StateDerivative},
        },
    };
    use glam::{DMat3, DQuat, DVec3};

    const EPS: f64 = 1e-12;

    struct CountingDynamics {
        calls: usize,
    }

    impl Dynamics for CountingDynamics {
        fn set_force_sources(&mut self, _sources: Vec<Box<dyn ForceSource>>) {}

        fn derivative(
            &mut self,
            _properties: &Properties,
            _states: &[State],
            _t: f64,
            state_derivatives: &mut [StateDerivative],
        ) -> Result<(), PhysicsError> {
            self.calls += 1;
            for derivative in state_derivatives {
                derivative.acceleration = DVec3::X;
                derivative.angular_acceleration = DVec3::ZERO;
            }
            Ok(())
        }
    }

    fn run_factory_step(kind: IntegratorKind) -> (DVec3, usize) {
        let mut integrator = kind.create();
        let mut dynamics = CountingDynamics { calls: 0 };
        let properties = Properties::new(vec![1.0], vec![DMat3::IDENTITY]).unwrap();
        let mut states = [State {
            position: DVec3::ZERO,
            velocity: DVec3::Y,
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
        }];
        let mut derivatives = [StateDerivative::ZERO];

        integrator
            .step(
                &mut dynamics,
                &properties,
                &mut states,
                &mut derivatives,
                0.0,
                0.5,
            )
            .unwrap();

        (states[0].position, dynamics.calls)
    }

    #[test]
    fn default_integrator_is_semi_implicit_euler() {
        assert_eq!(IntegratorKind::default(), IntegratorKind::SemiImplicitEuler);
    }

    #[test]
    fn factory_dispatches_to_requested_euler_implementation() {
        let (explicit_position, explicit_calls) = run_factory_step(IntegratorKind::Euler);
        let (semi_implicit_position, semi_implicit_calls) =
            run_factory_step(IntegratorKind::SemiImplicitEuler);

        assert!(explicit_position.abs_diff_eq(DVec3::Y * 0.5, EPS));
        assert!(semi_implicit_position.abs_diff_eq(DVec3::new(0.25, 0.5, 0.0), EPS));
        assert_eq!(explicit_calls, 1);
        assert_eq!(semi_implicit_calls, 1);
    }
}
