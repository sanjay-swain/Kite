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

#[cfg(test)]
mod tests {
    use super::{ExplicitEuler, SemiImplicitEuler};
    use crate::{
        dynamics::{Dynamics, sources::ForceSource},
        error::PhysicsError,
        integrator::Integrator,
        system::{
            properties::Properties,
            state::{State, StateDerivative},
        },
    };
    use glam::{DMat3, DQuat, DVec3};

    const DT: f64 = 0.25;
    const T: f64 = 7.0;
    const EPS: f64 = 1e-12;

    struct StubDynamics {
        result: StateDerivative,
        fail: bool,
        calls: usize,
        seen_times: Vec<f64>,
        seen_positions: Vec<DVec3>,
    }

    impl StubDynamics {
        fn new(acceleration: DVec3) -> Self {
            Self {
                result: StateDerivative {
                    acceleration,
                    angular_acceleration: DVec3::ZERO,
                },
                fail: false,
                calls: 0,
                seen_times: Vec::new(),
                seen_positions: Vec::new(),
            }
        }

        fn failing() -> Self {
            Self {
                fail: true,
                ..Self::new(DVec3::ZERO)
            }
        }
    }

    impl Dynamics for StubDynamics {
        fn set_force_sources(&mut self, _sources: Vec<Box<dyn ForceSource>>) {}

        fn derivative(
            &mut self,
            _properties: &Properties,
            states: &[State],
            t: f64,
            state_derivatives: &mut [StateDerivative],
        ) -> Result<(), PhysicsError> {
            self.calls += 1;
            self.seen_times.push(t);
            self.seen_positions
                .extend(states.iter().map(|state| state.position));

            if self.fail {
                return Err(PhysicsError::OutsideOperatingRange);
            }

            for (derivative, _) in state_derivatives.iter_mut().zip(states) {
                *derivative = self.result;
            }
            Ok(())
        }
    }

    fn initial_state() -> State {
        State {
            position: DVec3::new(1.0, 2.0, 3.0),
            velocity: DVec3::new(4.0, 5.0, 6.0),
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
        }
    }

    fn acceleration() -> DVec3 {
        DVec3::new(0.5, -1.0, 2.0)
    }

    fn props() -> Properties {
        Properties::new(vec![1.0], vec![DMat3::IDENTITY]).unwrap()
    }

    fn assert_vec_eq(actual: DVec3, expected: DVec3) {
        assert!(
            actual.abs_diff_eq(expected, EPS),
            "expected {expected:?}, got {actual:?}"
        );
    }

    fn run_linear_step(integrator: &mut dyn Integrator) -> (State, StateDerivative, StubDynamics) {
        let initial = initial_state();
        let properties = props();
        let mut dynamics = StubDynamics::new(acceleration());
        let mut states = [initial];
        let mut derivatives = [StateDerivative::ZERO];

        integrator
            .step(
                &mut dynamics,
                &properties,
                &mut states,
                &mut derivatives,
                T,
                DT,
            )
            .unwrap();

        (states[0], derivatives[0], dynamics)
    }

    fn assert_pre_step_evaluation(dynamics: &StubDynamics) {
        assert_eq!(dynamics.calls, 1);
        assert_eq!(dynamics.seen_times, vec![T]);
        assert_eq!(dynamics.seen_positions, vec![initial_state().position]);
    }

    #[test]
    fn explicit_euler_uses_pre_step_velocity_for_position() {
        let initial = initial_state();
        let (state, derivative, dynamics) = run_linear_step(&mut ExplicitEuler::new());
        let expected_velocity = initial.velocity + acceleration() * DT;

        assert_vec_eq(state.position, initial.position + initial.velocity * DT);
        assert_vec_eq(state.velocity, expected_velocity);
        assert_vec_eq(derivative.acceleration, acceleration());
        assert_vec_eq(derivative.angular_acceleration, DVec3::ZERO);
        assert_pre_step_evaluation(&dynamics);
        assert_eq!(state.orientation, DQuat::IDENTITY);
        assert_eq!(state.angular_velocity, DVec3::ZERO);
    }

    #[test]
    fn semi_implicit_euler_uses_updated_velocity_for_position() {
        let initial = initial_state();
        let (state, derivative, dynamics) = run_linear_step(&mut SemiImplicitEuler::new());
        let expected_velocity = initial.velocity + acceleration() * DT;

        assert_vec_eq(state.position, initial.position + expected_velocity * DT);
        assert_vec_eq(state.velocity, expected_velocity);
        assert_vec_eq(derivative.acceleration, acceleration());
        assert_vec_eq(derivative.angular_acceleration, DVec3::ZERO);
        assert_pre_step_evaluation(&dynamics);
        assert_eq!(state.orientation, DQuat::IDENTITY);
        assert_eq!(state.angular_velocity, DVec3::ZERO);
    }

    fn assert_error_before_mutation(integrator: &mut dyn Integrator) {
        let initial = initial_state();
        let sentinel = StateDerivative {
            acceleration: DVec3::ONE,
            angular_acceleration: DVec3::ONE,
        };
        let properties = props();
        let mut dynamics = StubDynamics::failing();
        let mut states = [initial];
        let mut derivatives = [sentinel];

        let result = integrator.step(
            &mut dynamics,
            &properties,
            &mut states,
            &mut derivatives,
            T,
            DT,
        );

        assert!(matches!(result, Err(PhysicsError::OutsideOperatingRange)));
        assert_eq!(dynamics.calls, 1);
        assert_eq!(states[0].position, initial.position);
        assert_eq!(states[0].velocity, initial.velocity);
        assert_eq!(states[0].orientation, initial.orientation);
        assert_eq!(states[0].angular_velocity, initial.angular_velocity);
        assert_eq!(derivatives[0].acceleration, sentinel.acceleration);
        assert_eq!(
            derivatives[0].angular_acceleration,
            sentinel.angular_acceleration
        );
    }

    #[test]
    fn euler_integrators_propagate_errors_before_mutating_state() {
        assert_error_before_mutation(&mut ExplicitEuler::new());
        assert_error_before_mutation(&mut SemiImplicitEuler::new());
    }
}
