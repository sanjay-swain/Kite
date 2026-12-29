//! Simulation ownership, validated construction, and fixed-step orchestration.

use crate::constraint::constraint::Constraint;
use crate::constraint::solvers::{ConstraintSolver, ConstraintSolverKind};
use crate::dynamics::sources::ForceSource;
use crate::dynamics::{Dynamics, DynamicsKind};
use crate::error::PhysicsError;
use crate::integrator::{Integrator, IntegratorKind};
use crate::system::properties::Properties;
use crate::system::state::{State, StateDerivative};
use crate::system::time::SimTime;
use glam::DMat3;
use std::sync::atomic::{AtomicU64, Ordering};

/// Selects a specific body within one [`World`](crate::world::World).
///
/// IDs are issued by `WorldBuilder` and combine a process-local world identity
/// with a dense body index. The index is private; users access body data through
/// checked `World` methods.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct BodyId {
    world_id: u64,
    index: usize,
}

impl BodyId {
    fn new(world_id: u64, index: usize) -> Self {
        BodyId { world_id, index }
    }

    pub(crate) fn index(&self) -> usize {
        self.index
    }

    pub(crate) fn world_id(&self) -> u64 {
        self.world_id
    }
}

/// Owns the simulation's states, properties, components, and clock.
pub struct World {
    world_id: u64,

    time: SimTime,
    states: Vec<State>,

    state_derivatives: Vec<StateDerivative>,

    properties: Properties,
    constraints: Vec<Constraint>,

    dynamics: Box<dyn Dynamics>,
    constraint_solver: Box<dyn ConstraintSolver>,
    integrator: Box<dyn Integrator>,
}

impl World {
    /// Returns the simulation clock for read-only access.
    pub fn time(&self) -> &SimTime {
        &self.time
    }

    /// Returns all states in body order.
    pub fn states(&self) -> &[State] {
        &self.states
    }

    /// Returns a copy of the state selected by `id`.
    ///
    /// Returns `None` if the ID's world ID does not match this world. IDs
    /// issued for this world by `WorldBuilder` have valid indices.
    pub fn state(&self, id: BodyId) -> Option<State> {
        let index = self.body_index(id)?;
        Some(self.states[index])
    }

    /// Returns the mass of the body selected by `id`, or `None` if the ID is
    /// invalid for this world.
    pub fn mass(&self, id: BodyId) -> Option<f64> {
        let index = self.body_index(id)?;
        Some(self.properties.mass(index))
    }

    /// Returns the inverse mass of the body selected by `id`, or `None` if the
    /// ID is invalid for this world.
    pub fn mass_inverse(&self, id: BodyId) -> Option<f64> {
        let index = self.body_index(id)?;
        Some(self.properties.mass_inverse(index))
    }

    /// Returns the inertia of the body selected by `id`, or `None` if the ID is
    /// invalid for this world.
    pub fn inertia(&self, id: BodyId) -> Option<DMat3> {
        let index = self.body_index(id)?;
        Some(self.properties.inertia(index))
    }

    /// Returns the inverse inertia of the body selected by `id`, or `None` if
    /// the ID is invalid for this world.
    pub fn inertia_inverse(&self, id: BodyId) -> Option<DMat3> {
        let index = self.body_index(id)?;
        Some(self.properties.inertia_inverse(index))
    }

    /// Returns the kinetic energy of the body selected by `id`, or `None` if
    /// the ID is invalid for this world.
    pub fn kinetic_energy(&self, id: BodyId) -> Option<f64> {
        let index = self.body_index(id)?;
        let state = &self.states[index];

        let translational = 0.5 * self.properties.mass(index) * state.velocity.dot(state.velocity);
        let rotational = 0.5
            * state.angular_velocity.dot(
                self.properties
                    .inertia(index)
                    .mul_vec3(state.angular_velocity),
            );

        Some(translational + rotational)
    }

    fn body_index(&self, id: BodyId) -> Option<usize> {
        if self.world_id != id.world_id() {
            return None;
        }

        Some(id.index())
    }

    /// Returns a read-only slice of all state derivatives in body order.
    ///
    /// Before the first step, every entry is zero. After a step, entries contain
    /// the most recent derivative evaluation, computed using the pre-step states
    /// and time.
    pub fn state_derivatives(&self) -> &[StateDerivative] {
        &self.state_derivatives
    }

    /// Returns a copy of the state derivative selected by `id`.
    ///
    /// Returns `None` if the ID's world ID does not match this world. Before the
    /// first step, the returned value is zero. After a step, it contains the most
    /// recent derivative evaluation, computed using the pre-step states and time.
    pub fn state_derivative(&self, id: BodyId) -> Option<StateDerivative> {
        let index = self.body_index(id)?;
        Some(self.state_derivatives[index])
    }

    /// Advances states with the owned integrator and dynamics, then advances
    /// the simulation clock.
    ///
    /// Constraints and the constraint solver are not currently evaluated.
    ///
    /// # Errors
    ///
    /// Returns an error reported by dynamics or the integrator. The simulation
    /// clock advances only after successful integration.
    pub fn step(&mut self) -> Result<(), PhysicsError> {
        let t = self.time.elapsed_seconds();
        let dt = self.time.dt_seconds();

        self.integrator.step(
            self.dynamics.as_mut(),
            &self.properties,
            &mut self.states,
            &mut self.state_derivatives,
            t,
            dt,
        )?;

        self.time.advance();

        Ok(())
    }
}

static NEXT_WORLD_ID: AtomicU64 = AtomicU64::new(1);

fn next_world_id() -> u64 {
    NEXT_WORLD_ID
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |current| {
            current.checked_add(1)
        })
        .expect("World ID space exhausted")
}

/// Describes a body to add during world construction.
pub struct BodyDesc {
    /// Mass in kilograms.
    pub mass: f64,
    /// Inertia about the center of mass in body-frame axes, in kg·m².
    pub inertia: DMat3,
    /// Initial state. Build requires finite components but does not check
    /// quaternion normalization.
    pub state: State,
}

/// Collects body and force-source configuration and builds an owned [`World`].
pub struct WorldBuilder {
    world_id: u64,
    time: SimTime,
    bodies: Vec<BodyDesc>,
    sources: Vec<Box<dyn ForceSource>>,
    dynamics: DynamicsKind,
    integrator: IntegratorKind,
    constraint_solver: ConstraintSolverKind,
}

impl WorldBuilder {
    /// Creates a builder with a fixed frequency of `hz` hertz.
    ///
    /// Defaults to Newton–Euler dynamics, semi-implicit Euler integration, no
    /// constraint solver, and no bodies or force sources.
    ///
    /// # Errors
    ///
    /// Returns `PhysicsError::InvalidFrequency` if `hz` is zero.
    pub fn new(hz: u64) -> Result<Self, PhysicsError> {
        Ok(Self {
            world_id: next_world_id(),
            time: SimTime::new(hz)?,
            bodies: Vec::new(),
            sources: Vec::new(),
            dynamics: DynamicsKind::NewtonEuler,
            integrator: IntegratorKind::SemiImplicitEuler,
            constraint_solver: ConstraintSolverKind::NoSolver,
        })
    }

    /// Appends a body and returns its zero-based sequential body ID.
    ///
    /// State, mass, and inertia validation occurs during `build`.
    pub fn add_body(&mut self, desc: BodyDesc) -> BodyId {
        self.bodies.push(desc);
        BodyId::new(self.world_id, self.bodies.len() - 1)
    }

    /// Appends a force source in evaluation order.
    ///
    /// Ownership transfers to the dynamics implementation during `build`.
    pub fn add_force_source(&mut self, s: Box<dyn ForceSource>) {
        self.sources.push(s);
    }

    /// Consumes the builder and constructs a world.
    ///
    /// Bodies retain insertion order. Initial states must be finite, and mass
    /// properties are validated by [`Properties::new`]. Components are created
    /// for the resulting body count, force sources are transferred to dynamics,
    /// and the constraint collection starts empty.
    ///
    /// # Errors
    ///
    /// Returns an error for a non-finite initial state or invalid mass properties.
    pub fn build(self) -> Result<World, PhysicsError> {
        let n = self.bodies.len();

        let mut states: Vec<State> = Vec::new();
        let mut masses: Vec<f64> = Vec::new();
        let mut inertias: Vec<DMat3> = Vec::new();
        for body in self.bodies {
            if body.state.is_valid() {
                states.push(body.state);
                masses.push(body.mass);
                inertias.push(body.inertia);
            } else {
                return Err(PhysicsError::InvalidState);
            }
        }

        let properties = Properties::new(masses, inertias)?;

        let mut dynamics = self.dynamics.create(n);
        dynamics.set_force_sources(self.sources);

        let integrator = self.integrator.create();
        let constraint_solver = self.constraint_solver.create(n);

        Ok(World {
            world_id: self.world_id,
            time: self.time,
            states,
            state_derivatives: vec![StateDerivative::ZERO; n],
            properties,
            constraints: Vec::new(),
            dynamics,
            constraint_solver,
            integrator,
        })
    }
}

#[cfg(test)]
mod tests {
    use crate::dynamics::sources::ForceSource;
    use crate::dynamics::sources::gravity_source::{BasicEarthGravity, ConstantGravity};
    use crate::error::PhysicsError;
    use crate::system::loads::{Force, Frame, Load, Torque};
    use crate::system::properties::Properties;
    use crate::system::state::{State, StateDerivative};
    use crate::world::{BodyDesc, WorldBuilder};
    use glam::{DMat3, DQuat, DVec3};

    const EPS: f64 = 1e-9;

    fn state_at(pos: DVec3, vel: DVec3) -> State {
        State {
            position: pos,
            velocity: vel,
            orientation: DQuat::IDENTITY,
            angular_velocity: DVec3::ZERO,
        }
    }

    fn desc(mass: f64) -> BodyDesc {
        BodyDesc {
            mass,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::ZERO, DVec3::ZERO),
        }
    }

    fn assert_derivative_eq(
        actual: StateDerivative,
        expected_acceleration: DVec3,
        expected_angular_acceleration: DVec3,
    ) {
        assert!(
            actual.acceleration.abs_diff_eq(expected_acceleration, EPS),
            "expected acceleration {expected_acceleration:?}, got {:?}",
            actual.acceleration
        );
        assert!(
            actual
                .angular_acceleration
                .abs_diff_eq(expected_angular_acceleration, EPS),
            "expected angular acceleration {expected_angular_acceleration:?}, got {:?}",
            actual.angular_acceleration
        );
    }

    fn assert_zero_derivative(actual: StateDerivative) {
        assert_derivative_eq(actual, DVec3::ZERO, DVec3::ZERO);
    }

    fn assert_linear_state_eq(actual: State, expected_position: DVec3, expected_velocity: DVec3) {
        assert!(
            actual.position.abs_diff_eq(expected_position, EPS),
            "expected position {expected_position:?}, got {:?}",
            actual.position
        );
        assert!(
            actual.velocity.abs_diff_eq(expected_velocity, EPS),
            "expected velocity {expected_velocity:?}, got {:?}",
            actual.velocity
        );
    }

    struct PositionTimeLoads {
        apply_torque: bool,
    }

    impl ForceSource for PositionTimeLoads {
        fn compute_loads(
            &self,
            _properties: &Properties,
            states: &[State],
            t: f64,
            loads: &mut [Load],
        ) -> Result<(), PhysicsError> {
            for (load, state) in loads.iter_mut().zip(states) {
                let scale = state.position.x + t;
                load.add_force(
                    Force::new(DVec3::X * scale, DVec3::ZERO, Frame::World),
                    state.orientation,
                );
                if self.apply_torque {
                    load.add_torque(
                        Torque::new(DVec3::Y * scale, Frame::World),
                        state.orientation,
                    );
                }
            }

            Ok(())
        }
    }

    // ---------- construction ----------

    #[test]
    fn zero_hz_is_rejected() {
        assert!(matches!(
            WorldBuilder::new(0),
            Err(PhysicsError::InvalidFrequency(0))
        ));
    }

    #[test]
    fn valid_hz_is_accepted() {
        assert!(WorldBuilder::new(240).is_ok());
    }

    // ---------- ids ----------

    #[test]
    fn identical_descriptions_still_get_distinct_ids() {
        let mut b = WorldBuilder::new(60).unwrap();
        let a = b.add_body(desc(1.0));
        let c = b.add_body(desc(1.0));
        assert_ne!(a, c);
    }

    #[test]
    fn property_access_is_scoped_to_the_world() {
        let mut first_builder = WorldBuilder::new(60).unwrap();
        let first_id = first_builder.add_body(desc(2.0));
        let first_world = first_builder.build().unwrap();

        let mut second_builder = WorldBuilder::new(60).unwrap();
        let second_id = second_builder.add_body(desc(3.0));
        let second_world = second_builder.build().unwrap();

        assert_eq!(first_world.mass(first_id), Some(2.0));
        assert_eq!(second_world.mass(second_id), Some(3.0));
        assert_eq!(first_world.mass(second_id), None);
        assert!(
            first_world
                .inertia(first_id)
                .unwrap()
                .abs_diff_eq(DMat3::IDENTITY, EPS)
        );
        assert!(first_world.kinetic_energy(first_id).is_some());
        assert!(first_world.kinetic_energy(second_id).is_none());
    }

    #[test]
    fn each_id_reads_back_its_own_initial_state() {
        let mut b = WorldBuilder::new(60).unwrap();
        let ids: Vec<_> = (0..3)
            .map(|i| {
                let x = i as f64 + 1.0;
                b.add_body(BodyDesc {
                    mass: x,
                    inertia: DMat3::IDENTITY,
                    state: state_at(DVec3::new(x, 0.0, 0.0), DVec3::ZERO),
                })
            })
            .collect();
        let w = b.build().unwrap();
        for (i, id) in ids.iter().enumerate() {
            let expected = DVec3::new(i as f64 + 1.0, 0.0, 0.0);
            assert!(w.state(*id).unwrap().position.abs_diff_eq(expected, EPS));
        }
    }

    // ---------- validation in build() ----------

    #[test]
    fn bad_mass_is_rejected_at_build() {
        for m in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut b = WorldBuilder::new(60).unwrap();
            b.add_body(desc(m));
            assert!(
                matches!(b.build(), Err(PhysicsError::InvalidMass(_))),
                "mass {m}"
            );
        }
    }

    #[test]
    fn one_bad_body_among_good_ones_fails_the_build() {
        let mut b = WorldBuilder::new(60).unwrap();
        b.add_body(desc(1.0));
        b.add_body(desc(-2.0));
        b.add_body(desc(3.0));
        assert!(b.build().is_err());
    }

    #[test]
    fn singular_inertia_is_rejected_at_build() {
        let mut b = WorldBuilder::new(60).unwrap();
        b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::ZERO,
            state: state_at(DVec3::ZERO, DVec3::ZERO),
        });
        assert!(matches!(b.build(), Err(PhysicsError::InvalidInertia(_))));
    }

    #[test]
    fn non_finite_initial_state_is_rejected() {
        let mut b = WorldBuilder::new(60).unwrap();
        b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::new(f64::NAN, 0.0, 0.0), DVec3::ZERO),
        });
        assert!(b.build().is_err());
    }

    #[test]
    fn empty_world_is_allowed() {
        assert!(WorldBuilder::new(60).unwrap().build().is_ok());
    }

    // ---------- state derivatives ----------

    #[test]
    fn initial_derivatives_are_zero_and_match_body_count() {
        let mut b = WorldBuilder::new(60).unwrap();
        let ids: Vec<_> = (0..3)
            .map(|i| {
                b.add_body(BodyDesc {
                    mass: 2.0,
                    inertia: DMat3::IDENTITY,
                    state: state_at(DVec3::X * (i + 1) as f64, DVec3::ZERO),
                })
            })
            .collect();
        b.add_force_source(Box::new(PositionTimeLoads { apply_torque: true }));
        let w = b.build().unwrap();

        assert_eq!(w.state_derivatives().len(), w.states().len());
        assert_eq!(w.state_derivatives().len(), ids.len());
        for (i, id) in ids.iter().enumerate() {
            assert_zero_derivative(w.state_derivatives()[i]);
            assert_zero_derivative(w.state_derivative(*id).unwrap());
        }
    }

    #[test]
    fn empty_world_derivatives_stay_empty_after_step() {
        let mut w = WorldBuilder::new(60).unwrap().build().unwrap();

        assert!(w.states().is_empty());
        assert!(w.state_derivatives().is_empty());

        w.step().unwrap();

        assert!(w.states().is_empty());
        assert!(w.state_derivatives().is_empty());
    }

    #[test]
    fn stepped_derivatives_follow_body_order() {
        let params = [(1.0, 2.0), (2.0, 3.0), (4.0, 5.0)];
        let mut b = WorldBuilder::new(60).unwrap();
        let ids: Vec<_> = params
            .iter()
            .map(|&(x, mass)| {
                b.add_body(BodyDesc {
                    mass,
                    inertia: DMat3::IDENTITY,
                    state: state_at(DVec3::X * x, DVec3::ZERO),
                })
            })
            .collect();
        b.add_force_source(Box::new(PositionTimeLoads { apply_torque: true }));
        let mut w = b.build().unwrap();

        w.step().unwrap();

        assert_eq!(w.state_derivatives().len(), ids.len());
        for (i, (&(x, mass), id)) in params.iter().zip(ids.iter()).enumerate() {
            let expected_acceleration = DVec3::X * (x / mass);
            let expected_angular_acceleration = DVec3::Y * x;
            assert_derivative_eq(
                w.state_derivatives()[i],
                expected_acceleration,
                expected_angular_acceleration,
            );
            assert_derivative_eq(
                w.state_derivative(*id).unwrap(),
                expected_acceleration,
                expected_angular_acceleration,
            );
        }
    }

    #[test]
    fn stepped_derivatives_use_pre_step_state_and_time() {
        let mut b = WorldBuilder::new(1).unwrap();
        let id = b.add_body(BodyDesc {
            mass: 2.0,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::X, DVec3::ZERO),
        });
        b.add_force_source(Box::new(PositionTimeLoads {
            apply_torque: false,
        }));
        let mut w = b.build().unwrap();

        w.step().unwrap();
        assert_derivative_eq(w.state_derivative(id).unwrap(), DVec3::X * 0.5, DVec3::ZERO);

        // The second step starts at x = 1.5 and t = 1, so a = (1.5 + 1) / 2.
        // Re-evaluating with the post-step state and time would give a different value.
        w.step().unwrap();
        assert_derivative_eq(
            w.state_derivative(id).unwrap(),
            DVec3::X * 1.25,
            DVec3::ZERO,
        );
    }

    #[test]
    fn state_rejects_cross_world_ids() {
        let mut first_builder = WorldBuilder::new(60).unwrap();
        let first_id = first_builder.add_body(desc(1.0));
        let first_world = first_builder.build().unwrap();

        let mut second_builder = WorldBuilder::new(60).unwrap();
        let second_id = second_builder.add_body(desc(1.0));
        let second_world = second_builder.build().unwrap();

        assert!(first_world.state(first_id).is_some());
        assert!(second_world.state(second_id).is_some());
        assert!(first_world.state(second_id).is_none());
        assert!(second_world.state(first_id).is_none());
    }

    #[test]
    fn state_derivative_rejects_cross_world_ids() {
        let mut first_builder = WorldBuilder::new(60).unwrap();
        let first_id = first_builder.add_body(desc(1.0));
        let first_world = first_builder.build().unwrap();

        let mut second_builder = WorldBuilder::new(60).unwrap();
        let second_id = second_builder.add_body(desc(1.0));
        let second_world = second_builder.build().unwrap();

        assert!(first_world.state_derivative(first_id).is_some());
        assert!(second_world.state_derivative(second_id).is_some());
        assert!(first_world.state_derivative(second_id).is_none());
        assert!(second_world.state_derivative(first_id).is_none());
    }

    #[test]
    fn step_propagates_errors_without_advancing_state_or_time() {
        let mut b = WorldBuilder::new(60).unwrap();
        let id = b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::X * 6_000_000.0, DVec3::ZERO),
        });
        b.add_force_source(Box::new(BasicEarthGravity::new()));
        let mut w = b.build().unwrap();
        let initial_state = w.state(id).unwrap();
        let initial_time = w.time().elapsed_seconds();

        let result = w.step();

        assert!(matches!(result, Err(PhysicsError::OutsideOperatingRange)));
        assert_linear_state_eq(
            w.state(id).unwrap(),
            initial_state.position,
            initial_state.velocity,
        );
        assert_zero_derivative(w.state_derivative(id).unwrap());
        assert_eq!(w.time().elapsed_seconds(), initial_time);
    }

    // ---------- configuration reaches the world ----------

    #[test]
    fn no_sources_means_straight_line_motion_at_the_chosen_hz() {
        // 10 Hz, 10 steps = exactly 1 s, so position = velocity * 1.
        let mut b = WorldBuilder::new(10).unwrap();
        let id = b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::ZERO, DVec3::new(1.0, 2.0, 3.0)),
        });
        let mut w = b.build().unwrap();
        for _ in 0..10 {
            w.step().unwrap();
        }
        assert!(
            w.state(id)
                .unwrap()
                .position
                .abs_diff_eq(DVec3::new(1.0, 2.0, 3.0), 1e-9)
        );
        assert!(
            w.state(id)
                .unwrap()
                .velocity
                .abs_diff_eq(DVec3::new(1.0, 2.0, 3.0), EPS)
        );
    }

    #[test]
    fn hz_controls_the_step_size() {
        // One step at 100 Hz moves a 1 m/s body by 0.01 m.
        let mut b = WorldBuilder::new(100).unwrap();
        let id = b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::ZERO, DVec3::X),
        });
        let mut w = b.build().unwrap();
        w.step().unwrap();
        assert!((w.state(id).unwrap().position.x - 0.01).abs() < EPS);
    }

    #[test]
    fn registered_source_reaches_the_dynamics() {
        // After one step at 100 Hz, v = g * dt for every Euler-type scheme.
        let g = DVec3::new(0.0, -9.81, 0.0);
        let mut b = WorldBuilder::new(100).unwrap();
        let light = b.add_body(desc(1.0));
        let heavy = b.add_body(desc(50.0));
        b.add_force_source(Box::new(ConstantGravity { acceleration: g }));
        let mut w = b.build().unwrap();
        w.step().unwrap();
        let expected = g * 0.01;
        assert!(w.state(light).unwrap().velocity.abs_diff_eq(expected, EPS));
        assert!(w.state(heavy).unwrap().velocity.abs_diff_eq(expected, EPS));
    }

    #[test]
    fn multiple_sources_all_reach_the_dynamics() {
        let mut b = WorldBuilder::new(100).unwrap();
        let id = b.add_body(desc(1.0));
        b.add_force_source(Box::new(ConstantGravity {
            acceleration: DVec3::X,
        }));
        b.add_force_source(Box::new(ConstantGravity {
            acceleration: DVec3::Y,
        }));
        let mut w = b.build().unwrap();
        w.step().unwrap();
        assert!(
            w.state(id)
                .unwrap()
                .velocity
                .abs_diff_eq(DVec3::new(0.01, 0.01, 0.0), EPS)
        );
    }

    // ---------- sizes ----------

    #[test]
    fn multi_body_world_steps_with_expected_states_and_derivatives() {
        let mut b = WorldBuilder::new(120).unwrap();
        let ids: Vec<_> = (0..5)
            .map(|i| {
                b.add_body(BodyDesc {
                    mass: 1.0 + i as f64,
                    inertia: DMat3::IDENTITY,
                    state: state_at(DVec3::new(i as f64, 0.0, 0.0), DVec3::Y),
                })
            })
            .collect();
        let gravity = DVec3::new(0.0, -9.81, 0.0);
        b.add_force_source(Box::new(ConstantGravity {
            acceleration: gravity,
        }));
        let mut w = b.build().unwrap();

        let steps = 200;
        for _ in 0..steps {
            w.step().unwrap();
        }

        assert_eq!(w.states().len(), ids.len());
        assert_eq!(w.state_derivatives().len(), w.states().len());

        let dt = 1.0 / 120.0;
        let elapsed = steps as f64 * dt;
        // Semi-implicit Euler applies each updated velocity to that step's position.
        let expected_y = elapsed + 0.5 * gravity.y * elapsed * (elapsed + dt);
        let expected_velocity = DVec3::Y * (1.0 + gravity.y * elapsed);

        for (i, id) in ids.iter().enumerate() {
            let expected_position = DVec3::new(i as f64, expected_y, 0.0);
            assert_linear_state_eq(w.states()[i], expected_position, expected_velocity);
            assert_linear_state_eq(w.state(*id).unwrap(), expected_position, expected_velocity);
            assert_derivative_eq(w.state_derivatives()[i], gravity, DVec3::ZERO);
            assert_derivative_eq(w.state_derivative(*id).unwrap(), gravity, DVec3::ZERO);
        }
    }

    #[test]
    fn bodies_do_not_influence_each_other_without_interaction() {
        // Body 0 moves, body 1 sits still; stepping must not leak between them.
        let mut b = WorldBuilder::new(60).unwrap();
        let moving = b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::IDENTITY,
            state: state_at(DVec3::ZERO, DVec3::X),
        });
        let still = b.add_body(desc(1.0));
        let mut w = b.build().unwrap();
        for _ in 0..60 {
            w.step().unwrap();
        }
        assert!(
            w.state(still)
                .unwrap()
                .position
                .abs_diff_eq(DVec3::ZERO, EPS)
        );
        assert!(
            w.state(moving)
                .unwrap()
                .position
                .abs_diff_eq(DVec3::X, 1e-9)
        );
    }

    // ---------- rotation passes through ----------

    #[test]
    fn initial_angular_velocity_rotates_the_body() {
        // 1 rad/s about Z for 1 s: z = sin(0.5), w = cos(0.5).
        let mut b = WorldBuilder::new(240).unwrap();
        let id = b.add_body(BodyDesc {
            mass: 1.0,
            inertia: DMat3::IDENTITY,
            state: State {
                position: DVec3::ZERO,
                velocity: DVec3::ZERO,
                orientation: DQuat::IDENTITY,
                angular_velocity: DVec3::Z,
            },
        });
        let mut w = b.build().unwrap();
        for _ in 0..240 {
            w.step().unwrap();
        }
        let q = w.state(id).unwrap().orientation;
        assert!((q.z - 0.5_f64.sin()).abs() < 1e-4);
        assert!((q.w - 0.5_f64.cos()).abs() < 1e-4);
    }
}
