use crate::{
    constraint::{constraint::Constraint, solvers::ConstraintSolver},
    dynamics::Dynamics,
    integrator::Integrator,
    system::{
        properties::{BodyId, Properties},
        state::State,
        time::SimTime,
    },
};
use glam::DMat3;

/// Owns the simulation's states, properties, components, and clock.
pub struct World {
    world_id: u64,

    /// Simulation clock supplying elapsed time and the fixed step size.
    pub time: SimTime,
    states: Vec<State>,

    /// Mass properties in the same body order as the states.
    pub properties: Properties,
    /// Configured constraints; currently not evaluated by `step`.
    pub constraints: Vec<Constraint>,

    /// Dynamics implementation used to evaluate state derivatives.
    pub dynamics: Box<dyn Dynamics>,
    /// Constraint solver retained for orchestration; currently unused by `step`.
    pub constraint_solver: Box<dyn ConstraintSolver>,
    /// Integrator used to advance states by one step.
    pub integrator: Box<dyn Integrator>,
}

impl World {
    /// Returns all states in body order.
    pub fn states(&self) -> &[State] {
        &self.states
    }

    /// Returns a copy of the state selected by `id`.
    ///
    /// Returns `None` if the ID belongs to another world or its index is out
    /// of bounds.
    pub fn state(&self, id: BodyId) -> Option<State> {
        let index = self.body_index(id)?;
        self.states.get(index).copied()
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

        let index = id.index();
        (index < self.states.len() && index < self.properties.len()).then_some(index)
    }

    /// Assembles a world from owned components without validating them.
    ///
    /// [`WorldBuilder`](crate::world::world_builder::WorldBuilder) provides the
    /// validating construction path.
    pub(crate) fn new(
        world_id: u64,
        time: SimTime,
        states: Vec<State>,
        properties: Properties,
        constraints: Vec<Constraint>,
        dynamics: Box<dyn Dynamics>,
        constraint_solver: Box<dyn ConstraintSolver>,
        integrator: Box<dyn Integrator>,
    ) -> Self {
        Self {
            world_id,
            time,
            states,
            properties,
            constraints,
            constraint_solver,
            integrator,
            dynamics,
        }
    }

    /// Advances states with the owned integrator and dynamics, then advances
    /// the simulation clock.
    ///
    /// Constraints and the constraint solver are not currently evaluated.
    pub fn step(&mut self) {
        let t = self.time.elapsed_seconds();
        let dt = self.time.dt_seconds();

        self.integrator.step(
            self.dynamics.as_mut(),
            &self.properties,
            &mut self.states,
            t,
            dt,
        );

        self.time.advance();
    }
}
