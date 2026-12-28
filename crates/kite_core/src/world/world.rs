use crate::{
    constraint::{constraint::Constraint, solvers::ConstraintSolver},
    dynamics::Dynamics,
    integrator::Integrator,
    system::{properties::BodyId, properties::Properties, state::State, time::SimTime},
};

/// Owns the simulation's states, properties, components, and clock.
pub struct World {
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

    /// Returns a copy of the state at the body index identified by `id`.
    ///
    /// The ID is not checked for membership in this world.
    ///
    /// # Panics
    ///
    /// Panics if the ID's index is out of bounds for this world.
    pub fn state(&self, id: BodyId) -> State {
        self.states[id.index()]
    }

    /// Assembles a world from owned components without validating them.
    ///
    /// [`WorldBuilder`](crate::world::world_builder::WorldBuilder) provides the
    /// validating construction path.
    pub fn new(
        time: SimTime,
        states: Vec<State>,
        properties: Properties,
        constraints: Vec<Constraint>,
        dynamics: Box<dyn Dynamics>,
        constraint_solver: Box<dyn ConstraintSolver>,
        integrator: Box<dyn Integrator>,
    ) -> Self {
        Self {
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
