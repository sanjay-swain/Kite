use crate::system::properties::{BodyId, Properties};
use crate::system::state::State;

/// Returns the kinetic energy of one body.
///
/// Translational energy uses the body's world-frame velocity. Rotational
/// energy uses its body-frame angular velocity and inertia tensor.
///
/// # Panics
///
/// Panics if `id` is not valid for both `states` and `properties`.
pub fn kinetic_energy(states: &[State], properties: &Properties, id: BodyId) -> f64 {
    0.5 * properties.mass(id) * (states[id.index()].velocity.dot(states[id.index()].velocity))
        + 0.5
            * states[id.index()].angular_velocity.dot(
                properties
                    .inertia(id)
                    .mul_vec3(states[id.index()].angular_velocity),
            )
}
