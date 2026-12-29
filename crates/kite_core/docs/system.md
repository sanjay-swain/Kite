# System Design

Status: working design; the plain-vector representation is decided, and individual API contracts are being documented.

`system` contains the simulator's core data structures. The most important cross-cutting contract is which reference frame each value uses.

## Frame representation

Use plain `glam` vectors and matrices with explicit frame documentation rather than frame-tagged wrapper types. Conversions between frames must be explicit at module boundaries. `DVec3` itself carries no physical meaning; each field, parameter, and return value defines its meaning and frame.

Masses are frame-independent scalars. Every inertia tensor stored in `Properties`, including its inverse, is about the corresponding body's center of mass and expressed in body-frame axes.

### Quaternion contract

`State::orientation` is assumed to be a **unit quaternion** `q` representing a body-to-world rotation:

- `v_world = q * v_body`
- `v_body = q⁻¹ * v_world`
- For body-frame angular velocity, `q_dot = 0.5 * q ⊗ (ω_body, 0)` and incremental orientation updates use `q_new = q_old * dq_body`.

Right multiplication defines the frame order; it does not make a finite-step update exact for time-varying angular velocity. These transformations preserve vector lengths only when `q` is normalized. `WorldBuilder` currently checks finite state components but does not enforce normalization; enforcement at builder and direct trait boundaries remains an open design decision tracked in `integrator.md` and `architecture.md`.

## Reference point

`State::position` tracks the body's center of mass in world coordinates. Future contact geometry may introduce additional body-frame offsets without changing this convention.

## Body identity and indexed access

Public `BodyId` is `Copy` and contains private `world_id: u64` and `index: usize` fields. It is defined in `world` and re-exported by `system::properties` for compatibility. Its constructor is private to `world` and its descendant tests, so other crate modules and library users cannot fabricate arbitrary IDs; they obtain IDs issued by `WorldBuilder`. `World` accessors validate world identity, returning `None` for cross-world IDs. Successful builder construction guarantees that public IDs issued for the world have valid indices for its lifetime because its body count cannot change, so accessors direct-index after this check. Code inside `world` that fabricates IDs must uphold that guarantee; out-of-range fabricated IDs may panic. Higher-level ID issuance and usage are outside `system`'s scope.

Crate-private low-level `Properties` accessors use plain `usize` vector indices, not public `BodyId`. They index body-ordered vectors directly and document that an out-of-bounds index panics. `Properties::new` and `len()` remain public. Public users select bodies through checked `World` state, property, and energy methods, which return `Option`. No `Vec<BodyId>` registry is stored.

## Current conventions

`StateDerivative` stores accelerations only; current velocities are read from `State`.

| Value | Current declared or intended convention |
| --- | --- |
| `State::position` | World-frame position of the body's center of mass. |
| `State::velocity` | World-frame vector. |
| `State::orientation` | Unit quaternion assumed for `orientation * body_vector`, representing a body-to-world rotation; normalization enforcement is still open. |
| `State::angular_velocity` | Body-frame vector. |
| `StateDerivative::acceleration` | World-frame linear acceleration. |
| `StateDerivative::angular_acceleration` | Body-frame angular acceleration. |
| `Properties` inertia and inverse inertia | About the body's center of mass, expressed in body-frame axes. |
| `Force::vector` and `Torque::torque` | World- or body-frame input, selected by `Frame`. |
| `Force::point` | Body-frame point relative to the center of mass, regardless of the force vector's frame. |
| `Load` force and torque | World-frame vectors. |

## Energy and time

- `World::kinetic_energy(BodyId)` returns `Option<f64>` and computes one body's translational and rotational kinetic energy after validating the ID and resolving its private index.
- `SimTime` tracks fixed-frequency time using an integer step count. `dt_seconds` is `1 / hz`; `elapsed_seconds` is `step_count / hz`, avoiding cumulative `dt`-addition drift. Zero frequency is rejected.

## API documentation requirements

Public fields and getters must state their meaning and frame at the point of use; locations must also state their reference point. `StateDerivative`, `Properties`, `loads`, and `time` now document their core contracts; other modules are being updated incrementally.
