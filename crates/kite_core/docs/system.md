# System Design

Status: working design; the plain-vector representation is decided, and individual API contracts are being documented.

`system` contains the simulator's core data structures. The most important cross-cutting contract is which reference frame each value uses.

## Frame representation

Use plain `glam` vectors and matrices with explicit frame documentation rather than frame-tagged wrapper types. Conversions between frames must be explicit at module boundaries. `DVec3` itself carries no physical meaning; each field, parameter, and return value defines its meaning and frame.

Masses are frame-independent scalars. Every inertia tensor stored in `Properties`, including its inverse, is about the corresponding body's center of mass and expressed in body-frame axes.

## Reference point

`State::position` tracks the body's center of mass in world coordinates. Future contact geometry may introduce additional body-frame offsets without changing this convention.

## Body identity

`BodyId` selects a specific body in body-indexed data. Instances are constructed within the crate, so library users cannot create arbitrary IDs directly. Higher-level ID issuance and usage are outside `system`'s scope.

## Current conventions

`StateDerivative` stores accelerations only; current velocities are read from `State`.

| Value | Current declared or intended convention |
| --- | --- |
| `State::position` | World-frame position of the body's center of mass. |
| `State::velocity` | World-frame vector. |
| `State::orientation` | Quaternion used as `orientation * body_vector`, implying a body-to-world rotation. |
| `State::angular_velocity` | Body-frame vector. |
| `StateDerivative::acceleration` | World-frame linear acceleration. |
| `StateDerivative::angular_acceleration` | Body-frame angular acceleration. |
| `Properties` inertia and inverse inertia | About the body's center of mass, expressed in body-frame axes. |
| `Force::vector` and `Torque::torque` | World- or body-frame input, selected by `Frame`. |
| `Force::point` | Body-frame point relative to the center of mass, regardless of the force vector's frame. |
| `Load` force and torque | World-frame vectors. |


## Energy and time

- `kinetic_energy` computes one body's translational and rotational kinetic energy from `State` and `Properties`.
- `SimTime` tracks fixed-frequency time using an integer step count. `dt_seconds` is `1 / hz`; `elapsed_seconds` is `step_count / hz`, avoiding cumulative `dt`-addition drift. Zero frequency is rejected.

## API documentation requirements

Public fields and getters must state their meaning and frame at the point of use; locations must also state their reference point. `StateDerivative`, `Properties`, `loads`, `energy`, and `time` now document their core contracts; other modules are being updated incrementally. `State::is_valid()` should also clarify that it checks finiteness, not quaternion normalization.
