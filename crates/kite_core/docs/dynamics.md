# Dynamics Design

Status: documents `dynamics.rs`, `sources.rs`, `sources/gravity_source.rs`, and `newton_euler.rs`. `gauss_seidel.rs` is deferred until the constraint solver is reimplemented.

## Responsibility and dependencies

`dynamics` evaluates accelerations from `system` properties, current states, and elapsed simulation time. It does not advance states; `integrator` consumes the derivatives to do that. The dependency direction keeps `system` below `dynamics`, with `integrator` above it.

## Force sources

Force sources are the extension point for effects such as constant gravity, orbital gravity, and drag. They contribute **loads**, not just a single force vector.

In the current API, `ForceSource::compute_loads` receives:

- Body properties and current states.
- `t`, the elapsed simulation time in seconds.
- A mutable slice of per-body `Load` values.

A source may add forces and pure torques to those loads. `compute_loads` returns `Result<(), PhysicsError>` so domain failures can be reported without panicking. `NewtonEuler` clears its load buffers before calling each source once, propagates source errors, then computes accelerations from the accumulated loads. This keeps effect-specific logic out of the integrator and allows time-dependent loads.

`Dynamics::set_force_sources` intentionally replaces the complete source collection on every call; passing an empty vector clears all sources. This is a trait-wide contract, distinguishing `set` from an additive operation.

Properties and states are immutable inputs; only per-body loads are mutable. Sources therefore cannot change mass, inertia, or states through the current API.

Indexed `Properties` getters are crate-private. External force-source implementations receive `&Properties` but cannot directly read mass or inertia through those getters; a future public extension API must provide the required data explicitly.

TODO: Revisit source and property ownership and borrowing to support source-driven changes to mass or other properties in the future.

### Gravity sources

`ConstantGravity` supplies a uniform world-frame acceleration. `BasicEarthGravity` instead uses world-frame position relative to the origin to supply inverse-square attraction toward that origin. Both multiply acceleration by mass and apply the resulting force at the center of mass, adding no torque. Both currently ignore elapsed time.

Under the crate's SI convention, acceleration is in m/s², positions in metres, masses in kilograms, and forces in newtons. The Earth gravitational parameter is `3.986e14 m³/s²`.

`BasicEarthGravity` uses a mean Earth radius of `6_371_000 m`. Finite distances at or above that radius are valid. Below-surface positions, the origin, and non-finite distances return `PhysicsError::OutsideOperatingRange`. The error propagates through derivative evaluation and integration; `World::step` advances its clock only after successful integration.

Direct tests cover `ConstantGravity` mass scaling and `BasicEarthGravity` inverse-square direction and magnitude, the surface boundary, and below-surface, origin, and non-finite distance errors. A World-level test verifies error propagation without state, derivative, or clock advancement.

## Newton-Euler evaluation

Each evaluation clears the load buffers, calls force sources in registration order, and computes linear acceleration as world-frame force times inverse mass. Caller-supplied and constraint-solver loads are not currently included.

The angular calculation currently uses world-frame `Load::torque()` directly alongside body-frame inertia and angular velocity, then stores the result as body-frame angular acceleration. This mixes the frame conventions established in `system.md`.

TODO: Resolve the rotational frame mismatch through the architecture-level body-frame/world-frame review tracked in `architecture.md`, rather than through an isolated `NewtonEuler` decision. Add rotational tests with non-identity orientations after the intended transformations are decided; current tests in `newton_euler.rs` do not cover this case.

TODO: Add general finiteness checks within `Dynamics::derivative` for accumulated loads and computed accelerations, and define how NaN or infinity should be reported. The method now returns `Result`, but does not yet check every accumulated load and computed acceleration.

## Implementation selection

`DynamicsKind` currently provides `NewtonEuler` as the only and default implementation. Derivative evaluation remains separate from state advancement.

## Body-count invariant

All body-indexed collections are assumed to have equal lengths and consistent body ordering. This architecture-wide invariant applies to `Dynamics`, `ForceSource`, and other implementations. Ownership, rather than runtime length checks, is intended to guarantee it.

Implementations may assume equal lengths. The current ownership model does not yet enforce that assumption, so mismatched external calls can still cause panics.

TODO: After the current documentation pass, enforce this invariant through ownership across the architecture. Test construction and preservation at the ownership boundary rather than adding runtime checks or permanent mismatch-panic tests.


## Future ideas

These are rough possibilities, not planned work:

- Alternative dynamics formulations, such as Lagrangian mechanics, might use different source abstractions—for example, a potential-oriented `FieldSource`. The same effect could implement multiple source traits so each formulation can consume the representation it needs.
