# Kite Core Architecture

`kite_core` is the core library for Kite's 3D rigid-body physics simulator. This document records the high-level module responsibilities and current design decisions. API details belong in Rustdoc; module internals will be documented incrementally.

## Module map

| Module | Responsibility |
| --- | --- |
| `system` | Defines the core simulation data structures: state, properties, loads, and time. |
| `dynamics` | Computes state derivatives from properties, current states, and time. Contains the Newton–Euler implementation and force sources. |
| `integrator` | Advances states over a time step using a dynamics implementation. Provides explicit and semi-implicit Euler integration. |
| `world` | Owns simulation state and components and orchestrates fixed-step advancement. `WorldBuilder` validates configuration and constructs the world. |
| `constraint` | Intended home for constraints, joint types, and constraint solvers. It is currently not working following a refactor and is outside the current documentation scope. |
| `error` | Defines shared physics errors for validation, force-source operating ranges, and fallible dynamics and integration. |

## Current design decisions

- `Dynamics` separates derivative evaluation from time integration.
- `Integrator` separates time stepping from the dynamics implementation.
- `State::orientation` is assumed to be a unit body-to-world quaternion. Angular velocity, angular acceleration, and inertia are body-frame quantities, while accumulated loads are world-frame. Reviewed load conversions, `NewtonEuler` torque transformation, and Euler orientation updates follow this convention; unit-quaternion enforcement remains open below.
- `ForceSource::compute_loads`, `Dynamics::derivative`, `Integrator::step`, and `World::step` return `Result<(), PhysicsError>`. Errors propagate to callers, and `World` advances its clock only after successful integration.
- `DynamicsKind` and `IntegratorKind` select implementations behind these traits.
- Newton–Euler is currently the only and default dynamics implementation.
- Semi-implicit Euler is the default integrator; explicit Euler is also available.
- `World` owns canonical simulation state and observable results, not algorithm-specific scratch. Ephemeral component storage remains component-owned but must obey the shared body layout and ordering contract while active.
- Constraint support is deferred while the architecture is being refactored.

## Current library scope

`kite_core` currently provides rigid-body worlds constructed through `WorldBuilder`. The builder assigns a process-local unique `u64` ID from a shared `AtomicU64`, transferred to `World` by consuming `build()`. `WorldBuilder::build` initializes `World` directly; there is no separate `World::new`. Public `BodyId` is `Copy`, with private world ID and index fields. Its constructor is restricted to `world` and its descendant tests, so other crate modules cannot fabricate arbitrary IDs. `World::state`, the property accessors, and `World::kinetic_energy` return `Option`, rejecting cross-world IDs with `None`. Successful builder construction guarantees valid indices for public IDs issued to that world for its lifetime because its body count cannot change, so accessors direct-index after validating world identity; code inside `world` that fabricates IDs must uphold that guarantee, and out-of-range fabricated IDs may panic. IDs issued by different builders are distinguished, and the current steppers preserve body count. Crate-private low-level property APIs use plain `usize` indices with documented out-of-bounds panics. No `Vec<BodyId>` registry is stored.

All `World` fields are private, with read-only clock and state access through `time()` and `states()`. This prevents component replacement through `World`, but the complete body-count and composition invariant is not yet enforced: public trait methods accept independent slices that do not encode equal lengths or consistent ordering.

Application-facing delete-and-rebuild, snapshot, and handle-remapping helpers are outside the current core scope. Missing reconstruction primitives and semantics are tracked below.

## Units

The intended convention is SI units throughout `kite_core`. Units are documented at API boundaries rather than encoded in types or checked at runtime.

## TODOs

- **Deferred invariant enforcement:** Structural enforcement of equal body-indexed lengths and ordering is deferred. Current `World` construction prevents resizing canonical storage through the public API, but public traits accept independent slices and mutable slices can reorder entries. Revisit before exposing the library more broadly or adding deletion, substepping, or solver scratch.
- Defer application-facing delete-and-rebuild, snapshot, and handle-remapping convenience helpers. Before adding them, expose sufficient read-only primitives from the core and define reconstruction semantics for clock, force-source, and solver-state preservation. Complete reconstruction from `&World` is not currently generally available because force sources are moved into `dyn Dynamics`.
- **Frame formula corrections completed:** `NewtonEuler` transforms external torque into the body frame, and Explicit Euler uses `q_dot = 0.5 * q_old ⊗ (ω_old, 0)` with right multiplication. Non-identity regressions cover both corrections.
- **Frame contract enforcement remains open:** Decide whether builder and direct trait boundaries reject or normalize non-unit quaternions, and characterize rotational error accumulation and the semi-implicit small-angle policy before declaring the full frame review complete.

## Future ideas

- Investigate energy-growth and energy-stability diagnostics across `system`, `dynamics`, and `integrator`. This may belong in a separate diagnostics module rather than adding monitoring methods to `Integrator`; the owning module is undecided.
- **Capability-based access:** Investigate small, purpose-specific capabilities with restricted constructors and narrow methods, such as load accumulation, instead of exposing mutable slices. Capabilities should compose without creating a god-object context, avoid raw mutable-slice escape hatches, and remain formulation-specific where needed—for example, separating Newton–Euler load accumulation from energy-based dynamics.
- **Structured error taxonomy:** Treat recoverable failures as part of public contracts rather than panics. Investigate category-specific errors for validation, force-source and dynamics domain failures, and integration or numerical failures, wrapped by a top-level error with manual `From` implementations for `?` propagation. Errors should carry actionable context such as the source, body index, offending value, and applicable operating limit. Define which failures leave canonical states, derivatives, and the clock unchanged before adding more variants, and avoid turning `PhysicsError` into an unstructured catch-all.
