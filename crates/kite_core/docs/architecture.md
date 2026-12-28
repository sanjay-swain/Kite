# Kite Core Architecture

`kite_core` is the core library for Kite's 3D rigid-body physics simulator. This document records the high-level module responsibilities and current design decisions. API details belong in Rustdoc; module internals will be documented incrementally.

## Module map

| Module | Responsibility |
| --- | --- |
| `system` | Defines the core simulation data structures: state, properties, loads, energy, and time. |
| `dynamics` | Computes state derivatives from properties, current states, and time. Contains the Newton–Euler implementation and force sources. |
| `integrator` | Advances states over a time step using a dynamics implementation. Provides explicit and semi-implicit Euler integration. |
| `world` | Owns simulation state and components and orchestrates fixed-step advancement. `WorldBuilder` validates configuration and constructs the world. |
| `constraint` | Intended home for constraints, joint types, and constraint solvers. It is currently not working following a refactor and is outside the current documentation scope. |
| `error` | Defines shared physics errors for invalid parameters or state and insufficient data. |

## Current design decisions

- `Dynamics` separates derivative evaluation from time integration.
- `Integrator` separates time stepping from the dynamics implementation.
- `DynamicsKind` and `IntegratorKind` select implementations behind these traits.
- Newton–Euler is currently the only and default dynamics implementation.
- Semi-implicit Euler is the default integrator; explicit Euler is also available.
- Constraint support is deferred while the architecture is being refactored.

## Units

The intended convention is SI units throughout `kite_core`. Units are documented at API boundaries rather than encoded in types or checked at runtime.

## TODOs

- Rethink ownership of body-indexed properties, states, derivatives, and scratch buffers across the architecture. Establish and preserve one consistent body count at the ownership boundary rather than repeatedly validating lengths in hot loops. Current `dynamics` code does not enforce this guarantee, and slices alone cannot provide it.
- During `world` module design, define body-deletion semantics and how stale `BodyId` values are invalidated or rejected.
- Perform a deferred, architecture-level body-frame/world-frame consistency review. Starting from the conventions in `system.md`, decide how rotational quantities must be transformed across `system`, `dynamics`, and `integrator`, including resolution of the known `NewtonEuler` torque/inertia mismatch documented in `dynamics.md`.

## Future ideas

- Investigate energy-growth and energy-stability diagnostics across `system`, `dynamics`, and `integrator`. This may belong in a separate diagnostics module rather than adding monitoring methods to `Integrator`; the owning module is undecided.
