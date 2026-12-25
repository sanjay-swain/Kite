# Kite Core Architecture

`kite_core` is the core library for Kite's 3D rigid-body physics simulator. This document records the high-level module responsibilities and current design decisions. API details belong in Rustdoc; module internals will be documented incrementally.

## Module map

| Module | Responsibility |
| --- | --- |
| `system` | Defines the core simulation data structures: state, properties, loads, energy, and time. |
| `dynamics` | Computes state derivatives from properties, current states, and time. Contains the Newton–Euler implementation and force sources. |
| `integrator` | Advances states over a time step using a dynamics implementation. Provides explicit and semi-implicit Euler integration. |
| `world` | Contains the world and world-builder APIs. Its orchestration and ownership model are not documented yet. |
| `constraint` | Intended home for constraints, joint types, and constraint solvers. It is currently not working following a refactor and is outside the current documentation scope. |
| `error` | Defines shared physics errors for invalid parameters or state and insufficient data. |

## Current design decisions

- `Dynamics` separates derivative evaluation from time integration.
- `Integrator` separates time stepping from the dynamics implementation.
- `DynamicsKind` and `IntegratorKind` select implementations behind these traits.
- Newton–Euler is currently the only and default dynamics implementation.
- Semi-implicit Euler is the default integrator; explicit Euler is also available.
- Constraint support is deferred while the architecture is being refactored.
