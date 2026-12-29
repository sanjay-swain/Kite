# World Design

Status: documents `world.rs`.

## Ownership and construction

`World` is the top-level owner of the simulation. It directly owns the clock, body states, state derivatives, mass properties, constraints, dynamics, constraint solver, and integrator. Force sources are owned indirectly through `dynamics`.

All `World` fields are private. `WorldBuilder::build` is the sole construction path and initializes `World` directly within the same module; there is no separate `World::new`. `time()` and `states()` provide read-only access, and `World::step` is the only public operation that advances the World's clock or states. Public trait methods still accept independent slices, so direct calls outside `World` remain a separate invariant gap.

### Canonical and ephemeral data

`World` should own canonical simulation state and observable results with World-level lifetime. Current body states, properties, and state derivatives are canonical, with state derivatives exposed through `World`'s read API. The latest loads would also be canonical if exposed similarly. Algorithm-specific work arrays, intermediate time-step states, stage derivatives, and solver iterations belong to their components.

Do not use `World` as a dumping ground for scratch storage. Physical significance alone does not determine ownership; required lifetime and observability also matter. Ephemeral ownership does not exempt body-indexed data from the shared length and ordering contract: intermediate states and work arrays must follow the same body layout while active.

`WorldBuilder` is a transient configuration owner with a process-local unique `u64` world ID issued by a shared `AtomicU64`. Its `build(self)` method consumes the builder and transfers that ID, the clock, bodies, and force sources into the new world and its components.

## Build pipeline

1. `WorldBuilder::new(hz)` creates the fixed-frequency clock, assigns a process-local unique world ID, and selects Newton–Euler dynamics, semi-implicit Euler integration, and no constraint solver. Bodies and sources start empty.
2. `add_body` appends descriptions in insertion order and returns `BodyId` values with zero-based sequential indices for that world. `add_force_source` appends sources in evaluation order.
3. `build` requires finite initial state components, but does not check quaternion normalization. It collects states, masses, and inertias in the same order; `Properties::new` validates the mass properties.
4. The builder creates components for the body count, transfers sources to dynamics, supplies an empty constraint collection, and initializes `World` directly with the world ID.

The World-owned state-derivative buffer starts with one zero `StateDerivative` per body.

An empty world is allowed. A validation error consumes the builder and returns no world.

Only frequency, bodies, and force sources are publicly configurable through the builder. The component kinds have defaults but no public setters. Builders also accept no constraints and always start with an empty constraint collection.

## Stepping and access

`World::step` reads the pre-step elapsed time and fixed `dt`, calls the owned integrator with the borrowed dynamics, immutable properties, and mutable states and state derivatives, and returns `Result<(), PhysicsError>`. It advances the clock only after successful integration and propagates dynamics or integrator errors to the caller. It does not evaluate constraints or call the constraint solver.

`time()` returns a read-only `&SimTime`. `states()` returns a read-only slice in body order. `state(id)` returns `Option<State>`: a copied state for an ID with a matching world ID, or `None` for a cross-world or stale ID. `mass`, `mass_inverse`, `inertia`, `inertia_inverse`, and `kinetic_energy` also return `Option` and use the same world-ID check. Successful builder construction guarantees that public IDs issued for the world have valid indices, so accessors direct-index canonical storage after this check rather than repeating length checks.

`state_derivatives()` returns a read-only slice in body order. `state_derivative(id)` returns `Option<StateDerivative>` containing a copy for a valid ID. Before the first step, every entry is zero. After a step, the entries contain the most recent derivative evaluation, computed from the pre-step states at the pre-step time; they are not recomputed for the already-advanced states.

## Body identity and current invariants

Public `BodyId` is `Copy` and contains private `world_id: u64` and `index: usize` fields. The process-local unique world ID distinguishes handles issued by different builders, while the index selects within the owning world. `BodyId` is defined in `world`, and its constructor is private to that module and its descendant tests. Other crate modules and external users obtain IDs issued by `WorldBuilder`; `system::properties` re-exports the type for compatibility. Code inside `world` that fabricates a matching-world ID with an invalid index can panic when used. No `Vec<BodyId>` registry is stored.

The builder preserves body count and ordering across states, properties, and component scratch buffers during construction. Private `World` fields prevent callers from replacing components or resizing body storage through `World` after construction. Public trait methods still accept independent slices, so direct callers can provide mismatched body data, and mutable slices permit reordering; the complete architecture-wide invariant therefore remains unenforced.

## Things to be decided

- Should the builder expose dynamics, integrator, solver, and constraint configuration, and when should constraint solving join the step pipeline?

## TODOs

- Enforce body-count and ordering invariants after construction. Prevent public and crate-internal paths from independently adding, removing, or reordering entries in states, properties, loads, derivatives, and scratch buffers. Validate component composition at the ownership boundary.
- Decide whether `Properties::new` and `Properties::len` should become crate-private. `World.properties` is private, the indexed property getters are crate-private, and public per-body access goes through checked `World` methods.
- Add direct `World` orchestration tests with test doubles for call order, time arguments, and clock advancement.
- Add explicit tests for cross-world and stale-ID `state()` calls. Current tests cover valid IDs and cross-world property/energy access, while existing stepping tests cover valid IDs across `step()` indirectly.
- Add direct tests for `state_derivatives()` and `state_derivative(id)`, including initial and post-step values, empty and multi-body worlds, body ordering, and cross-world or stale IDs.
