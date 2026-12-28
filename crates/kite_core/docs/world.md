# World Design

Status: documents `world.rs`, `world/world.rs`, and `world/world_builder.rs`.

## Ownership and construction

`World` is the top-level owner of the simulation. It directly owns the clock, body states, mass properties, constraints, dynamics, constraint solver, and integrator. Force sources are owned indirectly through `dynamics`.

`states` and `world_id` are private. `time`, `properties`, `constraints`, `dynamics`, `constraint_solver`, and `integrator` are currently public, so callers can replace those components. `World::new` is crate-private: external users cannot call it, but every module inside `kite_core` can. Consequently, component composition and body-count consistency are not yet fully encapsulated.

`WorldBuilder` is a transient configuration owner with a process-local unique `u64` world ID issued by a shared `AtomicU64`. Its `build(self)` method consumes the builder and transfers that ID, the clock, bodies, and force sources into the new world and its components.

## Build pipeline

1. `WorldBuilder::new(hz)` creates the fixed-frequency clock, assigns a process-local unique world ID, and selects Newton–Euler dynamics, semi-implicit Euler integration, and no constraint solver. Bodies and sources start empty.
2. `add_body` appends descriptions in insertion order and returns `BodyId` values with zero-based sequential indices for that world. `add_force_source` appends sources in evaluation order.
3. `build` requires finite initial state components, but does not check quaternion normalization. It collects states, masses, and inertias in the same order; `Properties::new` validates the mass properties.
4. The builder creates components for the body count, transfers sources to dynamics, supplies an empty constraint collection, and calls crate-private `World::new` with the world ID.

An empty world is allowed. A validation error consumes the builder and returns no world.

Only frequency, bodies, and force sources are publicly configurable through the builder. The component kinds have defaults but no public setters. Builders also accept no constraints and always start with an empty constraint collection.

## Stepping and access

`World::step` reads the pre-step elapsed time and fixed `dt`, calls the owned integrator with the borrowed dynamics, immutable properties, and mutable states, then advances the clock. It does not evaluate constraints or call the constraint solver.

`states()` returns a read-only slice in body order. `state(id)` returns `Option<State>`: a copied state for a matching world and valid index, or `None` for a cross-world or out-of-range ID. `mass`, `mass_inverse`, `inertia`, `inertia_inverse`, and `kinetic_energy` also return `Option` and use the same checked index resolution. That resolution checks the world ID and bounds against both `states.len()` and `properties.len()`.

## Body identity and current invariants

Public `BodyId` is `Copy` and contains private `world_id: u64` and `index: usize` fields. The process-local unique world ID distinguishes handles issued by different builders, while the index selects within the owning world. External users cannot construct arbitrary IDs through the public API, although crate-internal code can. No `Vec<BodyId>` registry is stored.

The builder preserves body count and ordering across states, properties, and component scratch buffers during construction. Preservation after construction is not yet fully enforced: public component fields and crate-visible constructors can bypass that composition. Replacing properties, dynamics, or integrator components with differently sized body data can therefore make subsequent stepping inconsistent or cause a panic.

## Things to be decided

- Should the builder expose dynamics, integrator, solver, and constraint configuration, and when should constraint solving join the step pipeline?

## TODOs

- Enforce body-count and ordering invariants after construction. Prevent public and crate-internal paths from independently adding, removing, or reordering entries in states, properties, loads, derivatives, and scratch buffers. Validate component composition at the ownership boundary.
- Decide whether `World.properties`, `Properties::new`, and `Properties::len` should also become crate-private. The indexed property getters are already crate-private, and public per-body access goes through checked `World` methods.
- Add direct `World` orchestration tests with test doubles for call order, time arguments, and clock advancement.
- Add explicit tests for cross-world `state()` calls and out-of-range IDs. Current tests cover valid IDs and cross-world property/energy access, while existing stepping tests cover valid IDs across `step()` indirectly.
