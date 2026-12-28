# World Design

Status: documents `world.rs`, `world/world.rs`, and `world/world_builder.rs`.

## Ownership and construction

`World` is the top-level owner of the simulation. It directly owns the clock, body states, mass properties, constraints, dynamics, constraint solver, and integrator. Force sources are owned indirectly through `dynamics`.

States are private and exposed through read-only accessors. The other components and `World::new` are public, so callers can currently replace components or assemble a world without the builder's validation. Ownership therefore does not yet guarantee a consistent composition.

`WorldBuilder` is a transient configuration owner. Its `build(self)` method consumes the builder and transfers the clock, bodies, and force sources into the new world and its components.

## Build pipeline

1. `WorldBuilder::new(hz)` creates the fixed-frequency clock and selects Newton–Euler dynamics, semi-implicit Euler integration, and no constraint solver. Bodies and sources start empty.
2. `add_body` appends descriptions in insertion order and returns zero-based sequential IDs. `add_force_source` appends sources in evaluation order.
3. `build` requires finite initial state components, but does not check quaternion normalization. It collects states, masses, and inertias in the same order; `Properties::new` validates the mass properties.
4. The builder creates components for the body count, transfers sources to dynamics, supplies an empty constraint collection, and calls `World::new`.

An empty world is allowed. A validation error consumes the builder and returns no world.

Only frequency, bodies, and force sources are publicly configurable. The component kinds have defaults but no public setters; the commented-out setter code is not an API. Builders also accept no constraints and always start with an empty constraint collection.

## Stepping and access

`World::step` reads the pre-step elapsed time and fixed `dt`, calls the owned integrator with the borrowed dynamics, immutable properties, and mutable states, then advances the clock. It does not evaluate constraints or call the constraint solver.

`states()` returns a read-only slice in body order. `state(id)` returns a copied state by directly indexing with the ID; it does not verify that the ID belongs to the world.

## Body identity and invariants

`BodyId` is a body-index value, not a world-specific or generational identity. An ID from another world can therefore select the wrong body or panic if out of bounds. No body-deletion API exists; deletion and stale-ID semantics remain open.

The builder preserves body count and ordering across states, properties, and component scratch buffers. Public construction and replaceable components can bypass that established composition.

## Things to be decided

- Should `World::new` become crate-private and should components be encapsulated so validated construction and body-count invariants cannot be bypassed? Existing `kite_sim` readers of `time` and `properties` would need corresponding accessors or migration.
- Should the builder expose dynamics, integrator, solver, and constraint configuration, and when should constraint solving join the step pipeline?
- Should `BodyId` carry world or generational identity, or should cross-world and stale IDs be rejected by another mechanism?

## TODOs

- Resolve the commented-out builder setter code after the configuration API is decided.
- Add direct `World` orchestration tests with test doubles for call order, time arguments, and clock advancement. Add ID membership tests after the identity policy is decided; existing builder tests cover validation, ID ordering, source propagation, and default stepping indirectly.
