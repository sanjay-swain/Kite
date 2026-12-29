# Integrator Design

Status: documents `integrator.rs` and `euler.rs`.

## Responsibility and dependencies

`integrator` defines the state-advance boundary above `dynamics` and `system`. `Integrator::step` receives dynamics, immutable properties, mutable body-state and state-derivative slices, elapsed time `t`, and step size `dt`; it returns `Result<(), PhysicsError>`. The state-derivative slice is owned by `World` for the current orchestration. Implementations can retain separate ephemeral scratch data because `step` takes `&mut self`.

`IntegratorKind` selects explicit or semi-implicit Euler through the crate-private `create` factory. Semi-implicit Euler is the default. Current Euler constructors need no body count because `World` supplies their canonical state-derivative buffer.

The dependency direction is `system` -> `dynamics` -> `integrator`, with `world` orchestrating. In the current direct call, `World::step` supplies pre-advance elapsed time and fixed `dt`, then advances `SimTime` only after successful integration.

## Decisions

- `Integrator::step` accepts `&mut dyn Dynamics`, not `&mut Box<dyn Dynamics>`. The caller retains ownership of the dynamics object. The integrator may call mutable trait methods and change internal state, but cannot replace the object through this borrow.
- Integrator-specific intermediate states, stage derivatives, and work arrays remain component-owned rather than becoming `World` fields. They are ephemeral, but any body-indexed scratch must follow the same body count and ordering as `World`'s canonical states while active.

## Current derivative evaluation

Both `ExplicitEuler::step` and `SemiImplicitEuler::step` call `Dynamics::derivative` exactly once before their state-update loops and propagate any error before entering those loops. The call receives the immutable properties, pre-update states, and `t`; the resulting derivatives are written to the World-owned buffer supplied through `Integrator::step` and then consumed by the update loop. Neither implementation currently substeps or evaluates dynamics additional times within a fixed world step.

`World::state_derivatives()` exposes this buffer read-only in body order, while `World::state_derivative(id)` returns a checked copy. Its entries are initialized to zero and, after stepping, describe the evaluation at the pre-update states and pre-step time rather than a fresh evaluation at the advanced states.

The trait does not prescribe a derivative-evaluation count or state-update ordering.

## Euler update ordering

Both implementations use the World-owned derivative buffer supplied for the current step. Linear quantities follow the world-frame conventions in `system.md`; angular velocity and acceleration are body-frame quantities.

| Implementation | Linear state | Rotational state |
| --- | --- | --- |
| `ExplicitEuler` | Position advances with the pre-step velocity; velocity is then updated with the pre-step acceleration. | Orientation is computed from the pre-step orientation and angular velocity using a component-wise quaternion derivative, then normalized. Angular velocity is updated afterward. |
| `SemiImplicitEuler` | Velocity is updated first; position then advances with the updated velocity. | Angular velocity is updated first. Orientation is right-multiplied by an SO(3) exponential (axis-angle) increment constructed from the updated angular velocity, then normalized. |

The orientation update is Lie-group-based: it applies an SO(3) exponential increment to the current orientation. This does not make the overall rotational scheme implicit, semi-implicit, or symplectic, and it does not preserve rotational phase-space structure. The "semi-implicit" description applies only to the linear update; angular velocity is still advanced using derivatives evaluated at the pre-step state.

For `SemiImplicitEuler`, the orientation update is skipped when `angular_velocity.length() * dt <= 1e-6` radians. The threshold was intended to handle floating-point errors near zero, but its necessity is unverified. Nonzero rotations at or below the threshold are discarded rather than approximated. Because the comparison uses rotation angle while normalization uses angular velocity, its effectiveness as a floating-point guard also depends on `dt`.

## Invariants

- `t` and `dt` are seconds; state and property frames remain those defined in `system.md`.
- Body-indexed collections, including ephemeral integrator scratch, follow the architecture-wide length and ordering assumption; ownership enforcement remains an architecture-level TODO.

## Things to be decided

- The intended quaternion derivative for `ExplicitEuler` is deferred to the architecture-level frame review tracked in `architecture.md`. Its formula needs verification against the conventions in `system.md`; in particular, the x component uses `w.x * q.x`.

## TODOs

- Define and add general finiteness checks within `Integrator::step` for received derivatives, updated states, and quaternion normalization results. Current implementations return `Result` and propagate dynamics errors, but do not yet perform comprehensive NaN/infinity checks.
- Add focused tests for the default kind, factory/dispatch behavior, and derivative-evaluation count.
- Add direct Euler tests for linear update ordering and rotational kinematics with non-identity orientations. Existing world tests exercise the default semi-implicit integrator indirectly; `euler.rs` has no direct tests.
- Decide the `SemiImplicitEuler` small-angle policy before changing the implementation:
  - Keeping `1e-6` avoids near-zero normalization but discards real rotations and depends on `dt`.
  - Using `angle > 0.0` retains nonzero rotations and avoids exact-zero normalization, but does not resolve near-zero rounding or non-finite inputs.
  - A zero-safe exponential-map utility is the longer-term robust option.

  Characterize zero angular velocity and tiny rotations accumulated over many steps with focused tests.

## Future ideas

- A substepping integrator could evaluate `Dynamics::derivative` at each internal substep while `World` retains its fixed outer `dt`. This is the reason to keep dynamics available at the integrator boundary, but no current implementation does it.
