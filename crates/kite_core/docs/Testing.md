# Testing

Status: review of the current test suite. `src/constraint/**` is excluded from this review as requested.

## Scope

The workspace currently reports **104 passing tests** in eleven inline `#[cfg(test)]` modules. Four tests belong to the excluded constraint module, leaving **100 tests in nine files** discussed here.

No external `tests/` integration-test directory, compile-fail tests, property-based test framework, or mutation tests were found. The World tests are integration-style in behavior, but they still live inline with the implementation.

Tests are useful for detecting regressions and documenting behavior. They cannot prove that misuse is impossible: a developer can change a test, ignore a failure, or use `unsafe`. Structural restrictions belong in types, visibility, and capabilities; tests then verify that the allowed behavior remains correct.

## Test inventory

| File | Tests | What the tests actually cover | Assessment |
| --- | ---:| --- | --- |
| `src/dynamics/gauss_seidel.rs` | 2 | Solutions of one fixed 3×3 and one fixed 6×6 linear system | Solver-related deferred coverage. Limited examples, with no convergence-edge or failure-case coverage. |
| `src/dynamics/newton_euler.rs` | 13 | Source registration and replacement, linear acceleration, multiple sources, mass dependence, gravity, external-torque frame transformation, gyroscopic terms, source call counts, load reset, and determinism | Good linear and rotational-frame coverage using observable derivative outputs. |
| `src/dynamics/sources/gravity_source.rs` | 4 | Constant-gravity mass scaling, inverse-square direction and magnitude, surface boundary, and invalid-distance errors | Direct source coverage, including operating-range validation. |
| `src/integrator.rs` | 2 | Default kind, factory dispatch, and derivative-evaluation counts | Direct selection and orchestration coverage. |
| `src/integrator/euler.rs` | 6 | Linear ordering, pre-step evaluation, error propagation, body-frame quaternion derivatives, multiplication order, and old-angular-velocity behavior | Direct behavioral coverage without changing rotational policy. |
| `src/system/loads.rs` | 20 | Force/torque frame conversions, rotation round-trips, lever arms, body/world frames, accumulation, and default loads | Strong pure-mathematical coverage. |
| `src/system/properties.rs` | 18 | Per-body getters, inverse properties, mass/inertia validation, length mismatch, and empty input | Good low-level mathematical and validation coverage, with some validation gaps. |
| `src/system/time.rs` | 11 | Frequency validation, `dt`, advancing, elapsed time, step count, monotonicity, whole seconds, and no-drift behavior | Good deterministic coverage, with some overlapping tests. |
| `src/world.rs` | 24 | Builder validation, IDs, initial-state ordering, straight-line motion, gravity, multiple sources, body independence, rotation, derivative-accessor initialization and post-step values, multi-body buffer preservation, empty worlds, cross-world state/derivative rejection, and step-error propagation | Useful public behavior coverage with some remaining smoke tests. |

The two Gauss–Seidel tests should not be treated as evidence of active constraint-solver or World behavior. They only demonstrate that the iterative routine finds expected solutions for two fixed systems.

## What the suite does well

### Pure mathematics and deterministic data structures

The strongest groups are:

- `system/loads.rs`: frame conversions, torque from lever arms, body-fixed forces and torques, and accumulation.
- `system/properties.rs`: mass and inertia inverses, inverse-product identities, and input validation.
- `system/time.rs`: integer step counting, elapsed-time calculation, monotonicity, and avoidance of cumulative `dt` drift.

These tests have clear inputs and observable outputs. They are good candidates to preserve.

### Newton–Euler behavior

Several tests exercise behavior rather than storage:

- `no_sources_gives_zero_acceleration`
- `registered_source_affects_derivative`
- `multiple_sources_sum`
- `setting_sources_again_replaces_the_old_ones`
- `setting_empty_list_clears_sources`
- `world_torque_is_transformed_to_body_frame`
- `gyroscopic_term_remains_in_body_frame`
- `source_applies_to_every_body_with_its_own_mass`
- `constant_gravity_gives_acceleration_g_regardless_of_mass`
- `each_source_is_evaluated_once_per_derivative_call`
- `loads_do_not_accumulate_across_calls`
- `same_inputs_give_same_output`

These cover useful linear- and angular-dynamics contracts, including external-torque transformation and the body-frame gyroscopic term.

### Gravity sources

- `constant_gravity_scales_force_with_mass`
- `basic_earth_gravity_computes_inverse_square_attraction`
- `basic_earth_gravity_accepts_the_surface_boundary`
- `basic_earth_gravity_rejects_invalid_distances`

These tests exercise source outputs directly, including analytical force values and operating-range errors.

### Euler integration

- `default_integrator_is_semi_implicit_euler`
- `factory_dispatches_to_requested_euler_implementation`
- `explicit_euler_uses_pre_step_velocity_for_position`
- `semi_implicit_euler_uses_updated_velocity_for_position`
- `explicit_euler_rotation_matches_body_derivative_at_identity`
- `explicit_euler_rotation_multiplies_on_the_right`
- `explicit_euler_rotation_uses_old_angular_velocity`
- `euler_integrators_propagate_errors_before_mutating_state`

These tests use dynamics test doubles to verify update ordering, pre-step inputs, dispatch, call counts, and error behavior directly. Rotational regressions cover the body-frame derivative, right multiplication, and use of old angular velocity; broader rotational error accumulation remains open.

### Public World behavior

Useful World-level examples include:

- `each_id_reads_back_its_own_initial_state`
- `identical_descriptions_still_get_distinct_ids`
- `property_access_is_scoped_to_the_world`
- `no_sources_means_straight_line_motion_at_the_chosen_hz`
- `registered_source_reaches_the_dynamics`
- `multiple_sources_all_reach_the_dynamics`
- `multi_body_world_steps_with_expected_states_and_derivatives`
- `bodies_do_not_influence_each_other_without_interaction`
- `initial_angular_velocity_rotates_the_body`
- `initial_derivatives_are_zero_and_match_body_count`
- `empty_world_derivatives_stay_empty_after_step`
- `stepped_derivatives_follow_body_order`
- `stepped_derivatives_use_pre_step_state_and_time`
- `state_rejects_cross_world_ids`
- `state_derivative_rejects_cross_world_ids`
- `step_propagates_errors_without_advancing_state_or_time`

These tests connect construction, dynamics, integration, and public accessors instead of merely inspecting storage. The derivative tests exercise both slice and per-ID accessors with distinct expected values. The multi-body test also verifies analytical post-step states, derivatives, buffer lengths, and slice/ID ordering.

Stale-ID tests are not applicable through the safe public API: only `WorldBuilder` creates IDs, and a built world's body count cannot change.

## Avoiding implementation-coupled tests

The previously identified private-field assertions in `newton_euler.rs` and `world.rs` have been removed. Source registration, replacement, and clearing are checked through derivative outputs; ID behavior is covered by distinct-ID and read-back tests. New tests should continue to favor observable behavior over storage details.

Hard-coded numerical expectations are not automatically brittle. They are appropriate when they represent an intentional mathematical or numerical contract. They become brittle when they merely duplicate the current implementation without defining a stable contract.

## Weak or incomplete tests

- `empty_world_is_allowed` still checks only `build().is_ok()`, although `empty_world_derivatives_stay_empty_after_step` now separately verifies empty state and derivative slices before and after an empty step.
- `one_bad_body_among_good_ones_fails_the_build` and `non_finite_initial_state_is_rejected` check only `is_err()`, rather than the expected error variant.
- `valid_hz_is_accepted` and `nonzero_hz_is_accepted` are limited smoke tests, not behavioral guarantees.

Smoke tests can still miss incorrect positions, velocities, derivatives, and body ordering when they do not assert observable outputs.

## Important coverage gaps

### Dynamics and integration

- No rotational error-accumulation comparisons or small-angle boundary coverage.
- No analytical convergence tests or systematic metamorphic tests.

### Validation

`system/properties.rs` does not directly cover every implemented validation branch, including inertia symmetry, the product-of-inertia condition, and infinite inertia components.

### Enforcement and test quality

- No compile-fail tests for private constructors or restricted capabilities.
- No property-based test framework.
- No mutation testing to measure whether deliberate bugs are caught.

## What this suite can and cannot prove

The suite can:

- Detect regressions in the behavior it actually exercises.
- Document mathematical and public-API contracts.
- Provide confidence during refactoring.

It cannot:

- Prove the absence of bugs.
- Prove the body-length and ordering invariant.
- Prove that private constructors or capabilities are inaccessible; those require visibility rules and, where useful, compile-fail tests.
- Prove numerical correctness for every orientation, integrator, or input.
- Prevent a determined developer from bypassing tests or using `unsafe`.

## Recommended strategy

Do not delete the suite wholesale. Use an incremental **keep / rewrite / remove** approach:

1. **Keep** the strong pure-mathematical, validation, and public-behavior tests.
2. **Rewrite** weak tests with observable assertions before removing them.
3. **Characterize rotational error accumulation** and decide unit-quaternion enforcement.
4. **Add compile-fail tests** when restricted constructors or capabilities need enforcement.
5. **Add analytical, convergence, and property-based checks** for numerical behavior where fixed examples are insufficient.

Examples of meaningful replacements:

- Strengthen `one_bad_body_among_good_ones_fails_the_build` and `non_finite_initial_state_is_rejected` to assert their specific `PhysicsError` variants.
- Optionally fold the focused empty-world derivative assertions into `empty_world_is_allowed` to remove overlapping smoke coverage.

The goal should be fewer implementation-coupled tests and stronger behavioral contracts, not a particular test count.
