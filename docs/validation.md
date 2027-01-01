# Validation

This document covers how `rpo-core` and `rpo-nyx` are validated against full-physics propagation and published reference data. For the headline accuracy numbers and the observed-error table, see the **Validated Accuracy** section of the [README](../README.md#validated-accuracy).

## Reproducing the headline numbers

The bundled validation example reproduces the observed errors in the README table with one command:

```bash
cargo run -p rpo-cli -- validate --input examples/validate.json              # J2
cargo run -p rpo-cli -- validate --input examples/validate.json --auto-drag  # J2 + DMF drag
```

First use downloads ~50 MB of ANISE kernels (DE440s, PCK) and caches them under the default `anise` path. Subsequent runs hit the cache.

## Test-suite gates

The regression tests enforce conservative pass/fail gates with ~10× margin over typically-observed errors. The gates live alongside the code that validates them:

| Constant                             | Value     | Location                                      |
| ------------------------------------ | --------- | --------------------------------------------- |
| `FULL_PHYSICS_SINGLE_LEG_POS_TOL_KM` | 500 m     | `rpo-nyx/src/validation/trajectory/pipeline.rs` |
| `DRAG_STM_VS_NYX_POS_TOL_KM`         | 1 km      | `rpo-nyx/src/validation/trajectory/pipeline.rs` |
| `FULL_PHYSICS_MULTI_LEG_POS_TOL_KM`  | 3 km      | `rpo-nyx/src/validation/trajectory/pipeline.rs` |
| `SUN_DIRECTION_VALIDATION_TOL_RAD`   | 3.5e-4 rad (≈ 0.02°) | `rpo-core/src/constants.rs`          |
| `ECLIPSE_TIMING_VALIDATION_TOL_S`    | 1 s       | `rpo-core/src/constants.rs`                   |

These are intentionally looser than the observed errors (see the README table) so the regression suite stays stable under small numerical perturbations while still catching genuine regressions. When an observed error approaches a gate, it is a signal to investigate and either tighten the test or fix the underlying method — not to loosen the gate.

## Planned legs against numerical J2

`planned_leg_is_flown_as_planned` in `rpo-core/src/mission/targeting.rs` plans two-burn legs from 5 km and 20 km, for chief eccentricities from 0.0001 to 0.5. It then integrates both spacecraft numerically under J2 with the planned burn and compares the whole path in RIC. Gate: `FLOWN_LEG_TOL_KM` (2 m). Observed: under 0.1 m for the 5 km legs and under 1 m for the 20 km legs. What is left comes from the first-order mean-element theory: it falls 100 times when J2 is cut 10 times.

## J2 propagation on the Koenig test orbits

The J2 propagation of ROE is compared with numerical integration under J2 for the three chief orbits and initial separations in Koenig et al. (2017), Table 2. Both spacecraft are integrated for 10 orbits and converted to mean elements. Each quasi-nonsingular ROE component must then match the propagated one to within `KOENIG_J2_RELATIVE_TOL` (0.1 percent) of the initial separation.

The test `koenig_table2_j2_accuracy` lives in `rpo-nyx/tests/regression_tests.rs` and runs with the default test suite (no ANISE kernels needed).

## Eclipse validation

Eclipse geometry is validated along three axes:

1. **Sun/Moon direction**: Meeus-series positions are cross-checked against ANISE DE440s ephemerides. Gate: `SUN_DIRECTION_VALIDATION_TOL_RAD` (≈ 0.02°). Observed: ~0.005°.
2. **Entry/exit timing**: shadow entry and exit of the planned chief are compared with those of the chief flown in full physics, with the ANISE Sun. Both are found on the continuous path, so the sample count does not matter. Gate: `ECLIPSE_TIMING_VALIDATION_TOL_S = 1 s`. Observed: 0.08 s, which is about the Sun direction error above divided by the orbital rate.
3. **Shadow model**: entry and exit of penumbra and umbra match the closed-form shadow cones for circular orbits to 10 us (`rpo-core/src/elements/eclipse/intervals.rs`), and ANISE's own eclipse model within 0.05 s (`flown_eclipses_agree_with_anise_shadow_model` in `rpo-nyx`).

Both gates live in `rpo-core/src/constants.rs`.

## References

- **Koenig, Guffanti, D'Amico** — "New State Transition Matrices for Spacecraft Relative Motion in Perturbed Orbits" ([PDF](references/Koenig_Guffanti_Damico.pdf)), JGCD 2017. J2/drag STMs, Tables 2–4 for validation targets.
- **D'Amico** — "Autonomous Formation Flying in Low Earth Orbit" ([PDF](references/Damico_PhD.pdf)), PhD thesis, TU Delft 2010. QNS ROE definitions, e/i separation, Sec. 2.1–2.2 worked examples.
- **Brouwer** — "Solution of the Problem of Artificial Satellite Theory Without Drag" ([PDF](references/Brouwer1959_AJ_ArtificialSatelliteTheoryWithoutDrag.pdf)), _The Astronomical Journal_ 64, No. 1274, 1959. Mean elements from osculating ones: short-period J2 terms, `rpo-core/src/elements/mean_osculating.rs`.
