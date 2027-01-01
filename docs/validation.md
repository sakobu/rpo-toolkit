# Validation

This document covers how `rpo-core` and `rpo-nyx` are validated against full-physics propagation and published reference data. For the headline accuracy numbers and the observed-error table, see the **Validated Accuracy** section of the [README](../README.md#validated-accuracy).

## Reproducing the headline numbers

The bundled validation example reproduces the observed errors in the README table with one command:

```bash
cargo run -p rpo-cli -- validate --input examples/validate.json              # J2
cargo run -p rpo-cli -- validate --input examples/validate.json --auto-drag  # J2 + drag
```

First use downloads ~50 MB of ANISE kernels (DE440s, PCK) and caches them under the default `anise` path. Subsequent runs hit the cache.

## Test-suite gates

The regression tests enforce pass/fail gates with margin over typically observed errors: 1.1 to 4 times for drag, about 10 times for the rest. The gates live alongside the code that validates them:

| Constant                             | Value     | Location                                      |
| ------------------------------------ | --------- | --------------------------------------------- |
| `FULL_PHYSICS_SINGLE_LEG_POS_TOL_KM` | 500 m     | `rpo-nyx/src/validation/trajectory/pipeline.rs` |
| `DRAG_PLAN_POS_TOL_KM`               | 0.5 m     | `rpo-nyx/src/validation/trajectory/pipeline.rs` |
| `DRAG_PREDICTION_TOL_KM`             | 0.2 m     | `rpo-nyx/tests/regression_tests.rs`           |
| `FULL_PHYSICS_MULTI_LEG_POS_TOL_KM`  | 3 km      | `rpo-nyx/src/validation/trajectory/pipeline.rs` |
| `SUN_DIRECTION_VALIDATION_TOL_RAD`   | 3.5e-4 rad (≈ 0.02°) | `rpo-core/src/constants.rs`          |
| `ECLIPSE_TIMING_VALIDATION_TOL_S`    | 1 s       | `rpo-core/src/constants.rs`                   |

These are intentionally looser than the observed errors (see the README table) so the regression suite stays stable under small numerical perturbations while still catching genuine regressions. When an observed error approaches a gate, it is a signal to investigate and either tighten the test or fix the underlying method — not to loosen the gate.

## Planned legs against numerical J2

`planned_leg_is_flown_as_planned` in `rpo-core/src/mission/targeting.rs` plans two-burn legs from 5 km and 20 km, for chief eccentricities from 0.0001 to 0.5. It then integrates both spacecraft numerically under J2 with the planned burn and compares the whole path in RIC. Gate: `FLOWN_LEG_TOL_KM` (2 m). Observed: under 0.1 m for the 5 km legs and under 1 m for the 20 km legs. What is left comes from the first-order mean-element theory: it falls 100 times when J2 is cut 10 times.

`leg_from_the_proximity_limit_is_flown_as_planned` does the same from the edge of the proximity regime, `δr/r = 0.005` or about 34 km in LEO, with the whole offset in one relative element at a time. Gate: `FLOWN_LEG_AT_LIMIT_TOL_KM` (5 m).

## Direction of Earth's axis

J2 is symmetric about the axis Earth turns about now, which precession has moved 0.13° from the J2000 pole by 2024. The planner uses the pole of date (`rpo-core/src/elements/equator_of_date.rs`, IERS Conventions 2010 Eq. 5.16, checked against ERFA), so mean elements are referred to the equator of date. Nutation, at most 10 arcsec, is left out.

Two identical spacecraft on the same orbit should keep their distance. Flown for one orbit in full physics, 50 km apart at 400 km altitude, they moved along-track by:

| Chief inclination, node | J2 about the J2000 pole | J2 about the pole of date |
| ----------------------- | ----------------------- | ------------------------- |
| 51.6°, 90°              | 3.1 m                   | 0.4 m                     |
| 97°, 180°               | 4.7 m                   | 1.4 m                     |

The rest is the first-order mean-element theory, and scales with the separation. `deputy_holds_at_the_proximity_limit` in `rpo-nyx/tests/transfer_accuracy.rs` guards it at 34 km. Gate: `LIMIT_HOLD_DRIFT_TOL_KM` (1.5 m per orbit). Observed: 0.2 to 1.2 m.

## J2 propagation on the Koenig test orbits

The J2 propagation of ROE is compared with numerical integration under J2 for the three chief orbits and initial separations in Koenig et al. (2017), Table 2. Both spacecraft are integrated for 10 orbits and converted to mean elements. Each quasi-nonsingular ROE component must then match the propagated one to within `KOENIG_J2_RELATIVE_TOL` (0.1 percent) of the initial separation.

The test `koenig_table2_j2_accuracy` lives in `rpo-nyx/tests/regression_tests.rs` and runs with the default test suite (no ANISE kernels needed).

## Differential drag

The drag model is measured, not derived from a density model: the chief and a second spacecraft with the properties of the deputy are flown from the same state for two revolutions, and `fit_drag_rates` fits the separation that appears between them. See `rpo-core/src/propagation/differential_drag/`.

`drag_rates_predict_the_separation` in `rpo-nyx/tests/regression_tests.rs` checks the result over four revolutions, for a 6U cubesat next to a 500 kg servicer and chief eccentricities from 0.0005 to 0.1. Every relative orbital element must match at every sample. Gate: `DRAG_PREDICTION_TOL_KM` (0.2 m). Observed: 0.06 m, of a separation of up to 410 m.

The rates repeat every revolution while the real orbit decays into denser air, so the error grows with time and with drag. Measured for the same pair, near-circular, along-track error against the separation drag causes:

| Altitude | 4 orbits        | 8 orbits        | 15 orbits (1 day) |
| -------- | --------------- | --------------- | ----------------- |
| 300 km   | 1 m of 1.9 km   | 13 m of 7.5 km  | 107 m of 26 km    |
| 400 km   | 0.1 m of 380 m  | 0.7 m of 1.5 km | 5 m of 5.3 km     |
| 600 km   | under 0.01 m of 12 m | 0.01 m of 47 m | 0.03 m of 160 m |

Density is taken at the chief. With a relative eccentricity of 2 km, the different density at the deputy adds about 12 m after a day at 400 km.

`drag_opposes_the_motion_through_the_air` in `rpo-nyx/src/nyx_bridge/dynamics.rs` checks the drag force of nyx itself. nyx 2.3.1 to 2.4.2 get it wrong by a factor between 0.01 and 3.8 that changes with the time of day, so results from those versions do not count.

The reference atmosphere is the US Standard Atmosphere 1976. nyx takes the altitude above a sphere of equatorial radius, and real density changes several times over with solar activity. The errors above say how well the plan follows the reference, not how well the reference follows a given day.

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
