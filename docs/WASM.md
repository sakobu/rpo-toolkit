# RPO WASM Engine

The `rpo-wasm` crate provides WebAssembly bindings for the RPO analytical engine. It covers classification, Lambert transfer (in-tree Izzo solver), waypoint mission planning, safety analysis, covariance propagation, eclipse computation, passively safe perches and arrivals, state queries, orbital elements and frame conversions. All functions run entirely in the browser with no server round-trip. TypeScript definitions are auto-generated via `tsify-next`.

## Build

```bash
wasm-pack build rpo-wasm --target web
```

This produces:

```
rpo-wasm/pkg/
  rpo_wasm.js          # ES module glue
  rpo_wasm.d.ts        # TypeScript definitions (auto-generated)
  rpo_wasm_bg.wasm     # compiled WASM binary
  rpo_wasm_bg.wasm.d.ts
  package.json
```

Initialize the WASM module before calling any function:

```typescript
import init, {
  classify_separation,
  plan_waypoint_mission,
  // ... other functions
} from "./pkg/rpo_wasm.js";

await init();
```

## Architecture

```
Browser (rpo-wasm)                          Server (rpo-api)
-------------------------------             -------------------------
every function in the                       extract_drag      <- nyx full-physics
Module Reference below                      validate          <- nyx validation
                                            run_mc            <- nyx Monte Carlo
```

The browser holds all mission state. The server handles only the 3 operations requiring nyx-space (drag extraction, full-physics validation, Monte Carlo ensemble). Every other computation — including the Lambert transfer — runs locally via WASM.

**Ownership model.** All parameters are passed by value across the WASM boundary. Inputs are consumed, and new objects are returned. There are no mutable references or shared state -- each call is a pure function from the JavaScript perspective. Functions that need to return both a result and a mutated input (e.g., `execute_mission_from_transfer`) wrap them in a combined output struct.

## Error Model

Fallible functions return `Result<T, WasmError>`. On error, `wasm-bindgen` throws a JavaScript exception whose value is a `WasmError` object.

**Wrong input shapes.** An argument with a missing field or a wrong type is rejected before the function runs. This throws a plain JavaScript `Error` (for example ``missing field `epoch` ``), not a `WasmError`, and it applies to every function that takes an object, including the infallible ones. Only the [JsValue parameters](#jsvalue-parameters) report it as a `WasmError` with code `deserialization`.

### WasmError

```typescript
interface WasmError {
  code: WasmErrorCode; // Machine-readable error category
  message: string; // Human-readable description
  details?: string; // Optional source error chain
}
```

### WasmErrorCode

All codes are `snake_case` strings.

| Code               | Description                                                   |
| ------------------ | ------------------------------------------------------------- |
| `mission`          | Mission planning error (classification, targeting, waypoints) |
| `propagation`      | Propagation error (ROE, mean elements, ECI conversion)        |
| `lambert`          | Lambert solver error (convergence, degenerate geometry, bad TOF) |
| `covariance`       | Covariance propagation error                                  |
| `avoidance`        | Collision avoidance maneuver error                            |
| `missing_field`    | A required field is missing                                   |
| `empty_trajectory` | Trajectory data is empty                                      |
| `eclipse`          | Eclipse computation error                                     |
| `formation`        | Formation design error                                        |
| `deserialization`  | A JsValue parameter has the wrong shape or types              |
| `frame`            | Element or frame conversion error, or an epoch that cannot be parsed |

A chief with zero inclination is rejected (code `mission` from `classify_separation`), because relative orbital elements are undefined for an equatorial orbit.

### Error handling in TypeScript

Fallible functions throw on error. Use try/catch:

```typescript
try {
  const result = classify_separation(chief, deputy, config);
} catch (e) {
  if (e instanceof Error) {
    // Wrong input shape: the function did not run
    console.error("Bad input:", e.message);
  } else {
    const err = e as WasmError;
    console.error(err.code, err.message, err.details);
  }
}
```

**Infallible functions.** `compute_safety_analysis`, `compute_transit_safety`, `engine_constants`, `eci_to_ecef_state` and `ecef_to_eci_state` never throw a `WasmError`. `compute_safety_analysis` lists the checks it could not complete in `failures` instead, so that the rest of the analysis stays available.

## Module Reference

### Planning

Classification and waypoint mission planning.

| Function                | Return            | Fallible |
| ----------------------- | ----------------- | -------- |
| `classify_separation`   | `MissionPhase`    | yes      |
| `plan_waypoint_mission` | `WaypointMission` | yes      |
| `plan_total_dv`         | `number` (km/s)   | yes      |

```typescript
classify_separation(chief: StateVector, deputy: StateVector, config: ProximityConfig): MissionPhase
plan_waypoint_mission(departure: DepartureState, waypoints: WaypointInput[], config: MissionConfig, propagator: PropagatorChoice): WaypointMission
plan_total_dv(transfer: TransferResult, mission: WaypointMission): number
```

`classify_separation` determines whether two spacecraft are in far-field or proximity regime based on their ECI (Earth-Centered Inertial) state vectors and a threshold. The threshold applies to `delta_r_over_r`, the largest difference between the two orbits in semi-major axis, eccentricity or inclination, relative to the orbit size. Times the chief's semi-major axis it is a distance: the default of 0.005 is about 34 km in LEO. Distance ahead or behind on the same orbit does not count.

`plan_waypoint_mission` plans a multi-waypoint mission from a departure state. The `waypoints` parameter accepts a plain `WaypointInput[]` array, deserialized internally via `serde_wasm_bindgen` -- see [JsValue Parameters](#jsvalue-parameters).

`WaypointMission.total_dv_km_s` counts the arrival burn of a leg and the departure burn of the next as one burn, because both happen at the waypoint at the same instant. `ManeuverLeg.total_dv_km_s` is the cost of that leg flown alone, so the legs can add up to more than the mission. `plan_total_dv` adds the Lambert transfer in the same way: its arrival burn and the first waypoint burn count as one.

```typescript
// Classify separation
const phase = classify_separation(chief, deputy, proximityConfig);

// Plan mission
const waypoints = [
  { position_ric_km: [0.0, -2.0, 0.0], tof_s: 5400.0 },
  { position_ric_km: [0.0, -0.5, 0.0], tof_s: 2700.0 },
];
const mission = plan_waypoint_mission(
  departure,
  waypoints,
  missionConfig,
  propagator,
);
```

### Lambert / Transfer

In-tree Izzo Lambert solver. Single solver code path. Multi-rev respects the requested direction. `TransferDirection::Auto` evaluates short-way and long-way and returns the lower-Δv branch.

| Function                             | Return                  | Fallible |
| ------------------------------------ | ----------------------- | -------- |
| `solve_lambert`                      | `LambertTransfer`       | yes      |
| `solve_lambert_with_config`          | `LambertTransfer`       | yes      |
| `solve_lambert_branches`             | `LambertTransfer[]`     | yes      |
| `compute_transfer_with_perch_design` | `ComputeTransferOutput` | yes      |

```typescript
solve_lambert(departure: StateVector, arrival: StateVector): LambertTransfer
solve_lambert_with_config(departure: StateVector, arrival: StateVector, config: LambertConfig): LambertTransfer
solve_lambert_branches(departure: StateVector, arrival: StateVector, max_revs: number): LambertTransfer[]
compute_transfer_with_perch_design(input: TransferComputationInput, safety_requirements: SafetyRequirements | null | undefined, propagator: PropagatorChoice): ComputeTransferOutput
```

`solve_lambert` solves the single-revolution direct problem with `TransferDirection::Auto`.

`solve_lambert_with_config` accepts an explicit `LambertConfig { direction, revolutions }`. For `revolutions == 0`, returns the single-revolution transfer in the requested direction. For `revolutions >= 1`, returns the lower-Δv transfer of the two in the M=N family in that direction.

These three functions solve the two-body problem. In LEO, J2 moves the real arrival point by kilometers, so use them for comparing transfers, not for aiming one.

`solve_lambert_branches` returns every feasible Lambert branch (short-way + long-way, 0..=max_revs revolutions) sorted by Δv ascending. Designed for "browse transfer options" UX where the operator picks a branch.

`compute_transfer_with_perch_design` is the higher-level pipeline: classify → Lambert → J2 correction → perch geometry → arc densification, with an optional passively safe perch. The two-body Lambert solution is the first guess; the burns are then corrected so that the deputy reaches the perch with J2 acting on both spacecraft. `transfer.plan.transfer.dynamics` is `"j2"` for a corrected transfer. A transfer that passes below the surface and cannot be corrected is returned uncorrected, with `dynamics: "two_body"` and `feasibility.kind: "sub_surface"`. Output bundles a `TransferResult` and a `PerchDesign` (`status` is `"proximity_start"` when the deputy is already in proximity, else `"nominal"` when no requirements are supplied and `"passively_safe"` on success). The perch is designed for the dynamics in `propagator`. Lambert-stage failures, including a J2 correction that does not converge, throw `WasmError` with code `lambert`; perch design failures throw with code `formation`.

```typescript
// Single-rev, auto direction
const transfer = solve_lambert(departure, arrival);

// Explicit multi-rev, long-way
const m2 = solve_lambert_with_config(departure, arrival, {
  direction: "long_way",
  revolutions: 2,
});

// Browse all feasible branches (0..=2 revs both directions)
const branches = solve_lambert_branches(departure, arrival, 2);

// Full far-field pipeline
const { transfer: tx, perch_design } = compute_transfer_with_perch_design(
  transferInput,
  safetyRequirements,  // pass null for the nominal perch
  "j2",                // dynamics that a passively safe perch is designed for
);
```

### Mission

Mission execution and replanning from a pre-computed Lambert transfer.

| Function                        | Return          | Fallible |
| ------------------------------- | --------------- | -------- |
| `execute_mission_from_transfer` | `MissionResult` | yes      |
| `replan_from_transfer`          | `MissionResult` | yes      |

```typescript
execute_mission_from_transfer(transfer: TransferResult, input: MissionInput): MissionResult
replan_from_transfer(transfer: TransferResult, input: MissionInput, modified_index: number, cached_mission?: WaypointMission | null): MissionResult
```

`execute_mission_from_transfer` runs the full analytical pipeline from a `TransferResult` produced by `compute_transfer_with_perch_design` (or any other route that yields one).

`replan_from_transfer` re-executes the mission after modifying a waypoint. When a `cached_mission` is provided, converged legs before `modified_index` are preserved, avoiding redundant re-targeting.

```typescript
// Full execution
const { output, transfer: updatedTransfer } = execute_mission_from_transfer(
  transfer,
  pipelineInput,
);

// Incremental replan after editing waypoint 2
const replanResult = replan_from_transfer(
  transfer,
  pipelineInput,
  2, // modified_index
  cachedMission, // reuse converged legs before index 2
);
```

### Analysis

Covariance propagation, free-drift analysis, POCA (Point of Closest Approach) refinement, and trajectory resampling.

| Function                      | Return                    | Fallible |
| ----------------------------- | ------------------------- | -------- |
| `compute_mission_covariance`  | `MissionCovarianceReport` | yes      |
| `compute_free_drift_analysis` | `FreeDriftResult`         | yes      |
| `compute_poca_analysis`       | `PocaResult`              | yes      |
| `compute_transit_safety`      | `TransitSafetyResult`     | no       |
| `resample_leg_trajectory`     | `ResampledTrajectory`     | yes      |

```typescript
compute_mission_covariance(mission: WaypointMission, chief_at_arrival: MeanElements, navigation_accuracy: NavigationAccuracy, maneuver_uncertainty: ManeuverUncertainty | null | undefined, propagator: PropagatorChoice, safety: SafetyConfig | null | undefined): MissionCovarianceReport
compute_free_drift_analysis(mission: WaypointMission, propagator: PropagatorChoice): FreeDriftResult
compute_poca_analysis(mission: WaypointMission, propagator: PropagatorChoice): PocaResult
compute_transit_safety(mission: WaypointMission, requirements: SafetyRequirements, propagator: PropagatorChoice): TransitSafetyResult
resample_leg_trajectory(leg: ManeuverLeg, n_steps: number, propagator: PropagatorChoice): ResampledTrajectory
```

`compute_mission_covariance` propagates position/velocity uncertainty through the mission. When `maneuver_uncertainty` is `null`/`undefined`, perfect maneuver execution is assumed (no covariance injection at burn epochs). With `safety`, the report and each leg have `max_keep_out_probability`: the largest probability at any one moment that the deputy is within `min_distance_3d_km` of the chief, between the samples too. All of it is open loop: the burns are flown as planned. Re-planning at the waypoints moves the legs and can bring them closer to the chief, so use a closed-loop Monte Carlo run for that case.

`compute_free_drift_analysis` evaluates abort-case safety for all legs (what happens if maneuvers are not executed). Throws if a leg fails. The message names the leg, counted from one, and the cause.

`compute_transit_safety` returns the e/i separation profile along every coast arc, resampling legs that span too many orbits for their step count. A leg that cannot be assessed is `undefined`.

`compute_poca_analysis` finds every closest approach of each leg on the continuous path, nearest first. The start and end of a leg count where the distance grows away from them, so each leg has at least one. Throws if a leg fails, like `compute_free_drift_analysis`.

`resample_leg_trajectory` re-propagates a single leg at a different step count, useful for visualization at higher or lower resolution.

```typescript
// Covariance
const covReport = compute_mission_covariance(
  mission,
  chiefAtArrival,
  navAccuracy,
  maneuverUncertainty,
  propagator,
  safetyConfig,
);

// Free-drift and POCA
try {
  const freeDrift = compute_free_drift_analysis(mission, propagator);
  console.log("Free-drift analyses:", freeDrift.analyses);
  const poca = compute_poca_analysis(mission, propagator);
  console.log("POCA per leg:", poca.legs);
} catch (e) {
  console.error("Safety check failed:", e.message);
}

// Resample for visualization
try {
  const resampled = resample_leg_trajectory(leg, 200, propagator);
  console.log("Resampled states:", resampled.states.length);
} catch (e) {
  console.error("Resample failed:", e.message);
}
```

### Safety

Safety analysis, COLA (Collision Avoidance) assessment, and avoidance maneuver computation.

| Function                  | Return              | Fallible |
| ------------------------- | ------------------- | -------- |
| `compute_safety_analysis` | `SafetyAnalysis`    | no       |
| `assess_cola`             | `ColaAssessment`    | no       |
| `compute_avoidance`       | `AvoidanceManeuver` | yes      |

```typescript
compute_safety_analysis(mission: WaypointMission, config: MissionConfig, cola: ColaConfig | null | undefined, propagator: PropagatorChoice): SafetyAnalysis
assess_cola(mission: WaypointMission, config: ColaConfig, targeting: TargetingConfig, propagator: PropagatorChoice): ColaAssessment
compute_avoidance(poca: ClosestApproach, roe: QuasiNonsingularROE, chief_mean: MeanElements, departure_epoch: string, tof_s: number, propagator: PropagatorChoice, config: ColaConfig): AvoidanceManeuver
```

`compute_safety_analysis` computes the free-drift analysis, the closest approaches and the COLA assessment in a single call. Pass the `MissionConfig` the mission was planned with. Without `config.safety` the free-drift and closest-approach checks are skipped. When `cola` is `null`/`undefined` but `config.safety` is given, COLAs are still suggested for every leg that passes inside `min_distance_3d_km`, with that distance as the target and a 10 m/s budget. Without either, `cola` is `undefined` in the result.

The checks run independently. One that cannot be completed leaves its field `undefined` and adds an entry to `failures`, with the `check` (`"free_drift"`, `"closest_approach"` or `"free_drift_closest_approach"`), the zero-based `leg_index` and the `error_message`. Treat an `undefined` field with a matching failure as unknown, never as safe.

`assess_cola` lists a COLA under `suggestions` for each leg that passes inside the target distance, and under `skipped` the legs that cannot be cleared, with the reason. A COLA is two burns on the same leg: `avoidance` opens up the closest approach and `rejoin` leads back to the waypoint on time, so the later legs stay as planned. `poca_km` is the closest approach with both burns, `missed_rejoin_poca_km` the one until the arrival time if the rejoin burn never fires, and `extra_dv_km_s` what the whole plan costs more, with the arrival burn and the next departure fired as one burn. To fly a suggestion, set `cola` to its `config` on the waypoint with the same index and plan again. The plan then carries the burns in `legs[i].cola` and includes them in every total and analysis.

`compute_avoidance` solves a single avoidance maneuver for a POCA violation using inverse GVE (Gauss Variational Equations). The `departure_epoch` is an ISO 8601 string parsed internally. ROE (Relative Orbital Elements) describes the deputy's relative orbit geometry. The burn always comes before the first pass of the leg that is closer than the target. If neither of the two effective burn locations per orbit comes up in time, it throws, and `assess_cola` lists the leg under `skipped`.

```typescript
// Full safety analysis
const safety = compute_safety_analysis(
  mission,
  missionConfig,
  colaConfig,
  propagator,
);

// Accept every suggested COLA and plan again
const colaByLeg = new Map(
  safety.cola?.suggestions.map((s) => [s.leg_index, s.cola.config]),
);
const accepted = waypoints.map((waypoint, i) => ({
  ...waypoint,
  cola: colaByLeg.get(i) ?? waypoint.cola,
}));
const withCola = plan_waypoint_mission(departure, accepted, missionConfig, propagator);

// Compute avoidance maneuver for a specific POCA violation
try {
  const maneuver = compute_avoidance(
    poca, // ClosestApproach to mitigate
    roe, // deputy ROE at leg departure
    chiefMean, // chief mean elements
    "2024-01-01T01:00:00 UTC", // departure epoch (ISO 8601)
    5400.0, // leg time-of-flight (seconds)
    propagator,
    colaConfig,
  );
} catch (e) {
  console.error("Avoidance failed:", e.message);
}
```

### Eclipse

Eclipse computation along transfer arcs and mission legs.

| Function                   | Return                | Fallible |
| -------------------------- | --------------------- | -------- |
| `compute_transfer_eclipse` | `TransferEclipseData` | yes      |
| `compute_mission_eclipse`  | `MissionEclipseData`  | yes      |

```typescript
compute_transfer_eclipse(transfer: LambertTransfer, chief: StateVector, arc_steps: number): TransferEclipseData
compute_mission_eclipse(mission: WaypointMission, propagator: PropagatorChoice): MissionEclipseData
```

`compute_transfer_eclipse` samples eclipse state (sunlit, penumbra, umbra) along a transfer arc, propagating both spacecraft with the gravity model the transfer was solved with.

`compute_mission_eclipse` computes the same for a planned mission: `summary` for the chief, `deputy_summary` for the deputy, and the illumination at each trajectory point per leg. Pass the propagator the mission was planned with.

Both find shadow entry and exit on the continuous path, so the intervals depend on neither `arc_steps` nor the trajectory sampling. Each interval covers the penumbra on both sides and lists its `umbra` parts.

```typescript
// Transfer arc eclipse
try {
  const eclipseData = compute_transfer_eclipse(lambertTransfer, chief, 100);
} catch (e) {
  console.error("Eclipse computation failed:", e.message);
}

// Mission eclipse
try {
  const missionEclipse = compute_mission_eclipse(mission, propagator);
} catch (e) {
  console.error("Mission eclipse failed:", e.message);
}
```

### Query

Mission state queries at arbitrary elapsed times.

| Function                    | Return             | Fallible |
| --------------------------- | ------------------ | -------- |
| `get_mission_state_at_time` | `PropagatedState?` | yes      |

```typescript
get_mission_state_at_time(mission: WaypointMission, elapsed_s: number, propagator: PropagatorChoice): PropagatedState | undefined
```

`get_mission_state_at_time` returns the propagated deputy state at an arbitrary time within the mission. Returns `undefined` (not an error) if `elapsed_s` is outside the mission duration.

```typescript
try {
  const state = get_mission_state_at_time(mission, 3600.0, propagator);
  if (state !== undefined) {
    console.log("Position RIC:", state.position_ric_km);
  } else {
    console.log("Elapsed time outside mission duration");
  }
} catch (e) {
  console.error("Propagation failed:", e.message);
}
```

### Passive safety

Design passively safe perches and arrivals, apply them, and re-execute the mission with them. A passively safe perch or arrival keeps `min_separation_km` from the flight path of the chief for `coast_s` without burns (default one day), under the J2 and drag of the given propagator. See [formation-design.md](formation-design.md).

| Function                        | Return                 | Fallible |
| ------------------------------- | ---------------------- | -------- |
| `design_perch_for_mission`      | `PerchDesign?`         | yes      |
| `apply_perch_design`            | `TransferResult`       | yes      |
| `accept_passively_safe_arrival` | `AcceptArrivalResult`  | yes      |
| `design_passively_safe_arrival` | `PassivelySafeArrival` | yes      |
| `roe_to_ric`                    | `RICState`             | yes      |

```typescript
design_perch_for_mission(transfer: TransferResult, input: MissionInput): PerchDesign | undefined
apply_perch_design(transfer: TransferResult, design: PerchDesign): TransferResult
accept_passively_safe_arrival(input: MissionInput, transfer: TransferResult, waypoint_index: number, safe_roe: QuasiNonsingularROE, chief_at_waypoint: MeanElements): AcceptArrivalResult
design_passively_safe_arrival(position_ric_km: [number, number, number], velocity_ric_km_s: [number, number, number] | null, chief_mean: MeanElements, requirements: SafetyRequirements, propagator: PropagatorChoice): PassivelySafeArrival
roe_to_ric(roe: QuasiNonsingularROE, chief_mean: MeanElements): RICState
```

`design_perch_for_mission` designs a passively safe perch for a given transfer and pipeline input, under the dynamics in `input.propagator`. Returns `undefined` if safety requirements are not configured. For a deputy already in proximity the status is `"proximity_start"`: no transfer ends at a perch, so there is none to design, and the mission starts from the deputy's own state.

`apply_perch_design` re-solves the Lambert transfer so it arrives at the passively safe perch, keeping the time of flight, direction and revolutions. It returns the updated transfer, including its new Δv and perch states. Other designs change nothing. Throws if no transfer on that branch reaches that perch, or if a passively safe perch is applied to a mission that starts in proximity.

`accept_passively_safe_arrival` updates a waypoint's velocity target to the safe arrival, then re-runs the full mission pipeline. Returns both the new pipeline output and the mutated input/transfer.

`design_passively_safe_arrival` computes a safe arrival at a single RIC (Radial-In-track-Cross-track) position for a "safe alternative" card. `nominal_coast_min_separation_km` and `safe_coast_min_separation_km` are the smallest separations over the coast, before and after. A planned arrival that is already safe comes back unchanged. Throws if the position has no safe arrival, which is the case for every position closer to the flight path than the separation, such as one straight ahead or behind. The `position_ric_km` and `velocity_ric_km_s` parameters accept plain arrays, deserialized internally via `serde_wasm_bindgen` -- see [JsValue Parameters](#jsvalue-parameters).

`roe_to_ric` converts an ROE state to RIC position and velocity. Use the velocity of `PassivelySafeArrival.roe` as a waypoint's `velocity_ric_km_s` to fly the safe alternative.

```typescript
// Design a passively safe perch
const design = design_perch_for_mission(transfer, pipelineInput);
if (design !== undefined) {
  // Aim the transfer at it
  const safeTransfer = apply_perch_design(transfer, design);
}

// Accept a passively safe arrival at a waypoint
try {
  const {
    output,
    input: updatedInput,
    transfer: updatedTransfer,
  } = accept_passively_safe_arrival(
    pipelineInput,
    transfer,
    1,
    safeRoe,
    chiefAtWaypoint,
  );
} catch (e) {
  console.error("Safe arrival not accepted:", e.message);
}

// Preview of a safe arrival
try {
  const safeArrival = design_passively_safe_arrival(
    [0.3, -2.0, 0.2], // position_ric_km
    null, // velocity_ric_km_s (optional)
    chiefMean,
    safetyRequirements,
    { j2_drag: { drag } }, // or "j2"
  );
} catch (e) {
  console.error("No safe arrival:", e.message);
}
```

### Elements

Orbital element conversions and orbit sampling.

| Function             | Return                       | Fallible |
| -------------------- | ---------------------------- | -------- |
| `state_to_keplerian` | `KeplerianElements`          | yes      |
| `state_to_mean`      | `MeanElements`               | yes      |
| `mean_to_state`      | `StateVector`                | yes      |
| `sample_orbit_eci`   | `[number, number, number][]` | yes      |

```typescript
state_to_keplerian(state: StateVector): KeplerianElements
state_to_mean(state: StateVector): MeanElements
mean_to_state(mean: MeanElements, epoch: string): StateVector
sample_orbit_eci(elements: KeplerianElements, n_points: number): [number, number, number][]
```

`state_to_keplerian` gives the osculating elements: the two-body orbit at that instant. Use it for drawing an orbit with `sample_orbit_eci`.

`state_to_mean` removes the short-period J2 oscillation (Brouwer's first-order theory). Every `chief_mean`, `chief_at_arrival` and ROE in this API refers to mean elements, as does the `chief` of a `DepartureState`. `mean_to_state` is the way back.

`sample_orbit_eci` returns one revolution as ECI positions in km, evenly spaced in mean anomaly. Connect the last point to the first to close the curve.

### Frames

Earth rotation, Sun and Moon positions, and conversions between ECI (J2000), ECEF, WGS-84 geodetic and RIC. Positions are in km, velocities in km/s, angles in radians. Epochs are ISO 8601 strings such as `"2024-01-01T00:00:00 UTC"`.

| Function                      | Return                       | Fallible |
| ----------------------------- | ---------------------------- | -------- |
| `earth_rotation_angle_rad`    | `number`                     | yes      |
| `sun_position_eci_km`         | `[number, number, number]`   | yes      |
| `moon_position_eci_km`        | `[number, number, number]`   | yes      |
| `eci_to_ecef_position_km`     | `[number, number, number]`   | yes      |
| `ecef_to_eci_position_km`     | `[number, number, number]`   | yes      |
| `eci_to_ecef_state`           | `EcefState`                  | no       |
| `ecef_to_eci_state`           | `StateVector`                | no       |
| `eci_to_ecef_states_at_epoch` | `EcefState[]`                | yes      |
| `geodetic_to_ecef_km`         | `[number, number, number]`   | yes      |
| `ecef_to_geodetic`            | `GeodeticCoord`              | yes      |
| `eci_to_ric_dcm`              | 3x3 row-major matrix         | yes      |
| `eci_to_ric_relative_state`   | `RICState`                   | yes      |

```typescript
earth_rotation_angle_rad(epoch: string): number
sun_position_eci_km(epoch: string): [number, number, number]
moon_position_eci_km(epoch: string): [number, number, number]
eci_to_ecef_position_km(r_eci_km: [number, number, number], epoch: string): [number, number, number]
ecef_to_eci_position_km(r_ecef_km: [number, number, number], epoch: string): [number, number, number]
eci_to_ecef_state(state: StateVector): EcefState
ecef_to_eci_state(state: EcefState): StateVector
eci_to_ecef_states_at_epoch(epoch: string, states: StateVector[]): EcefState[]
geodetic_to_ecef_km(latitude_rad: number, longitude_rad: number, altitude_km: number): [number, number, number]
ecef_to_geodetic(r_ecef_km: [number, number, number]): GeodeticCoord
eci_to_ric_dcm(chief: StateVector): [[number, number, number], [number, number, number], [number, number, number]]
eci_to_ric_relative_state(chief: StateVector, deputy: StateVector): RICState
```

The generated definitions name the vector type `Vec3` and the matrix type `Matrix3Rows`.

The ECI to ECEF conversions apply precession and the Earth rotation angle, with UT1 taken as equal to UTC. Nutation and polar motion are left out, so ground positions are good to several hundred meters. `earth_rotation_angle_rad` is the angle alone, about Earth's axis of date.

`eci_to_ecef_states_at_epoch` uses one rotation for all states and ignores their own epochs. Use `eci_to_ecef_state` for states at different times.

`eci_to_ric_dcm` has the radial, in-track and cross-track unit vectors as rows, in ECI coordinates, so that `v_ric = M * v_eci`.

`eci_to_ric_relative_state` gives the deputy relative to the chief. The velocity is the rate of change seen in the rotating RIC frame.

### Constants

| Function           | Return            | Fallible |
| ------------------ | ----------------- | -------- |
| `engine_constants` | `EngineConstants` | no       |

```typescript
engine_constants(): EngineConstants
```

`engine_constants` returns the limits and defaults the engine uses, such as the Earth radius, the default classification threshold and the default collision avoidance budget. Read them from here instead of copying the values.

## Wrapper Types

Output-only structs that exist solely for WASM boundary compatibility. These wrap collections or combine multiple return values that cannot be passed directly across the WASM boundary. They are `Tsify` structs with `into_wasm_abi` only (never passed from JS to Rust).

| Type                    | Fields                                                                      | Description                                             |
| ----------------------- | --------------------------------------------------------------------------- | ------------------------------------------------------- |
| `MissionResult`         | `output: PipelineOutput`, `transfer: TransferResult`                        | Combined pipeline output and mutated transfer           |
| `AcceptArrivalResult`   | `output: PipelineOutput`, `input: MissionInput`, `transfer: TransferResult` | Pipeline output, mutated input, and mutated transfer    |
| `FreeDriftResult`       | `analyses: FreeDriftAnalysis[]`                                             | Per-leg free-drift analysis results                     |
| `PocaResult`            | `legs: ClosestApproach[][]`                                                 | Per-leg POCA results (outer = legs, inner = approaches) |
| `ResampledTrajectory`   | `states: PropagatedState[]`                                                 | Resampled propagated states along a leg                 |
| `ComputeTransferOutput` | `transfer: TransferResult`, `perch_design: PerchDesign`                     | Transfer and its perch design                           |
| `TransitSafetyResult`   | `legs: (TransitSafetyReport \| undefined)[]`                                | Per-leg e/i separation profiles                         |
| `WasmError`             | `code: WasmErrorCode`, `message: string`, `details?: string`                | Structured error with machine-readable code             |

For full field definitions, consult the generated `rpo_wasm.d.ts`.

## JsValue Parameters

Three parameters across two functions use `JsValue` instead of typed Tsify bindings. This is required when tsify cannot generate `FromWasmAbi` for bare `Vec<T>` or fixed-size arrays.

| Function                        | Parameter           | Expected JS Type                   | Reason                                                     |
| ------------------------------- | ------------------- | ---------------------------------- | ---------------------------------------------------------- |
| `plan_waypoint_mission`         | `waypoints`         | `WaypointInput[]`                  | tsify cannot generate `FromWasmAbi` for `Vec<T>`           |
| `design_passively_safe_arrival` | `position_ric_km`   | `[number, number, number]`         | tsify cannot generate `FromWasmAbi` for `[f64; 3]`         |
| `design_passively_safe_arrival` | `velocity_ric_km_s` | `[number, number, number] \| null` | tsify cannot generate `FromWasmAbi` for `Option<[f64; 3]>` |

These parameters are deserialized internally via `serde_wasm_bindgen`. Pass plain JavaScript objects/arrays -- they are serialized automatically. On deserialization failure, a `WasmError` with code `deserialization` is thrown.

```typescript
// JsValue parameters accept plain JS values directly:
const mission = plan_waypoint_mission(
  departure,
  [{ position_ric_km: [0, -2, 0], tof_s: 5400 }], // plain array, not a typed object
  config,
  propagator,
);
```

## Typical Browser Flows

### Far-Field Mission

A far-field mission begins with a Lambert transfer computed locally in the browser (milliseconds), then proceeds with all planning and analysis in WASM. The server is only consulted for drag extraction, validation, and Monte Carlo.

```
Browser (WASM)                              Server
--------------                              ------
classify_separation() -> far_field
compute_transfer_with_perch_design()
                                            extract_drag -> drag_result
execute_mission_from_transfer()
compute_safety_analysis()
compute_mission_covariance()
compute_mission_eclipse()
design_perch_for_mission()
  ... user reviews the perch ...
apply_perch_design()
  ... user edits waypoints ...
replan_from_transfer()
compute_safety_analysis()
  ... user reviews safety ...
                                            validate -> progress* + validation_result
                                            run_mc -> progress* + monte_carlo_result
```

### Proximity Mission

A proximity mission needs no Lambert transfer (spacecraft are already co-orbital). `compute_transfer_with_perch_design` still accepts it, and returns the `TransferResult` that `replan_from_transfer` and `accept_passively_safe_arrival` take, with no `plan.transfer`. The server is used only for drag extraction and final validation.

```
Browser (WASM)                              Server
--------------                              ------
classify_separation() -> proximity
compute_transfer_with_perch_design()
                                            extract_drag -> drag_result
execute_mission_from_transfer()
compute_safety_analysis()
compute_mission_covariance()
compute_mission_eclipse()
  ... user edits waypoints ...
replan_from_transfer()
design_passively_safe_arrival()             (per-waypoint safe alternative preview)
accept_passively_safe_arrival()
compute_safety_analysis()
  ... user reviews mission ...
                                            validate -> progress* + validation_result
                                            run_mc -> progress* + monte_carlo_result
```
