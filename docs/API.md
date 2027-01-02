# RPO WebSocket API

The `rpo-api` crate provides a stateless WebSocket server for the RPO mission planner. It handles the 3 operations that require nyx-space: drag extraction, full-physics validation, and Monte Carlo ensemble. All analytical operations run in the browser via the WASM engine (`rpo-wasm`, see the [WASM reference](WASM.md)).

## Architecture

```
Browser (rpo-wasm)                          Server (rpo-api)
─────────────────                           ────────────────
classification, transfer, waypoints,        extract_drag     ← nyx full-physics sim
safety, covariance, eclipse, formation      validate         ← nyx full-physics validation
design                                      run_mc           ← nyx Monte Carlo ensemble
```

The browser holds all mission state. Each server message is self-contained -- the client sends complete inputs with every request and the server holds no persistent state between messages.

## Connection

| Endpoint      | Description                   |
| ------------- | ----------------------------- |
| `GET /ws`     | WebSocket upgrade             |
| `GET /health` | Health check (returns `ok` as plain text) |

Any other path serves the web app from the `static` folder in the working directory, if there is one.

Default bind address: `127.0.0.1:3001`

Environment variables:

- `RPO_BIND` -- bind address (default: `127.0.0.1`)
- `RPO_PORT` -- port (default: `3001`)

This is a single-user desktop tool, meant for one WebSocket connection at a time. The server does not enforce that: each connection has its own background job.

## Protocol

All messages are JSON text frames with a `"type"` discriminator tag (serde internally-tagged enum, `snake_case`).

- Binary WebSocket frames receive an `error` response with `code: "invalid_input"`.
- The server is **stateless**: every client message carries all inputs needed for the operation.
- Client-assigned `request_id` (u64) correlates requests with responses.
- Unknown fields in a message are ignored.
- Field types are defined by the Rust structs they name. The generated `rpo_wasm.d.ts` has the same types for TypeScript, except `ColaBurn` and `TransferLeg`, which are described below.

## Client Messages

The server exposes 4 client messages: `extract_drag`, `validate`, `run_mc`, and `cancel`.

### extract_drag

Extract differential drag rates via nyx full-physics propagation. The server flies both spacecraft properties from the chief state for two revolutions, so the deputy state is not needed. Background job (a few seconds at most). Short-circuits to zero-rate `DragConfig` when spacecraft configs are identical (no differential drag).

| Field           | Type               | Required | Description                           |
| --------------- | ------------------ | -------- | ------------------------------------- |
| `type`          | `"extract_drag"`   | yes      | Message discriminator                 |
| `request_id`    | `u64`              | yes      | Client-assigned correlation ID        |
| `chief_eci`     | `StateVector`      | yes      | Chief ECI state vector                |
| `chief_config`  | `SpacecraftConfig` | yes      | Chief spacecraft physical properties  |
| `deputy_config` | `SpacecraftConfig` | yes      | Deputy spacecraft physical properties |

Response: `drag_result`

### validate

Full-physics nyx validation of an analytical mission plan. Background job (seconds to minutes). Streams `progress` messages during execution. Supports optional COLA avoidance burns injected into the nyx propagation.

| Field                     | Type                  | Required | Default | Description                                                      |
| ------------------------- | --------------------- | -------- | ------- | ---------------------------------------------------------------- |
| `type`                    | `"validate"`          | yes      |         | Message discriminator                                            |
| `request_id`              | `u64`                 | yes      |         | Client-assigned correlation ID                                   |
| `mission`                 | `WaypointMission`     | yes      |         | Analytical mission to validate                                   |
| `propagator`              | `PropagatorChoice`    | yes      |         | Propagator the mission was planned with (`"j2"` or `j2_drag`)     |
| `transfer`                | `TransferLeg \| null` | no       | `null`  | Far-field transfer to fly as well, for missions that have one    |
| `chief_eci`               | `StateVector`         | yes      |         | Chief ECI state at mission start                                 |
| `deputy_eci`              | `StateVector`         | yes      |         | Deputy ECI state at mission start                                |
| `chief_config`            | `SpacecraftConfig`    | yes      |         | Chief spacecraft physical properties                             |
| `deputy_config`           | `SpacecraftConfig`    | yes      |         | Deputy spacecraft physical properties                            |
| `samples_per_leg`         | `u32`                 | yes      |         | Comparison samples per leg. Closest distances are refined between samples |
| `cola_burns`              | `ColaBurn[]`          | no       | `[]`    | Optional COLA avoidance burns to inject during validation        |
| `analytical_cola`         | `AvoidanceManeuver[]` | no       | `[]`    | Analytical COLA avoidance maneuvers for effectiveness comparison |
| `cola_target_distance_km` | `f64 \| null`         | no       | `null`  | Target COLA separation threshold (km) from ColaConfig            |

`TransferLeg` fields:

| Field             | Type              | Description                               |
| ----------------- | ----------------- | ----------------------------------------- |
| `chief_departure` | `StateVector`     | Chief ECI state when the transfer starts  |
| `transfer`        | `LambertTransfer` | Planned transfer (`plan.transfer` in WASM) |

When `transfer` is given, `report.transfer` says how close the deputy came to the perch in full physics. `status: "flown"` carries the planned and flown positions relative to the chief, and the position and velocity errors. `status: "not_flown"` means the planned arc drops below 100 km, and carries its lowest altitude. Leg results start from the planned perch and do not include the transfer error.

`ColaBurn` fields:

| Field         | Type        | Description                                    |
| ------------- | ----------- | ---------------------------------------------- |
| `leg_index`   | `usize`     | Index of the mission leg this burn applies to  |
| `elapsed_s`   | `f64`       | Time from leg departure to COLA burn (seconds) |
| `dv_ric_km_s` | `[R, I, C]` | Δv in RIC frame (km/s)                         |

When COLA burns were injected, `report.cola_effectiveness` is an array with these fields per entry. Without COLA burns the field is left out:

| Field                           | Type           | Description                                                      |
| ------------------------------- | -------------- | ---------------------------------------------------------------- |
| `leg_index`                     | `usize`        | Mission leg index                                                |
| `analytical_post_cola_poca_km`  | `f64 \| null`  | Analytical post-avoidance POCA (km), from `AvoidanceManeuver`    |
| `nyx_post_cola_min_distance_km` | `f64`          | Minimum chief-deputy distance in post-COLA segment from nyx (km) |
| `target_distance_km`            | `f64 \| null`  | Target separation threshold (km), from `ColaConfig`              |
| `threshold_met`                 | `bool \| null` | Whether nyx min distance meets the target (`null` if no target)  |

Response: `progress` (0 or more), then `validation_result`

### run_mc

Monte Carlo ensemble with nyx full-physics propagation. Background job (minutes to hours). Streams `progress` messages during execution.

| Field               | Type                      | Required | Default | Description                                                             |
| ------------------- | ------------------------- | -------- | ------- | ----------------------------------------------------------------------- |
| `type`              | `"run_mc"`                | yes      |         | Message discriminator                                                   |
| `request_id`        | `u64`                     | yes      |         | Client-assigned correlation ID                                          |
| `mission`           | `WaypointMission`         | yes      |         | Nominal mission plan (reference for dispersions)                        |
| `chief_eci`         | `StateVector`             | yes      |         | Chief ECI state at mission start                                        |
| `deputy_eci`        | `StateVector`             | yes      |         | Deputy ECI state at mission start                                       |
| `chief_config`      | `SpacecraftConfig`        | yes      |         | Chief spacecraft physical properties                                    |
| `deputy_config`     | `SpacecraftConfig`        | yes      |         | Deputy spacecraft physical properties                                   |
| `mission_config`    | `MissionConfig`           | yes      |         | Mission targeting configuration (its targeting settings drive closed-loop re-planning) |
| `propagator`        | `PropagatorChoice`        | yes      |         | `"j2"` or `{ "j2_drag": { "drag": { ... } } }` (externally-tagged enum) |
| `drag_config`       | `DragConfig`              | no       | `null`  | Replaces the drag rates inside a `j2_drag` propagator. Ignored with `"j2"` |
| `monte_carlo`       | `MonteCarloConfig`        | yes      |         | MC configuration (samples, dispersions, mode, seed, trajectory_steps)   |
| `covariance_report` | `MissionCovarianceReport` | no       | `null`  | Optional covariance predictions for cross-check                         |

`monte_carlo.dispersions` is used as sent. A `state`, `navigation`, `maneuver` or `spacecraft` entry that is missing or `null` is not dispersed, so `closed_loop` without `navigation` means perfect navigation. (The CLI fills missing entries from `navigation_accuracy` and `maneuver_uncertainty`; the server does not.)

Every sample flies chief and deputy in full physics. `monte_carlo.mode` decides which burns it flies:

- `open_loop`: the burns of `mission`, without corrections. The errors of every leg add up. Only this mode can be compared with `covariance_report`.
- `closed_loop`: re-plans at mission start and at every waypoint. The deputy gets its true relative state plus a new random error from `dispersions.navigation`, and computes the arrival burn and the burn to the next waypoint from it.

Assumptions of `closed_loop`:

- Navigation errors are independent between fixes and between RIC axes. Velocity is the rate in the rotating RIC frame, as in `NavigationAccuracy`.
- The orbit of the chief is known exactly.
- Re-plans use `propagator`, the waypoints and the flight times of `mission`. They do not know the dispersed spacecraft properties or the burn errors.
- There are no corrections between waypoints.
- If a re-plan finds no burn, the sample flies the nominal departure burn of that leg and has `converged: false`.

Response: `progress` (0 or more), then `monte_carlo_result`

### cancel

Cancel a background job. If that job is not running, for example because it has just finished, the server still replies with `cancelled`, and a job started by another request keeps running.

| Field        | Type       | Required | Description                    |
| ------------ | ---------- | -------- | ------------------------------ |
| `type`       | `"cancel"` | yes      | Message discriminator          |
| `request_id` | `u64`      | yes      | ID of the request to cancel    |

Response: `cancelled`

## Server Messages

The server emits 7 message types: `drag_result`, `validation_result`, `monte_carlo_result`, `progress`, `error`, `cancelled`, and `heartbeat`.

### drag_result

Extracted differential drag configuration. Response to `extract_drag`.

| Field        | Type            | Description                            |
| ------------ | --------------- | -------------------------------------- |
| `type`       | `"drag_result"` | Message discriminator                  |
| `request_id` | `u64`           | Correlation ID from the client request |
| `drag`       | `DragConfig`    | Mean rates and 8 harmonics, see below  |

`DragConfig` holds the rates of the relative orbital elements (1/s, normalized by the chief semi-major axis): `mean` over a revolution, and `harmonics` for the variation along the orbit. Entry `k` of `harmonics`, counted from 1, adds `cos * cos(k M) + sin * sin(k M)` with `M` the mean anomaly of the chief. `dex_dot` points to the perigee of the chief and `dey_dot` 90 degrees ahead of it. Pass the object on to planning and `run_mc` unchanged.

### validation_result

Full-physics validation report. Response to `validate`.

| Field        | Type                  | Description                                       |
| ------------ | --------------------- | ------------------------------------------------- |
| `type`       | `"validation_result"` | Message discriminator                             |
| `request_id` | `u64`                 | Correlation ID from the client request            |
| `report`     | `ValidationReport`    | Per-leg comparison and aggregate error statistics |

### monte_carlo_result

Monte Carlo ensemble report. Response to `run_mc`.

| Field        | Type                   | Description                                |
| ------------ | ---------------------- | ------------------------------------------ |
| `type`       | `"monte_carlo_result"` | Message discriminator                      |
| `request_id` | `u64`                  | Correlation ID from the client request     |
| `report`     | `MonteCarloReport`     | Ensemble statistics and per-sample results |

### progress

Streamed during long-running operations (`validate`, `run_mc`), at most ten times per second. Each message is the latest state, so a slow connection skips intermediate ones.

`fraction` is the simulated flight time of both spacecraft divided by the total for the run. It never decreases. Evaluating the flown path comes after the last step, and a run can end below 1.0 when a part is not flown, so wait for the result message to know that the job has ended.

| Field        | Type                | Description                                                 |
| ------------ | ------------------- | ----------------------------------------------------------- |
| `type`       | `"progress"`        | Message discriminator                                       |
| `request_id` | `u64`               | Correlation ID of the operation in progress                 |
| `phase`      | `string`            | `"validate"` or `"mc"`                                      |
| `detail`     | `string`            | Human-readable status (e.g., `"Flying leg 2 of 3"`)         |
| `fraction`   | `number`            | Completion fraction, 0.0 to 1.0                             |

### error

Error response for any operation.

| Field        | Type                | Description                                                              |
| ------------ | ------------------- | ------------------------------------------------------------------------ |
| `type`       | `"error"`           | Message discriminator                                                    |
| `request_id` | `u64` or omitted    | Correlation ID (omitted for connection-level errors like malformed JSON) |
| `code`       | `string`            | Machine-readable error code (see below)                                  |
| `message`    | `string`            | Human-readable error message                                             |
| `detail`     | `object` or omitted | Diagnostic fields, only sent with `invalid_input`                        |

### cancelled

Final response to a request whose job was cancelled, or replaced by a new one. The computation has stopped when this is sent.

| Field        | Type          | Description                               |
| ------------ | ------------- | ----------------------------------------- |
| `type`       | `"cancelled"` | Message discriminator                     |
| `request_id` | `u64`         | The request that was cancelled            |

### heartbeat

Sent every 30 seconds while a background job is running. The counter resets to 0 when a job finishes, but not when one is cancelled or replaced.

| Field  | Type          | Description                                   |
| ------ | ------------- | --------------------------------------------- |
| `type` | `"heartbeat"` | Message discriminator                         |
| `seq`  | `u64`         | Monotonic counter (increments each heartbeat) |

## Error Codes

All error codes are lowercase `snake_case` strings.

| Code                | Description                                       |
| ------------------- | ------------------------------------------------- |
| `nyx_bridge_error`  | Nyx bridge error (almanac, dynamics, propagation) |
| `validation_error`  | Full-physics validation error                     |
| `monte_carlo_error` | Monte Carlo execution error                       |
| `invalid_input`     | Malformed JSON, missing fields, bad values        |
| `cancelled`         | Reserved. Cancellation is reported by a `cancelled` message, not an `error` |
| `internal_error`    | The computation crashed (a bug in the server)     |

`invalid_input` covers every message the server cannot read, including a missing field or an unknown `type`. These errors have no `request_id`, even if the message contained one, and always carry this `detail`:

```json
{
  "reason": "malformed_json",
  "detail": "missing field `chief_eci`"
}
```

The other errors carry the `request_id` of the job that failed and no `detail`.

## Background Job Behavior

- Every request except `cancel` is a background job (`extract_drag`, `validate`, `run_mc`).
- Only one background job runs at a time per connection.
- Every background request gets exactly one final response: its result, `error` or `cancelled`. Nothing is sent for it afterwards.
- Sending a new background request cancels the active job. The server answers the replaced request with `cancelled` and then starts the new job.
- Cancellation is cooperative. The computation checks for it after every propagation step, so it stops within a fraction of a second while it is flying, and `cancelled` is sent once it has stopped.
- `heartbeat` messages are sent every 30 seconds during background jobs to keep the connection alive through proxies.
- When the connection closes, any active background job is cancelled.

## Typical Flows

### Far-Field Mission

The browser handles all analytical operations via WASM. The server is called only for nyx-dependent steps.

```
Browser (WASM)                              Server
──────────────                              ──────
classify_separation() → far_field
compute_transfer_with_enrichment() (μs)
                                            extract_drag → drag_result (~3s)
plan_waypoint_mission()
compute_safety_analysis()
compute_mission_covariance()
compute_mission_eclipse()
  ... user iterates waypoints ...
                                            validate → progress* + validation_result
                                            run_mc → progress* + monte_carlo_result
```

### Proximity Mission

```
Browser (WASM)                              Server
──────────────                              ──────
classify_separation() → proximity
                                            extract_drag → drag_result (~3s)
plan_waypoint_mission()
compute_safety_analysis()
  ... user iterates waypoints ...
                                            validate → progress* + validation_result
                                            run_mc → progress* + monte_carlo_result
```

## Examples

### extract_drag

Request:

```json
{
  "type": "extract_drag",
  "request_id": 2,
  "chief_eci": {
    "epoch": "2024-01-01T00:00:00 UTC",
    "position_eci_km": [5876.261, 3392.661, 0.0],
    "velocity_eci_km_s": [-2.380512, 4.123167, 6.006917]
  },
  "chief_config": {
    "dry_mass_kg": 500.0,
    "drag_area_m2": 1.0,
    "coeff_drag": 2.2,
    "srp_area_m2": 1.0,
    "coeff_reflectivity": 1.5
  },
  "deputy_config": {
    "dry_mass_kg": 12.0,
    "drag_area_m2": 0.06,
    "coeff_drag": 2.2,
    "srp_area_m2": 0.06,
    "coeff_reflectivity": 1.5
  }
}
```

Response:

```json
{
  "type": "drag_result",
  "request_id": 2,
  "drag": {
    "mean": {
      "da_dot": -1.23e-10, "dlambda_dot": 1.2e-15, "dex_dot": -8.49e-12,
      "dey_dot": 9.89e-13, "dix_dot": -1.5e-12, "diy_dot": 2.1e-13
    },
    "harmonics": [
      {
        "cos": {
          "da_dot": -8.1e-12, "dlambda_dot": 3.4e-13, "dex_dot": -1.22e-10,
          "dey_dot": 1.1e-12, "dix_dot": -4.2e-13, "diy_dot": 1.9e-13
        },
        "sin": {
          "da_dot": 9.0e-13, "dlambda_dot": -2.2e-13, "dex_dot": 1.3e-12,
          "dey_dot": -1.21e-10, "dix_dot": 2.0e-13, "diy_dot": 3.1e-13
        }
      }
    ]
  }
}
```

### validate (with progress)

Request:

```json
{
  "type": "validate",
  "request_id": 3,
  "mission": { "...": "WaypointMission" },
  "chief_eci": { "...": "StateVector" },
  "deputy_eci": { "...": "StateVector" },
  "chief_config": { "...": "SpacecraftConfig" },
  "deputy_config": { "...": "SpacecraftConfig" },
  "propagator": "j2",
  "samples_per_leg": 50,
  "cola_burns": [],
  "analytical_cola": [],
  "cola_target_distance_km": null
}
```

Response stream:

```json
{"type": "progress", "request_id": 3, "phase": "validate", "detail": "Flying leg 1 of 3", "fraction": 0.04}
{"type": "progress", "request_id": 3, "phase": "validate", "detail": "Flying leg 2 of 3", "fraction": 0.51}
{"type": "heartbeat", "seq": 1}
{"type": "progress", "request_id": 3, "phase": "validate", "detail": "Flying leg 3 of 3", "fraction": 0.98}
{"type": "validation_result", "request_id": 3, "report": { "...": "ValidationReport" }}
```

### cancel

Request:

```json
{
  "type": "cancel",
  "request_id": 3
}
```

Response:

```json
{
  "type": "cancelled",
  "request_id": 3
}
```

### error

Malformed JSON (no `request_id` available):

```json
{
  "type": "error",
  "code": "invalid_input",
  "message": "Malformed JSON: missing field `type` at line 1 column 2",
  "detail": {
    "reason": "malformed_json",
    "detail": "missing field `type` at line 1 column 2"
  }
}
```

### progress + heartbeat

During a long validation or MC run, the client may see interleaved progress and heartbeat messages:

```json
{"type": "progress", "request_id": 3, "phase": "validate", "detail": "Flying leg 1 of 3", "fraction": 0.04}
{"type": "progress", "request_id": 3, "phase": "validate", "detail": "Flying leg 2 of 3", "fraction": 0.51}
{"type": "heartbeat", "seq": 1}
{"type": "heartbeat", "seq": 2}
{"type": "progress", "request_id": 3, "phase": "validate", "detail": "Flying leg 3 of 3", "fraction": 0.98}
{"type": "validation_result", "request_id": 3, "report": { "...": "..." }}
```
