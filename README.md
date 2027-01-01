# RPO Toolkit

RPO Toolkit is a paper-traceable implementation of spacecraft rendezvous and proximity-operations mission design in Rust. Every algorithm — quasi-nonsingular ROE, J2 and differential-drag analytical propagation, e/i-separation passive safety, null-space-projected formation design, closest approach — cites its source equation (Koenig 2017, D'Amico 2010, Meeus) and is validated against nyx-space full-physics propagation to the meter.

The workspace is split into two engines: a fast, browser-deployable analytical core (MIT/Apache) and a full-physics numerical engine (AGPL, via nyx-space) for drag extraction, validation, and Monte Carlo. The same mission designer that plans a formation in a browser tab runs Monte Carlo on a server.

## Who this is for

- **Formation-flying and proximity-ops researchers** — paper-traceable implementations of quasi-nonsingular ROE methods (Koenig 2017, D'Amico 2010) with equation-level provenance and full-physics validation.
- **Rust and frontend engineers building interactive mission-design tools** — millisecond analytical planning in the browser via WASM and full-physics Monte Carlo on the server, both from the same code.

This is a **ground-based mission-design assistant for human analysts** — interactive, advisory, dual-plan — not an autonomous flight-software stack. See _Formation Design_ below for the distinction.

## Architecture

The crate boundary enforces at compile time that the WASM binary never links AGPL code.

```
rpo-core (MIT/Apache-2.0)  <--  rpo-wasm (MIT/Apache-2.0)
     ^
rpo-nyx (AGPL-3.0)  <--  rpo-cli (AGPL-3.0)
                    <--  rpo-api (AGPL-3.0)
```

|                   | Analytical Engine (rpo-core)                            | Numerical Engine (rpo-nyx)                 |
| ----------------- | ------------------------------------------------------- | ------------------------------------------ |
| **Crates**        | rpo-core, rpo-wasm                                      | rpo-nyx, rpo-cli, rpo-api                  |
| **License**       | MIT OR Apache-2.0                                       | AGPL-3.0-or-later (nyx-space)              |
| **WASM**          | Yes (`wasm32-unknown-unknown`)                          | No (requires nyx/anise/rayon)              |
| **Speed**         | Microseconds to milliseconds                            | Seconds to minutes                         |
| **Perturbations** | J2 + differential drag, varying along the orbit         | Full: gravity field, drag, SRP, 3rd-body   |
| **Use cases**     | Lambert transfers, formation design, targeting, covariance, interactive UI | Drag extraction, validation, Monte Carlo |
| **Valid regime**  | Relative motion: delta-r/r < 0.5%                       | Any separation                             |

## Quick Start

**Prerequisites:** Rust `1.90.0` (pinned via `rust-toolchain.toml`, edition 2024). For the WASM crate, install `wasm-pack` with `cargo +stable install wasm-pack --locked`; it needs a newer compiler than the pinned one.

```bash
cargo build                     # build workspace
cargo test                      # run all tests
```

Run an example mission (CLI):

```bash
cargo run -p rpo-cli -- mission --input examples/mission.json
cargo run -p rpo-cli -- validate --input examples/validate.json --auto-drag   # full-physics validation
cargo run -p rpo-cli -- mc --input examples/mc.json --auto-drag               # Monte Carlo ensemble
```

Build the WASM module with TypeScript definitions:

```bash
wasm-pack build rpo-wasm --target web
```

See [CLI Reference](docs/CLI.md) for all commands and flags.

## Run the app

The mission planner is a React and React Three Fiber app (`rpo-app`) with an interactive 3D view, backed by a WebSocket server (`rpo-api`). On first start the server downloads about 50 MB of orbital data and caches it. Waypoint planning runs in the browser; drag estimation, validation and Monte Carlo need the server.

### For development

You need Node 22 (see `rpo-app/.nvmrc`), Rust through [rustup](https://rustup.rs), and `wasm-pack`:

```bash
cargo +stable install wasm-pack --locked
```

Then, from the repository root:

```bash
cd rpo-app
npm run dev:all
```

This builds the WASM package, installs the npm dependencies if `node_modules` is missing, builds the server if its Rust sources changed, and starts the server and Vite together. The first run compiles everything, so it takes several minutes. Open the address Vite prints, normally <http://localhost:5173>. `Ctrl+C` stops both.

Changes in `rpo-app/src` show up immediately. After changing a Rust crate, restart the command. After pulling changes to `package-lock.json`, run `npm ci`.

### With Docker

To try the app or deploy it, without installing Rust or Node:

```bash
docker compose up --build
```

Then open <http://localhost:3001>. The orbital data is kept in a volume, so only the first start downloads it. Every code change needs a rebuild. This uses the same port as the development server, so run one or the other.

### Load a scenario

Open one of the demo missions on the Setup screen. They are complete plans, checked in full physics by `rpo-nyx/tests/demo_missions.rs`, and the CLI reads the same files from `rpo-app/public/missions`:

| Mission | Shows |
|---|---|
| Rendezvous | Far-field transfer and approach that passes every check |
| Keep-out sphere violation | A trajectory that enters the keep-out sphere between two waypoints, and two ways to clear it |
| Differential drag | A servicer next to a CubeSat, where a J2 plan misses by 1 km and a J2 + drag plan by less than 5 m |
| D'Amico, Table 2.4 | The three formations of the thesis on its reference orbit, with the PRISMA spacecraft |

Or upload a chief and a deputy state from `rpo-app/public/samples`:

| Chief            | Deputy                   | What it shows                                                    |
| ---------------- | ------------------------ | ---------------------------------------------------------------- |
| `chief.json`     | `deputy-proximity.json`  | 5 km apart, goes straight to waypoint planning                   |
| `chief.json`     | `deputy-far-field.json`  | 1,790 km apart, needs a Lambert transfer first                   |
| `chief.json`     | `deputy-borderline.json` | Just under the proximity threshold, shows the borderline warning |
| `bad-chief.json` | any of the above         | Epochs do not match, shows the error and blocks the next step    |

## Mission Pipeline

```mermaid
flowchart TD
    A["Configure spacecraft\n(chief + deputy)"] --> B["Upload ECI\nstate vectors"]
    B --> C{"Auto-classify\n(microseconds)"}
    C -- "Far-field\n(delta-r/r >= 0.005)" --> D["Lambert transfer\n+ perch handoff\n(milliseconds)"]
    C -- "Proximity\n(delta-r/r < 0.005)" --> E2["Drag estimation\nfrom current states\n(~3 s, async)"]
    D -- "iterate" --> D
    D -- "lock in" --> E1["Drag estimation\nfrom perch states\n(~3 s, async)"]
    E1 --> S["Formation safety\nrequirements\n(optional)"]
    E2 --> S
    S --> F["Waypoint planning\nformation design . safety . POCA . COLA . free-drift . covariance + mahalanobis . eclipse\n(milliseconds)"]
    F -- "iterate" --> F
    F --> G["Validate\nnyx full-physics\n(seconds)"]
    G -- "adjust" --> F
    G --> H["Monte Carlo\nensemble analysis\n(minutes)"]
```

| Step                         | Function                                                                               | Engine     | Speed        |
| ---------------------------- | -------------------------------------------------------------------------------------- | ---------- | ------------ |
| Classify separation          | `classify_separation()`                                                                | Analytical | microseconds |
| Lambert transfer (two-body)  | `solve_lambert()`                                                                      | Analytical | microseconds |
| Transfer to perch (J2)       | `compute_transfer()`                                                                   | Numerical  | milliseconds |
| Drag estimation              | `extract_drag_rates()`                                                                 | nyx-space  | ~3 s         |
| Waypoint targeting + eclipse | `plan_waypoint_mission()`                                                              | Analytical | milliseconds |
| Formation design             | `suggest_enrichment_from_parts()`, `enrich_waypoint()`, `accept_waypoint_enrichment()` | Analytical | microseconds |
| Safety analysis              | `assess_safety()`                                                                      | Analytical | microseconds |
| Free-drift abort analysis    | `compute_free_drift_analysis()`                                                        | Analytical | microseconds |
| Closest approach (POCA)      | `compute_poca_analysis()`                                                              | Analytical | microseconds |
| Collision avoidance          | `assess_cola()`                                                                        | Analytical | milliseconds |
| Covariance + Mahalanobis     | `propagate_mission_covariance()`                                                       | Analytical | milliseconds |
| Full-physics validation      | `validate_mission_nyx()`                                                               | nyx-space  | seconds      |
| Monte Carlo ensemble         | `run_monte_carlo()`                                                                    | nyx-space  | minutes      |

## Formation Design

What this tool _is_, in one contrast:

```
PRISMA FSW     : sensor → classify → compute correction → execute maneuver
                 (autonomous, closed-loop, onboard)

RPO Toolkit    : compute baseline + enriched plans → present both →
                 analyst decides → replan
                 (advisory, human-in-the-loop, ground)
```

The toolkit implements the quasi-nonsingular ROE formation-design vocabulary from D'Amico 2010 as an advisory layer with accept/dismiss affordance. Short maneuver legs naturally produce poor intermediate e/i geometry even when 3D keep-out is fully satisfied, so the tool enforces what must not be violated (keep-out distance, checked along the whole path, not only at samples) and evaluates what requires analyst judgment (passive safety, advisory cards with explicit opt-in).

See [docs/formation-design.md](docs/formation-design.md) for the primitives (e/i separation, null-space waypoint enrichment, perch enrichment, transit monitoring, free-drift abort) and their equation-to-function mapping.

## Performance

Analytical engine benchmarks (x86-64 cloud VM, single core, `cargo bench -p rpo-core`):

| Operation                 | Time    | Notes                                        |
| ------------------------- | ------- | -------------------------------------------- |
| `analyze_safety`          | 44 ns   | passive safety analysis                      |
| `roe_to_ric`              | 0.78 us | ROE -> RIC through both spacecraft states    |
| `propagate_j2_drag_stm`   | 1.3 us  | J2+drag propagation (1 orbit)                |
| `classify_separation`     | 2.0 us  | ECI -> mean elements -> ROE -> classify      |
| `find_closest_approaches` | 451 us  | all closest points, ends included (1 leg)    |
| `solve_leg`               | 285 us  | Newton-Raphson dv targeting (1 leg)          |
| `plan_waypoint_mission`   | 2.2 ms  | full 2-waypoint mission plan (incl. eclipse) |
| `assess_cola`             | 8.8 ms  | COLA assessment (2-leg mission)              |

Full benchmark suite (component conversions, intermediate eclipse stages, free-drift, etc.) runs via `cargo bench -p rpo-core`; Criterion HTML reports land in `target/criterion/`.

## Validated Accuracy

Validated against nyx-space full-physics propagation — J2 harmonics, US Std Atm 1976 drag, SRP with conical eclipses, Sun/Moon third-body perturbations — for LEO orbits (~400 km altitude, ~51.6° inclination, ISS-class) with ~300 m formation separations.

The table below shows **actual observed errors** from running the bundled validation example — reproducible with one command:

```bash
cargo run -p rpo-cli -- validate --input examples/validate.json              # J2
cargo run -p rpo-cli -- validate --input examples/validate.json --auto-drag  # J2 + drag
```

| Scenario                                      | Max        | Mean   | RMS  |
| --------------------------------------------- | ---------- | ------ | ---- |
| J2, 3 legs, ~4.5 orbits (no drag)             | 113 m      | 37 m   | 51 m |
| J2 + drag, 3 legs (auto-drag)                 | **0.9 m**  | 0.3 m  | 0.5 m |
| J2, same legs, same spacecraft on both sides  | **0.3 m**  | 0.1 m  | 0.2 m |
| Eclipse Sun direction (Meeus vs ANISE DE440s) | **0.005°** | 0.005° | —    |
| Eclipse entry/exit timing                     | **0.08 s** | 0.08 s | —    |

Velocity error stays under 20 mm/s (no drag) and 0.2 mm/s (auto-drag) across the same run. The no-drag error is the differential drag that model leaves out: the two example spacecraft have different ballistic coefficients. With the same spacecraft on both sides the maximum is 0.3 m, so about 0.5 m of the auto-drag error comes from the drag model. The drag rates are fitted to nyx and repeat every orbit, so the error grows as the orbit decays: about 5 m after a day at 400 km, and about 100 m after a day at 300 km. This is agreement with the reference atmosphere, not with the real density of a given day.

Regression tests enforce pass/fail gates with margin over observed errors, and J2 propagation is checked against numerical J2 propagation for the three test orbits in Koenig et al. (2017), Table 2. See [docs/validation.md](docs/validation.md) for the exact constants and test names.

Farther apart the error grows with the separation. Two identical spacecraft 34 km apart on the same orbit drift 0.2 to 1.2 m per orbit from the plan in full physics.

**Outside this regime:** GEO, HEO, highly eccentric orbits, and formations with `δr/r > 0.5%` are not currently validated against full physics. `δr/r` compares the orbits (semi-major axis, eccentricity, inclination), so it does not limit the distance along-track.

## Library Usage

### Rust

For the full pipeline (classify -> Lambert -> waypoints -> covariance -> eclipse), use `rpo_nyx::pipeline::execute_mission()`. For WASM/browser contexts, the analytical Lambert solver lives in `rpo_core::propagation::lambert` and `rpo_core::pipeline::compute_transfer_with_enrichment()`; pair it with `rpo_core::pipeline::execute_mission_from_transfer()` for end-to-end browser-side planning. The sketch below shows the lower-level waypoint planning API (analytical only, no nyx dependency); `examples/mission.json` is a complete runnable scenario driven via `rpo-cli`.

```rust
use rpo_core::prelude::*;
use rpo_core::elements::{compute_roe, state_to_mean};
use rpo_core::mission::ProximityConfig;
use nalgebra::Vector3;

// chief, deputy: ECI StateVector values from your scenario
// (see examples/mission.json for a ~300 m formation at ISS altitude)

let phase = classify_separation(&chief, &deputy, &ProximityConfig::default())?;
let chief_mean = state_to_mean(&chief)?;
let departure = DepartureState {
    roe: compute_roe(&chief_mean, &state_to_mean(&deputy)?)?,
    chief: chief_mean,
    epoch: chief.epoch,
};
let waypoints = vec![Waypoint {
    position_ric_km: Vector3::new(0.0, 0.5, 0.0),
    velocity_ric_km_s: Some(Vector3::zeros()),
    tof_s: Some(4200.0),
}];
let mission = plan_waypoint_mission(
    &departure, &waypoints, &MissionConfig::default(), &PropagationModel::J2Stm,
)?;
println!("Phase: {phase:?}  dv: {:.3} m/s  legs: {}",
    mission.total_dv_km_s * 1000.0, mission.legs.len());
```

### TypeScript (WASM)

The `rpo-wasm` crate compiles to WebAssembly with auto-generated TypeScript definitions via `tsify-next`. Build with `wasm-pack build rpo-wasm --target web`, then import:

```typescript
import init, {
  classify_separation,
  compute_transfer_with_enrichment,
  plan_waypoint_mission,
  compute_safety_analysis,
} from "rpo-wasm";

await init();

// Classify — far-field or proximity?
const phase = classify_separation(chief, deputy, { roe_threshold: 0.005 });
if (!("proximity" in phase)) {
  // Far-field: solve the transfer locally (milliseconds, no server round-trip),
  // then resume from the perch state.
  const { transfer } = compute_transfer_with_enrichment(transferInput, null);
  // ... use `transfer` as the departure for the proximity-ops loop below.
}

// Plan — a 2-waypoint approach in milliseconds
const mission = plan_waypoint_mission(
  departure,
  [
    { position_ric_km: [0, 0.5, 0], velocity_ric_km_s: null, tof_s: 4200 },
    { position_ric_km: [0, 0.1, 0], velocity_ric_km_s: [0, 0, 0], tof_s: 4200 },
  ],
  {}, // MissionConfig — all fields optional
  "j2", // PropagatorChoice
);

// Safety — e/i passive safety + keep-out
const safety = compute_safety_analysis(
  mission,
  { min_distance_3d_km: 0.05, min_ei_separation_km: 0.2 },
  null,
  "j2",
);

// Everything above runs in about 10 ms in the browser. See docs/WASM.md for POCA,
// COLA, covariance, eclipse, formation enrichment, and the full API.
```

All input/output types have full TypeScript definitions. See [docs/WASM.md](docs/WASM.md) for the complete API reference.

## Documentation

- [CLI Reference](docs/CLI.md) -- all commands, flags, input formats
- [API Reference](docs/API.md) -- WebSocket protocol, message types, error codes
- [WASM Reference](docs/WASM.md) -- WASM bindings, TypeScript API, browser usage
- [Formation Design](docs/formation-design.md) -- D'Amico primitive-to-equation mapping
- [Validation](docs/validation.md) -- test-suite gates, J2 STM accuracy on the Koenig test orbits
- [Input Schema](docs/schema/pipeline-input.schema.json) -- shared JSON schema for `PipelineInput`

The CLI provides batch execution and shell-composable plumbing for scripting. The WebSocket API is a stateless backend for the 3 nyx-dependent operations (drag extraction, validation, Monte Carlo) with progress streaming. The WASM crate exposes the full analytical engine to the browser with auto-generated TypeScript definitions.

## Testing

The slow tests, most of them full-physics, are `#[ignore]` by default and run in their own CI job. Running `validate`, `mc`, or `cargo test -- --ignored` downloads ~50 MB of ANISE kernels (DE440s, PCK) on first use and caches them. Analytical-only operations (`mission` without `--auto-drag`, all WASM functions) have no external dependencies.

```bash
cargo test                      # full suite (5 crates)
cargo test -- --ignored         # slow and full-physics tests
cargo test -p rpo-core          # analytical engine only
cargo bench -p rpo-core         # criterion benchmarks
cargo clippy --workspace -- -D warnings   # lint (pedantic)
```

## References

- **Koenig, Guffanti, D'Amico** -- "New State Transition Matrices for Spacecraft Relative Motion in Perturbed Orbits" ([PDF](docs/references/Koenig_Guffanti_Damico.pdf)), JGCD 2017. J2/drag STMs, ROE definitions, perturbation parameters.
- **D'Amico** -- "Autonomous Formation Flying in Low Earth Orbit" ([PDF](docs/references/Damico_PhD.pdf)), PhD thesis, TU Delft 2010. QNS ROE, e/i separation, formation design, collision avoidance.
- **Izzo** -- "Revisiting Lambert's Problem" ([PDF](docs/references/Izzo.pdf)), _Celestial Mechanics and Dynamical Astronomy_ 121.1:1-15, 2015. In-tree Izzo Lambert solver: Lancaster-Blanchard time-of-flight, Householder iteration, multi-revolution branches.
- **Brouwer** -- "Solution of the Problem of Artificial Satellite Theory Without Drag" ([PDF](docs/references/Brouwer1959_AJ_ArtificialSatelliteTheoryWithoutDrag.pdf)), _The Astronomical Journal_ 64, No. 1274, 1959. Mean elements from osculating ones: short-period J2 terms, `rpo-core/src/elements/mean_osculating.rs`.
- **Meeus** -- _Astronomical Algorithms_, 2nd ed. Sun/Moon ephemeris, eclipse geometry.
- **Brent** -- _Algorithms for Minimization without Derivatives_, 1973. Golden-section search for closest distances.

Every module traces to specific equations in these papers; see inline doc-comments for mappings.

## Status & Roadmap

Solo-authored, actively developed, research-grade Rust. Not on `crates.io` — build from source at the workspace root. See _Validated Accuracy_ above for the regime in which numerical results are backed by full-physics tests; GEO, HEO, and larger separations are not validated.

**In progress / next:**

1. **Drag-aware formation design** — drag-rate feedback into waypoint null-space enrichment so drift compensation happens upstream of the analyst advisory rather than as a post-hoc warning.
2. **Attitude timeline** — pointing over the mission, including slews and turning to the burn direction.
3. **Finite burns** — burns with duration, for maneuvers that cannot be treated as impulsive.

## Contact & Citation

Bug reports and questions: [GitHub issues](https://github.com/sakobu/rpo-toolkit/issues).

If you use RPO Toolkit in research, please cite:

```bibtex
@software{melkonian_rpo_toolkit,
  author = {Melkonian, Sarkis},
  title  = {RPO Toolkit: A Paper-Traceable Implementation of Spacecraft
            Rendezvous and Proximity-Operations Mission Design in Rust},
  year   = {2026},
  url    = {https://github.com/sakobu/rpo-toolkit}
}
```

## License

- **rpo-core**, **rpo-wasm** -- MIT OR Apache-2.0
- **rpo-nyx**, **rpo-cli**, **rpo-api** -- AGPL-3.0-or-later (required by nyx-space)

Sarkis Melkonian
