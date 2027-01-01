import type { Result } from '@railway-ts/pipelines/result';

import type {
  PropagatorChoice,
  SafetyRequirements,
  TransitSafetyResult,
  WasmError,
  WaypointMission,
} from 'rpo-wasm';
import { compute_transit_safety } from 'rpo-wasm';

import { callWasm } from './error';

export function assessTransitSafety(
  mission: WaypointMission,
  requirements: SafetyRequirements,
  propagator: PropagatorChoice,
): Result<TransitSafetyResult, WasmError> {
  return callWasm(() => compute_transit_safety(mission, requirements, propagator));
}
