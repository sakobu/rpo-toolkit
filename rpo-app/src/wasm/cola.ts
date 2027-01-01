import type { Result } from '@railway-ts/pipelines/result';

import type {
  ClosestApproach,
  ColaAssessment,
  ColaConfig,
  PropagatorChoice,
  WasmError,
  WaypointMission,
} from 'rpo-wasm';
import { assess_cola } from 'rpo-wasm';

import { callWasm } from './error';

export type AvoidanceInput = {
  mission: WaypointMission;
  poca: readonly (readonly ClosestApproach[])[];
  propagator: PropagatorChoice;
  config: ColaConfig;
};

export function assessAvoidance({
  mission,
  poca,
  propagator,
  config,
}: AvoidanceInput): Result<ColaAssessment, WasmError> {
  return callWasm(() => assess_cola(mission, poca, propagator, config));
}
