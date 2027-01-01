import type { Result } from '@railway-ts/pipelines/result';

import type { MissionEclipseData, PropagatorChoice, WasmError, WaypointMission } from 'rpo-wasm';
import { compute_mission_eclipse } from 'rpo-wasm';

import { callWasm } from './error';

export function computeMissionEclipse(
  mission: WaypointMission,
  propagator: PropagatorChoice,
): Result<MissionEclipseData, WasmError> {
  return callWasm(() => compute_mission_eclipse(mission, propagator));
}
