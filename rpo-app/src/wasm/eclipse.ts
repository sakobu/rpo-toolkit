import type { Result } from '@railway-ts/pipelines/result';

import type { MissionEclipseData, WasmError, WaypointMission } from 'rpo-wasm';
import { compute_mission_eclipse } from 'rpo-wasm';

import { callWasm } from './error';

export function computeMissionEclipse(
  mission: WaypointMission,
): Result<MissionEclipseData, WasmError> {
  return callWasm(() => compute_mission_eclipse(mission));
}
