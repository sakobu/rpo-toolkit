import { pipe } from '@railway-ts/pipelines/composition';
import { flatMapWith, mapWith, type Result } from '@railway-ts/pipelines/result';

import type {
  ColaConfig,
  DepartureState,
  MissionConfig,
  PropagatedState,
  PropagatorChoice,
  SafetyAnalysis,
  TransferResult,
  WasmError,
  WaypointInput,
  WaypointMission,
} from 'rpo-wasm';
import {
  compute_safety_analysis,
  get_mission_state_at_time,
  plan_total_dv,
  plan_waypoint_mission,
} from 'rpo-wasm';

import { callWasm } from './error';

export type PlanMissionInput = {
  departure: DepartureState;
  waypoints: readonly WaypointInput[];
  config: MissionConfig;
  /// What a COLA on a leg that passes too close would have to achieve.
  cola: ColaConfig;
  propagator: PropagatorChoice;
};

export type PlanMissionResult = {
  mission: WaypointMission;
  safety: SafetyAnalysis;
};

/**
 * Target every waypoint leg, then run the closest-approach, free-drift and
 * COLA analysis on the result. Both calls are analytical. A few waypoints take
 * some milliseconds with given TOFs and about 0.1 s with auto TOFs, so this can run
 * on every edit.
 */
export function planMission({
  departure,
  waypoints,
  config,
  cola,
  propagator,
}: PlanMissionInput): Result<PlanMissionResult, WasmError> {
  return pipe(
    callWasm(() => plan_waypoint_mission(departure, waypoints, config, propagator)),
    flatMapWith((mission: WaypointMission) =>
      pipe(
        callWasm(() => compute_safety_analysis(mission, config, cola, propagator)),
        mapWith((safety: SafetyAnalysis) => ({ mission, safety })),
      ),
    ),
  );
}

/// Delta-v of a transfer and the mission that starts where it ends (km/s). Less
/// than the two added up, because the transfer arrives with the first burn.
export function planTotalDvKmS(
  transfer: TransferResult,
  mission: WaypointMission,
): Result<number, WasmError> {
  return callWasm(() => plan_total_dv(transfer, mission));
}

/// Exact state at a time into the mission. `undefined` outside the mission.
export function missionStateAt(
  mission: WaypointMission,
  elapsedS: number,
  propagator: PropagatorChoice,
): Result<PropagatedState | undefined, WasmError> {
  return callWasm(() => get_mission_state_at_time(mission, elapsedS, propagator));
}
