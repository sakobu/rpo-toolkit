import { pipe } from '@railway-ts/pipelines/composition';
import { flatMapWith, mapWith, type Result } from '@railway-ts/pipelines/result';

import type {
  DepartureState,
  MissionConfig,
  PropagatorChoice,
  SafetyAnalysis,
  WasmError,
  WaypointInput,
  WaypointMission,
} from 'rpo-wasm';
import { compute_safety_analysis, plan_waypoint_mission } from 'rpo-wasm';

import { callWasm } from './error';

export type PlanMissionInput = {
  departure: DepartureState;
  waypoints: readonly WaypointInput[];
  config: MissionConfig;
  propagator: PropagatorChoice;
};

export type PlanMissionResult = {
  mission: WaypointMission;
  safety: SafetyAnalysis;
};

/**
 * Target every waypoint leg, then run the closest-approach, free-drift and
 * avoidance analysis on the result. Both calls are analytical and take a few
 * milliseconds, so this is safe to run on every edit.
 */
export function planMission({
  departure,
  waypoints,
  config,
  propagator,
}: PlanMissionInput): Result<PlanMissionResult, WasmError> {
  return pipe(
    callWasm(() => plan_waypoint_mission(departure, waypoints, config, propagator)),
    flatMapWith((mission: WaypointMission) =>
      pipe(
        callWasm(() => compute_safety_analysis(mission, config.safety, undefined, propagator)),
        mapWith((safety: SafetyAnalysis) => ({ mission, safety })),
      ),
    ),
  );
}
