import { flatMap, type Result } from '@railway-ts/pipelines/result';

import type {
  ManeuverUncertainty,
  MissionCovarianceReport,
  NavigationAccuracy,
  PropagatorChoice,
  StateVector,
  WasmError,
  WaypointMission,
} from 'rpo-wasm';
import { compute_mission_covariance } from 'rpo-wasm';

import { stateToMean } from './elements';
import { callWasm } from './error';

export type MissionCovarianceInput = {
  mission: WaypointMission;
  chief: StateVector;
  navigation: NavigationAccuracy;
  maneuver: ManeuverUncertainty;
  propagator: PropagatorChoice;
};

export function computeMissionCovariance({
  mission,
  chief,
  navigation,
  maneuver,
  propagator,
}: MissionCovarianceInput): Result<MissionCovarianceReport, WasmError> {
  return flatMap(stateToMean(chief), (chiefMean) =>
    callWasm(() =>
      compute_mission_covariance(mission, chiefMean, navigation, maneuver, propagator),
    ),
  );
}
