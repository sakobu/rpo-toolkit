import * as S from '@railway-ts/pipelines/schema';

import type { SafetyConfig, WaypointInput } from 'rpo-wasm';

export const ARRIVAL_VALUES = ['transit', 'hold'] as const;
export type ArrivalMode = (typeof ARRIVAL_VALUES)[number];

export const ARRIVAL_LABELS: Record<ArrivalMode, string> = {
  transit: 'Transit',
  hold: 'Hold',
};

export const ARRIVAL_HINTS: Record<ArrivalMode, string> = {
  transit: 'arrive with the cheapest velocity for this position',
  hold: 'arrive with zero relative velocity',
};

export type WaypointDraft = {
  id: number;
  position_ric_km: [number, number, number];
  arrival: ArrivalMode;
  // `null` lets the engine optimize the time of flight.
  tof_s: number | null;
};

export type WaypointPatch = Partial<Omit<WaypointDraft, 'id'>>;

export const RIC_AXIS_LABELS = ['R', 'I', 'C'] as const;

/// Typo guard, matching the top of the proximity grid scale ladder. Whether a
/// waypoint is inside the linear regime depends on the orbit and is reported
/// separately as an advisory.
export const WAYPOINT_POSITION_MAX_KM = 500;

export const WAYPOINT_TOF_MIN_MIN = 1;
export const WAYPOINT_TOF_MAX_MIN = 48 * 60;
/// Seed for a fixed time of flight when there is no solved leg to copy from.
export const WAYPOINT_TOF_DEFAULT_S = 45 * 60;

export const SAFETY_THRESHOLD_MAX_KM = 50;

/// Initial thresholds for the operator to edit: 100 m keep-out sphere, 200 m
/// passive e/i separation. Matches the engine's own `SafetyConfig` default.
export const DEFAULT_SAFETY_CONFIG = {
  min_distance_3d_km: 0.1,
  min_ei_separation_km: 0.2,
} as const satisfies SafetyConfig;

function boundedNumber(min: number, max: number, message: string) {
  return S.chain(
    S.parseNumber('Must be a number'),
    S.finite('Must be finite'),
    S.between(min, max, message),
  );
}

export const waypointPositionSchema = boundedNumber(
  -WAYPOINT_POSITION_MAX_KM,
  WAYPOINT_POSITION_MAX_KM,
  `Must be ±${WAYPOINT_POSITION_MAX_KM} km`,
);

export const waypointTofMinSchema = boundedNumber(
  WAYPOINT_TOF_MIN_MIN,
  WAYPOINT_TOF_MAX_MIN,
  `Must be ${WAYPOINT_TOF_MIN_MIN}–${WAYPOINT_TOF_MAX_MIN} min`,
);

export const safetyThresholdSchema = boundedNumber(
  0,
  SAFETY_THRESHOLD_MAX_KM,
  `Must be 0–${SAFETY_THRESHOLD_MAX_KM} km`,
);

export function toWaypointInput(draft: WaypointDraft): WaypointInput {
  return {
    position_ric_km: draft.position_ric_km,
    velocity_ric_km_s: draft.arrival === 'hold' ? [0, 0, 0] : undefined,
    tof_s: draft.tof_s ?? undefined,
  };
}
