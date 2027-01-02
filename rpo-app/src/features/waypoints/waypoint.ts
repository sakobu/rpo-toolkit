import type { ColaConfig, WaypointInput } from 'rpo-wasm';

import { boundedNumber } from '@/utils/schema';

export const ARRIVAL_VALUES = ['transit', 'hold'] as const;
export type ArrivalMode = (typeof ARRIVAL_VALUES)[number];

export const ARRIVAL_LABELS: Record<ArrivalMode, string> = {
  transit: 'Transit',
  hold: 'Hold',
};

export const ARRIVAL_HINTS: Record<ArrivalMode, string> = {
  transit: 'Arrive on the smallest relative orbit through this point',
  hold: 'Arrive with zero relative velocity',
};

/// Arrive with a chosen velocity, taken from an accepted safe alternative. Only
/// valid for the position it was computed at.
export type SafeArrival = { safe_velocity_ric_km_s: [number, number, number] };

/// Arrive with a velocity given by a mission file, such as the one that puts the
/// deputy on a chosen relative orbit. Only valid for its position, like the above.
export type GivenArrival = { given_velocity_ric_km_s: [number, number, number] };

export type WaypointArrival = ArrivalMode | SafeArrival | GivenArrival;

export const isSafeArrival = (arrival: WaypointArrival): arrival is SafeArrival =>
  typeof arrival === 'object' && 'safe_velocity_ric_km_s' in arrival;

export const isGivenArrival = (arrival: WaypointArrival): arrival is GivenArrival =>
  typeof arrival === 'object' && 'given_velocity_ric_km_s' in arrival;

export type WaypointDraft = {
  id: number;
  position_ric_km: [number, number, number];
  arrival: WaypointArrival;
  // `null` lets the engine optimize the time of flight.
  tof_s: number | null;
  // The user declined the safe alternative for this position.
  alternative_dismissed: boolean;
  // Fly a COLA on the leg to this waypoint while that leg passes too close.
  cola: boolean;
  // What the stop is for, in missions that come with names.
  label?: string;
};

export type WaypointPatch = Partial<Omit<WaypointDraft, 'id'>>;

/// Apply an edit. Moving a waypoint drops its name and what was decided about its
/// arrival, because all of it was for the old position.
export function patchWaypoint(draft: WaypointDraft, patch: WaypointPatch): WaypointDraft {
  const decided = patch.position_ric_km
    ? {
        arrival: typeof draft.arrival === 'object' ? ('transit' as const) : draft.arrival,
        alternative_dismissed: false,
        label: undefined,
      }
    : {};
  return { ...draft, ...decided, ...patch };
}

export const RIC_AXIS_LABELS = ['R', 'I', 'C'] as const;

/// Typo guard, matching the top of the proximity grid scale ladder. Whether a
/// waypoint is inside the linear regime depends on the orbit and is reported
/// separately as an advisory.
export const WAYPOINT_POSITION_MAX_KM = 500;

export const WAYPOINT_TOF_MIN_MIN = 1;
export const WAYPOINT_TOF_MAX_MIN = 48 * 60;
/// Seed for a fixed time of flight when there is no solved leg to copy from.
export const WAYPOINT_TOF_DEFAULT_S = 45 * 60;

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

function arrivalVelocity(arrival: WaypointArrival): [number, number, number] | undefined {
  if (isSafeArrival(arrival)) return arrival.safe_velocity_ric_km_s;
  if (isGivenArrival(arrival)) return arrival.given_velocity_ric_km_s;
  return arrival === 'hold' ? [0, 0, 0] : undefined;
}

export function toWaypointInput(draft: WaypointDraft, cola: ColaConfig): WaypointInput {
  return {
    position_ric_km: draft.position_ric_km,
    velocity_ric_km_s: arrivalVelocity(draft.arrival),
    tof_s: draft.tof_s ?? undefined,
    cola: draft.cola ? cola : undefined,
  };
}
