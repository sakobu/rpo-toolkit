import type {
  DepartureState,
  LambertTransfer,
  ManeuverLeg,
  MissionConfig,
  MissionPhase,
  PropagatorChoice,
  SafetyAnalysis,
  SafetyConfig,
  StateVector,
  TransferResult,
  WaypointMission,
} from 'rpo-wasm';

import { vectorMag } from '@/utils/math';

type RicKm = [number, number, number];

/// The far-field transfer that leads to the perch, with the chief state it
/// starts from. Mirrors `TransferLeg` in rpo-nyx.
export type TransferLeg = {
  chief_departure: StateVector;
  transfer: LambertTransfer;
};

/// Where waypoint planning begins: the deputy's relative state for the
/// targeting solver, plus the same moment as a pair of ECI states. `transfer` is
/// how the deputy got there, or `null` when the mission starts in proximity.
export type MissionStart = {
  departure: DepartureState;
  chief: StateVector;
  deputy: StateVector;
  transfer: TransferLeg | null;
};

/// A planned mission with everything needed to replay it elsewhere. Replaced
/// on every successful replan, so a new reference means older results derived
/// from it are stale.
export type MissionSlot = {
  mission: WaypointMission;
  config: MissionConfig;
  propagator: PropagatorChoice;
  chief: StateVector;
  deputy: StateVector;
  transfer: TransferLeg | null;
};

export type MissionPlan =
  | { status: 'idle' }
  | { status: 'ok'; slot: MissionSlot; safety: SafetyAnalysis }
  | { status: 'err'; message: string };

export const IDLE_PLAN: MissionPlan = { status: 'idle' };

export function startFromTransfer(
  transfer: TransferResult,
  chiefDeparture: StateVector | null,
): MissionStart {
  const planned = transfer.plan.transfer;
  return {
    departure: {
      roe: transfer.plan.perch_roe,
      chief: transfer.plan.chief_at_arrival,
      epoch: transfer.arrival_epoch,
    },
    chief: transfer.perch_chief,
    deputy: transfer.perch_deputy,
    transfer:
      planned && chiefDeparture ? { chief_departure: chiefDeparture, transfer: planned } : null,
  };
}

export function startFromProximity(
  phase: MissionPhase,
  chief: StateVector,
  deputy: StateVector,
): MissionStart | null {
  if (!('proximity' in phase)) return null;
  return {
    departure: {
      roe: phase.proximity.roe,
      chief: phase.proximity.chief_elements,
      epoch: chief.epoch,
    },
    chief,
    deputy,
    transfer: null,
  };
}

export type ClosestPoint = {
  distance_km: number;
  position_ric_km: RicKm;
  legIndex: number;
};

/// Closest point of the planned trajectory to the chief. The refined approaches
/// only cover interior minima, so a leg that is closest at one of its ends is
/// found by the sampled minimum instead. Take whichever is nearer.
export function closestPoint(
  mission: WaypointMission,
  safety: SafetyAnalysis,
): ClosestPoint | null {
  const sampled = mission.safety?.operational;
  const candidates: ClosestPoint[] = [
    ...(sampled
      ? [
          {
            distance_km: sampled.min_distance_3d_km,
            position_ric_km: sampled.min_3d_ric_position_km,
            legIndex: sampled.min_3d_leg_index,
          },
        ]
      : []),
    ...(safety.poca ?? []).flat().map((p) => ({
      distance_km: p.distance_km,
      position_ric_km: p.position_ric_km,
      legIndex: p.leg_index,
    })),
  ];
  return candidates.reduce<ClosestPoint | null>(
    (best, c) => (best === null || c.distance_km < best.distance_km ? c : best),
    null,
  );
}

/// Closest the deputy would come if any one departure burn failed to fire.
export function minAbortDistanceKm(safety: SafetyAnalysis): number | null {
  const distances = [
    ...(safety.free_drift ?? []).map((d) => d.safety.operational.min_distance_3d_km),
    ...(safety.free_drift_poca ?? []).flat().map((p) => p.distance_km),
  ];
  return distances.length > 0 ? Math.min(...distances) : null;
}

export type SafetyVerdict = {
  closest: ClosestPoint | null;
  keepOutViolated: boolean;
  minEiKm: number | null;
  passiveBelowThreshold: boolean;
  abortDistanceKm: number | null;
};

/// Compare a plan with its thresholds. The keep-out distance is a hard limit;
/// e/i separation is advisory because it describes free drift, not guided flight.
export function assessPlan(
  mission: WaypointMission,
  safety: SafetyAnalysis,
  config: SafetyConfig,
): SafetyVerdict {
  const closest = closestPoint(mission, safety);
  const minEiKm = mission.safety?.passive.min_ei_separation_km ?? null;
  return {
    closest,
    keepOutViolated: closest !== null && closest.distance_km < config.min_distance_3d_km,
    minEiKm,
    passiveBelowThreshold: minEiKm !== null && minEiKm < config.min_ei_separation_km,
    abortDistanceKm: minAbortDistanceKm(safety),
  };
}

export function legBurnsKmS(leg: ManeuverLeg): { departure: number; arrival: number } {
  return {
    departure: vectorMag(leg.departure_maneuver.dv_ric_km_s),
    arrival: vectorMag(leg.arrival_maneuver.dv_ric_km_s),
  };
}
