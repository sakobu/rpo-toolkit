import { match, type Result } from '@railway-ts/pipelines/result';

import type { PropagatedState, WasmError } from 'rpo-wasm';

import type { MissionPlan } from '@/domain/missionPlan';
import type { StateVectorInput } from '@/domain/stateVector';
import { vectorMag } from '@/utils/math';
import type { Vec3 } from '@/viewport3d/types';
import { moonPositionEciKm, sunPositionEciKm } from '@/wasm/ephemeris';
import { eciToRicDcm, eciToRicRelativeState } from '@/wasm/ric';

import { deputyDMaxM, fallbackScale, pickScale, type ProximityScale } from './scale';

export type CelestialBodyDir = {
  unitRic: Vec3;
  distanceKm: number;
};

type CelestialDirsRic = {
  earth: CelestialBodyDir | null;
  sun: CelestialBodyDir | null;
  moon: CelestialBodyDir | null;
};

const KM_TO_M = 1000;

export function computeDeputyPositionRicM(
  chief: StateVectorInput | null,
  deputy: StateVectorInput | null,
): Vec3 | null {
  if (!chief || !deputy) return null;
  return match(eciToRicRelativeState(chief, deputy), {
    ok: (s) => [
      s.position_ric_km[0] * KM_TO_M,
      s.position_ric_km[1] * KM_TO_M,
      s.position_ric_km[2] * KM_TO_M,
    ],
    err: () => null,
  });
}

/// Frame every point of interest: the deputy, the waypoints and the planned path.
export function computeScale(pointsRicM: readonly Vec3[]): ProximityScale {
  if (pointsRicM.length === 0) return fallbackScale();
  return pickScale(pointsRicM.reduce((max, p) => Math.max(max, deputyDMaxM(p)), 0));
}

export function ricKmToM([r, i, c]: Vec3): Vec3 {
  return [r * KM_TO_M, i * KM_TO_M, c * KM_TO_M];
}

export type BurnArrow = { positionRicM: Vec3; directionRic: Vec3 };

export type PlanGeometry = {
  legPathsRicM: Vec3[][];
  abortPathsRicM: Vec3[][];
  burns: BurnArrow[];
};

const EMPTY_PLAN_GEOMETRY: PlanGeometry = { legPathsRicM: [], abortPathsRicM: [], burns: [] };

export function toBurnArrow(positionRicKm: Vec3, dvRicKmS: Vec3): BurnArrow[] {
  const magnitude = vectorMag(dvRicKmS);
  if (magnitude === 0) return [];
  const [r, i, c] = dvRicKmS;
  return [
    {
      positionRicM: ricKmToM(positionRicKm),
      directionRic: [r / magnitude, i / magnitude, c / magnitude],
    },
  ];
}

export function computePlanGeometry(plan: MissionPlan): PlanGeometry {
  if (plan.status !== 'ok') return EMPTY_PLAN_GEOMETRY;
  const { legs } = plan.slot.mission;
  const toPath = (states: readonly PropagatedState[]): Vec3[] =>
    states.map((s) => ricKmToM(s.ric.position_ric_km));
  return {
    legPathsRicM: legs.map((leg) => toPath(leg.trajectory)),
    abortPathsRicM: (plan.safety.free_drift ?? []).map((drift) => toPath(drift.trajectory)),
    burns: legs.flatMap((leg) => [
      ...toBurnArrow(leg.from_position_ric_km, leg.departure_maneuver.dv_ric_km_s),
      ...toBurnArrow(leg.to_position_ric_km, leg.arrival_maneuver.dv_ric_km_s),
    ]),
  };
}

// Earth direction is `-r_chief_eci` rotated into RIC. Sun and Moon use
// their ECI positions directly: chief-ECI offset is ≤ 10⁻⁴ of heliocentric
// / lunar distance, negligible for both a unit direction indicator and the
// magnitude used downstream for log-scaled length/opacity.
export function computeCelestialDirsRic(chief: StateVectorInput | null): CelestialDirsRic {
  if (!chief) return { earth: null, sun: null, moon: null };
  return match(eciToRicDcm(chief), {
    ok: (dcm) => ({
      earth: bodyFromEci(dcm, negate(chief.position_eci_km)),
      sun: bodyFromWasm(dcm, sunPositionEciKm(chief.epoch)),
      moon: bodyFromWasm(dcm, moonPositionEciKm(chief.epoch)),
    }),
    err: () => ({ earth: null, sun: null, moon: null }),
  });
}

function negate(v: Vec3): Vec3 {
  return [-v[0], -v[1], -v[2]];
}

// Rotate an ECI vector into RIC and split it into a unit direction and the
// magnitude in km. Rows of `m` are R̂, Î, Ĉ expressed in ECI (per
// `eci_to_ric_dcm`); rotation preserves length so the magnitude is the
// chief-relative distance to the body.
function bodyFromEci(m: [Vec3, Vec3, Vec3], v: Vec3): CelestialBodyDir | null {
  const r = m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2];
  const i = m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2];
  const c = m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2];
  const distanceKm = Math.hypot(r, i, c);
  if (distanceKm === 0) return null;
  return { unitRic: [r / distanceKm, i / distanceKm, c / distanceKm], distanceKm };
}

function bodyFromWasm(
  dcm: [Vec3, Vec3, Vec3],
  r: Result<Vec3, WasmError>,
): CelestialBodyDir | null {
  return match(r, {
    ok: (eci) => bodyFromEci(dcm, eci),
    err: () => null,
  });
}
