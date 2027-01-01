import { err, flatMap, map, ok, type Result } from '@railway-ts/pipelines/result';

import type {
  ClosestApproach,
  ColaAssessment,
  CovarianceState,
  EclipseSummary,
  FreeDriftAnalysis,
  ManeuverLeg,
  MissionCovarianceReport,
  MissionEclipseData,
  PropagatedState,
  SafetyAnalysis,
  SafetyCheck,
  WaypointMission,
} from 'rpo-wasm';

import { secondsBetween } from '@/utils/epoch';
import { probabilityWithin } from '@/utils/gaussian';
import { vectorMag } from '@/utils/math';

import { missingCheckMessage } from './safetyChecks';
import { passBands, type ShadowBand } from './shadowPass';

type RicKm = [number, number, number];

// ─── Time and position along the plan ──────────────────────────────────────

/// Seconds from mission start to the start of each leg.
export function legStartsS(mission: WaypointMission): number[] {
  return mission.legs.reduce<number[]>(
    (starts, _leg, i) => [...starts, i === 0 ? 0 : starts[i - 1] + mission.legs[i - 1].tof_s],
    [],
  );
}

/// Planned position at a time within one leg, interpolated between samples.
export function positionAt(trajectory: readonly PropagatedState[], elapsedS: number): RicKm | null {
  if (trajectory.length === 0) return null;
  const after = trajectory.findIndex((s) => s.elapsed_s >= elapsedS);
  if (after === 0) return trajectory[0].ric.position_ric_km;
  if (after === -1) return trajectory[trajectory.length - 1].ric.position_ric_km;
  const a = trajectory[after - 1];
  const b = trajectory[after];
  const t = (elapsedS - a.elapsed_s) / (b.elapsed_s - a.elapsed_s);
  const lerp = (axis: 0 | 1 | 2) =>
    a.ric.position_ric_km[axis] + t * (b.ric.position_ric_km[axis] - a.ric.position_ric_km[axis]);
  return [lerp(0), lerp(1), lerp(2)];
}

// ─── Safety checks ─────────────────────────────────────────────────────────

/// Why the engine has no result for a check.
export type CheckFailure = { message: string };

/// A missing result is never an empty one: that would read as a clean check.
const checked = <T>(
  result: T | undefined,
  safety: SafetyAnalysis,
  check: SafetyCheck,
): Result<T, CheckFailure> =>
  result === undefined ? err({ message: missingCheckMessage(safety, check) }) : ok(result);

/// Every POCA of each planned leg.
export const plannedApproaches = (
  safety: SafetyAnalysis,
): Result<ClosestApproach[][], CheckFailure> => checked(safety.poca, safety, 'closest_approach');

// ─── POCA ──────────────────────────────────────────────────────

export type LegApproach = {
  distanceKm: number;
  positionRicKm: RicKm;
  elapsedS: number;
  /// The leg is nearest at its start or end, not at a pass in between.
  atLegEnd: boolean;
  isMissionMinimum: boolean;
};

const nearest = (approaches: readonly ClosestApproach[]): ClosestApproach | null =>
  approaches.reduce<ClosestApproach | null>(
    (best, a) => (best === null || a.distance_km < best.distance_km ? a : best),
    null,
  );

type Candidate = Omit<LegApproach, 'isMissionMinimum'>;

// Leg times are sums of floats, so the end is not hit exactly.
const LEG_END_TOLERANCE_S = 1e-3;

function toCandidate(
  approaches: readonly ClosestApproach[] | undefined,
  tofS: number,
): Candidate | null {
  const closest = nearest(approaches ?? []);
  return (
    closest && {
      distanceKm: closest.distance_km,
      positionRicKm: closest.position_ric_km,
      elapsedS: closest.elapsed_s,
      atLegEnd:
        closest.elapsed_s < LEG_END_TOLERANCE_S || closest.elapsed_s > tofS - LEG_END_TOLERANCE_S,
    }
  );
}

function flagMinimum(approaches: readonly (Candidate | null)[]): (LegApproach | null)[] {
  const minimumKm = Math.min(...approaches.map((a) => a?.distanceKm ?? Infinity));
  const first = approaches.findIndex((a) => a?.distanceKm === minimumKm);
  return approaches.map((a, i) => (a ? { ...a, isMissionMinimum: i === first } : null));
}

/// Nearest point of each planned leg, indexed like `mission.legs`.
export const legApproaches = (
  mission: WaypointMission,
  planned: readonly ClosestApproach[][],
): (LegApproach | null)[] =>
  flagMinimum(mission.legs.map((leg, i) => toCandidate(planned[i], leg.tof_s)));

// ─── Free drift ──────────────────────────────────────────────────────────

export type FreeDriftLeg = {
  approach: LegApproach | null;
  minEiKm: number;
  /// In-track drift per orbit in km. Zero means the relative orbit is closed.
  driftPerOrbitKm: number;
};

// The engine's residual is (da + 7 * gamma * sin(2i) * dix) / 7, and in-track
// drift per orbit is 3 * pi * a times that bracket.
const DRIFT_PER_ORBIT_FACTOR = 21 * Math.PI;

const driftPerOrbitKm = (drift: FreeDriftAnalysis, leg: ManeuverLeg): number =>
  DRIFT_PER_ORBIT_FACTOR * leg.departure_chief_mean.a_km * Math.abs(drift.bounded_motion_residual);

/// Free drift over each leg's TOF, as if its departure burn never fired.
export const freeDrift = (
  mission: WaypointMission,
  safety: SafetyAnalysis,
): Result<FreeDriftLeg[], CheckFailure> =>
  flatMap(checked(safety.free_drift, safety, 'free_drift'), (drifts) =>
    map(
      checked(safety.free_drift_poca, safety, 'free_drift_closest_approach'),
      (driftApproaches) => {
        const approaches = legApproaches(mission, driftApproaches);
        return drifts.map((drift, i) => ({
          approach: approaches[i],
          minEiKm: drift.safety.passive.min_ei_separation_km,
          driftPerOrbitKm: driftPerOrbitKm(drift, mission.legs[i]),
        }));
      },
    ),
  );

// ─── Covariance ───────────────────────────────────────────────────────────

const AXES: readonly RicKm[] = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

const dot = (a: readonly number[], b: readonly number[]): number =>
  a.reduce((sum, v, i) => sum + v * b[i], 0);

/// `covariance` is a symmetric 3x3 matrix as the engine sends it: 9 numbers.
function sigmaAlong(direction: RicKm, covariance: readonly number[]): number {
  const variance = covariance.reduce(
    (sum, v, k) => sum + v * direction[Math.floor(k / 3)] * direction[k % 3],
    0,
  );
  return Math.sqrt(Math.max(0, variance));
}

const lineOfSight = (position: RicKm): RicKm | null => {
  const range = vectorMag(position);
  return range === 0 ? null : [position[0] / range, position[1] / range, position[2] / range];
};

/// Upper bound on the chance that the deputy is inside a sphere around the
/// chief at one instant. The sphere fits inside a slab of the same half-width
/// in any direction, so each slab probability is a bound. Use the tightest of
/// the line of sight and the three axes.
export function insideSphereBound(
  position: RicKm,
  covariance: readonly number[],
  radiusKm: number,
): number {
  const sight = lineOfSight(position);
  const directions = sight ? [sight, ...AXES] : AXES;
  return Math.min(
    ...directions.map((u) =>
      probabilityWithin(dot(u, position), sigmaAlong(u, covariance), radiusKm),
    ),
  );
}

export type UncertaintySummary = {
  minSigmaDistance: number;
  legMinSigmaDistance: number[];
  maxThreeSigmaKm: number;
  /// Planned miss distance with its 3-sigma spread along the line of sight.
  miss: { distanceKm: number; threeSigmaKm: number } | null;
  insideKeepOutBound: number;
};

const nearestInTime = (states: readonly CovarianceState[], elapsedS: number): CovarianceState =>
  states.reduce((best, s) =>
    Math.abs(s.elapsed_s - elapsedS) < Math.abs(best.elapsed_s - elapsedS) ? s : best,
  );

export function summarizeUncertainty(
  mission: WaypointMission,
  report: MissionCovarianceReport,
  approaches: readonly (LegApproach | null)[],
  keepOutKm: number,
): UncertaintySummary {
  const closestLeg = approaches.findIndex((a) => a?.isMissionMinimum);
  const closest = approaches[closestLeg] ?? null;
  const sight = closest ? lineOfSight(closest.positionRicKm) : null;
  const bounds = report.legs.flatMap(({ states }, i) =>
    states.flatMap((s) => {
      const position = positionAt(mission.legs[i].trajectory, s.elapsed_s);
      return position
        ? [insideSphereBound(position, s.covariance_ric_position_km2, keepOutKm)]
        : [];
    }),
  );
  return {
    minSigmaDistance: report.min_mahalanobis_distance,
    legMinSigmaDistance: report.legs.map((leg) => leg.min_mahalanobis_distance),
    maxThreeSigmaKm: report.max_sigma3_position_km,
    miss:
      closest && sight
        ? {
            distanceKm: closest.distanceKm,
            threeSigmaKm:
              3 *
              sigmaAlong(
                sight,
                nearestInTime(report.legs[closestLeg].states, closest.elapsedS)
                  .covariance_ric_position_km2,
              ),
          }
        : null,
    insideKeepOutBound: Math.max(0, ...bounds),
  };
}

// ─── Eclipse ───────────────────────────────────────────────────────────────

export type ShadowBands = { chief: ShadowBand[]; deputy: ShadowBand[] };

export function shadowBands(mission: WaypointMission, eclipse: MissionEclipseData): ShadowBands {
  const missionStart = mission.legs[0].departure_maneuver.epoch;
  const toS = (epoch: string) => secondsBetween(missionStart, epoch);
  const bands = ({ intervals }: EclipseSummary) => intervals.flatMap((i) => passBands(i, toS));
  return { chief: bands(eclipse.summary), deputy: bands(eclipse.deputy_summary) };
}

/// Planned positions from one time to another, one path per leg, with both ends
/// interpolated.
export function pathBetween(mission: WaypointMission, fromS: number, toS: number): RicKm[][] {
  const starts = legStartsS(mission);
  return mission.legs.flatMap((leg, i) => {
    const from = Math.max(fromS - starts[i], 0);
    const to = Math.min(toS - starts[i], leg.tof_s);
    const ends = [positionAt(leg.trajectory, from), positionAt(leg.trajectory, to)];
    if (to <= from || ends[0] === null || ends[1] === null) return [];
    const between = leg.trajectory
      .filter((s) => s.elapsed_s > from && s.elapsed_s < to)
      .map((s) => s.ric.position_ric_km);
    return [[ends[0], ...between, ends[1]]];
  });
}

// ─── COLA ──────────────────────────────────────────────────────────────────

/// A COLA for every leg that still passes too close. It is solved on the same
/// closest approaches, so it is missing when they are.
export const colaAssessment = (safety: SafetyAnalysis): Result<ColaAssessment, CheckFailure> =>
  checked(safety.cola, safety, 'closest_approach');
