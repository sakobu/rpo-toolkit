import type {
  AvoidanceManeuver,
  ClosestApproach,
  ColaAssessment,
  CovarianceState,
  EclipseState,
  FreeDriftAnalysis,
  ManeuverLeg,
  MissionCovarianceReport,
  MissionEclipseData,
  PropagatedState,
  SafetyAnalysis,
  WaypointMission,
} from 'rpo-wasm';

import { epochToMs } from '@/utils/epoch';
import { probabilityWithin } from '@/utils/gaussian';
import { vectorMag } from '@/utils/math';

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

// ─── Closest approach ──────────────────────────────────────────────────────

export type LegApproach = {
  distanceKm: number;
  positionRicKm: RicKm;
  elapsedS: number;
  /// A leg that only closes or only opens is nearest at one of its ends, where
  /// the engine reports no refined approach.
  atLegEnd: boolean;
  isMissionMinimum: boolean;
};

const nearest = (approaches: readonly ClosestApproach[]): ClosestApproach | null =>
  approaches.reduce<ClosestApproach | null>(
    (best, a) => (best === null || a.distance_km < best.distance_km ? a : best),
    null,
  );

type Candidate = Omit<LegApproach, 'isMissionMinimum'>;

function nearestOnArc(
  trajectory: readonly PropagatedState[],
  refined: readonly ClosestApproach[],
): Candidate | null {
  const sampled: Candidate[] = trajectory.map((s, i) => ({
    distanceKm: vectorMag(s.ric.position_ric_km),
    positionRicKm: s.ric.position_ric_km,
    elapsedS: s.elapsed_s,
    atLegEnd: i === 0 || i === trajectory.length - 1,
  }));
  const interior = nearest(refined);
  const candidates: Candidate[] = [
    ...(interior
      ? [
          {
            distanceKm: interior.distance_km,
            positionRicKm: interior.position_ric_km,
            elapsedS: interior.elapsed_s,
            atLegEnd: false,
          },
        ]
      : []),
    ...sampled,
  ];
  return candidates.reduce<Candidate | null>(
    (best, c) => (best === null || c.distanceKm < best.distanceKm ? c : best),
    null,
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
  safety: SafetyAnalysis,
): (LegApproach | null)[] =>
  flagMinimum(mission.legs.map((leg, i) => nearestOnArc(leg.trajectory, safety.poca?.[i] ?? [])));

// ─── Missed burns ──────────────────────────────────────────────────────────

export type MissedBurn = {
  approach: LegApproach | null;
  minEiKm: number;
  /// Along-track drift per orbit in km. Zero means the relative orbit is closed.
  driftPerOrbitKm: number;
};

// The engine's residual is (da + 7 * gamma * sin(2i) * dix) / 7, and along-track
// drift per orbit is 3 * pi * a times that bracket.
const DRIFT_PER_ORBIT_FACTOR = 21 * Math.PI;

const driftPerOrbitKm = (drift: FreeDriftAnalysis, leg: ManeuverLeg): number =>
  DRIFT_PER_ORBIT_FACTOR * leg.departure_chief_mean.a_km * Math.abs(drift.bounded_motion_residual);

/// What happens over each leg's flight time if its departure burn never fires.
export function missedBurns(mission: WaypointMission, safety: SafetyAnalysis): MissedBurn[] {
  const drifts = safety.free_drift ?? [];
  const approaches = flagMinimum(
    drifts.map((d, i) => nearestOnArc(d.trajectory, safety.free_drift_poca?.[i] ?? [])),
  );
  return drifts.map((drift, i) => ({
    approach: approaches[i],
    minEiKm: drift.safety.passive.min_ei_separation_km,
    driftPerOrbitKm: driftPerOrbitKm(drift, mission.legs[i]),
  }));
}

// ─── Uncertainty ───────────────────────────────────────────────────────────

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

export type ShadowKind = 'penumbra' | 'umbra';

export type ShadowBand = {
  kind: ShadowKind;
  legIndex: number;
  /// Sample range within the leg trajectory, both ends included.
  from: number;
  to: number;
  /// Seconds from mission start.
  startS: number;
  endS: number;
};

// The engine serializes unit variants as strings and penumbra as an object.
const shadowKind = (state: EclipseState): ShadowKind | null => {
  if (state === 'sunlit') return null;
  return state === 'umbra' ? 'umbra' : 'penumbra';
};

/// Group consecutive shadowed samples. Edges sit halfway between samples, so
/// they are as accurate as the plan's own time step.
function legShadowBands(
  leg: ManeuverLeg,
  states: readonly EclipseState[],
  legIndex: number,
  legStartS: number,
): ShadowBand[] {
  const time = (i: number) => leg.trajectory[i].elapsed_s;
  const last = states.length - 1;
  const edge = (a: number, b: number) =>
    legStartS + (time(Math.max(a, 0)) + time(Math.min(b, last))) / 2;
  return states.reduce<ShadowBand[]>((bands, state, i) => {
    const kind = shadowKind(state);
    if (kind === null) return bands;
    const open = bands.at(-1);
    const endS = edge(i, i + 1);
    return open && open.kind === kind && open.to === i - 1
      ? [...bands.slice(0, -1), { ...open, to: i, endS }]
      : [...bands, { kind, legIndex, from: i, to: i, startS: edge(i - 1, i), endS }];
  }, []);
}

export type ShadowBands = { chief: ShadowBand[]; deputy: ShadowBand[] };

export function shadowBands(mission: WaypointMission, eclipse: MissionEclipseData): ShadowBands {
  const starts = legStartsS(mission);
  const bands = (pick: (i: number) => readonly EclipseState[]) =>
    mission.legs.flatMap((leg, i) => legShadowBands(leg, pick(i), i, starts[i]));
  return {
    chief: bands((i) => eclipse.legs[i].chief_celestial.map((c) => c.eclipse_state)),
    deputy: bands((i) => eclipse.legs[i].deputy_eclipse),
  };
}

// ─── Avoidance ─────────────────────────────────────────────────────────────

export type AvoidanceBurns = { usable: AvoidanceManeuver[]; late: AvoidanceManeuver[] };

/// The engine picks the burn location from the orbit geometry alone and checks
/// only the path after it. A burn placed after a pass it should have prevented
/// still reports a clearance, so keep those apart.
export function splitAvoidanceBurns(
  assessment: ColaAssessment,
  poca: readonly (readonly ClosestApproach[])[],
  targetKm: number,
): AvoidanceBurns {
  if (assessment.status === 'nominal') return { usable: [], late: [] };
  const isLate = (m: AvoidanceManeuver): boolean =>
    (poca[m.leg_index] ?? []).some(
      (pass) => pass.distance_km < targetKm && epochToMs(pass.epoch) <= epochToMs(m.epoch),
    );
  return {
    usable: assessment.maneuvers.filter((m) => !isLate(m)),
    late: assessment.maneuvers.filter(isLate),
  };
}
