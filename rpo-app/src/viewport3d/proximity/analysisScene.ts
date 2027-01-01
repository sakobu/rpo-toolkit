import { Matrix4 } from 'three';

import { avoidanceManeuvers, legStartsS, positionAt } from '@/domain/missionAnalysis';
import type { MissionAnalysis } from '@/stores/analysis';
import { secondsBetween } from '@/utils/epoch';
import type { Vec3 } from '@/viewport3d/types';

import { ELLIPSOIDS_PER_LEG } from './constants';
import { ricToPosition } from './coordinates';
import { type BurnArrow, ricKmToM, toBurnArrow } from './scene';

const KM_TO_M = 1000;
const SIGMA_LEVEL = 3;

/// Takes a symmetric 3x3 matrix as 9 numbers, like the engine sends it.
/// Lower-triangular factor L with L * transpose(L) = covariance. It maps the
/// unit sphere onto the 1-sigma ellipsoid, so no eigenvectors are needed.
function cholesky(p: readonly number[]): number[][] {
  const root = (x: number) => Math.sqrt(Math.max(0, x));
  const ratio = (x: number, d: number) => (d === 0 ? 0 : x / d);
  const l00 = root(p[0]);
  const l10 = ratio(p[3], l00);
  const l20 = ratio(p[6], l00);
  const l11 = root(p[4] - l10 * l10);
  const l21 = ratio(p[7] - l20 * l10, l11);
  const l22 = root(p[8] - l20 * l20 - l21 * l21);
  return [
    [l00, 0, 0],
    [l10, l11, 0],
    [l20, l21, l22],
  ];
}

/// Unit sphere to 3-sigma ellipsoid at `centerRicKm`, in scene axes.
function ellipsoidMatrix(centerRicKm: Vec3, covarianceKm2: readonly number[]): Matrix4 {
  const l = cholesky(covarianceKm2);
  const column = (i: number): Vec3 => {
    const k = SIGMA_LEVEL * KM_TO_M;
    return ricToPosition([l[0][i] * k, l[1][i] * k, l[2][i] * k]);
  };
  const [x, y, z] = [column(0), column(1), column(2)];
  const c = ricToPosition(ricKmToM(centerRicKm));
  return new Matrix4(
    ...[x[0], y[0], z[0], c[0]],
    ...[x[1], y[1], z[1], c[1]],
    ...[x[2], y[2], z[2], c[2]],
    ...[0, 0, 0, 1],
  );
}

export function uncertaintyEllipsoids({ uncertainty, mission }: MissionAnalysis): Matrix4[] {
  if (uncertainty.status === 'err') return [];
  return uncertainty.value.report.legs.flatMap(({ states }, leg) => {
    const last = states.length - 1;
    return Array.from({ length: ELLIPSOIDS_PER_LEG }, (_, i) => {
      const state = states[Math.round(((i + 1) / ELLIPSOIDS_PER_LEG) * last)];
      const center = positionAt(mission.legs[leg].trajectory, state.elapsed_s);
      return center ? [ellipsoidMatrix(center, state.covariance_ric_position_km2)] : [];
    }).flat();
  });
}

/// Parts of the path the deputy flies in Earth's shadow. Single-sample bands
/// have no length to draw.
export function shadowPaths({ eclipse, mission }: MissionAnalysis): Vec3[][] {
  if (eclipse.status === 'err') return [];
  return eclipse.value.bands.deputy
    .filter((b) => b.to > b.from)
    .map((b) =>
      mission.legs[b.legIndex].trajectory
        .slice(b.from, b.to + 1)
        .map((s) => ricToPosition(ricKmToM(s.ric.position_ric_km))),
    );
}

export function avoidanceBurns({ avoidance, mission }: MissionAnalysis): BurnArrow[] {
  if (avoidance.status === 'err') return [];
  const starts = legStartsS(mission);
  const missionStart = mission.legs[0].departure_maneuver.epoch;
  return avoidanceManeuvers(avoidance.value.assessment).flatMap((m) => {
    const elapsedS = secondsBetween(missionStart, m.epoch) - starts[m.leg_index];
    const position = positionAt(mission.legs[m.leg_index].trajectory, elapsedS);
    return position ? toBurnArrow(position, m.dv_ric_km_s) : [];
  });
}

export const legClosestPositions = ({ approaches }: MissionAnalysis): Vec3[] =>
  approaches.flatMap((a) =>
    a && !a.isMissionMinimum ? [ricToPosition(ricKmToM(a.positionRicKm))] : [],
  );
