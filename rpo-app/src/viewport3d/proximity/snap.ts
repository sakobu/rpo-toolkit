import { WAYPOINT_POSITION_MAX_KM } from '@/features/waypoints/waypoint';
import type { Vec3 } from '@/viewport3d/types';

import { PLACEMENT_SNAP_RATIO } from './constants';

const M_PER_KM = 1000;

/// Snap one in-plane coordinate to the grid and keep it on the visible grid.
function snapToKm(meters: number, sectionM: number, extentM: number): number {
  const snapM = sectionM * PLACEMENT_SNAP_RATIO;
  const limitKm = Math.min(extentM / 2 / M_PER_KM, WAYPOINT_POSITION_MAX_KM);
  const km = (Math.round(meters / snapM) * snapM) / M_PER_KM;
  // `|| 0` turns -0 into 0 for the sidebar fields.
  return Number(Math.min(limitKm, Math.max(-limitKm, km)).toFixed(6)) || 0;
}

/// Waypoint position for a point in the R/I plane. Cross-track passes through
/// untouched because the pointer does not control it.
export function snapPositionKm(
  [rM, iM]: Vec3,
  crossTrackKm: number,
  { sectionM, extentM }: { sectionM: number; extentM: number },
): Vec3 {
  return [snapToKm(rM, sectionM, extentM), snapToKm(iM, sectionM, extentM), crossTrackKm];
}
