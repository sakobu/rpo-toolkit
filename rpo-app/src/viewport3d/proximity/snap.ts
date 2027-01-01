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

/// Waypoint position for a point in the view plane. The coordinate along
/// `normalAxis` is `heldKm` exactly, because the pointer does not control it.
export function snapPositionKm(
  positionRicM: Vec3,
  { normalAxis, heldKm }: { normalAxis: 0 | 1 | 2; heldKm: number },
  { sectionM, extentM }: { sectionM: number; extentM: number },
): Vec3 {
  const coordinate = (axis: 0 | 1 | 2) =>
    axis === normalAxis ? heldKm : snapToKm(positionRicM[axis], sectionM, extentM);
  return [coordinate(0), coordinate(1), coordinate(2)];
}
