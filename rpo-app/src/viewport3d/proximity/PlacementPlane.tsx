import type { ThreeEvent } from '@react-three/fiber';

import { usePlanner } from '@/stores/planner';

import { PLACEMENT_MAX_DRAG_PX, PLACEMENT_SNAP_RATIO } from './constants';
import { threeToRicPosition } from './coordinates';

const M_PER_KM = 1000;

type Props = {
  sizeM: number;
  sectionM: number;
};

/**
 * Invisible plane over the R/I grid. Shift-click adds a waypoint there with
 * zero cross-track offset; plain clicks and drags still go to the camera.
 */
export default function PlacementPlane({ sizeM, sectionM }: Props) {
  const addWaypoint = usePlanner((s) => s.addWaypoint);
  const snapM = sectionM * PLACEMENT_SNAP_RATIO;
  const snapToKm = (meters: number): number =>
    Number(((Math.round(meters / snapM) * snapM) / M_PER_KM).toFixed(6)) || 0;

  const handleClick = (e: ThreeEvent<MouseEvent>) => {
    if (!e.shiftKey || e.delta > PLACEMENT_MAX_DRAG_PX) return;
    e.stopPropagation();
    const [r, i] = threeToRicPosition(e.point);
    addWaypoint([snapToKm(r), snapToKm(i), 0]);
  };

  return (
    // The raycaster ignores `visible`, so this still receives clicks.
    <mesh visible={false} onClick={handleClick}>
      <planeGeometry args={[sizeM, sizeM]} />
    </mesh>
  );
}
