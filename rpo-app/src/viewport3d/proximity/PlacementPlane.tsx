import type { ThreeEvent } from '@react-three/fiber';

import { usePlanner } from '@/stores/planner';

import { PLACEMENT_MAX_DRAG_PX } from './constants';
import { threeToRicPosition } from './coordinates';
import { snapPositionKm } from './snap';

type Props = {
  extentM: number;
  sectionM: number;
};

/**
 * Invisible plane over the R/I grid. Shift-click adds a waypoint there with
 * zero cross-track offset; plain clicks and drags still go to the camera.
 */
export default function PlacementPlane({ extentM, sectionM }: Props) {
  const addWaypoint = usePlanner((s) => s.addWaypoint);

  const handleClick = (e: ThreeEvent<MouseEvent>) => {
    if (!e.shiftKey || e.delta > PLACEMENT_MAX_DRAG_PX) return;
    // A marker behind the plane is hit second, but the click was meant for it.
    if (e.intersections.some((hit) => hit.eventObject !== e.eventObject)) return;
    e.stopPropagation();
    addWaypoint(snapPositionKm(threeToRicPosition(e.point), 0, { extentM, sectionM }));
  };

  return (
    // The raycaster ignores `visible`, so this still receives clicks.
    <mesh visible={false} onClick={handleClick}>
      <planeGeometry args={[extentM, extentM]} />
    </mesh>
  );
}
