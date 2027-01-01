import type { ThreeEvent } from '@react-three/fiber';

import { usePlanner } from '@/stores/planner';
import type { ProximityPlane } from '@/stores/ui';

import { PLACEMENT_MAX_DRAG_PX } from './constants';
import { snapPositionKm } from './snap';
import { PLANE_VIEWS, viewToRic } from './viewPlane';

type Props = {
  plane: ProximityPlane;
  extentM: number;
  sectionM: number;
};

/**
 * Invisible plane over the grid. Shift-click adds a waypoint there, with zero
 * offset out of the plane; plain clicks and drags still go to the camera.
 */
export default function PlacementPlane({ plane, extentM, sectionM }: Props) {
  const addWaypoint = usePlanner((s) => s.addWaypoint);

  const handleClick = (e: ThreeEvent<MouseEvent>) => {
    if (!e.shiftKey || e.delta > PLACEMENT_MAX_DRAG_PX) return;
    // A marker behind the plane is hit second, but the click was meant for it.
    if (e.intersections.some((hit) => hit.eventObject !== e.eventObject)) return;
    e.stopPropagation();
    const held = { normalAxis: PLANE_VIEWS[plane].normalAxis, heldKm: 0 };
    addWaypoint(snapPositionKm(viewToRic(plane, e.point), held, { extentM, sectionM }));
  };

  return (
    // The raycaster ignores `visible`, so this still receives clicks.
    <mesh visible={false} onClick={handleClick}>
      <planeGeometry args={[extentM, extentM]} />
    </mesh>
  );
}
