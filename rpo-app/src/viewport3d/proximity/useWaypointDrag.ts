import { useEffect, useEffectEvent, useRef } from 'react';
import { type RootState, type ThreeEvent, useThree } from '@react-three/fiber';
import { type EventDispatcher, Plane, Raycaster, Vector2, Vector3 } from 'three';

import type { ProximityPlane } from '@/stores/ui';
import type { Vec3 } from '@/viewport3d/types';

import { PLACEMENT_MAX_DRAG_PX } from './constants';
import { ricToView, viewToRic } from './viewPlane';

const VIEW_PLANE_NORMAL = new Vector3(0, 0, 1);

type ClientPoint = { clientX: number; clientY: number };

type Grab = {
  id: number;
  pointerId: number;
  start: ClientPoint;
  // Where the waypoint was relative to the pointer, so it does not jump.
  offsetM: Vector3;
  plane: Plane;
  moved: boolean;
};

type Options = {
  viewPlane: ProximityPlane;
  draggingId: number | null;
  onDragStart: (id: number) => void;
  onDrag: (id: number, positionRicM: Vec3) => void;
  onDragEnd: () => void;
};

/// Point of `plane` under the pointer. `null` when the plane is seen edge-on or
/// lies behind the camera, where the pointer picks no point on it.
function pointOnPlane(
  { clientX, clientY }: ClientPoint,
  plane: Plane,
  { gl, camera }: Pick<RootState, 'gl' | 'camera'>,
): Vector3 | null {
  const { left, top, width, height } = gl.domElement.getBoundingClientRect();
  const ndc = new Vector2(((clientX - left) / width) * 2 - 1, 1 - ((clientY - top) / height) * 2);
  const raycaster = new Raycaster();
  raycaster.setFromCamera(ndc, camera);
  return raycaster.ray.intersectPlane(plane, new Vector3());
}

function setControlsEnabled(controls: EventDispatcher | null, enabled: boolean): void {
  if (controls) Object.assign(controls, { enabled });
}

/**
 * Drag waypoint markers parallel to the view plane, at their own offset from it.
 * The camera controls are paused while a marker is held, and a press that
 * barely moves leaves the waypoint alone. Returns the press handler.
 */
export function useWaypointDrag({
  viewPlane,
  draggingId,
  onDragStart,
  onDrag,
  onDragEnd,
}: Options) {
  const get = useThree((s) => s.get);
  const grab = useRef<Grab | null>(null);

  const handleMove = useEffectEvent((e: PointerEvent) => {
    const held = grab.current;
    if (held === null || e.pointerId !== held.pointerId) return;
    const travelPx = Math.hypot(e.clientX - held.start.clientX, e.clientY - held.start.clientY);
    if (!held.moved && travelPx <= PLACEMENT_MAX_DRAG_PX) return;
    held.moved = true;
    const point = pointOnPlane(e, held.plane, get());
    if (point !== null) onDrag(held.id, viewToRic(viewPlane, point.add(held.offsetM)));
  });

  const handleRelease = useEffectEvent((e: PointerEvent) => {
    if (e.pointerId === grab.current?.pointerId) onDragEnd();
  });

  // Listen on the window so the drag survives leaving the canvas, and a release
  // out there or a cancelled touch still ends it.
  useEffect(() => {
    if (draggingId === null) return;
    const move = (e: PointerEvent) => handleMove(e);
    const release = (e: PointerEvent) => handleRelease(e);
    window.addEventListener('pointermove', move);
    window.addEventListener('pointerup', release);
    window.addEventListener('pointercancel', release);
    return () => {
      window.removeEventListener('pointermove', move);
      window.removeEventListener('pointerup', release);
      window.removeEventListener('pointercancel', release);
      grab.current = null;
      setControlsEnabled(get().controls, true);
    };
  }, [draggingId, get]);

  return (id: number, positionRicM: Vec3) => (e: ThreeEvent<PointerEvent>) => {
    if (e.button !== 0 || grab.current !== null) return;
    const origin = ricToView(viewPlane, positionRicM);
    const plane = new Plane().setFromNormalAndCoplanarPoint(VIEW_PLANE_NORMAL, origin);
    const start = { clientX: e.clientX, clientY: e.clientY };
    const point = pointOnPlane(start, plane, get());
    if (point === null) return;
    e.stopPropagation();
    // Set here, not in an effect, so the camera controls never see the press.
    setControlsEnabled(get().controls, false);
    grab.current = {
      id,
      pointerId: e.pointerId,
      start,
      offsetM: origin.sub(point),
      plane,
      moved: false,
    };
    onDragStart(id);
  };
}
