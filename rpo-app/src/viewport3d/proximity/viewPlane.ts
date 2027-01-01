import { Euler, Quaternion, Vector3 } from 'three';

import type { ProximityPlane } from '@/stores/ui';
import type { Vec3 } from '@/viewport3d/types';

import { ricToPosition, threeToRicPosition } from './coordinates';

// The camera, grid and placement plane stay put, in "view" axes: X right, Y up,
// Z toward the default camera. Choosing a plane turns the RIC scene instead, so
// that plane faces the camera. Positive is always to the left.

type PlaneView = {
  /// Turns scene axes (see ricToPosition) into view axes. XYZ Euler, radians.
  rotation: Vec3;
  /// Index of the RIC axis perpendicular to the plane.
  normalAxis: 0 | 1 | 2;
  /// Whether the vertical axis of the plane is positive up (1) or down (-1).
  verticalSign: 1 | -1;
};

const QUARTER_TURN = Math.PI / 2;

export const PLANE_VIEWS: Record<ProximityPlane, PlaneView> = {
  // R up, I left, seen from +C.
  RI: { rotation: [0, 0, 0], normalAxis: 2, verticalSign: 1 },
  // I left, C down, seen from above the chief (+R), looking at the Earth.
  IC: { rotation: [QUARTER_TURN, 0, 0], normalAxis: 0, verticalSign: -1 },
  // R up, C left, seen from behind the chief (-I).
  RC: { rotation: [0, -QUARTER_TURN, 0], normalAxis: 1, verticalSign: 1 },
};

const sceneToView = (plane: ProximityPlane): Quaternion =>
  new Quaternion().setFromEuler(new Euler(...PLANE_VIEWS[plane].rotation));

export const ricToView = (plane: ProximityPlane, ric: Vec3): Vector3 =>
  new Vector3(...ricToPosition(ric)).applyQuaternion(sceneToView(plane));

export const viewToRic = (plane: ProximityPlane, point: Vector3): Vec3 =>
  threeToRicPosition(point.clone().applyQuaternion(sceneToView(plane).invert()));
