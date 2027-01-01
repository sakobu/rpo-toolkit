import type { Vector3 } from 'three';

import type { Vec3 } from '@/viewport3d/types';

// RIC → Three.js scene position: R → +Y (up), I → -X (left), C → +Z (toward the
// default camera). I is negated because both frames are right-handed: with R up
// and C toward the viewer, C x R = I points left. +X would mirror the scene.
export function ricToPosition([r, i, c]: Vec3): Vec3 {
  return [-i, r, c];
}

export function threeToRicPosition(v: Vector3): Vec3 {
  return [v.y, -v.x, v.z];
}
