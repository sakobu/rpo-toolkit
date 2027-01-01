import { type ComponentRef, useEffect, useEffectEvent } from 'react';
import type { OrbitControls } from '@react-three/drei';
import { useThree } from '@react-three/fiber';

import { useUI } from '@/stores/ui';

/** Turns the camera square to the grid whenever a plane is picked. */
export default function SquareCamera({ distanceM }: { distanceM: number }) {
  const view = useUI((s) => s.proximityView);
  const get = useThree((s) => s.get);

  const square = useEffectEvent(() => {
    const controls = get().controls as ComponentRef<typeof OrbitControls> | null;
    if (controls === null) return;
    // An update without damping uses up any spin left from the last drag, which
    // would otherwise tilt the new view.
    const { enableDamping } = controls;
    controls.enableDamping = false;
    controls.update();
    controls.target.set(0, 0, 0);
    controls.object.position.set(0, 0, distanceM);
    controls.update();
    controls.enableDamping = enableDamping;
  });

  useEffect(() => square(), [view]);

  return null;
}
