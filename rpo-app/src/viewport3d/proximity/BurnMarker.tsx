import { useMemo } from 'react';
import { Vector3 } from 'three';

import { PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';
import type { BurnArrow } from './scene';

type Props = { burn: BurnArrow; sectionM: number; color: string };

export default function BurnMarker({ burn, sectionM, color }: Props) {
  const args = useMemo(
    () =>
      [
        new Vector3(...ricToPosition(burn.directionRic)),
        new Vector3(...ricToPosition(burn.positionRicM)),
        PLAN_MARKER_RATIOS.burnLength * sectionM,
        color,
        PLAN_MARKER_RATIOS.burnHeadLength * sectionM,
        PLAN_MARKER_RATIOS.burnHeadWidth * sectionM,
      ] as const,
    [burn, sectionM, color],
  );
  return <arrowHelper args={[...args]} />;
}
