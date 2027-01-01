import { useMemo } from 'react';
import { Line } from '@react-three/drei';

import { useUI } from '@/stores/ui';

import {
  FREE_DRIFT_LINE_OPACITY,
  FREE_DRIFT_LINE_WIDTH_PX,
  PLAN_COLORS,
  PLAN_LINE_WIDTH_PX,
} from './constants';
import { ricToPosition } from './coordinates';
import type { PlanGeometry } from './scene';

/** Planned trajectory of every leg, and its free drift on request. */
export default function PlannedTrajectory({ geometry }: { geometry: PlanGeometry }) {
  const showFreeDrift = useUI((s) => s.showFreeDrift);
  const legPaths = useMemo(
    () => geometry.legPathsRicM.map((path) => path.map(ricToPosition)),
    [geometry],
  );
  const freeDriftPaths = useMemo(
    () => geometry.freeDriftPathsRicM.map((path) => path.map(ricToPosition)),
    [geometry],
  );

  return (
    <group>
      {legPaths.map((points, leg) => (
        <Line
          key={`leg-${leg}`}
          points={points}
          color={PLAN_COLORS.path}
          lineWidth={PLAN_LINE_WIDTH_PX}
        />
      ))}
      {showFreeDrift &&
        freeDriftPaths.map((points, leg) => (
          <Line
            key={`abort-${leg}`}
            points={points}
            color={PLAN_COLORS.freeDrift}
            lineWidth={FREE_DRIFT_LINE_WIDTH_PX}
            opacity={FREE_DRIFT_LINE_OPACITY}
            transparent
          />
        ))}
    </group>
  );
}
