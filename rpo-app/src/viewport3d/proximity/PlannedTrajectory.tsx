import { useMemo } from 'react';
import { Line, Sphere } from '@react-three/drei';
import { Vector3 } from 'three';

import type { ClosestPoint } from '@/domain/missionPlan';
import { useUI } from '@/stores/ui';

import {
  ABORT_LINE_OPACITY,
  ABORT_LINE_WIDTH_PX,
  PLAN_COLORS,
  PLAN_LINE_WIDTH_PX,
  PLAN_MARKER_RATIOS,
} from './constants';
import { ricToPosition } from './coordinates';
import { type BurnArrow, type PlanGeometry, ricKmToM } from './scene';

type Props = {
  geometry: PlanGeometry;
  closest: ClosestPoint | null;
  sectionM: number;
};

/**
 * Planned coast arcs, a burn arrow at each end of every leg, and the point of
 * closest approach joined to the chief. Arrows show direction only; magnitudes
 * are in the sidebar. Missed-burn paths draw on request.
 */
export default function PlannedTrajectory({ geometry, closest, sectionM }: Props) {
  const showAbortPaths = useUI((s) => s.showAbortPaths);
  const legPaths = useMemo(
    () => geometry.legPathsRicM.map((path) => path.map(ricToPosition)),
    [geometry],
  );
  const abortPaths = useMemo(
    () => geometry.abortPathsRicM.map((path) => path.map(ricToPosition)),
    [geometry],
  );
  const closestPosition = closest ? ricToPosition(ricKmToM(closest.position_ric_km)) : null;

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
      {showAbortPaths &&
        abortPaths.map((points, leg) => (
          <Line
            key={`abort-${leg}`}
            points={points}
            color={PLAN_COLORS.abort}
            lineWidth={ABORT_LINE_WIDTH_PX}
            opacity={ABORT_LINE_OPACITY}
            transparent
          />
        ))}
      {geometry.burns.map((burn, index) => (
        <BurnMarker key={`burn-${index}`} burn={burn} sectionM={sectionM} />
      ))}
      {closestPosition && (
        <group>
          <Line points={[[0, 0, 0], closestPosition]} color={PLAN_COLORS.closest} lineWidth={1} />
          <Sphere
            args={[PLAN_MARKER_RATIOS.closestRadius * sectionM, 16, 16]}
            position={closestPosition}
          >
            <meshBasicMaterial color={PLAN_COLORS.closest} />
          </Sphere>
        </group>
      )}
    </group>
  );
}

function BurnMarker({ burn, sectionM }: { burn: BurnArrow; sectionM: number }) {
  const args = useMemo(
    () =>
      [
        new Vector3(...ricToPosition(burn.directionRic)),
        new Vector3(...ricToPosition(burn.positionRicM)),
        PLAN_MARKER_RATIOS.burnLength * sectionM,
        PLAN_COLORS.burn,
        PLAN_MARKER_RATIOS.burnHeadLength * sectionM,
        PLAN_MARKER_RATIOS.burnHeadWidth * sectionM,
      ] as const,
    [burn, sectionM],
  );
  return <arrowHelper args={[...args]} />;
}
