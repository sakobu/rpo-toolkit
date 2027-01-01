import { useMemo } from 'react';
import { Line, Sphere } from '@react-three/drei';

import { type MissionAnalysis, useAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';

import {
  avoidanceBurns,
  legClosestPositions,
  shadowPaths,
  uncertaintyEllipsoids,
} from './analysisScene';
import BurnMarker from './BurnMarker';
import {
  ELLIPSOID_OPACITY,
  ELLIPSOID_SEGMENTS,
  PLAN_COLORS,
  PLAN_MARKER_RATIOS,
  SHADOW_LINE_OPACITY,
  SHADOW_LINE_WIDTH_PX,
} from './constants';

/**
 * Analysis drawn over the planned path: each leg's closest point, suggested
 * avoidance burns, the deputy's time in shadow, and 3-sigma ellipsoids.
 */
export default function AnalysisOverlay({ sectionM }: { sectionM: number }) {
  const analysis = useAnalysis((s) => s.analysis);
  return analysis ? <Overlay analysis={analysis} sectionM={sectionM} /> : null;
}

function Overlay({ analysis, sectionM }: { analysis: MissionAnalysis; sectionM: number }) {
  const showShadow = useUI((s) => s.showShadow);
  const showUncertainty = useUI((s) => s.showUncertainty);
  const shadows = useMemo(() => shadowPaths(analysis), [analysis]);
  const burns = useMemo(() => avoidanceBurns(analysis), [analysis]);
  const closest = useMemo(() => legClosestPositions(analysis), [analysis]);
  const ellipsoids = useMemo(
    () => (showUncertainty ? uncertaintyEllipsoids(analysis) : []),
    [analysis, showUncertainty],
  );

  return (
    <group>
      {closest.map((position, i) => (
        <Sphere
          key={`closest-${i}`}
          args={[PLAN_MARKER_RATIOS.legClosestRadius * sectionM, 12, 12]}
          position={position}
        >
          <meshBasicMaterial color={PLAN_COLORS.closest} />
        </Sphere>
      ))}
      {burns.map((burn, i) => (
        <BurnMarker
          key={`avoid-${i}`}
          burn={burn}
          sectionM={sectionM}
          color={PLAN_COLORS.avoidance}
        />
      ))}
      {showShadow &&
        shadows.map((points, i) => (
          <Line
            key={`shadow-${i}`}
            points={points}
            color={PLAN_COLORS.shadow}
            lineWidth={SHADOW_LINE_WIDTH_PX}
            opacity={SHADOW_LINE_OPACITY}
            transparent
            depthWrite={false}
          />
        ))}
      {ellipsoids.map((matrix, i) => (
        <mesh key={`ellipsoid-${i}`} matrix={matrix} matrixAutoUpdate={false}>
          <sphereGeometry args={[1, ELLIPSOID_SEGMENTS, ELLIPSOID_SEGMENTS]} />
          <meshBasicMaterial
            color={PLAN_COLORS.path}
            transparent
            opacity={ELLIPSOID_OPACITY}
            depthWrite={false}
          />
        </mesh>
      ))}
    </group>
  );
}
