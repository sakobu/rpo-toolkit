import { useMemo } from 'react';
import { Line } from '@react-three/drei';

import { type MissionAnalysis, useAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';

import { shadowPaths, uncertaintyEllipsoids } from './analysisScene';
import {
  ELLIPSOID_OPACITY,
  ELLIPSOID_SEGMENTS,
  PLAN_COLORS,
  SHADOW_LINE_OPACITY,
  SHADOW_LINE_WIDTH_PX,
} from './constants';

/** Eclipse arcs of the deputy and 3-sigma ellipsoids, over the planned trajectory. */
export default function AnalysisOverlay() {
  const analysis = useAnalysis((s) => s.analysis);
  return analysis ? <Overlay analysis={analysis} /> : null;
}

function Overlay({ analysis }: { analysis: MissionAnalysis }) {
  const showShadow = useUI((s) => s.showShadow);
  const showCovariance = useUI((s) => s.showCovariance);
  const shadows = useMemo(() => shadowPaths(analysis), [analysis]);
  const ellipsoids = useMemo(
    () => (showCovariance ? uncertaintyEllipsoids(analysis) : []),
    [analysis, showCovariance],
  );

  return (
    <group>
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
