import { useMemo } from 'react';
import { Billboard, GizmoHelper, Line, Sphere, Text } from '@react-three/drei';

import { selectDockOffsetPx, useUI } from '@/stores/ui';
import type { Vec3 } from '@/viewport3d/types';

import { AXES, AXES_GIZMO } from './constants';
import { ricToPosition } from './coordinates';

type AxisProps = {
  direction: Vec3;
  color: string;
  label: string;
};

function Axis({ direction, color, label }: AxisProps) {
  const end: Vec3 = [
    direction[0] * AXES_GIZMO.lineLength,
    direction[1] * AXES_GIZMO.lineLength,
    direction[2] * AXES_GIZMO.lineLength,
  ];
  return (
    <group>
      <Line points={[[0, 0, 0], end]} color={color} lineWidth={AXES_GIZMO.lineWidth} />
      <Sphere
        args={[AXES_GIZMO.sphereRadius, AXES_GIZMO.sphereSegments, AXES_GIZMO.sphereSegments]}
        position={end}
      >
        <meshBasicMaterial color={color} />
      </Sphere>
      <Billboard position={end}>
        <Text
          fontSize={AXES_GIZMO.labelFontSize}
          color={AXES_GIZMO.labelColor}
          anchorX="center"
          anchorY="middle"
          fontWeight="bold"
          renderOrder={1}
          material-depthTest={false}
        >
          {label}
        </Text>
      </Billboard>
    </group>
  );
}

export default function RICAxes() {
  const dockOffsetPx = useUI(selectDockOffsetPx);
  // Lift by the dock's contribution to the chrome stack; the static base already
  // accounts for the legend's clearance in the dock-hidden ("fine") baseline.
  // Memoized so GizmoHelper doesn't see a fresh tuple reference per render.
  const margin = useMemo<[number, number]>(() => {
    const [mx, my] = AXES_GIZMO.margin;
    return [mx, my + dockOffsetPx];
  }, [dockOffsetPx]);

  return (
    <GizmoHelper alignment="bottom-right" margin={margin}>
      <group scale={AXES_GIZMO.scale}>
        <Axis direction={ricToPosition([1, 0, 0])} color={AXES.R.color} label={AXES.R.label} />
        <Axis direction={ricToPosition([0, 1, 0])} color={AXES.I.color} label={AXES.I.label} />
        <Axis direction={ricToPosition([0, 0, 1])} color={AXES.C.color} label={AXES.C.label} />
      </group>
    </GizmoHelper>
  );
}
