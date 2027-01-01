import { useMemo, useState } from 'react';
import { Billboard, GizmoHelper, Line, Sphere, Text, useCursor } from '@react-three/drei';

import { type ProximityPlane, selectDockOffsetPx, useUI } from '@/stores/ui';
import type { Vec3 } from '@/viewport3d/types';

import { AXES, AXES_GIZMO, PLACEMENT_MAX_DRAG_PX } from './constants';
import { ricToPosition } from './coordinates';
import { PLANE_VIEWS } from './viewPlane';

type RicAxis = keyof typeof AXES;

const DIRECTIONS: Record<RicAxis, Vec3> = {
  R: ricToPosition([1, 0, 0]),
  I: ricToPosition([0, 1, 0]),
  C: ricToPosition([0, 0, 1]),
};

// Clicking a head looks along that axis, which shows the plane of the other two.
const PLANE_ACROSS: Record<RicAxis, ProximityPlane> = { R: 'IC', I: 'RC', C: 'RI' };

function Axis({ axis }: { axis: RicAxis }) {
  const direction = DIRECTIONS[axis];
  const { color, label } = AXES[axis];
  const end: Vec3 = [
    direction[0] * AXES_GIZMO.lineLength,
    direction[1] * AXES_GIZMO.lineLength,
    direction[2] * AXES_GIZMO.lineLength,
  ];
  const setPlane = useUI((s) => s.setProximityPlane);
  const [hovered, setHovered] = useState(false);
  useCursor(hovered);

  return (
    <group>
      <Line points={[[0, 0, 0], end]} color={color} lineWidth={AXES_GIZMO.lineWidth} />
      <Sphere
        args={[AXES_GIZMO.sphereRadius, AXES_GIZMO.sphereSegments, AXES_GIZMO.sphereSegments]}
        position={end}
        scale={hovered ? AXES_GIZMO.hoverScale : 1}
      >
        <meshBasicMaterial color={color} />
      </Sphere>
      {/* Invisible and larger than the head, so it is easy to hit. */}
      <Sphere
        args={[AXES_GIZMO.hitRadius, AXES_GIZMO.sphereSegments, AXES_GIZMO.sphereSegments]}
        position={end}
        visible={false}
        onClick={(e) => {
          // A drag that ends here was turning the camera.
          if (e.delta > PLACEMENT_MAX_DRAG_PX) return;
          e.stopPropagation();
          setPlane(PLANE_ACROSS[axis]);
        }}
        onPointerOver={(e) => {
          e.stopPropagation();
          setHovered(true);
        }}
        onPointerOut={() => setHovered(false)}
      />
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
  const plane = useUI((s) => s.proximityView.plane);
  // Lift by the dock's contribution to the chrome stack; the static base already
  // accounts for the legend's clearance in the dock-hidden ("fine") baseline.
  // Memoized so GizmoHelper doesn't see a fresh tuple reference per render.
  const margin = useMemo<[number, number]>(() => {
    const [mx, my] = AXES_GIZMO.margin;
    return [mx, my + dockOffsetPx];
  }, [dockOffsetPx]);

  return (
    <GizmoHelper alignment="bottom-right" margin={margin}>
      <group scale={AXES_GIZMO.scale} rotation={PLANE_VIEWS[plane].rotation}>
        <Axis axis="R" />
        <Axis axis="I" />
        <Axis axis="C" />
      </group>
    </GizmoHelper>
  );
}
