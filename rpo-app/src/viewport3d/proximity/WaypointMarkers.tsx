import { useState } from 'react';
import { Billboard, Sphere, Text, useCursor } from '@react-three/drei';

import { usePlanner } from '@/stores/planner';
import type { ProximityPlane } from '@/stores/ui';
import type { Vec3 } from '@/viewport3d/types';

import { PLAN_COLORS, PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';
import { snapPositionKm } from './snap';
import { useWaypointDrag } from './useWaypointDrag';
import { PLANE_VIEWS } from './viewPlane';

type Props = {
  plane: ProximityPlane;
  waypoints: readonly { id: number; positionRicM: Vec3 }[];
  extentM: number;
  sectionM: number;
  labelFontSizeM: number;
  editable: boolean;
  draggingId: number | null;
  onDragStart: (id: number) => void;
  onDragEnd: () => void;
};

/** Numbered waypoint markers. While the plan is editable they can be dragged. */
export default function WaypointMarkers({
  plane,
  waypoints,
  extentM,
  sectionM,
  labelFontSizeM,
  editable,
  draggingId,
  onDragStart,
  onDragEnd,
}: Props) {
  const updateWaypoint = usePlanner((s) => s.updateWaypoint);
  const selectedId = usePlanner((s) => s.selectedWaypointId);
  const selectWaypoint = usePlanner((s) => s.selectWaypoint);
  const [hoveredId, setHoveredId] = useState<number | null>(null);
  const activeId = editable ? (draggingId ?? hoveredId) : null;
  useCursor(
    waypoints.some((w) => w.id === activeId),
    draggingId === null ? 'grab' : 'grabbing',
  );

  const handlePointerDown = useWaypointDrag({
    viewPlane: plane,
    draggingId,
    onDragStart: (id) => {
      selectWaypoint(id);
      onDragStart(id);
    },
    onDragEnd,
    onDrag: (id, positionRicM) => {
      const current = usePlanner.getState().waypoints.find((w) => w.id === id)?.position_ric_km;
      if (!current) return;
      const { normalAxis } = PLANE_VIEWS[plane];
      const held = { normalAxis, heldKm: current[normalAxis] };
      const next = snapPositionKm(positionRicM, held, { extentM, sectionM });
      // Most pointer moves stay within one snap step; replan only on a change.
      if (next.some((v, axis) => v !== current[axis]))
        updateWaypoint(id, { position_ric_km: next });
    },
  });

  return (
    <group>
      {waypoints.map(({ id, positionRicM }, index) => {
        const color =
          id === activeId || id === selectedId ? PLAN_COLORS.waypointActive : PLAN_COLORS.waypoint;
        return (
          <group key={id} position={ricToPosition(positionRicM)}>
            <Sphere args={[PLAN_MARKER_RATIOS.waypointRadius * sectionM, 16, 16]}>
              <meshBasicMaterial color={color} />
            </Sphere>
            {editable && (
              // Invisible and larger than the marker, so it is easy to grab.
              <Sphere
                args={[PLAN_MARKER_RATIOS.waypointGrabRadius * sectionM, 12, 12]}
                visible={false}
                onPointerDown={handlePointerDown(id, positionRicM)}
                onPointerOver={() => setHoveredId(id)}
                onPointerOut={() => setHoveredId((current) => (current === id ? null : current))}
              />
            )}
            <Billboard>
              <Text
                position={[0, PLAN_MARKER_RATIOS.labelOffset * sectionM, 0]}
                fontSize={labelFontSizeM}
                color={color}
                anchorX="center"
                anchorY="bottom"
                outlineWidth={labelFontSizeM * 0.03}
                outlineColor="#000000"
              >
                {`WP${index + 1}`}
              </Text>
            </Billboard>
          </group>
        );
      })}
    </group>
  );
}
