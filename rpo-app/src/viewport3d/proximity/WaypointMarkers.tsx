import { useState } from 'react';
import { Sphere, useCursor } from '@react-three/drei';
import type { ThreeEvent } from '@react-three/fiber';

import { stopName } from '@/domain/burns';
import { usePlanner } from '@/stores/planner';
import type { ProximityPlane } from '@/stores/ui';
import type { Vec3 } from '@/viewport3d/types';

import { PLAN_COLORS, PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';
import { useMarkerHover } from './hover';
import MarkerLabel from './MarkerLabel';
import type { MarkerInfo, StopMarker } from './markers';
import { snapPositionKm } from './snap';
import { useWaypointDrag } from './useWaypointDrag';
import { PLANE_VIEWS } from './viewPlane';

type Props = {
  plane: ProximityPlane;
  waypoints: readonly { id: number; positionRicM: Vec3 }[];
  /// The solved stops, with the start at index 0. Empty while there is no plan.
  stops: readonly StopMarker[];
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
  stops,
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
          <WaypointMarker
            key={id}
            name={stopName(index + 1)}
            positionRicM={positionRicM}
            info={stops[index + 1]?.info ?? null}
            color={color}
            sectionM={sectionM}
            labelFontSizeM={labelFontSizeM}
            onPointerDown={editable ? handlePointerDown(id, positionRicM) : undefined}
            onHoverChange={(hovered) =>
              setHoveredId((current) => (hovered ? id : current === id ? null : current))
            }
          />
        );
      })}
    </group>
  );
}

type WaypointMarkerProps = {
  name: string;
  positionRicM: Vec3;
  /// `null` while the waypoint is not part of a solved plan.
  info: MarkerInfo | null;
  color: string;
  sectionM: number;
  labelFontSizeM: number;
  onPointerDown?: (e: ThreeEvent<PointerEvent>) => void;
  onHoverChange: (hovered: boolean) => void;
};

function WaypointMarker({
  name,
  positionRicM,
  info,
  color,
  sectionM,
  labelFontSizeM,
  onPointerDown,
  onHoverChange,
}: WaypointMarkerProps) {
  const hover = useMarkerHover(info, positionRicM);
  return (
    <group position={ricToPosition(positionRicM)}>
      <Sphere args={[PLAN_MARKER_RATIOS.waypointRadius * sectionM, 16, 16]}>
        <meshBasicMaterial color={color} />
      </Sphere>
      {/* Invisible and larger than the marker, so it is easy to grab. */}
      <Sphere
        args={[PLAN_MARKER_RATIOS.waypointGrabRadius * sectionM, 12, 12]}
        visible={false}
        onPointerDown={onPointerDown}
        onPointerOver={() => {
          hover.onPointerOver();
          onHoverChange(true);
        }}
        onPointerOut={() => {
          hover.onPointerOut();
          onHoverChange(false);
        }}
      />
      <MarkerLabel
        text={name}
        color={color}
        side="above"
        offsetM={PLAN_MARKER_RATIOS.labelOffset * sectionM}
        fontSizeM={labelFontSizeM}
      />
    </group>
  );
}
