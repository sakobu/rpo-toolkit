import { PROXIMITY_PLANES, selectDockOffsetPx, useUI } from '@/stores/ui';
import { SegControl } from '@/ui/SegControl';

// Clears the axis gizmo below it at every camera angle.
const GIZMO_CLEARANCE_PX = 176;

/** Picks the plane that faces the camera. Picking it again squares the view. */
export default function PlaneSwitch() {
  const plane = useUI((s) => s.proximityView.plane);
  const setPlane = useUI((s) => s.setProximityPlane);
  const dockOffsetPx = useUI(selectDockOffsetPx);

  return (
    <div
      role="group"
      aria-label="view plane"
      style={{ bottom: dockOffsetPx + GIZMO_CLEARANCE_PX }}
      className="absolute right-4 z-30 flex w-32 justify-center gap-0.5 text-[10px]"
    >
      {PROXIMITY_PLANES.map((p) => (
        <SegControl key={p} active={p === plane} onClick={() => setPlane(p)}>
          {p}
        </SegControl>
      ))}
    </div>
  );
}
