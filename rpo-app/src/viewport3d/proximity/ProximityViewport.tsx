import { useMemo, useState } from 'react';
import { OrbitControls, PerspectiveCamera } from '@react-three/drei';
import { Canvas } from '@react-three/fiber';
import { useShallow } from 'zustand/react/shallow';

import { DEFAULT_SPACECRAFT } from '@/domain/spacecraft';
import { loadedVector, useConfig } from '@/stores/configuration';
import { planVerdict, selectTransfer, usePlanner } from '@/stores/planner';
import { useUI } from '@/stores/ui';

import AnalysisOverlay from './AnalysisOverlay';
import { ORBIT_CONTROLS } from './constants';
import FlownTrajectory from './FlownTrajectory';
import Grid from './Grid';
import KeepOutSphere from './KeepOutSphere';
import MissionScene from './MissionScene';
import PlacementPlane from './PlacementPlane';
import PlaneSwitch from './PlaneSwitch';
import PlannedTrajectory from './PlannedTrajectory';
import RICAxes from './RICAxes';
import type { ProximityScale } from './scale';
import { computeDeputyPositionRicM, computePlanGeometry, computeScale, ricKmToM } from './scene';
import SquareCamera from './SquareCamera';
import { PLANE_VIEWS } from './viewPlane';
import WaypointMarkers from './WaypointMarkers';

type WaypointDrag = { id: number; scale: ProximityScale };

export default function ProximityViewport() {
  const { chiefConfig, deputyConfig, chiefState, deputyState } = useConfig(
    useShallow((s) => ({
      chiefConfig: s.chiefConfig?.values ?? DEFAULT_SPACECRAFT.chief,
      deputyConfig: s.deputyConfig?.values ?? DEFAULT_SPACECRAFT.deputy,
      chiefState: s.chiefState,
      deputyState: s.deputyState,
    })),
  );
  const plane = useUI((s) => s.proximityView.plane);
  const transfer = usePlanner(selectTransfer);
  const { plan, waypoints, keepOutKm, canEdit } = usePlanner(
    useShallow((s) => ({
      plan: s.missionPlan,
      waypoints: s.waypoints,
      keepOutKm: s.safetyConfig.min_distance_3d_km,
      canEdit: s.phases.px.state === 'active',
    })),
  );

  // Post-Lambert, render the perch (arrival) geometry. Before Accept (or in
  // the direct-to-proximity branch where no Lambert runs), fall back to the
  // user's configured departure states.
  const chiefVector = transfer?.perch_chief ?? loadedVector(chiefState);
  const deputyVector = transfer?.perch_deputy ?? loadedVector(deputyState);

  const deputyRicM = useMemo(
    () => computeDeputyPositionRicM(chiefVector, deputyVector),
    [chiefVector, deputyVector],
  );
  const waypointsRicM = useMemo(
    () => waypoints.map((w) => ({ id: w.id, positionRicM: ricKmToM(w.position_ric_km) })),
    [waypoints],
  );
  const geometry = useMemo(() => computePlanGeometry(plan), [plan]);
  const verdict = useMemo(() => planVerdict(plan), [plan]);
  const fittedScale = useMemo(
    () =>
      computeScale([
        ...(deputyRicM ? [deputyRicM] : []),
        ...waypointsRicM.map((w) => w.positionRicM),
        ...geometry.legPathsRicM.flat(),
      ]),
    [deputyRicM, waypointsRicM, geometry],
  );
  // Hold the grid and camera still while a waypoint is dragged. Refitting to
  // the changing path would move the scene under the pointer.
  const [drag, setDrag] = useState<WaypointDrag | null>(null);
  const scale = drag?.scale ?? fittedScale;

  return (
    <div className="relative h-full w-full">
      <Canvas dpr={[1, 2]}>
        <PerspectiveCamera
          makeDefault
          fov={50}
          position={[0, 0, scale.cameraDistanceM]}
          near={scale.nearPlaneM}
          far={scale.farPlaneM}
        />

        <ambientLight intensity={0.35} />
        <hemisphereLight args={['#8aa0c0', '#1a1f2c', 0.4]} />
        <directionalLight
          position={[scale.extentM, scale.extentM / 2, scale.extentM]}
          intensity={1.0}
        />

        <Grid
          sizeM={scale.extentM}
          sectionSizeM={scale.sectionM}
          verticalSign={PLANE_VIEWS[plane].verticalSign}
        />
        <RICAxes />

        {canEdit && (
          <PlacementPlane plane={plane} extentM={scale.extentM} sectionM={scale.sectionM} />
        )}

        <group rotation={PLANE_VIEWS[plane].rotation}>
          <MissionScene
            chiefConfig={chiefConfig}
            deputyConfig={deputyConfig}
            startChief={chiefVector}
            startDeputyRicM={deputyRicM}
            scale={scale}
          />

          <PlannedTrajectory
            geometry={geometry}
            closest={verdict?.closest ?? null}
            sectionM={scale.sectionM}
          />
          <FlownTrajectory sectionM={scale.sectionM} />
          <AnalysisOverlay sectionM={scale.sectionM} />
          <WaypointMarkers
            plane={plane}
            waypoints={waypointsRicM}
            sectionM={scale.sectionM}
            extentM={scale.extentM}
            labelFontSizeM={scale.labelFontSizeM}
            editable={canEdit}
            draggingId={drag?.id ?? null}
            onDragStart={(id) => setDrag({ id, scale: fittedScale })}
            onDragEnd={() => setDrag(null)}
          />
          {waypoints.length > 0 && (
            <KeepOutSphere
              radiusM={keepOutKm * 1000}
              violated={verdict?.keepOutViolated ?? false}
            />
          )}
        </group>

        <OrbitControls
          makeDefault
          enablePan
          enableDamping={ORBIT_CONTROLS.enableDamping}
          minDistance={scale.orbitMinM}
          maxDistance={scale.orbitMaxM}
        />
        <SquareCamera distanceM={scale.cameraDistanceM} />
      </Canvas>
      <PlaneSwitch />
    </div>
  );
}
