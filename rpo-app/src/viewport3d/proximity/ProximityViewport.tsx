import { useMemo } from 'react';
import { OrbitControls, PerspectiveCamera } from '@react-three/drei';
import { Canvas } from '@react-three/fiber';
import { useShallow } from 'zustand/react/shallow';

import { PRESETS, type SpacecraftConfig } from '@/domain/spacecraft';
import { loadedVector, useConfig } from '@/stores/configuration';
import { planVerdict, selectTransfer, usePlanner } from '@/stores/planner';
import type { Vec3 } from '@/viewport3d/types';

import CelestialIndicator from './CelestialIndicator';
import { CELESTIAL_TINTS, ORBIT_CONTROLS } from './constants';
import Grid from './Grid';
import KeepOutSphere from './KeepOutSphere';
import PlacementPlane from './PlacementPlane';
import PlannedTrajectory from './PlannedTrajectory';
import RICAxes from './RICAxes';
import {
  computeCelestialDirsRic,
  computeDeputyPositionRicM,
  computePlanGeometry,
  computeScale,
  ricKmToM,
} from './scene';
import VehicleMesh from './VehicleMesh';
import WaypointMarkers from './WaypointMarkers';

const CHIEF_ORIGIN_RIC_M: Vec3 = [0, 0, 0];

const FALLBACK_CONFIG: SpacecraftConfig = {
  preset: 'Servicer 500kg',
  ...PRESETS['Servicer 500kg'],
};

export default function ProximityViewport() {
  const { chiefConfig, deputyConfig, chiefState, deputyState } = useConfig(
    useShallow((s) => ({
      chiefConfig: s.chiefConfig?.values ?? FALLBACK_CONFIG,
      deputyConfig: s.deputyConfig?.values ?? FALLBACK_CONFIG,
      chiefState: s.chiefState,
      deputyState: s.deputyState,
    })),
  );
  const transfer = usePlanner(selectTransfer);
  const { plan, waypoints, keepOutKm, canPlace } = usePlanner(
    useShallow((s) => ({
      plan: s.missionPlan,
      waypoints: s.waypoints,
      keepOutKm: s.safetyConfig.min_distance_3d_km,
      canPlace: s.phases.px.state === 'active',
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
  const scale = useMemo(
    () =>
      computeScale([
        ...(deputyRicM ? [deputyRicM] : []),
        ...waypointsRicM.map((w) => w.positionRicM),
        ...geometry.legPathsRicM.flat(),
      ]),
    [deputyRicM, waypointsRicM, geometry],
  );
  const celestials = useMemo(() => computeCelestialDirsRic(chiefVector), [chiefVector]);

  return (
    <div className="h-full w-full">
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

        <Grid sizeM={scale.extentM} sectionSizeM={scale.sectionM} />
        <RICAxes />

        {chiefVector && (
          <VehicleMesh
            vehicle="chief"
            config={chiefConfig}
            positionRicM={CHIEF_ORIGIN_RIC_M}
            scale={scale.spacecraftScale}
            labelFontSizeM={scale.labelFontSizeM}
          />
        )}
        {chiefVector && deputyVector && deputyRicM && (
          <VehicleMesh
            vehicle="deputy"
            config={deputyConfig}
            positionRicM={deputyRicM}
            scale={scale.spacecraftScale}
            labelFontSizeM={scale.labelFontSizeM}
          />
        )}

        {canPlace && <PlacementPlane sizeM={scale.extentM} sectionM={scale.sectionM} />}
        <PlannedTrajectory
          geometry={geometry}
          closest={verdict?.closest ?? null}
          sectionM={scale.sectionM}
        />
        <WaypointMarkers
          waypoints={waypointsRicM}
          sectionM={scale.sectionM}
          labelFontSizeM={scale.labelFontSizeM}
        />
        {waypoints.length > 0 && (
          <KeepOutSphere radiusM={keepOutKm * 1000} violated={verdict?.keepOutViolated ?? false} />
        )}

        {celestials.earth && (
          <CelestialIndicator
            dir={celestials.earth}
            gridExtentM={scale.extentM}
            body="earth"
            color={CELESTIAL_TINTS.earth}
          />
        )}
        {celestials.sun && (
          <CelestialIndicator
            dir={celestials.sun}
            gridExtentM={scale.extentM}
            body="sun"
            color={CELESTIAL_TINTS.sun}
          />
        )}
        {celestials.moon && (
          <CelestialIndicator
            dir={celestials.moon}
            gridExtentM={scale.extentM}
            body="moon"
            color={CELESTIAL_TINTS.moon}
          />
        )}

        <OrbitControls
          enablePan
          enableDamping={ORBIT_CONTROLS.enableDamping}
          minDistance={scale.orbitMinM}
          maxDistance={scale.orbitMaxM}
        />
      </Canvas>
    </div>
  );
}
