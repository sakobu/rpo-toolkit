import { Billboard, Sphere, Text } from '@react-three/drei';

import type { Vec3 } from '@/viewport3d/types';

import { PLAN_COLORS, PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';

type Props = {
  waypoints: readonly { id: number; positionRicM: Vec3 }[];
  sectionM: number;
  labelFontSizeM: number;
};

export default function WaypointMarkers({ waypoints, sectionM, labelFontSizeM }: Props) {
  return (
    <group>
      {waypoints.map(({ id, positionRicM }, index) => (
        <group key={id} position={ricToPosition(positionRicM)}>
          <Sphere args={[PLAN_MARKER_RATIOS.waypointRadius * sectionM, 16, 16]}>
            <meshBasicMaterial color={PLAN_COLORS.waypoint} />
          </Sphere>
          <Billboard position={[0, PLAN_MARKER_RATIOS.labelOffset * sectionM, 0]}>
            <Text
              fontSize={labelFontSizeM}
              color={PLAN_COLORS.waypoint}
              anchorX="center"
              anchorY="bottom"
              outlineWidth={labelFontSizeM * 0.03}
              outlineColor="#000000"
            >
              {`WP${index + 1}`}
            </Text>
          </Billboard>
        </group>
      ))}
    </group>
  );
}
