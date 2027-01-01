import {
  KEEP_OUT_OPACITY,
  KEEP_OUT_SEGMENTS,
  KEEP_OUT_VIOLATED_OPACITY,
  PLAN_COLORS,
} from './constants';

type Props = {
  radiusM: number;
  violated: boolean;
};

export default function KeepOutSphere({ radiusM, violated }: Props) {
  if (radiusM <= 0) return null;
  return (
    <mesh>
      <sphereGeometry args={[radiusM, KEEP_OUT_SEGMENTS, KEEP_OUT_SEGMENTS]} />
      <meshBasicMaterial
        color={PLAN_COLORS.keepOut}
        wireframe
        transparent
        opacity={violated ? KEEP_OUT_VIOLATED_OPACITY : KEEP_OUT_OPACITY}
        depthWrite={false}
      />
    </mesh>
  );
}
