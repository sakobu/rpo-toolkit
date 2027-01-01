import { useMemo } from 'react';
import { Sphere } from '@react-three/drei';
import { Vector3 } from 'three';

import type { Vec3 } from '@/viewport3d/types';

import { PLAN_COLORS, PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';
import { useMarkerHover } from './hover';
import type { BurnArrow } from './markers';

const COLORS: Record<BurnArrow['kind'], string> = {
  planned: PLAN_COLORS.burn,
  cola: PLAN_COLORS.cola,
  suggested: PLAN_COLORS.colaSuggested,
};

type Props = { burn: BurnArrow; longestDvKmS: number; sectionM: number };

/** An arrow along the burn. Its length is in proportion to the delta-v. */
export default function BurnMarker({ burn, longestDvKmS, sectionM }: Props) {
  const { kind, directionRic, positionRicM, dvKmS, info } = burn;
  const lengthM = (dvKmS / longestDvKmS) * PLAN_MARKER_RATIOS.burnMaxLength * sectionM;
  const args = useMemo(() => {
    // A short arrow gets a smaller head, so that the head never adds length.
    const headM = Math.min(
      PLAN_MARKER_RATIOS.burnHeadLength * sectionM,
      lengthM * PLAN_MARKER_RATIOS.burnHeadMaxShare,
    );
    return [
      new Vector3(...ricToPosition(directionRic)),
      new Vector3(...ricToPosition(positionRicM)),
      lengthM,
      COLORS[kind],
      headM,
      headM * PLAN_MARKER_RATIOS.burnHeadAspect,
    ] as const;
  }, [kind, directionRic, positionRicM, lengthM, sectionM]);

  const tipRicM: Vec3 = [
    positionRicM[0] + directionRic[0] * lengthM,
    positionRicM[1] + directionRic[1] * lengthM,
    positionRicM[2] + directionRic[2] * lengthM,
  ];
  const hover = useMarkerHover(info, tipRicM);

  return (
    <group>
      <arrowHelper args={[...args]} />
      <Sphere
        args={[PLAN_MARKER_RATIOS.hoverRadius * sectionM, 12, 12]}
        position={ricToPosition(tipRicM)}
        visible={false}
        {...hover}
      />
    </group>
  );
}
