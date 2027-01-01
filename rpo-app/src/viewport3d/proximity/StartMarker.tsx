import { Sphere } from '@react-three/drei';

import { PLAN_COLORS, PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';
import { useMarkerHover } from './hover';
import MarkerLabel from './MarkerLabel';
import type { StopMarker } from './markers';

type Props = { start: StopMarker; sectionM: number; labelFontSizeM: number };

/** Where the deputy is when the plan begins. */
export default function StartMarker({ start, sectionM, labelFontSizeM }: Props) {
  const hover = useMarkerHover(start.info, start.positionRicM);
  return (
    <group position={ricToPosition(start.positionRicM)}>
      <Sphere args={[PLAN_MARKER_RATIOS.startRadius * sectionM, 16, 16]}>
        <meshBasicMaterial color={PLAN_COLORS.start} />
      </Sphere>
      <Sphere
        args={[PLAN_MARKER_RATIOS.hoverRadius * sectionM, 12, 12]}
        visible={false}
        {...hover}
      />
      <MarkerLabel
        text="Start"
        color={PLAN_COLORS.start}
        side="above"
        offsetM={PLAN_MARKER_RATIOS.labelOffset * sectionM}
        fontSizeM={labelFontSizeM}
      />
    </group>
  );
}
