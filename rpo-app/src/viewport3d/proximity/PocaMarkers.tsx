import { Line, Sphere } from '@react-three/drei';

import { PLAN_COLORS, PLAN_MARKER_RATIOS } from './constants';
import { ricToPosition } from './coordinates';
import { useMarkerHover } from './hover';
import MarkerLabel from './MarkerLabel';
import type { PocaMarker } from './markers';

type SizeProps = { sectionM: number; labelFontSizeM: number };

/** The POCA of every leg. The one of the whole plan is joined to the chief. */
export default function PocaMarkers({
  pocas,
  ...size
}: SizeProps & { pocas: readonly PocaMarker[] }) {
  return (
    <group>
      {pocas.map((poca) => (
        <Marker key={poca.key} poca={poca} {...size} />
      ))}
    </group>
  );
}

function Marker({ poca, sectionM, labelFontSizeM }: SizeProps & { poca: PocaMarker }) {
  const { isMissionMinimum, positionRicM, info } = poca;
  const hover = useMarkerHover(info, positionRicM);
  const position = ricToPosition(positionRicM);
  const radius = isMissionMinimum
    ? PLAN_MARKER_RATIOS.pocaRadius
    : PLAN_MARKER_RATIOS.legPocaRadius;
  return (
    <group>
      {isMissionMinimum && (
        <Line points={[[0, 0, 0], position]} color={PLAN_COLORS.poca} lineWidth={1} />
      )}
      <group position={position}>
        <Sphere args={[radius * sectionM, 16, 16]}>
          <meshBasicMaterial color={PLAN_COLORS.poca} />
        </Sphere>
        <Sphere
          args={[PLAN_MARKER_RATIOS.hoverRadius * sectionM, 12, 12]}
          visible={false}
          {...hover}
        />
        {isMissionMinimum && (
          <MarkerLabel
            text="POCA"
            color={PLAN_COLORS.poca}
            side="right"
            offsetM={PLAN_MARKER_RATIOS.labelOffset * sectionM}
            fontSizeM={labelFontSizeM}
          />
        )}
      </group>
    </group>
  );
}
