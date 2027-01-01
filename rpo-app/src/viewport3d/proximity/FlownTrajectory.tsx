import { useMemo } from 'react';
import { Line, Sphere } from '@react-three/drei';

import { flownLegPath, type FlownSample } from '@/domain/flownPath';
import { selectFlownLegs, useRuns } from '@/stores/runs';
import { useUI } from '@/stores/ui';
import { useFlownMoment } from '@/stores/useFlownMoment';
import { useMissionMoment } from '@/stores/useMissionMoment';

import {
  FLOWN_LINE_WIDTH_PX,
  FLOWN_SEGMENTS_PER_LEG,
  PLAN_COLORS,
  PLAN_MARKER_RATIOS,
} from './constants';
import { ricToPosition } from './coordinates';
import { ricKmToM } from './scene';

/**
 * The plan as full physics flew it, over the planned path. Shown while the
 * current plan has a validation.
 */
export default function FlownTrajectory({ sectionM }: { sectionM: number }) {
  const shown = useUI((s) => s.showFlownPath);
  const legs = useRuns(selectFlownLegs);
  return shown && legs ? (
    <group>
      <FlownPath legs={legs} sectionM={sectionM} />
      <FlownMarker sectionM={sectionM} />
    </group>
  ) : null;
}

type FlownPathProps = { legs: readonly (readonly FlownSample[])[]; sectionM: number };

function FlownPath({ legs, sectionM }: FlownPathProps) {
  const paths = useMemo(
    () =>
      legs
        .filter((leg) => leg.length > 1)
        .map((leg) =>
          flownLegPath(leg, FLOWN_SEGMENTS_PER_LEG).map((p) => ricToPosition(ricKmToM(p))),
        ),
    [legs],
  );
  const dashM = PLAN_MARKER_RATIOS.flownDash * sectionM;
  return paths.map((points, leg) => (
    <Line
      key={`flown-${leg}`}
      points={points}
      color={PLAN_COLORS.flown}
      lineWidth={FLOWN_LINE_WIDTH_PX}
      dashed
      dashSize={dashM}
      gapSize={dashM}
      // Drawn last and without a depth check: a line a few meters behind the plan
      // would vanish into it.
      renderOrder={1}
      depthTest={false}
      transparent
    />
  ));
}

/** Where the deputy really is at the playhead, joined to where it was planned. */
function FlownMarker({ sectionM }: { sectionM: number }) {
  const moment = useMissionMoment();
  const flown = useFlownMoment(moment);
  if (moment === null || flown === null) return null;
  const position = ricToPosition(ricKmToM(flown.deputyRicKm));
  const planned = ricToPosition(ricKmToM(moment.deputyRicKm));
  return (
    <group>
      <Line points={[planned, position]} color={PLAN_COLORS.flown} lineWidth={1} />
      <Sphere args={[PLAN_MARKER_RATIOS.flownRadius * sectionM, 12, 12]} position={position}>
        <meshBasicMaterial color={PLAN_COLORS.flown} />
      </Sphere>
    </group>
  );
}
