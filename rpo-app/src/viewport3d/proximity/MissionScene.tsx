import { useMemo } from 'react';

import type { SpacecraftConfig } from '@/domain/spacecraft';
import type { StateVectorInput } from '@/domain/stateVector';
import { useMissionMoment } from '@/stores/useMissionMoment';
import type { Vec3 } from '@/viewport3d/types';

import CelestialIndicator from './CelestialIndicator';
import { CELESTIAL_TINTS } from './constants';
import type { ProximityScale } from './scale';
import { computeCelestialDirsRic, ricKmToM } from './scene';
import VehicleMesh from './VehicleMesh';

const CHIEF_ORIGIN_RIC_M: Vec3 = [0, 0, 0];
const BODIES = ['earth', 'sun', 'moon'] as const;

type Props = {
  chiefConfig: SpacecraftConfig;
  deputyConfig: SpacecraftConfig;
  /// Where things stand before there is a plan to move through.
  startChief: StateVectorInput | null;
  startDeputyRicM: Vec3 | null;
  scale: ProximityScale;
};

/**
 * Everything that moves with the playhead. The chief is the origin of this
 * frame, so its travel around the orbit shows as the Sun and Moon turning
 * around it while the deputy moves along the plan.
 */
export default function MissionScene({
  chiefConfig,
  deputyConfig,
  startChief,
  startDeputyRicM,
  scale,
}: Props) {
  const moment = useMissionMoment();
  const chief = moment?.chief ?? startChief;
  const deputyRicM = moment ? ricKmToM(moment.deputyRicKm) : startDeputyRicM;
  const celestials = useMemo(() => computeCelestialDirsRic(chief), [chief]);

  return (
    <>
      {chief && (
        <VehicleMesh
          vehicle="chief"
          config={chiefConfig}
          positionRicM={CHIEF_ORIGIN_RIC_M}
          scale={scale.spacecraftScale}
          labelFontSizeM={scale.labelFontSizeM}
        />
      )}
      {deputyRicM && (
        <VehicleMesh
          vehicle="deputy"
          config={deputyConfig}
          positionRicM={deputyRicM}
          scale={scale.spacecraftScale}
          labelFontSizeM={scale.labelFontSizeM}
        />
      )}
      {BODIES.map((body) => {
        const dir = celestials[body];
        return dir ? (
          <CelestialIndicator
            key={body}
            dir={dir}
            gridExtentM={scale.extentM}
            body={body}
            color={CELESTIAL_TINTS[body]}
          />
        ) : null;
      })}
    </>
  );
}
