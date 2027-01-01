import { match } from '@railway-ts/pipelines/result';

import type { MissionSlot } from '@/domain/missionPlan';
import { eciToRicRelativeState } from '@/wasm/ric';

const ABSOLUTE_TOLERANCE_KM = 0.05;
const RELATIVE_TOLERANCE = 0.01;

/// Distance between where the plan's first leg starts and where the deputy is
/// at mission start, or `null` when it is within linearization error.
///
/// The server flies the plan's burns from the deputy's actual state. When the
/// plan assumes a different start (an accepted safety-enriched perch changes
/// the planned ROE but not the arrival state), the whole offset shows up as
/// position error and has nothing to do with model fidelity.
export function planStartOffsetKm({ mission, chief, deputy }: MissionSlot): number | null {
  const planned = mission.legs[0]?.trajectory[0]?.ric.position_ric_km;
  if (planned === undefined) return null;
  return match(eciToRicRelativeState(chief, deputy), {
    ok: ({ position_ric_km: actual }) => {
      const offset = Math.hypot(...actual.map((x, i) => x - planned[i]));
      const tolerance = ABSOLUTE_TOLERANCE_KM + RELATIVE_TOLERANCE * Math.hypot(...actual);
      return offset > tolerance ? offset : null;
    },
    err: () => null,
  });
}
