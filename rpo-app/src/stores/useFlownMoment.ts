import { useMemo } from 'react';

import { flownPositionAt } from '@/domain/flownPath';

import { selectFlownLegs, useRuns } from './runs';
import type { MissionMoment } from './useMissionMoment';

/// The deputy at the playhead as full physics flew it.
export type FlownMoment = {
  deputyRicKm: [number, number, number];
  /// Distance to the planned position at the same time.
  offPlanKm: number;
};

/// `null` without a validated plan.
export function useFlownMoment(moment: MissionMoment | null): FlownMoment | null {
  const legs = useRuns(selectFlownLegs);
  return useMemo(() => {
    if (moment === null || legs === null) return null;
    const flown = flownPositionAt(legs[moment.legIndex] ?? [], moment.atS);
    if (flown === null) return null;
    const planned = moment.deputyRicKm;
    return {
      deputyRicKm: flown,
      offPlanKm: Math.hypot(...flown.map((x, axis) => x - planned[axis])),
    };
  }, [legs, moment]);
}
