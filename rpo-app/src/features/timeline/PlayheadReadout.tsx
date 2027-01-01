import { useFlownMoment } from '@/stores/useFlownMoment';
import { useMissionMoment } from '@/stores/useMissionMoment';
import { formatClock, formatDistanceKm } from '@/utils/format';
import { vectorMag } from '@/utils/math';

/** Mission time at the playhead, with the leg and range there once planned, and how far off
 * the flown path is once validated. */
export function PlayheadReadout() {
  const moment = useMissionMoment();
  const flown = useFlownMoment(moment);
  return (
    <span className="ml-1 font-mono text-xs text-text-dim">
      T+ {formatClock(moment?.atS ?? 0)}
      {moment
        ? `, leg ${moment.legIndex + 1}, range ${formatDistanceKm(vectorMag(moment.deputyRicKm))}`
        : null}
      {flown ? `, flown path ${formatDistanceKm(flown.offPlanKm)} off plan` : null}
    </span>
  );
}
