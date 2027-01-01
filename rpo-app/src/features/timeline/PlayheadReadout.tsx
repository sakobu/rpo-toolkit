import { useMissionMoment } from '@/stores/useMissionMoment';
import { formatClock, formatDistanceKm } from '@/utils/format';
import { vectorMag } from '@/utils/math';

/** Mission time at the playhead, with the leg and range there once planned. */
export function PlayheadReadout() {
  const moment = useMissionMoment();
  return (
    <span className="ml-1 font-mono text-[10px] text-text-dim">
      T+ {formatClock(moment?.atS ?? 0)}
      {moment
        ? `, leg ${moment.legIndex + 1}, range ${formatDistanceKm(vectorMag(moment.deputyRicKm))}`
        : null}
    </span>
  );
}
