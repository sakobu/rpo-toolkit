import { selectMissionSlot, usePlanner } from '@/stores/planner';
import { Caps } from '@/ui/Caps';
import { formatDurationShort, formatDvKmS } from '@/utils/format';

export function PlanSummary() {
  const slot = usePlanner(selectMissionSlot);
  if (slot === null) return null;
  const { legs, total_dv_km_s: dv, total_duration_s: duration } = slot.mission;
  return (
    <Caps>
      {`${legs.length} ${legs.length === 1 ? 'leg' : 'legs'} · ${formatDvKmS(dv)} · ${formatDurationShort(duration)}`}
    </Caps>
  );
}
