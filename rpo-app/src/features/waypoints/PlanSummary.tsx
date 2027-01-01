import { PROPAGATOR_LABELS } from '@/features/drag/propagatorLabels';
import { selectIsEnriched, selectMissionSlot, usePlanner } from '@/stores/planner';
import { Caps } from '@/ui/Caps';
import { formatDurationShort, formatDvKmS } from '@/utils/format';

export function PlanSummary() {
  const slot = usePlanner(selectMissionSlot);
  const isEnriched = usePlanner(selectIsEnriched);
  if (slot === null) return null;
  const { legs, total_dv_km_s: dv, total_duration_s: duration } = slot.mission;
  const dynamics = PROPAGATOR_LABELS[slot.propagator === 'j2' ? 'j2' : 'j2_drag'];
  return (
    <Caps>
      {`${legs.length} ${legs.length === 1 ? 'leg' : 'legs'} · ${formatDvKmS(dv)} · ${formatDurationShort(duration)} · ${dynamics}${isEnriched ? ' · enriched perch' : ''}`}
    </Caps>
  );
}
