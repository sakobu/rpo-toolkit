import { useMemo } from 'react';

import { selectMissionSlot, usePlanner } from '@/stores/planner';
import { Callout } from '@/ui/Callout';
import { formatDistanceKm } from '@/utils/format';

import { planStartOffsetKm } from './startOffset';

export function StartOffsetWarning() {
  const slot = usePlanner(selectMissionSlot);
  const offsetKm = useMemo(() => (slot === null ? null : planStartOffsetKm(slot)), [slot]);
  if (offsetKm === null) return null;
  return (
    <Callout tone="hold">
      <span className="text-[10px]">
        The plan starts {formatDistanceKm(offsetKm)} from the deputy&apos;s actual state. The server
        flies from the actual state, so results will include that offset.
      </span>
    </Callout>
  );
}
