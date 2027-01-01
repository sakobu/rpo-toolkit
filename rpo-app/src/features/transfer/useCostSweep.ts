import { useEffect } from 'react';

import type { PerchGeometry } from 'rpo-wasm';

import { loadedVector, useConfig } from '@/stores/configuration';
import { selectProximityConfig, usePlanner } from '@/stores/planner';
import { type CostSweepInput, sweepTransferCost } from '@/stores/transferCost';

/// Long enough to sit out a slider drag.
const SETTLE_MS = 250;

/** Recomputes the cost curve when something other than the flight time changes. */
export function useCostSweep(perch: PerchGeometry | null, direction: CostSweepInput['direction']) {
  const chief = useConfig((s) => loadedVector(s.chiefState));
  const deputy = useConfig((s) => loadedVector(s.deputyState));
  const proximityConfig = usePlanner((s) => s.proximityConfig);
  const chiefElements = usePlanner((s) =>
    s.classification.status === 'ok' && 'far_field' in s.classification.phase
      ? s.classification.phase.far_field.chief_elements
      : null,
  );

  useEffect(() => {
    if (!chief || !deputy || !chiefElements || !perch) return;
    let stop = () => {};
    const timer = setTimeout(() => {
      stop = sweepTransferCost(
        {
          chief_eci: chief,
          deputy_eci: deputy,
          perch,
          proximity: selectProximityConfig(proximityConfig),
          direction,
        },
        chiefElements,
      );
    }, SETTLE_MS);
    return () => {
      clearTimeout(timer);
      stop();
    };
  }, [chief, deputy, chiefElements, perch, proximityConfig, direction]);
}
