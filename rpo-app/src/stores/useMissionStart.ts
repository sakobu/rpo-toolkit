import { useMemo } from 'react';
import { useShallow } from 'zustand/react/shallow';

import type { MissionStart } from '@/domain/missionPlan';
import { useConfig } from '@/stores/configuration';
import { resolveMissionStart, usePlanner } from '@/stores/planner';

export function useMissionStart(): MissionStart | null {
  const inputs = usePlanner(
    useShallow((s) => ({
      phases: s.phases,
      transferSlot: s.transferSlot,
      perchDesign: s.perchDesign,
      planView: s.planView,
      classification: s.classification,
    })),
  );
  const chiefState = useConfig((s) => s.chiefState);
  const deputyState = useConfig((s) => s.deputyState);
  return useMemo(
    () => resolveMissionStart(inputs, chiefState, deputyState),
    [inputs, chiefState, deputyState],
  );
}
