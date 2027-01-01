import { useShallow } from 'zustand/react/shallow';

import { type PhaseKey, type PhaseState, usePlanner } from '@/stores/planner';
import { type RunState, useRuns } from '@/stores/runs';

const overlay = (planned: PhaseState, status: RunState<unknown>['status']): PhaseState => {
  if (status === 'running') return 'active';
  return status === 'done' ? 'done' : planned;
};

/// Phase states as shown to the user: planning phases come from the planner,
/// while Validate and Monte Carlo reflect their server runs. Monte Carlo shows as
/// locked until the plan is validated.
export function usePhaseStates(): Record<PhaseKey, PhaseState> {
  const { xfr, px, val, mc } = usePlanner(
    useShallow((s) => ({
      xfr: s.phases.xfr.state,
      px: s.phases.px.state,
      val: s.phases.val.state,
      mc: s.phases.mc.state,
    })),
  );
  const { valRun, mcRun } = useRuns(
    useShallow((s) => ({ valRun: s.val.status, mcRun: s.mc.status })),
  );
  return {
    xfr,
    px,
    val: overlay(val, valRun),
    mc: overlay(valRun === 'done' ? mc : 'locked', mcRun),
  };
}
