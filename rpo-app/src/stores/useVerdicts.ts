import { useMemo } from 'react';

import { judgeMonteCarlo, judgePlan, judgeValidation, type Verdict } from '@/domain/verdict';

import { useAnalysis } from './analysis';
import { planVerdict, selectMissionSlot, usePlanner } from './planner';
import { useRuns } from './runs';

export type StepVerdicts = Record<'px' | 'val' | 'mc', Verdict | null>;

/** The verdict of each step that has one, `null` until there is a result. */
export function useVerdicts(): StepVerdicts {
  const plan = usePlanner((s) => s.missionPlan);
  const limits = usePlanner((s) => selectMissionSlot(s)?.config.safety ?? null);
  const uncertainty = useAnalysis((s) =>
    s.analysis?.uncertainty.status === 'ok' ? s.analysis.uncertainty.value.summary : null,
  );
  // Runs reset whenever the plan changes, so its limits are the ones flown with.
  const validation = useRuns((s) => (s.val.status === 'done' ? s.val.report : null));
  const monteCarlo = useRuns((s) => (s.mc.status === 'done' ? s.mc.report : null));

  return useMemo(() => {
    const safety = planVerdict(plan);
    return {
      px: safety && limits ? judgePlan(safety, limits, uncertainty) : null,
      val: validation && limits ? judgeValidation(validation, limits) : null,
      mc: monteCarlo && limits ? judgeMonteCarlo(monteCarlo, limits) : null,
    };
  }, [plan, limits, uncertainty, validation, monteCarlo]);
}
