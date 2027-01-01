import { useMemo } from 'react';

import {
  judgeMonteCarlo,
  judgePlan,
  judgeTransfer,
  judgeValidation,
  type Verdict,
} from '@/domain/verdict';

import { useAnalysis } from './analysis';
import { planVerdict, selectMissionSlot, selectTransfer, usePlanner } from './planner';
import { useRuns } from './runs';
import { cheapest, useTransferCost } from './transferCost';

export type StepVerdicts = Record<'xfr' | 'px' | 'val' | 'mc', Verdict | null>;

/** The verdict of each step that has one, `null` until there is a result. */
export function useVerdicts(): StepVerdicts {
  const plan = usePlanner((s) => s.missionPlan);
  const transfer = usePlanner(selectTransfer);
  // Half a curve could name the wrong transfer as the cheapest.
  const cost = useTransferCost((s) => (s.complete ? s.points : null));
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
      xfr: transfer ? judgeTransfer(transfer, cost && cheapest(cost)) : null,
      px: safety && limits ? judgePlan(safety, limits, uncertainty) : null,
      val: validation && limits ? judgeValidation(validation, limits) : null,
      mc: monteCarlo && limits ? judgeMonteCarlo(monteCarlo, limits) : null,
    };
  }, [transfer, cost, plan, limits, uncertainty, validation, monteCarlo]);
}
