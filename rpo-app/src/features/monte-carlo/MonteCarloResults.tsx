import { SidePanel } from '@/chrome/SidePanel';
import { selectMissionSlot, usePlanner } from '@/stores/planner';
import { useRuns } from '@/stores/runs';
import { useVerdicts } from '@/stores/useVerdicts';
import { VerdictLine } from '@/ui/VerdictLine';

import { MonteCarloReportView } from './MonteCarloReportView';

export function MonteCarloResults() {
  const run = useRuns((s) => s.mc);
  // Runs reset whenever the plan changes, so the current plan is the one flown.
  const slot = usePlanner(selectMissionSlot);
  const verdict = useVerdicts().mc;
  return run.status === 'done' && slot !== null ? (
    <SidePanel
      title="Monte Carlo results"
      intro={verdict ? <VerdictLine verdict={verdict} /> : null}
    >
      <MonteCarloReportView
        report={run.report}
        limits={slot.config.safety ?? null}
        missionDurationS={slot.mission.total_duration_s}
      />
    </SidePanel>
  ) : (
    <SidePanel
      title="Monte Carlo results"
      intro="Run the ensemble to see how the plan holds up with navigation, burn and spacecraft errors."
    />
  );
}
