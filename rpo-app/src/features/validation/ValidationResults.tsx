import { SidePanel } from '@/chrome/SidePanel';
import { useRuns } from '@/stores/runs';
import { useVerdicts } from '@/stores/useVerdicts';
import { VerdictLine } from '@/ui/VerdictLine';

import { ValidationReportView } from './ValidationReportView';

export function ValidationResults() {
  const run = useRuns((s) => s.val);
  const verdict = useVerdicts().val;
  return run.status === 'done' ? (
    <SidePanel
      title="Validation results"
      intro={verdict ? <VerdictLine verdict={verdict} /> : null}
    >
      <ValidationReportView report={run.report} elapsedMs={run.elapsedMs} />
    </SidePanel>
  ) : (
    <SidePanel
      title="Validation results"
      intro="Run the validation for the position error against full physics."
    />
  );
}
