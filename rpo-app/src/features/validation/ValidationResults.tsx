import { SidePanel } from '@/chrome/SidePanel';
import { useRuns } from '@/stores/runs';

import { ValidationReportView } from './ValidationReportView';

export function ValidationResults() {
  const run = useRuns((s) => s.val);
  return run.status === 'done' ? (
    <SidePanel title="Validation results">
      <ValidationReportView report={run.report} elapsedMs={run.elapsedMs} />
    </SidePanel>
  ) : (
    <SidePanel
      title="Validation results"
      intro="Run the validation to see how far the plan drifts from full physics."
    />
  );
}
