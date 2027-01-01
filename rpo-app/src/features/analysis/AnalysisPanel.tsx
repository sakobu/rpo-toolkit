import { ColaSection } from '@/features/cola/ColaSection';
import { useAnalysis } from '@/stores/analysis';

import { CovarianceSection } from './CovarianceSection';
import { EclipseSection } from './EclipseSection';
import { FreeDriftSection } from './FreeDriftSection';
import { PocaSection } from './PocaSection';

/** What-if analysis of the current plan. Every section follows each replan. */
export function AnalysisPanel() {
  const analysis = useAnalysis((s) => s.analysis);
  if (analysis === null) return null;
  return (
    <section aria-label="Plan analysis" className="flex flex-col gap-1.5">
      <PocaSection
        approaches={analysis.approaches}
        keepOutKm={analysis.keepOutKm}
        mission={analysis.mission}
      />
      <FreeDriftSection freeDrift={analysis.freeDrift} keepOutKm={analysis.keepOutKm} />
      <ColaSection
        cola={analysis.cola}
        approaches={analysis.approaches}
        keepOutKm={analysis.keepOutKm}
        mission={analysis.mission}
      />
      <CovarianceSection uncertainty={analysis.uncertainty} mission={analysis.mission} />
      <EclipseSection eclipse={analysis.eclipse} />
    </section>
  );
}
