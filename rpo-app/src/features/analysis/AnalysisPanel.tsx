import { useAnalysis } from '@/stores/analysis';

import { ApproachSection } from './ApproachSection';
import { AvoidanceSection } from './AvoidanceSection';
import { EclipseSection } from './EclipseSection';
import { MissedBurnSection } from './MissedBurnSection';
import { UncertaintySection } from './UncertaintySection';

/** What-if analysis of the current plan. Every section follows each replan. */
export function AnalysisPanel() {
  const analysis = useAnalysis((s) => s.analysis);
  if (analysis === null) return null;
  return (
    <section aria-label="plan analysis" className="flex flex-col gap-1.5">
      <ApproachSection approaches={analysis.approaches} keepOutKm={analysis.keepOutKm} />
      <MissedBurnSection missedBurns={analysis.missedBurns} keepOutKm={analysis.keepOutKm} />
      <AvoidanceSection
        avoidance={analysis.avoidance}
        approaches={analysis.approaches}
        keepOutKm={analysis.keepOutKm}
      />
      <UncertaintySection uncertainty={analysis.uncertainty} mission={analysis.mission} />
      <EclipseSection eclipse={analysis.eclipse} />
    </section>
  );
}
