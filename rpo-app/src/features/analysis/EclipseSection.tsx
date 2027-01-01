import type { MissionAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { OverlayToggle } from '@/ui/OverlayToggle';
import { formatDurationShort, formatPercent } from '@/utils/format';

import { AnalysisSection, Note, UnavailableSection } from './AnalysisSection';

type Props = Pick<MissionAnalysis, 'eclipse'>;

export function EclipseSection({ eclipse }: Props) {
  const showShadow = useUI((s) => s.showShadow);
  const toggleShadow = useUI((s) => s.toggleShadow);
  const openTimeline = useUI((s) => s.openTimeline);

  if (eclipse.status === 'err') {
    return <UnavailableSection title="Eclipse" reason={eclipse.message} />;
  }
  const { summary } = eclipse.value;
  return (
    <AnalysisSection
      title="Eclipse"
      limit="Share of the plan, chief"
      headline={formatPercent(summary.time_in_shadow_fraction)}
    >
      <OverlayToggle label="Deputy eclipse arcs" shown={showShadow} onToggle={toggleShadow} />
      <KV k="Eclipses" v={String(summary.intervals.length)} />
      <KV k="Total time" v={formatDurationShort(summary.total_shadow_duration_s)} />
      <KV k="Longest eclipse" v={formatDurationShort(summary.max_shadow_duration_s)} />
      <div className="flex items-center justify-between">
        <Note>Times are for the chief.</Note>
        <InlineActionButton label="Open timeline" onClick={openTimeline} />
      </div>
    </AnalysisSection>
  );
}
