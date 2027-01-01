import type { MissionAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { formatDurationShort, formatPercent } from '@/utils/format';

import { AnalysisSection, Note, OverlayToggle } from './AnalysisSection';

type Props = Pick<MissionAnalysis, 'eclipse'>;

export function EclipseSection({ eclipse }: Props) {
  const showShadow = useUI((s) => s.showShadow);
  const toggleShadow = useUI((s) => s.toggleShadow);
  const openTimeline = useUI((s) => s.openTimeline);

  if (eclipse.status === 'err') {
    return (
      <AnalysisSection title="Eclipse" headline="unavailable" headlineColor="text-signal-hold">
        <Note>{eclipse.message}</Note>
      </AnalysisSection>
    );
  }
  const { summary } = eclipse.value;
  return (
    <AnalysisSection
      title="Eclipse"
      headline={`${formatPercent(summary.time_in_shadow_fraction)} in shadow`}
    >
      <OverlayToggle label="Deputy shadow on path" shown={showShadow} onToggle={toggleShadow} />
      <KV k="Shadow passes" v={String(summary.intervals.length)} />
      <KV k="Total" v={formatDurationShort(summary.total_shadow_duration_s)} />
      <KV k="Longest" v={formatDurationShort(summary.max_shadow_duration_s)} />
      <div className="flex items-center justify-between">
        <Note>Times are for the chief.</Note>
        <InlineActionButton label="Open timeline" onClick={openTimeline} />
      </div>
    </AnalysisSection>
  );
}
