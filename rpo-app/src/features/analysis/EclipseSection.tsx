import type { MissionAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { OverlayToggle } from '@/ui/OverlayToggle';
import { formatDurationShort, formatPercent } from '@/utils/format';

import { AnalysisSection, Note } from './AnalysisSection';

type Props = Pick<MissionAnalysis, 'eclipse'>;

export function EclipseSection({ eclipse }: Props) {
  const showShadow = useUI((s) => s.showShadow);
  const toggleShadow = useUI((s) => s.toggleShadow);
  const openTimeline = useUI((s) => s.openTimeline);

  if (eclipse.status === 'err') {
    return (
      <AnalysisSection title="Time in shadow" headline="Unavailable" level="warn">
        <Note>{eclipse.message}</Note>
      </AnalysisSection>
    );
  }
  const { summary } = eclipse.value;
  return (
    <AnalysisSection
      title="Time in shadow"
      headline={formatPercent(summary.time_in_shadow_fraction)}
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
