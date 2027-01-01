import { ChevronDown, ChevronUp } from 'lucide-react';

import { TIMELINE_MAX_HEIGHT_PX, TIMELINE_MIN_HEIGHT_PX } from '@/chrome/constants';
import { ResizeHandle } from '@/chrome/ResizeHandle';
import { MissionTimeline } from '@/features/timeline/MissionTimeline';
import { PlayheadReadout } from '@/features/timeline/PlayheadReadout';
import { useHotkey } from '@/hooks/useHotkey';
import { useUI } from '@/stores/ui';
import { withBlur } from '@/utils/blur';

/** Burns, eclipses, range and passive separation over time. The title bar is always there. */
export function TimelineDock() {
  const open = useUI((s) => s.timelineOpen);
  const toggle = useUI((s) => s.toggleTimeline);
  const height = useUI((s) => s.timelineHeight);
  const setHeight = useUI((s) => s.setTimelineHeight);
  const Chevron = open ? ChevronDown : ChevronUp;

  useHotkey('t', toggle);

  return (
    <aside
      aria-label="Timeline"
      style={open ? { height } : undefined}
      className="z-30 flex shrink-0 flex-col border-t border-border bg-surface-1"
    >
      {open ? (
        <ResizeHandle
          initialHeight={height}
          minHeight={TIMELINE_MIN_HEIGHT_PX}
          maxHeight={TIMELINE_MAX_HEIGHT_PX}
          onResize={setHeight}
        />
      ) : null}
      <button
        type="button"
        aria-expanded={open}
        onClick={withBlur(toggle)}
        className="flex h-10 shrink-0 cursor-pointer items-center gap-4 px-5 text-left hover:bg-surface-2"
      >
        <span className="text-sm font-semibold text-text">Timeline</span>
        <PlayheadReadout />
        <span className="flex-1" />
        <span className="flex items-center gap-1 text-xs text-text-muted">
          {open ? 'Close' : 'Open'} (T)
          <Chevron size={14} strokeWidth={1.5} aria-hidden />
        </span>
      </button>
      {open ? (
        <div className="min-h-0 flex-1 overflow-y-auto px-5 py-3 font-mono text-xs text-text-dim">
          <MissionTimeline />
        </div>
      ) : null}
    </aside>
  );
}
