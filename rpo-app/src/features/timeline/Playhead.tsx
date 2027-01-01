import { usePlayhead } from '@/stores/playhead';
import { formatClock } from '@/utils/format';

import { percent } from './timeScale';

// The input runs half a thumb past each end of the track, so the middle of the
// thumb lines up with the time it stands for.
const SLIDER_CLASS = [
  'absolute -inset-x-1.5 inset-y-0 w-[calc(100%+0.75rem)] cursor-ew-resize appearance-none bg-transparent',
  '[&::-webkit-slider-thumb]:h-4 [&::-webkit-slider-thumb]:w-3 [&::-webkit-slider-thumb]:appearance-none [&::-webkit-slider-thumb]:rounded-xs [&::-webkit-slider-thumb]:bg-accent',
  '[&::-moz-range-thumb]:h-4 [&::-moz-range-thumb]:w-3 [&::-moz-range-thumb]:rounded-xs [&::-moz-range-thumb]:border-0 [&::-moz-range-thumb]:bg-accent',
].join(' ');

/** Grab, click or use the arrow keys to move through the mission. */
export function PlayheadSlider({ totalS }: { totalS: number }) {
  const atS = usePlayhead((s) => Math.min(s.atS, totalS));
  const seek = usePlayhead((s) => s.seek);
  return (
    <input
      type="range"
      min={0}
      max={totalS}
      step="any"
      value={atS}
      onChange={(e) => seek(e.currentTarget.valueAsNumber)}
      // Hotkeys are ignored while an input has focus.
      onPointerUp={(e) => e.currentTarget.blur()}
      aria-label="Mission time"
      aria-valuetext={`T+ ${formatClock(atS)}`}
      className={SLIDER_CLASS}
    />
  );
}

/** The line through every row at the playhead. */
export function PlayheadLine({ totalS }: { totalS: number }) {
  const atS = usePlayhead((s) => Math.min(s.atS, totalS));
  return (
    <div
      className="absolute inset-y-0 w-px -translate-x-1/2 bg-accent"
      style={{ left: percent(atS, totalS) }}
    />
  );
}
