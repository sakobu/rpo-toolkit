import type { ReactNode } from 'react';
import { useShallow } from 'zustand/react/shallow';

import { useAnalysis } from '@/stores/analysis';
import { selectFlownLegs, useRuns } from '@/stores/runs';
import { useUI } from '@/stores/ui';
import { formatDvKmS } from '@/utils/format';

import { PLAN_COLORS } from './constants';
import type { BurnArrow, MissionMarkers } from './markers';

type Entry = { label: string; swatch: ReactNode };

/** What the colors in the view mean. Lists only what is drawn right now. */
export default function SceneLegend({ markers }: { markers: MissionMarkers }) {
  const shown = useUI(
    useShallow((s) => ({
      flown: s.showFlownPath,
      eclipse: s.showShadow,
      freeDrift: s.showFreeDrift,
      covariance: s.showCovariance,
    })),
  );
  const validated = useRuns((s) => selectFlownLegs(s) !== null);
  const eclipsed = useAnalysis(
    (s) => s.analysis?.eclipse.status === 'ok' && s.analysis.eclipse.value.bands.deputy.length > 0,
  );
  const hasCovariance = useAnalysis((s) => s.analysis?.uncertainty.status === 'ok');
  if (markers.stops.length === 0) return null;

  const hasBurn = (kind: BurnArrow['kind']) => markers.burns.some((b) => b.kind === kind);
  const entries: readonly (Entry & { drawn: boolean })[] = [
    { drawn: true, label: 'Planned', swatch: <Stroke color={PLAN_COLORS.path} /> },
    {
      drawn: shown.flown && validated,
      label: 'Flown, full physics',
      swatch: <Stroke color={PLAN_COLORS.flown} dashed />,
    },
    {
      drawn: shown.freeDrift,
      label: 'Free drift',
      swatch: <Stroke color={PLAN_COLORS.freeDrift} />,
    },
    {
      drawn: shown.eclipse && eclipsed,
      label: 'Deputy eclipse',
      swatch: <Stroke color={PLAN_COLORS.shadow} wide />,
    },
    { drawn: markers.pocas.length > 0, label: 'POCA per leg', swatch: <Dot /> },
    {
      drawn: hasBurn('planned'),
      label: 'Burn Δv',
      swatch: <Arrow color={PLAN_COLORS.burn} />,
    },
    {
      drawn: hasBurn('cola'),
      label: 'COLA and rejoin burns',
      swatch: <Arrow color={PLAN_COLORS.cola} />,
    },
    {
      drawn: hasBurn('suggested'),
      label: 'COLA burn, suggested',
      swatch: <Arrow color={PLAN_COLORS.colaSuggested} />,
    },
    {
      drawn: shown.covariance && hasCovariance,
      label: '3σ covariance',
      swatch: <Ring color={PLAN_COLORS.path} />,
    },
    { drawn: true, label: 'Keep-out sphere, KOS', swatch: <Ring color={PLAN_COLORS.keepOut} /> },
  ];

  return (
    <section
      aria-label="Legend"
      className="pointer-events-none absolute bottom-4 left-4 flex flex-col gap-1 rounded-md border border-border bg-surface-1/85 px-2.5 py-2 text-xs text-text-muted"
    >
      <ul className="flex flex-col gap-0.5">
        {entries
          .filter((e) => e.drawn)
          .map(({ label, swatch }) => (
            <li key={label} className="flex items-center gap-2">
              <svg viewBox="0 0 20 10" aria-hidden className="h-2.5 w-5 shrink-0">
                {swatch}
              </svg>
              {label}
            </li>
          ))}
      </ul>
      {markers.burns.length > 0 ? (
        <span className="text-text-dim">{`Longest Δv ${formatDvKmS(markers.longestDvKmS)}`}</span>
      ) : null}
    </section>
  );
}

function Stroke({ color, dashed, wide }: { color: string; dashed?: boolean; wide?: boolean }) {
  return (
    <line
      x1={0}
      x2={20}
      y1={5}
      y2={5}
      stroke={color}
      strokeWidth={wide ? 5 : 2}
      strokeDasharray={dashed ? '4 4' : undefined}
    />
  );
}

const Dot = () => <circle cx={10} cy={5} r={4} fill={PLAN_COLORS.poca} />;

const Ring = ({ color }: { color: string }) => (
  <circle cx={10} cy={5} r={4} fill={color} fillOpacity={0.2} stroke={color} />
);

const Arrow = ({ color }: { color: string }) => (
  <path d="M0 5H13M12 1.5L20 5L12 8.5Z" stroke={color} fill={color} />
);
