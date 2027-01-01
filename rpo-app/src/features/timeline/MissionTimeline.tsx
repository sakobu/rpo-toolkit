import { type PointerEvent, type ReactNode, useId, useMemo, useState } from 'react';

import { useAnalysis } from '@/stores/analysis';
import { Label } from '@/ui/Label';
import { formatDurationShort } from '@/utils/format';

import { PlayheadLine, PlayheadSlider } from './Playhead';
import {
  SHADOW_COLORS,
  type TimelineBar,
  type TimelineMarker,
  type TimelineRow,
  timelineRows,
  type TimelineTick,
} from './timelineRows';
import { percent } from './timeScale';

const TICK_COUNT = 5;
const LABEL_WIDTH_CLASS = 'w-44';
/// Left edge of every track. Keep in sync with the label width.
const TRACK_LEFT_CLASS = 'left-44';

/** Everything in the current plan on one time axis, one row per kind of thing. */
export function MissionTimeline() {
  const analysis = useAnalysis((s) => s.analysis);
  const rows = useMemo(() => (analysis ? timelineRows(analysis) : []), [analysis]);
  if (analysis === null) return <p>Add a waypoint to see the plan on a timeline.</p>;
  const totalS = analysis.mission.total_duration_s;

  return (
    <div className="flex flex-col gap-1.5">
      <div className="relative flex flex-col gap-1.5">
        <Track label="Playhead" className="h-5 bg-surface-3">
          <PlayheadSlider totalS={totalS} />
        </Track>
        {rows.map((row) => (
          <Row key={row.id} row={row} totalS={totalS} />
        ))}
        <div className={`pointer-events-none absolute inset-y-0 right-0 ${TRACK_LEFT_CLASS}`}>
          <PlayheadLine totalS={totalS} />
        </div>
      </div>
      <Track label={null}>
        <div className="flex justify-between text-xs">
          {Array.from({ length: TICK_COUNT }, (_, i) => (
            <span key={i}>{formatDurationShort(Math.round((totalS * i) / (TICK_COUNT - 1)))}</span>
          ))}
        </div>
        <ul className="mt-1 flex gap-4 text-xs text-text-muted">
          <LegendItem swatch={SHADOW_COLORS.umbra} label="Umbra" />
          <LegendItem swatch={SHADOW_COLORS.penumbra} label="Penumbra" />
        </ul>
      </Track>
    </div>
  );
}

function Row({ row, totalS }: { row: TimelineRow; totalS: number }) {
  switch (row.kind) {
    case 'bars':
      return (
        <Track label={row.label} className="h-5 bg-surface-3">
          {row.bars.map((bar) => (
            <Bar key={bar.key} bar={bar} totalS={totalS} />
          ))}
        </Track>
      );
    case 'ticks':
      return (
        <Track label={row.label} className="h-8 bg-surface-3">
          {row.ticks.map((tick) => (
            <Tick key={tick.key} tick={tick} totalS={totalS} />
          ))}
        </Track>
      );
    case 'profile':
      return <ProfileRow row={row} totalS={totalS} />;
  }
}

function Track({
  label,
  value,
  className = '',
  children,
}: {
  label: string | null;
  value?: string;
  className?: string;
  children: ReactNode;
}) {
  return (
    <div className="flex items-center">
      <div className={`${LABEL_WIDTH_CLASS} flex shrink-0 flex-col`}>
        {label ? <Label>{label}</Label> : null}
        {value ? <span className="text-xs text-text">{value}</span> : null}
      </div>
      <div className={`relative flex-1 rounded-xs ${className}`}>{children}</div>
    </div>
  );
}

function Bar({ bar, totalS }: { bar: TimelineBar; totalS: number }) {
  // Padding and border widen a short bar, so only bars with text have them.
  const spacing = bar.text ? 'border-l border-surface-1 px-1' : '';
  return (
    <div
      title={bar.title}
      className={`absolute inset-y-0 overflow-hidden text-xs leading-5 whitespace-nowrap text-text ${spacing} ${bar.color}`}
      style={{ left: percent(bar.startS, totalS), width: percent(bar.endS - bar.startS, totalS) }}
    >
      {bar.text}
    </div>
  );
}

function Tick({ tick, totalS }: { tick: TimelineTick; totalS: number }) {
  // The last tick has no room on its right, so its label goes on the left.
  const atEnd = tick.atS > totalS * 0.95;
  return (
    <div
      title={tick.title}
      className={`absolute inset-y-0 flex w-max gap-1 ${tick.edge === 'top' ? 'items-start' : 'items-end'} ${atEnd ? '-translate-x-full flex-row-reverse' : ''}`}
      style={{ left: percent(tick.atS, totalS) }}
    >
      <span className={`w-1 ${tick.color}`} style={{ height: `${tick.height * 100}%` }} />
      <span className="text-xs leading-4 text-text">{tick.text}</span>
    </div>
  );
}

function Marker({
  marker,
  totalS,
  topPercent,
}: {
  marker: TimelineMarker;
  totalS: number;
  topPercent: number;
}) {
  return (
    <div
      title={marker.title}
      className="absolute flex h-4 w-4 -translate-x-1/2 -translate-y-1/2 items-center justify-center"
      style={{ left: percent(marker.atS, totalS), top: `${topPercent}%` }}
    >
      <span className="h-2 w-2 rotate-45 bg-signal-hold" />
    </div>
  );
}

const PROFILE_HEIGHT = 100;

function ProfileRow({
  row,
  totalS,
}: {
  row: Extract<TimelineRow, { kind: 'profile' }>;
  totalS: number;
}) {
  const { segments, threshold, markers, format } = row;
  const [hoverS, setHoverS] = useState<number | null>(null);
  const clipId = useId();
  const points = useMemo(() => segments.flat(), [segments]);

  // Log scale: a 100 m keep-out sphere next to a 5 km approach is invisible otherwise.
  const { path, toY } = useMemo(() => {
    const values = [...points.map(([, v]) => v), threshold.value].filter((v) => v > 0);
    const low = Math.log(Math.min(...values) / 1.5);
    const high = Math.log(Math.max(...values) * 1.1);
    const toY = (v: number) =>
      v <= 0
        ? PROFILE_HEIGHT
        : Math.min(PROFILE_HEIGHT, ((high - Math.log(v)) / (high - low)) * PROFILE_HEIGHT);
    const path = segments
      .flatMap((segment) =>
        segment.map(
          ([s, v], i) =>
            `${i === 0 ? 'M' : 'L'}${((s / totalS) * 100).toFixed(3)} ${toY(v).toFixed(2)}`,
        ),
      )
      .join('');
    return { path, toY };
  }, [points, segments, threshold.value, totalS]);

  const hover =
    hoverS === null || points.length === 0
      ? null
      : points.reduce((best, p) =>
          Math.abs(p[0] - hoverS) < Math.abs(best[0] - hoverS) ? p : best,
        );

  const handlePointerMove = (e: PointerEvent<HTMLDivElement>) => {
    const { left, width } = e.currentTarget.getBoundingClientRect();
    setHoverS(((e.clientX - left) / width) * totalS);
  };

  return (
    <Track
      label={`${row.label} (log)`}
      value={
        hover
          ? `${format(hover[1])} at T+ ${formatDurationShort(hover[0])}`
          : `${threshold.label} ${format(threshold.value)}`
      }
      className="h-14 bg-surface-3"
    >
      <div
        className="absolute inset-0"
        onPointerMove={handlePointerMove}
        onPointerLeave={() => setHoverS(null)}
      >
        <svg
          viewBox={`0 0 100 ${PROFILE_HEIGHT}`}
          preserveAspectRatio="none"
          role="img"
          aria-label={`${row.label} over time`}
          className="h-full w-full"
        >
          {threshold.value > 0 ? (
            <line
              x1={0}
              x2={100}
              y1={toY(threshold.value)}
              y2={toY(threshold.value)}
              strokeDasharray="4 3"
              vectorEffect="non-scaling-stroke"
              className="stroke-signal-abort"
            />
          ) : null}
          <path
            d={path}
            fill="none"
            strokeWidth={2}
            vectorEffect="non-scaling-stroke"
            className="stroke-viz-analytical"
          />
          {threshold.value > 0 ? (
            <>
              <clipPath id={clipId}>
                <rect x={0} width={100} y={toY(threshold.value)} height={PROFILE_HEIGHT} />
              </clipPath>
              <path
                d={path}
                fill="none"
                strokeWidth={3}
                vectorEffect="non-scaling-stroke"
                clipPath={`url(#${clipId})`}
                className="stroke-signal-abort"
              />
            </>
          ) : null}
          {hover ? (
            <line
              x1={(hover[0] / totalS) * 100}
              x2={(hover[0] / totalS) * 100}
              y1={0}
              y2={PROFILE_HEIGHT}
              vectorEffect="non-scaling-stroke"
              className="stroke-text-dim"
            />
          ) : null}
        </svg>
        {markers.map((m) => (
          <Marker
            key={m.key}
            marker={m}
            totalS={totalS}
            topPercent={(toY(m.value) / PROFILE_HEIGHT) * 100}
          />
        ))}
      </div>
    </Track>
  );
}

function LegendItem({ swatch, label }: { swatch: string; label: string }) {
  return (
    <li className="flex items-center gap-1.5">
      <span aria-hidden className={`h-2 w-3 ${swatch}`} />
      {label}
    </li>
  );
}
