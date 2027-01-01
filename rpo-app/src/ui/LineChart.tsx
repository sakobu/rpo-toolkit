import { type PointerEvent, useState } from 'react';

import { Caps } from '@/ui/Caps';

export type LinePoint = readonly [x: number, y: number];
export type LineSeries = { label: string; color: string; points: readonly LinePoint[] };

type Props = {
  title: string;
  /// Series share one x grid: point `i` of every series sits at the same x.
  series: readonly LineSeries[];
  markers?: readonly number[];
  formatX: (x: number) => string;
  formatY: (y: number) => string;
};

const WIDTH = 270;
const HEIGHT = 96;
const PAD = 5;

const toPath = (points: readonly LinePoint[]): string =>
  points.map(([x, y], i) => `${i === 0 ? 'M' : 'L'}${x.toFixed(1)} ${y.toFixed(1)}`).join('');

const nearestIndex = (points: readonly LinePoint[], x: number): number =>
  points.reduce(
    (best, [px], i) => (Math.abs(px - x) < Math.abs(points[best][0] - x) ? i : best),
    0,
  );

export function LineChart({ title, series, markers = [], formatX, formatY }: Props) {
  const [hoverIndex, setHoverIndex] = useState<number | null>(null);
  const grid = series[0]?.points ?? [];
  if (grid.length < 2) return null;

  const xMin = grid[0][0];
  const xMax = grid[grid.length - 1][0];
  const yMax = series.reduce((max, s) => s.points.reduce((m, [, y]) => Math.max(m, y), max), 0);
  const scaleX = (x: number) => PAD + ((x - xMin) / (xMax - xMin || 1)) * (WIDTH - 2 * PAD);
  const scaleY = (y: number) => HEIGHT - PAD - (y / (yMax || 1)) * (HEIGHT - 2 * PAD);

  const handlePointerMove = (e: PointerEvent<SVGSVGElement>) => {
    const { left, width } = e.currentTarget.getBoundingClientRect();
    const viewX = ((e.clientX - left) / width) * WIDTH;
    const x = xMin + ((viewX - PAD) / (WIDTH - 2 * PAD)) * (xMax - xMin);
    setHoverIndex(nearestIndex(grid, x));
  };

  const hoverX = hoverIndex === null ? null : grid[hoverIndex][0];

  return (
    <figure className="flex flex-col gap-1">
      <figcaption className="flex items-baseline justify-between">
        <Caps>{title}</Caps>
        <span className="font-mono text-[9px] text-text-dim">
          {hoverX === null ? `max ${formatY(yMax)}` : `T+ ${formatX(hoverX)}`}
        </span>
      </figcaption>
      <svg
        viewBox={`0 0 ${WIDTH} ${HEIGHT}`}
        role="img"
        aria-label={`${title}, maximum ${formatY(yMax)}`}
        className="w-full rounded-xs border border-border bg-surface-2"
        onPointerMove={handlePointerMove}
        onPointerLeave={() => setHoverIndex(null)}
      >
        <line
          x1={PAD}
          x2={WIDTH - PAD}
          y1={scaleY(0)}
          y2={scaleY(0)}
          className="stroke-border-strong"
        />
        {markers.map((x) => (
          <line
            key={x}
            x1={scaleX(x)}
            x2={scaleX(x)}
            y1={PAD}
            y2={HEIGHT - PAD}
            className="stroke-border"
          />
        ))}
        {series.map(({ label, color, points }) => (
          <path
            key={label}
            d={toPath(points.map(([x, y]) => [scaleX(x), scaleY(y)]))}
            fill="none"
            stroke={color}
            strokeWidth={2}
            strokeLinejoin="round"
          />
        ))}
        {hoverX !== null && hoverIndex !== null ? (
          <>
            <line
              x1={scaleX(hoverX)}
              x2={scaleX(hoverX)}
              y1={PAD}
              y2={HEIGHT - PAD}
              className="stroke-text-dim"
            />
            {series.map(({ label, color, points }) => (
              <circle
                key={label}
                cx={scaleX(hoverX)}
                cy={scaleY(points[hoverIndex][1])}
                r={4}
                fill={color}
                strokeWidth={2}
                className="stroke-surface-2"
              />
            ))}
          </>
        ) : null}
      </svg>
      <div className="flex justify-between font-mono text-[9px] text-text-dim">
        <span>T+ {formatX(xMin)}</span>
        <span>{formatX(xMax)}</span>
      </div>
      {series.length > 1 || hoverIndex !== null ? (
        <ul className="flex flex-wrap gap-x-3 gap-y-0.5">
          {series.map(({ label, color, points }) => (
            <li
              key={label}
              className="flex items-center gap-1 font-mono text-[10px] text-text-muted"
            >
              <span aria-hidden className="h-0.5 w-2.5" style={{ background: color }} />
              {label}
              {hoverIndex !== null ? (
                <span className="text-text tabular-nums">{formatY(points[hoverIndex][1])}</span>
              ) : null}
            </li>
          ))}
        </ul>
      ) : null}
    </figure>
  );
}
