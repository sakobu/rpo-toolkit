import { type PointerEvent, useState } from 'react';

import { cheapest, type CostPoint, useTransferCost } from '@/stores/transferCost';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { Label } from '@/ui/Label';
import { formatDurationShort } from '@/utils/format';

const WIDTH = 288;
const HEIGHT = 132;
const LEFT = 34;
const RIGHT = 6;
const TOP = 8;
const BOTTOM = 18;

/// Above this a transfer is out of reach for any spacecraft here, so the curve
/// leaves the chart instead of flattening the useful part.
const TOP_DV_M_S = 10_000;
const HOUR_S = 3600;

const toMS = (kmS: number): number => kmS * 1e3;
const formatCost = (kmS: number): string => `${Math.round(toMS(kmS)).toLocaleString('en-US')} m/s`;
const describe = ({ tofS, revolutions, dvKmS }: CostPoint): string =>
  `${formatCost(dvKmS)} in ${formatDurationShort(tofS)}, ${revolutions} rev`;

type Scale = { x: (tofS: number) => number; y: (dvMS: number) => number; decades: number[] };

function toScale(points: readonly CostPoint[], maxTofS: number): Scale {
  const top = Math.log10(TOP_DV_M_S);
  const lowest = Math.min(TOP_DV_M_S / 10, ...points.map((p) => toMS(p.dvKmS)));
  const bottom = Math.floor(Math.log10(Math.max(lowest, 1)));
  return {
    x: (tofS) => LEFT + (tofS / maxTofS) * (WIDTH - LEFT - RIGHT),
    y: (dvMS) =>
      TOP + ((top - Math.log10(Math.max(dvMS, 1))) / (top - bottom)) * (HEIGHT - TOP - BOTTOM),
    decades: Array.from({ length: top - bottom + 1 }, (_, i) => 10 ** (bottom + i)),
  };
}

const toPath = (points: readonly CostPoint[], { x, y }: Scale): string =>
  points
    .map((p, i) => {
      const gap = i === 0 || toMS(points[i - 1].dvKmS) > TOP_DV_M_S;
      return toMS(p.dvKmS) > TOP_DV_M_S
        ? ''
        : `${gap ? 'M' : 'L'}${x(p.tofS).toFixed(1)} ${y(toMS(p.dvKmS)).toFixed(1)}`;
    })
    .join('');

const nearest = (points: readonly CostPoint[], tofS: number): CostPoint =>
  points.reduce((best, p) => (Math.abs(p.tofS - tofS) < Math.abs(best.tofS - tofS) ? p : best));

type Props = {
  /// The transfer in the form, `null` while it has no solution.
  current: { tofS: number; dvKmS: number } | null;
  onPick: (point: CostPoint) => void;
};

/** Cheapest cost for each flight time. Click to use that flight time. */
export function CostCurve({ current, onPick }: Props) {
  const { points, complete } = useTransferCost();
  const [hovered, setHovered] = useState<CostPoint | null>(null);
  const best = cheapest(points);
  const last = points.at(-1);
  if (!last || !best) {
    return complete ? null : <p className="text-xs text-text-dim">Comparing flight times.</p>;
  }

  const scale = toScale(points, last.tofS);
  const hours = Array.from({ length: Math.floor(last.tofS / HOUR_S / 2) + 1 }, (_, i) => i * 2);
  const isCurrentShown =
    current !== null && current.tofS <= last.tofS && toMS(current.dvKmS) <= TOP_DV_M_S;

  const pointAt = (e: PointerEvent<SVGSVGElement>): CostPoint => {
    const { left, width } = e.currentTarget.getBoundingClientRect();
    const viewX = ((e.clientX - left) / width) * WIDTH;
    return nearest(points, ((viewX - LEFT) / (WIDTH - LEFT - RIGHT)) * last.tofS);
  };

  return (
    <figure className="flex flex-col gap-1.5">
      <figcaption className="flex flex-col">
        <Label>Cheapest Δv by flight time (m/s)</Label>
        <span className="text-xs text-text-dim">
          {hovered ? describe(hovered) : 'Click the curve to use a flight time.'}
        </span>
      </figcaption>
      <svg
        viewBox={`0 0 ${WIDTH} ${HEIGHT}`}
        role="img"
        aria-label={`Cheapest delta-v by flight time. Lowest is ${describe(best)}.`}
        className="w-full cursor-crosshair rounded-sm border border-border bg-surface-2"
        onPointerMove={(e) => setHovered(pointAt(e))}
        onPointerLeave={() => setHovered(null)}
        onPointerUp={(e) => onPick(pointAt(e))}
      >
        {scale.decades.map((dv) => (
          <g key={dv}>
            <line
              x1={LEFT}
              x2={WIDTH - RIGHT}
              y1={scale.y(dv)}
              y2={scale.y(dv)}
              className="stroke-border"
            />
            <text
              x={LEFT - 4}
              y={scale.y(dv) + 3}
              textAnchor="end"
              className="fill-text-dim text-[10px]"
            >
              {dv >= 1000 ? `${dv / 1000}k` : dv}
            </text>
          </g>
        ))}
        {hours.map((h) => (
          <text
            key={h}
            x={scale.x(h * HOUR_S)}
            y={HEIGHT - 5}
            textAnchor="middle"
            className="fill-text-dim text-[10px]"
          >
            {`${h}h`}
          </text>
        ))}
        <path
          d={toPath(points, scale)}
          fill="none"
          strokeWidth={2}
          strokeLinejoin="round"
          className="stroke-viz-analytical"
        />
        {hovered ? (
          <line
            x1={scale.x(hovered.tofS)}
            x2={scale.x(hovered.tofS)}
            y1={TOP}
            y2={HEIGHT - BOTTOM}
            className="stroke-text-dim"
          />
        ) : null}
        {isCurrentShown ? (
          <circle
            cx={scale.x(current.tofS)}
            cy={scale.y(toMS(current.dvKmS))}
            r={5}
            strokeWidth={2}
            className="fill-accent stroke-surface-2"
          />
        ) : null}
      </svg>
      {complete ? (
        <div className="flex items-center justify-between gap-2">
          <span className="text-xs text-text-muted">{describe(best)}</span>
          <InlineActionButton label="Use cheapest" onClick={() => onPick(best)} />
        </div>
      ) : null}
    </figure>
  );
}
