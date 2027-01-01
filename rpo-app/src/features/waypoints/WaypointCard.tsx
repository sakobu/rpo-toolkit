import { Trash2 } from 'lucide-react';

import type { ManeuverLeg, SafetyRequirements } from 'rpo-wasm';

import { legBurnsKmS } from '@/domain/missionPlan';
import { Caps } from '@/ui/Caps';
import { Chip } from '@/ui/Chip';
import { IconButton } from '@/ui/IconButton';
import { KV } from '@/ui/KV';
import { NumberField } from '@/ui/NumberField';
import { SegControl } from '@/ui/SegControl';
import { withBlur } from '@/utils/blur';
import { formatDurationShort, formatDvKmS } from '@/utils/format';

import { SafeAlternativeCard } from './SafeAlternativeCard';
import {
  ARRIVAL_HINTS,
  ARRIVAL_LABELS,
  ARRIVAL_VALUES,
  isSafeArrival,
  RIC_AXIS_LABELS,
  WAYPOINT_TOF_DEFAULT_S,
  type WaypointDraft,
  type WaypointPatch,
  waypointPositionSchema,
  waypointTofMinSchema,
} from './waypoint';

const SECONDS_PER_MINUTE = 60;

type WaypointCardProps = {
  waypoint: WaypointDraft;
  number: number;
  leg: ManeuverLeg | null;
  // `null` when formation safety is not set.
  requirements: SafetyRequirements | null;
  onChange: (patch: WaypointPatch) => void;
  onRemove: () => void;
};

function withAxis(
  position: WaypointDraft['position_ric_km'],
  axis: number,
  value: number,
): WaypointDraft['position_ric_km'] {
  const [r, i, c] = position.map((v, k) => (k === axis ? value : v));
  return [r, i, c];
}

// Whole minutes keep the field readable when seeded from an optimized leg.
function toWholeMinutes(seconds: number): number {
  return Math.max(1, Math.round(seconds / SECONDS_PER_MINUTE)) * SECONDS_PER_MINUTE;
}

export function WaypointCard({
  waypoint,
  number,
  leg,
  requirements,
  onChange,
  onRemove,
}: WaypointCardProps) {
  const { id, position_ric_km: position, arrival, tof_s: tof } = waypoint;
  const name = `waypoint ${number}`;

  return (
    <li className="flex flex-col gap-2 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
      <div className="flex items-center justify-between">
        <Caps color="text-text">{`wp${number}`}</Caps>
        <IconButton onClick={withBlur(onRemove)} aria-label={`remove ${name}`}>
          <Trash2 size={11} strokeWidth={1.5} />
        </IconButton>
      </div>

      <div className="grid grid-cols-3 gap-1.5">
        {RIC_AXIS_LABELS.map((axisLabel, axis) => (
          <NumberField
            key={axisLabel}
            id={`waypoint-${id}-${axisLabel}`}
            label={`${axisLabel} (km)`}
            aria-label={`${name} ${axisLabel} position in km`}
            value={position[axis]}
            schema={waypointPositionSchema}
            onCommit={(value) => onChange({ position_ric_km: withAxis(position, axis, value) })}
          />
        ))}
      </div>

      <div className="flex items-center justify-between">
        <Caps>arrival</Caps>
        <div className="flex gap-0.5 text-[9px]">
          {ARRIVAL_VALUES.map((mode) => (
            <SegControl
              key={mode}
              active={arrival === mode}
              onClick={() => onChange({ arrival: mode })}
            >
              <span title={ARRIVAL_HINTS[mode]}>{ARRIVAL_LABELS[mode]}</span>
            </SegControl>
          ))}
          {isSafeArrival(arrival) ? <Chip tone="go">safe</Chip> : null}
        </div>
      </div>

      <div className="flex items-center justify-between">
        <Caps>flight time</Caps>
        <div className="flex gap-0.5 text-[9px]">
          <SegControl active={tof === null} onClick={() => onChange({ tof_s: null })}>
            Auto
          </SegControl>
          <SegControl
            active={tof !== null}
            onClick={() => {
              if (tof === null) {
                onChange({ tof_s: toWholeMinutes(leg?.tof_s ?? WAYPOINT_TOF_DEFAULT_S) });
              }
            }}
          >
            Fixed
          </SegControl>
        </div>
      </div>
      {tof !== null ? (
        <NumberField
          id={`waypoint-${id}-tof`}
          label="minutes"
          aria-label={`${name} flight time in minutes`}
          value={tof / SECONDS_PER_MINUTE}
          schema={waypointTofMinSchema}
          onCommit={(minutes) => onChange({ tof_s: minutes * SECONDS_PER_MINUTE })}
        />
      ) : null}

      {leg ? <LegReadout leg={leg} /> : null}
      {leg && requirements ? (
        <SafeAlternativeCard
          waypoint={waypoint}
          name={name}
          leg={leg}
          requirements={requirements}
          onChange={onChange}
        />
      ) : null}
    </li>
  );
}

function LegReadout({ leg }: { leg: ManeuverLeg }) {
  const burns = legBurnsKmS(leg);
  return (
    <div className="flex flex-col gap-1 border-t border-border pt-1.5">
      <KV k="Δv leg" v={formatDvKmS(leg.total_dv_km_s)} />
      <KV
        k="out / in"
        v={`${(burns.departure * 1000).toFixed(2)} / ${formatDvKmS(burns.arrival)}`}
      />
      <KV k="tof" v={formatDurationShort(leg.tof_s)} />
      <KV k="solver" v={`converged in ${leg.iterations}`} />
    </div>
  );
}
