import { ChevronDown, ChevronRight } from 'lucide-react';

import type { ManeuverLeg, PropagatorChoice, SafetyRequirements } from 'rpo-wasm';

import type { StopBurn } from '@/domain/burns';
import { ColaToggle } from '@/features/cola/ColaToggle';
import { Chip } from '@/ui/Chip';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { Label } from '@/ui/Label';
import { NumberField } from '@/ui/NumberField';
import { SegControl } from '@/ui/SegControl';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';
import { vectorMag } from '@/utils/math';

import { SafeAlternativeCard } from './SafeAlternativeCard';
import {
  ARRIVAL_HINTS,
  ARRIVAL_LABELS,
  ARRIVAL_VALUES,
  isGivenArrival,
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
  expanded: boolean;
  // Shown, but not editable.
  locked: boolean;
  leg: ManeuverLeg | null;
  // What is fired at the waypoint. `null` until the plan is solved.
  burn: StopBurn | null;
  // The auto TOF before an edit elsewhere changed it. `null` if none did.
  tofBeforeS: number | null;
  // `null` when formation safety is not set.
  requirements: SafetyRequirements | null;
  propagator: PropagatorChoice;
  onToggle: () => void;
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
  expanded,
  locked,
  leg,
  burn,
  tofBeforeS,
  requirements,
  propagator,
  onToggle,
  onChange,
  onRemove,
}: WaypointCardProps) {
  const { id, position_ric_km: position, arrival, tof_s: tof } = waypoint;
  const name = `waypoint ${number}`;
  const Chevron = expanded ? ChevronDown : ChevronRight;

  return (
    <li
      className={`rounded-md border bg-surface-2 ${expanded ? 'border-accent' : 'border-border hover:border-border-strong'}`}
    >
      <button
        type="button"
        aria-expanded={expanded}
        onClick={onToggle}
        className="flex w-full cursor-pointer items-center gap-2 px-2.5 py-2 text-left"
      >
        <Chevron size={14} strokeWidth={1.75} className="shrink-0 text-text-dim" />
        <span className="text-sm font-semibold whitespace-nowrap text-text">{`WP${number}`}</span>
        <span className="flex-1 truncate text-xs text-text-muted">
          {[
            waypoint.label ?? formatDistanceKm(vectorMag(position)),
            ...(leg ? [formatDurationShort(leg.tof_s)] : []),
          ].join(', ')}
        </span>
        {leg?.cola ? <Chip tone="go">COLA</Chip> : null}
        {burn ? (
          <span className="font-mono text-xs text-text">{`Δv ${formatDvKmS(burn.dvKmS)}`}</span>
        ) : null}
      </button>
      {leg && tofBeforeS !== null ? (
        <p className="px-2.5 pb-2 text-xs text-accent">
          {`Auto TOF is now ${formatDurationShort(toWholeMinutes(leg.tof_s))}, was ${formatDurationShort(toWholeMinutes(tofBeforeS))}`}
        </p>
      ) : null}
      {expanded ? (
        <fieldset disabled={locked} className="flex min-w-0 flex-col gap-2 px-2.5 pb-2.5">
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
            <Label>Arrival</Label>
            <div className="flex gap-0.5 text-xs">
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
              {isGivenArrival(arrival) ? <Chip>given</Chip> : null}
            </div>
          </div>

          <div className="flex items-center justify-between">
            <Label>TOF</Label>
            <div className="flex gap-0.5 text-xs">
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
              label="Minutes"
              aria-label={`${name} time of flight in minutes`}
              value={tof / SECONDS_PER_MINUTE}
              schema={waypointTofMinSchema}
              onCommit={(minutes) => onChange({ tof_s: minutes * SECONDS_PER_MINUTE })}
            />
          ) : null}

          {leg && burn ? <WaypointReadout leg={leg} burn={burn} /> : null}
          {leg && requirements ? (
            <SafeAlternativeCard
              waypoint={waypoint}
              name={name}
              leg={leg}
              requirements={requirements}
              propagator={propagator}
              onChange={onChange}
            />
          ) : null}
          {waypoint.cola && leg && !leg.cola ? (
            <p className="text-xs text-text-dim">
              COLA applied, but the leg is clear without it. No burns are planned.
            </p>
          ) : null}
          <div className="flex justify-end gap-1.5">
            {waypoint.cola ? <ColaToggle legIndex={number - 1} applied /> : null}
            <InlineActionButton
              label="Remove"
              tone="abort"
              onClick={onRemove}
              aria-label={`remove ${name}`}
            />
          </div>
        </fieldset>
      ) : null}
    </li>
  );
}

function WaypointReadout({ leg, burn }: { leg: ManeuverLeg; burn: StopBurn }) {
  return (
    <div className="flex flex-col gap-1 border-t border-border pt-1.5">
      <KV
        k="Arrival / departure Δv"
        v={`${(burn.arrivalDvKmS * 1000).toFixed(2)} / ${formatDvKmS(burn.departureDvKmS)}`}
      />
      {leg.cola ? (
        <KV
          k="COLA / rejoin Δv"
          v={`${(vectorMag(leg.cola.avoidance.burn.dv_ric_km_s) * 1000).toFixed(2)} / ${formatDvKmS(vectorMag(leg.cola.rejoin.burn.dv_ric_km_s))}`}
        />
      ) : null}
      <KV k="Iterations" v={String(leg.iterations)} />
    </div>
  );
}
