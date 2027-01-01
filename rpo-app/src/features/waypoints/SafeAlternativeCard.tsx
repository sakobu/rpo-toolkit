import { useMemo } from 'react';

import { match } from '@railway-ts/pipelines/result';

import type { ManeuverLeg, PropagatorChoice, SafetyRequirements } from 'rpo-wasm';

import { ALIGNMENT_LABELS, DEFAULT_HOLD_S } from '@/features/safety/missionSafety';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { formatDistanceKm, formatDurationShort } from '@/utils/format';
import { type SafeAlternative, safeAlternative } from '@/wasm/enrichment';

import { isGivenArrival, isSafeArrival, type WaypointDraft, type WaypointPatch } from './waypoint';

// An accepted alternative lands on the requested separation to rounding error.
const MET_FRACTION = 0.999;

type Props = {
  waypoint: WaypointDraft;
  name: string;
  leg: ManeuverLeg;
  requirements: SafetyRequirements;
  propagator: PropagatorChoice;
  onChange: (patch: WaypointPatch) => void;
};

/**
 * Separation this waypoint keeps without further burns, and a safer arrival when
 * it falls short. Advisory: nothing changes until the user accepts.
 */
export function SafeAlternativeCard({
  waypoint,
  name,
  leg,
  requirements,
  propagator,
  onChange,
}: Props) {
  const alternative = useMemo(
    () =>
      match(safeAlternative(leg, requirements, propagator), {
        ok: (a): SafeAlternative | string => a,
        err: (e): SafeAlternative | string => e.message,
      }),
    [leg, requirements, propagator],
  );

  if (typeof alternative === 'string') {
    return <span className="text-xs text-text-dim">{`No safe arrival here: ${alternative}.`}</span>;
  }

  const { plannedSeparationKm, safeSeparationKm, perturbationNorm, alignment, velocityRicKmS } =
    alternative;
  const met = plannedSeparationKm >= requirements.min_separation_km * MET_FRACTION;
  const accepted = isSafeArrival(waypoint.arrival);
  const hold = formatDurationShort(requirements.coast_s ?? DEFAULT_HOLD_S);
  const planned = (
    <KV
      k={`Without burns, ${hold}`}
      v={formatDistanceKm(plannedSeparationKm)}
      color={met ? 'text-signal-go' : 'text-signal-hold'}
    />
  );

  if (accepted || met) {
    return (
      <div className="flex flex-col gap-1 border-t border-border pt-1.5">
        {planned}
        {accepted ? (
          <div className="flex items-center justify-between">
            <span className="text-xs text-text-dim">Safe arrival accepted</span>
            <InlineActionButton
              label="Undo"
              onClick={() => onChange({ arrival: 'transit' })}
              aria-label={`undo safe arrival for ${name}`}
            />
          </div>
        ) : null}
      </div>
    );
  }

  // The arrival velocity is already chosen, which leaves none to adjust.
  if (waypoint.arrival === 'hold' || isGivenArrival(waypoint.arrival)) {
    return (
      <div className="flex flex-col gap-1 border-t border-border pt-1.5">
        {planned}
        <span className="text-xs leading-relaxed text-text-dim">
          The arrival velocity is fixed. Switch to transit for a safe alternative.
        </span>
      </div>
    );
  }

  if (waypoint.alternative_dismissed) {
    return (
      <div className="flex flex-col gap-1 border-t border-border pt-1.5">
        {planned}
        <div className="flex justify-end">
          <InlineActionButton
            label="Show safe alternative"
            onClick={() => onChange({ alternative_dismissed: false })}
            aria-label={`show safe alternative for ${name}`}
          />
        </div>
      </div>
    );
  }

  return (
    <section
      aria-label={`safe alternative for ${name}`}
      className="flex flex-col gap-1 rounded-xs border border-signal-hold/40 px-2 py-1.5"
    >
      <span className="text-xs font-semibold text-signal-hold">Safe alternative</span>
      {planned}
      <KV k="Safe arrival" v={formatDistanceKm(safeSeparationKm)} color="text-signal-go" />
      <KV k="Alignment" v={ALIGNMENT_LABELS[alignment].toLowerCase()} />
      <KV k="δroe norm" v={perturbationNorm.toExponential(1)} />
      <span className="text-xs leading-relaxed text-text-dim">
        Same position, different arrival velocity. Later legs replan.
      </span>
      <div className="flex justify-end gap-1">
        <InlineActionButton
          label="Dismiss"
          onClick={() => onChange({ alternative_dismissed: true })}
          aria-label={`dismiss safe alternative for ${name}`}
        />
        <InlineActionButton
          label="Accept"
          onClick={() => onChange({ arrival: { safe_velocity_ric_km_s: velocityRicKmS } })}
          aria-label={`accept safe alternative for ${name}`}
        />
      </div>
    </section>
  );
}
