import { useMemo } from 'react';

import { match } from '@railway-ts/pipelines/result';

import type { ManeuverLeg, SafetyRequirements } from 'rpo-wasm';

import { ALIGNMENT_LABELS } from '@/features/safety/missionSafety';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { formatDistanceKm } from '@/utils/format';
import { type SafeAlternative, safeAlternative } from '@/wasm/enrichment';

import { isSafeArrival, type WaypointDraft, type WaypointPatch } from './waypoint';

// An accepted alternative lands on the requested separation to rounding error.
const MET_FRACTION = 0.999;

type Props = {
  waypoint: WaypointDraft;
  name: string;
  leg: ManeuverLeg;
  requirements: SafetyRequirements;
  onChange: (patch: WaypointPatch) => void;
};

/**
 * Passive e/i separation this waypoint leaves behind, and a safer arrival when
 * it falls short. Advisory: nothing changes until the user accepts.
 */
export function SafeAlternativeCard({ waypoint, name, leg, requirements, onChange }: Props) {
  const alternative = useMemo(
    () =>
      match(safeAlternative(leg, requirements), {
        ok: (a): SafeAlternative | string => a,
        err: (e): SafeAlternative | string => e.message,
      }),
    [leg, requirements],
  );

  if (typeof alternative === 'string') {
    return (
      <span className="font-mono text-[10px] text-text-dim lowercase">
        {`no safe alternative here. ${alternative}`}
      </span>
    );
  }

  const { plannedEiKm, safeEiKm, perturbationNorm, alignment, velocityRicKmS } = alternative;
  const met = plannedEiKm >= requirements.min_separation_km * MET_FRACTION;
  const accepted = isSafeArrival(waypoint.arrival);
  const planned = (
    <KV
      k="passive separation"
      v={formatDistanceKm(plannedEiKm)}
      color={met ? 'text-signal-go' : 'text-signal-hold'}
    />
  );

  if (accepted || met) {
    return (
      <div className="flex flex-col gap-1 border-t border-border pt-1.5">
        {planned}
        {accepted ? (
          <div className="flex items-center justify-between">
            <span className="font-mono text-[10px] text-text-dim">safe arrival accepted</span>
            <InlineActionButton
              label="undo"
              onClick={() => onChange({ arrival: 'transit' })}
              aria-label={`undo safe arrival for ${name}`}
            />
          </div>
        ) : null}
      </div>
    );
  }

  // Holding means arriving at rest, which leaves no velocity to adjust.
  if (waypoint.arrival === 'hold') {
    return (
      <div className="flex flex-col gap-1 border-t border-border pt-1.5">
        {planned}
        <span className="font-mono text-[10px] leading-relaxed text-text-dim">
          a hold fixes the arrival velocity. switch to transit for a safe alternative.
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
            label="show safe alternative"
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
      <span className="font-mono text-[9px] tracking-wider text-signal-hold uppercase">
        safe alternative
      </span>
      {planned}
      <KV k="safe arrival" v={formatDistanceKm(safeEiKm)} color="text-signal-go" />
      <KV k="alignment" v={ALIGNMENT_LABELS[alignment].toLowerCase()} />
      <KV k="δroe norm" v={perturbationNorm.toExponential(1)} />
      <span className="font-mono text-[10px] leading-relaxed text-text-dim">
        same position, different arrival velocity. later legs replan.
      </span>
      <div className="flex justify-end gap-1">
        <InlineActionButton
          label="dismiss"
          onClick={() => onChange({ alternative_dismissed: true })}
          aria-label={`dismiss safe alternative for ${name}`}
        />
        <InlineActionButton
          label="accept"
          onClick={() => onChange({ arrival: { safe_velocity_ric_km_s: velocityRicKmS } })}
          aria-label={`accept safe alternative for ${name}`}
        />
      </div>
    </section>
  );
}
