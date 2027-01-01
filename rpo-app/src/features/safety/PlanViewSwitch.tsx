import { useShallow } from 'zustand/react/shallow';

import type { TransferResult } from 'rpo-wasm';

import { type PlanView, usePlanner } from '@/stores/planner';
import { Caps } from '@/ui/Caps';
import { Chip } from '@/ui/Chip';
import { SegControl } from '@/ui/SegControl';
import { formatDistanceKm, formatDvKmS } from '@/utils/format';

import { ALIGNMENT_LABELS } from './safetyRequirements';

const PLAN_VIEWS: readonly PlanView[] = ['baseline', 'enriched'];

const isSubSurface = (transfer: TransferResult): boolean =>
  transfer.plan.transfer?.feasibility.kind === 'sub_surface';

/**
 * Choose whether the mission starts from the requested perch or the one
 * adjusted for formation safety. Hidden unless both a transfer and safety
 * requirements exist.
 */
export function PlanViewSwitch() {
  const { slot, enrichment, planView, setPlanView } = usePlanner(
    useShallow((s) => ({
      slot: s.transferSlot,
      enrichment: s.perchEnrichment,
      planView: s.planView,
      setPlanView: s.setPlanView,
    })),
  );
  if (slot === null || enrichment.status === 'off') return null;

  if (enrichment.status === 'err') {
    return (
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <div className="flex items-center justify-between">
          <Caps>start perch</Caps>
          <Chip tone="hold">fallback</Chip>
        </div>
        <span className="font-mono text-[10px] text-signal-hold lowercase">
          {`using the baseline perch. ${enrichment.message}`}
        </span>
      </div>
    );
  }

  const transfers: Record<PlanView, TransferResult> = {
    baseline: slot.transfer,
    enriched: enrichment.transfer,
  };
  const { min_separation_km: separation, alignment = 'parallel' } = enrichment.requirements;

  return (
    <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
      <div className="flex items-center justify-between">
        <Caps>start perch</Caps>
        <div className="flex gap-0.5 text-[9px]">
          {PLAN_VIEWS.map((view) => (
            <SegControl
              key={view}
              active={planView === view}
              // Once accepted, the transfer's altitude check no longer runs.
              disabled={isSubSurface(transfers[view])}
              onClick={() => setPlanView(view)}
            >
              {view}
            </SegControl>
          ))}
        </div>
      </div>
      <span className="font-mono text-[10px] leading-relaxed text-text-dim">
        {planView === 'enriched'
          ? `${formatDistanceKm(separation)} passive separation, ${ALIGNMENT_LABELS[alignment].toLowerCase()}. transfer ${formatDvKmS(transfers.enriched.lambert_dv_km_s)}, baseline ${formatDvKmS(transfers.baseline.lambert_dv_km_s)}.`
          : 'requested perch, without the safety adjustment.'}
      </span>
    </div>
  );
}
