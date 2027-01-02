import { useShallow } from 'zustand/react/shallow';

import type { TransferResult } from 'rpo-wasm';

import { type PlanView, usePlanner } from '@/stores/planner';
import { Chip } from '@/ui/Chip';
import { Label } from '@/ui/Label';
import { SegControl } from '@/ui/SegControl';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';

import { ALIGNMENT_LABELS, DEFAULT_ALIGNMENT } from './missionSafety';

const PLAN_VIEWS: readonly PlanView[] = ['nominal', 'passively_safe'];

const PLAN_VIEW_LABELS: Record<PlanView, string> = {
  nominal: 'nominal',
  passively_safe: 'passively safe',
};

const isSubSurface = (transfer: TransferResult): boolean =>
  transfer.plan.transfer?.feasibility.kind === 'sub_surface';

/**
 * Choose whether the mission starts from the requested perch or the one
 * designed for passive safety. Hidden unless both a transfer and safety
 * requirements exist.
 */
export function PlanViewSwitch() {
  const { slot, perchDesign, planView, holdS, setPlanView } = usePlanner(
    useShallow((s) => ({
      slot: s.transferSlot,
      perchDesign: s.perchDesign,
      planView: s.planView,
      holdS: s.formationHoldS,
      setPlanView: s.setPlanView,
    })),
  );
  if (slot === null || perchDesign.status === 'off') return null;

  if (perchDesign.status === 'err') {
    return (
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <div className="flex items-center justify-between">
          <Label>Start perch</Label>
          <Chip tone="hold">fallback</Chip>
        </div>
        <span className="text-xs text-signal-hold">
          {`Using the nominal perch: ${perchDesign.message}.`}
        </span>
      </div>
    );
  }

  const transfers: Record<PlanView, TransferResult> = {
    nominal: slot.transfer,
    passively_safe: perchDesign.transfer,
  };
  const { min_separation_km: separation, alignment = DEFAULT_ALIGNMENT } = perchDesign.requirements;

  return (
    <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
      <div className="flex items-center justify-between">
        <Label>Start perch</Label>
        <div className="flex gap-0.5 text-xs">
          {PLAN_VIEWS.map((view) => (
            <SegControl
              key={PLAN_VIEW_LABELS[view]}
              active={planView === view}
              // Once accepted, the transfer's altitude check no longer runs.
              disabled={isSubSurface(transfers[view])}
              onClick={() => setPlanView(view)}
            >
              {PLAN_VIEW_LABELS[view]}
            </SegControl>
          ))}
        </div>
      </div>
      <span className="text-xs leading-relaxed text-text-dim">
        {planView === 'passively_safe'
          ? `${formatDistanceKm(separation)} passive separation over ${formatDurationShort(holdS)} of free drift, ${ALIGNMENT_LABELS[alignment].toLowerCase()}. Transfer Δv ${formatDvKmS(transfers.passively_safe.lambert_dv_km_s)}, nominal transfer ${formatDvKmS(transfers.nominal.lambert_dv_km_s)}.`
          : 'Requested perch, not designed for passive separation.'}
      </span>
    </div>
  );
}
