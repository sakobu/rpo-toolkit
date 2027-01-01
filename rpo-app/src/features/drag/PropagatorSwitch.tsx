import { useShallow } from 'zustand/react/shallow';

import { type DragEstimate, retryDragEstimate, useDragEstimate } from '@/stores/dragEstimate';
import { type PropagatorModel, usePlanner } from '@/stores/planner';
import { selectIsAnyRunning, useRuns } from '@/stores/runs';
import { Caps } from '@/ui/Caps';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { SegControl } from '@/ui/SegControl';
import { formatDistanceKm } from '@/utils/format';
import { useConnection } from '@/ws/connection';

import { PROPAGATOR_LABELS } from './propagatorLabels';

const MODELS: readonly PropagatorModel[] = ['j2', 'j2_drag'];

function useWaitReason(): string {
  const online = useConnection(
    (s) => s.connection.status === 'IDLE' || s.connection.status === 'BUSY',
  );
  const anyRunning = useRuns(selectIsAnyRunning);
  if (!online) return 'drag estimate needs the server. start rpo-api.';
  return anyRunning ? 'drag estimate continues after the current run.' : 'estimating drag.';
}

function describe(estimate: DragEstimate, chiefSmaKm: number | null, waitReason: string): string {
  switch (estimate.status) {
    case 'idle':
      return 'drag estimate needs a start state and valid spacecraft.';
    case 'skipped':
      return 'both spacecraft are the same. click edit above and change one to plan with drag.';
    case 'pending':
      return waitReason;
    case 'running':
      return 'estimating drag. you can keep planning on j2.';
    case 'failed':
      return `drag estimate failed. ${estimate.message}`;
    case 'ready':
      return chiefSmaKm === null
        ? 'drag estimate ready.'
        : `drag changes the relative semi-major axis by ${formatDistanceKm(estimate.rates.da_dot * chiefSmaKm * 3600)} per hour.`;
  }
}

/**
 * Choose whether the analytical plan includes differential drag. The rates
 * come from the server in the background, so J2 is always available.
 */
export function PropagatorSwitch({ chiefSmaKm }: { chiefSmaKm: number | null }) {
  const estimate = useDragEstimate((s) => s.estimate);
  const { model, setModel } = usePlanner(
    useShallow((s) => ({ model: s.propagatorModel, setModel: s.setPropagatorModel })),
  );
  const waitReason = useWaitReason();
  const failed = estimate.status === 'failed';

  return (
    <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
      <div className="flex items-center justify-between">
        <Caps>dynamics</Caps>
        <div className="flex gap-0.5 text-[9px]">
          {MODELS.map((option) => (
            <SegControl
              key={option}
              active={model === option}
              disabled={option === 'j2_drag' && estimate.status !== 'ready'}
              onClick={() => setModel(option)}
            >
              {PROPAGATOR_LABELS[option]}
            </SegControl>
          ))}
        </div>
      </div>
      <div className="flex items-start justify-between gap-2">
        <span
          role="status"
          className={`font-mono text-[10px] leading-relaxed lowercase ${failed ? 'text-signal-hold' : 'text-text-dim'}`}
        >
          {describe(estimate, chiefSmaKm, waitReason)}
        </span>
        {failed ? <InlineActionButton label="retry" onClick={retryDragEstimate} /> : null}
      </div>
    </div>
  );
}
