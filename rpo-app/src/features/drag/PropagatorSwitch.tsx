import { useShallow } from 'zustand/react/shallow';

import { type DragEstimate, retryDragEstimate, useDragEstimate } from '@/stores/dragEstimate';
import { type PropagatorModel, usePlanner } from '@/stores/planner';
import { selectIsAnyRunning, useRuns } from '@/stores/runs';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { Label } from '@/ui/Label';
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
  if (!online) return 'Drag estimate needs the server. Start rpo-api.';
  return anyRunning ? 'Drag estimate continues after the current run.' : 'Estimating drag.';
}

/// Below the last digit on screen the rate would read 0.0 or -0.0.
const SHOWN_RATE_KM = 1e-4;

const describeRate = (kmPerHour: number): string =>
  Math.abs(kmPerHour) < SHOWN_RATE_KM
    ? `less than ${formatDistanceKm(SHOWN_RATE_KM)}`
    : formatDistanceKm(kmPerHour);

function describe(estimate: DragEstimate, chiefSmaKm: number | null, waitReason: string): string {
  switch (estimate.status) {
    case 'idle':
      return 'Drag estimate needs a start state and valid spacecraft.';
    case 'skipped':
      return 'Both spacecraft are the same. Change one in Setup to plan with drag.';
    case 'pending':
      return waitReason;
    case 'running':
      return 'Estimating drag. You can keep planning on J2.';
    case 'failed':
      return `Drag estimate failed. ${estimate.message}`;
    case 'ready':
      return chiefSmaKm === null
        ? 'Drag estimate ready.'
        : `Drag changes the relative semi-major axis by ${describeRate(estimate.rates.mean.da_dot * chiefSmaKm * 3600)} per hour.`;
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
        <Label>Dynamics</Label>
        <div className="flex gap-0.5 text-xs">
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
          className={`text-xs leading-relaxed ${failed ? 'text-signal-hold' : 'text-text-dim'}`}
        >
          {describe(estimate, chiefSmaKm, waitReason)}
        </span>
        {failed ? <InlineActionButton label="Retry" onClick={retryDragEstimate} /> : null}
      </div>
    </div>
  );
}
