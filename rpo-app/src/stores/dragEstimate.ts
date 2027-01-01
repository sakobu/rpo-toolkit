import { create } from 'zustand';
import { devtools } from 'zustand/middleware';
import { shallow } from 'zustand/shallow';

import { match, type Result } from '@railway-ts/pipelines/result';

import type { DragConfig } from 'rpo-wasm';

import { toWireSpacecraft } from '@/features/runs/requests';
import { cancel, send } from '@/ws/client';
import { useConnection } from '@/ws/connection';
import {
  type DragResultMsg,
  type ExtractDragMsg,
  nextRequestId,
  type ServerError,
} from '@/ws/wsProtocol';

import { useConfig } from './configuration';
import { resolveMissionStart, usePlanner } from './planner';
import { selectIsAnyRunning, useRuns } from './runs';

// ─── Types ─────────────────────────────────────────────────────────────────

/// Differential drag rates for the current mission start and spacecraft.
/// `key` identifies the inputs an estimate belongs to.
export type DragEstimate =
  /// No mission start yet, or a spacecraft configuration is invalid.
  | { status: 'idle' }
  /// The spacecraft are identical, so drag pulls on both the same way.
  | { status: 'skipped' }
  /// Needed but not sent: the server is offline or busy, or inputs just changed.
  | { status: 'pending'; key: string }
  | { status: 'running'; key: string; requestId: number }
  | { status: 'ready'; key: string; rates: DragConfig }
  | { status: 'failed'; key: string; message: string };

type DragState = { estimate: DragEstimate };

type DragInputs = Omit<ExtractDragMsg, 'type' | 'request_id'>;

// ─── Store ─────────────────────────────────────────────────────────────────

const IDLE: DragEstimate = { status: 'idle' };
const SKIPPED: DragEstimate = { status: 'skipped' };

export const useDragEstimate = create<DragState>()(
  devtools((): DragState => ({ estimate: IDLE }), {
    name: 'dragEstimate',
    enabled: import.meta.env.DEV,
  }),
);

const currentEstimate = (): DragEstimate => useDragEstimate.getState().estimate;

function setEstimate(estimate: DragEstimate): void {
  if (estimate === currentEstimate()) return;
  useDragEstimate.setState({ estimate }, false, `estimate/${estimate.status}`);
  const { setDragRates, setPropagatorModel } = usePlanner.getState();
  setDragRates(estimate.status === 'ready' ? estimate.rates : null);
  if (estimate.status === 'skipped') setPropagatorModel('j2');
}

// ─── Inputs ────────────────────────────────────────────────────────────────

function currentInputs(): DragInputs | null {
  const { chiefState, deputyState, chiefConfig, deputyConfig } = useConfig.getState();
  const start = resolveMissionStart(usePlanner.getState(), chiefState, deputyState);
  if (start === null || !chiefConfig?.isValid || !deputyConfig?.isValid) return null;
  return {
    chief_eci: start.chief,
    deputy_eci: start.deputy,
    chief_config: toWireSpacecraft(chiefConfig.values),
    deputy_config: toWireSpacecraft(deputyConfig.values),
  };
}

const hasIdenticalSpacecraft = ({ chief_config, deputy_config }: DragInputs): boolean =>
  shallow(chief_config, deputy_config);

// ─── Requests ──────────────────────────────────────────────────────────────

// Editing safety requirements or a spacecraft moves the inputs in quick steps.
const SETTLE_MS = 300;

// Switching between the baseline and enriched perch goes back and forth over
// the same inputs, so keep what the server already answered.
const answered = new Map<string, DragConfig>();

/// The server runs one job per connection and cancels the previous one when a
/// new one arrives. Validate and Monte Carlo take priority over the estimate.
const canSend = (): boolean =>
  useConnection.getState().connection.status === 'IDLE' && !selectIsAnyRunning(useRuns.getState());

let settleTimer: number | undefined;

function scheduleRequest(): void {
  window.clearTimeout(settleTimer);
  settleTimer = window.setTimeout(() => void requestEstimate(), SETTLE_MS);
}

const toEstimate = (key: string, result: Result<DragResultMsg, ServerError>): DragEstimate =>
  match(result, {
    ok: ({ drag }): DragEstimate => ({ status: 'ready', key, rates: drag }),
    err: ({ code, message }): DragEstimate =>
      code === 'connection_lost' || code === 'cancelled'
        ? { status: 'pending', key }
        : { status: 'failed', key, message },
  });

async function requestEstimate(): Promise<void> {
  const estimate = currentEstimate();
  const inputs = currentInputs();
  if (estimate.status !== 'pending' || inputs === null || !canSend()) return;
  const { key } = estimate;
  const requestId = nextRequestId();
  setEstimate({ status: 'running', key, requestId });
  const result = await send({ type: 'extract_drag', request_id: requestId, ...inputs });
  const latest = currentEstimate();
  if (latest.status !== 'running' || latest.requestId !== requestId) return;
  const settled = toEstimate(key, result);
  if (settled.status === 'ready') answered.set(key, settled.rates);
  setEstimate(settled);
  sync();
}

function abandonRequest(): void {
  const estimate = currentEstimate();
  if (estimate.status === 'running') cancel(estimate.requestId);
}

export function retryDragEstimate(): void {
  const estimate = currentEstimate();
  if (estimate.status !== 'failed') return;
  setEstimate({ status: 'pending', key: estimate.key });
  sync();
}

// ─── Synchronization ───────────────────────────────────────────────────────

/// The estimate for these inputs before asking the server.
function initialEstimate(key: string): DragEstimate {
  const rates = answered.get(key);
  return rates ? { status: 'ready', key, rates } : { status: 'pending', key };
}

const estimateKey = (estimate: DragEstimate): string | null =>
  'key' in estimate ? estimate.key : null;

/// Bring the estimate in line with the mission start, spacecraft, connection
/// and server runs. Safe to call at any time.
function sync(): void {
  const inputs = currentInputs();
  if (inputs === null || hasIdenticalSpacecraft(inputs)) {
    abandonRequest();
    setEstimate(inputs === null ? IDLE : SKIPPED);
    return;
  }
  const key = JSON.stringify(inputs);
  if (estimateKey(currentEstimate()) !== key) {
    abandonRequest();
    setEstimate(initialEstimate(key));
  }
  if (currentEstimate().status === 'running' && selectIsAnyRunning(useRuns.getState())) {
    // Runs report that they are running before they send, so this cancel always
    // reaches the server ahead of the run.
    abandonRequest();
    setEstimate({ status: 'pending', key });
  }
  if (currentEstimate().status === 'pending' && canSend()) scheduleRequest();
}

usePlanner.subscribe(
  (s) =>
    [s.phases.xfr.state, s.transferSlot, s.perchEnrichment, s.planView, s.classification] as const,
  sync,
  { equalityFn: shallow },
);
useConfig.subscribe((s) => [s.chiefConfig, s.deputyConfig] as const, sync, { equalityFn: shallow });
useConnection.subscribe((s, previous) => {
  if (s.connection.status !== previous.connection.status) sync();
});
useRuns.subscribe((s, previous) => {
  if (selectIsAnyRunning(s) !== selectIsAnyRunning(previous)) sync();
});
