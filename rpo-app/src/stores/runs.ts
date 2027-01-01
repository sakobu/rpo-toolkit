import { create } from 'zustand';
import { devtools } from 'zustand/middleware';
import { shallow } from 'zustand/shallow';

import { match, type Result } from '@railway-ts/pipelines/result';

import type { MonteCarloReport, ValidationReport } from 'rpo-wasm';

import { cancel } from '@/ws/client';
import type { ProgressMsg, ServerError } from '@/ws/wsProtocol';

import { useConfig, type VehicleState } from './configuration';
import { selectMissionSlot, usePlanner } from './planner';

// ─── Types ─────────────────────────────────────────────────────────────────

export type RunReports = { val: ValidationReport; mc: MonteCarloReport };
export type RunKey = keyof RunReports;

export type RunProgress = { detail: string | null; fraction: number };

export type RunState<TReport> =
  | { status: 'idle' }
  | {
      status: 'running';
      requestId: number;
      startedAt: number;
      progress: RunProgress;
      cancelling: boolean;
    }
  | { status: 'done'; report: TReport; elapsedMs: number }
  | { status: 'failed'; error: ServerError }
  | { status: 'cancelled' };

type Runs = { [K in RunKey]: RunState<RunReports[K]> };

// ─── Store ─────────────────────────────────────────────────────────────────

const IDLE = { status: 'idle' } as const;
const INITIAL_RUNS: Runs = { val: IDLE, mc: IDLE };
const NO_PROGRESS: RunProgress = { detail: null, fraction: 0 };

export const useRuns = create<Runs>()(
  devtools(() => INITIAL_RUNS, { name: 'runs', enabled: import.meta.env.DEV }),
);

function setRun<K extends RunKey>(key: K, run: Runs[K], action: string): void {
  useRuns.setState({ [key]: run } as Pick<Runs, K>, false, `${action}/${key}`);
}

/// The server runs one job per connection and silently drops the previous job
/// when a new one arrives, so callers must not start a second run.
export const selectIsAnyRunning = (s: Runs): boolean =>
  s.val.status === 'running' || s.mc.status === 'running';

/// True while the current plan has a validation report. Runs reset when the plan
/// or a spacecraft changes, so a report never outlives the plan it describes.
export const selectIsValidated = (s: Runs): boolean => s.val.status === 'done';

/// The legs as full physics flew them, or `null` before a validation.
export const selectFlownLegs = (s: Runs): ValidationReport['leg_points'] | null =>
  s.val.status === 'done' ? s.val.report.leg_points : null;

// ─── Transitions ───────────────────────────────────────────────────────────

function isCurrent(key: RunKey, requestId: number): boolean {
  const run = useRuns.getState()[key];
  return run.status === 'running' && run.requestId === requestId;
}

const WIRE_PHASE: Record<RunKey, ProgressMsg['phase']> = { val: 'validate', mc: 'mc' };

function applyProgress(key: RunKey, { request_id, phase, detail, fraction }: ProgressMsg): void {
  const run = useRuns.getState()[key];
  if (run.status !== 'running' || run.requestId !== request_id) return;
  // The server stamps progress with whichever job is active, so a cancelled job
  // that is still winding down can report against the next one. Drop the other
  // phase, and drop "complete": only the result message ends a run.
  if (phase !== WIRE_PHASE[key]) return;
  if (fraction !== undefined && fraction >= 1) return;
  setRun(
    key,
    {
      ...run,
      progress: { detail: detail ?? null, fraction: fraction ?? run.progress.fraction },
    },
    'progress',
  );
}

export async function trackRun<K extends RunKey>(
  key: K,
  requestId: number,
  request: (
    onProgress: (msg: ProgressMsg) => void,
  ) => Promise<Result<{ report: RunReports[K] }, ServerError>>,
): Promise<void> {
  if (selectIsAnyRunning(useRuns.getState())) return;
  const startedAt = Date.now();
  setRun(
    key,
    { status: 'running', requestId, startedAt, progress: NO_PROGRESS, cancelling: false },
    'start',
  );
  const result = await request((msg) => applyProgress(key, msg));
  if (!isCurrent(key, requestId)) return;
  setRun(
    key,
    match(result, {
      ok: ({ report }): RunState<RunReports[K]> => ({
        status: 'done',
        report,
        elapsedMs: Date.now() - startedAt,
      }),
      err: (error): RunState<RunReports[K]> =>
        error.code === 'cancelled' ? { status: 'cancelled' } : { status: 'failed', error },
    }) as Runs[K],
    'settle',
  );
}

export function cancelRun(key: RunKey): void {
  const run = useRuns.getState()[key];
  if (run.status !== 'running' || run.cancelling) return;
  setRun(key, { ...run, cancelling: true }, 'cancel');
  cancel(run.requestId);
}

function resetRuns(): void {
  const { val, mc } = useRuns.getState();
  [val, mc].forEach((run) => {
    if (run.status === 'running') cancel(run.requestId);
  });
  useRuns.setState(INITIAL_RUNS, false, 'reset');
}

// ─── Staleness ─────────────────────────────────────────────────────────────
// A report describes exactly one plan flown by one pair of vehicles. When any
// of those change, stop the job and drop the reports.

usePlanner.subscribe(selectMissionSlot, resetRuns);

const vehicleValues = (vehicle: VehicleState | null) =>
  vehicle ? Object.values(vehicle.values) : [];

useConfig.subscribe(
  (s) => [...vehicleValues(s.chiefConfig), ...vehicleValues(s.deputyConfig)],
  resetRuns,
  { equalityFn: shallow },
);
