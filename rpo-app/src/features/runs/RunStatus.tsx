import { useEffect, useState } from 'react';

import { cancelRun, type RunKey, type RunState } from '@/stores/runs';
import { Button } from '@/ui/Button';
import { Callout } from '@/ui/Callout';
import { Caps } from '@/ui/Caps';
import { withBlur } from '@/utils/blur';
import { formatDurationShort } from '@/utils/format';
import { useConnection } from '@/ws/connection';

type Running = Extract<RunState<unknown>, { status: 'running' }>;

function useElapsedSeconds(startedAt: number): number {
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    const timer = window.setInterval(() => setNow(Date.now()), 1000);
    return () => window.clearInterval(timer);
  }, []);
  return Math.max(0, Math.floor((now - startedAt) / 1000));
}

function RunningStatus({ runKey, run }: { runKey: RunKey; run: Running }) {
  const elapsed = useElapsedSeconds(run.startedAt);
  const slow = useConnection((s) => s.heartbeatWarning);
  const percent = Math.round(run.progress.fraction * 100);
  return (
    <div className="flex flex-col gap-1.5 rounded-xs border border-border bg-surface-2 px-2 py-2">
      <div className="flex items-center justify-between gap-2">
        <Caps color="text-text-muted">
          {run.cancelling ? 'cancelling' : (run.progress.detail ?? 'waiting for server')}
        </Caps>
        <span className="font-mono text-[11px] text-text tabular-nums">
          {formatDurationShort(elapsed)}
        </span>
      </div>
      <div
        role="progressbar"
        aria-label="run progress"
        aria-valuemin={0}
        aria-valuemax={100}
        aria-valuenow={percent}
        className="h-1 overflow-hidden rounded-xs bg-surface-3"
      >
        <div
          className="h-full animate-pulse bg-accent transition-[width]"
          style={{ width: `${Math.max(percent, 2)}%` }}
        />
      </div>
      <div className="flex items-center justify-between">
        <Caps color={slow ? 'text-signal-hold' : 'text-text-dim'}>
          {slow ? 'no word from server for 60s' : `server stage ${percent}%`}
        </Caps>
        <Button
          variant="ghost"
          disabled={run.cancelling}
          onClick={withBlur(() => cancelRun(runKey))}
        >
          cancel
        </Button>
      </div>
    </div>
  );
}

/// Shows a run that is in progress or ended without a report. A finished run is
/// rendered by the feature that owns the report.
export function RunStatus({ runKey, run }: { runKey: RunKey; run: RunState<unknown> }) {
  switch (run.status) {
    case 'running':
      return <RunningStatus runKey={runKey} run={run} />;
    case 'failed':
      return (
        <Callout tone="abort">
          <div className="flex flex-col gap-1">
            <span className="tracking-wider uppercase">run failed</span>
            <span className="text-[10px] break-words">{run.error.message}</span>
          </div>
        </Callout>
      );
    case 'cancelled':
      return <Caps>run cancelled · no results</Caps>;
    case 'idle':
    case 'done':
      return null;
  }
}
