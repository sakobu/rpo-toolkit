import { Link, useLocation } from 'react-router';
import { Check, Minus, X } from 'lucide-react';
import { useShallow } from 'zustand/react/shallow';

import type { Level, Verdict } from '@/domain/verdict';
import { type PlannerState, usePlanner } from '@/stores/planner';
import { useRuns } from '@/stores/runs';
import {
  type Step,
  STEP_PATHS,
  STEP_TITLES,
  stepBlocker,
  stepFromPath,
  STEPS,
} from '@/stores/steps';
import { useVerdicts } from '@/stores/useVerdicts';

import { ConnectionIndicator } from './ConnectionIndicator';

type Progress = 'done' | 'warned' | 'failed' | 'skipped' | 'running' | 'open' | 'blocked';

type RunStatuses = Record<'val' | 'mc', ReturnType<typeof useRuns.getState>['val']['status']>;

const runProgress = (status: RunStatuses['val']): Progress =>
  status === 'done' || status === 'running' ? status : 'open';

function stepProgress(
  planner: Pick<PlannerState, 'classification' | 'phases'>,
  runs: RunStatuses,
  step: Step,
): Progress {
  if (step === 'setup') return planner.classification.status === 'ok' ? 'done' : 'open';
  if (planner.classification.status !== 'ok') return 'blocked';
  if (planner.phases[step].state === 'skipped') return 'skipped';
  if (stepBlocker(planner, step) !== null) return 'blocked';
  if (step === 'val' || step === 'mc') return runProgress(runs[step]);
  return planner.phases[step].state === 'done' ? 'done' : 'open';
}

/// A finished step keeps the color of its verdict, so a bad result stays in sight.
const FINISHED: Record<Level, Progress> = { pass: 'done', warn: 'warned', fail: 'failed' };

const withVerdict = (progress: Progress, verdict: Verdict | null): Progress =>
  progress === 'done' && verdict ? FINISHED[verdict.level] : progress;

const BADGE: Record<Progress, string> = {
  done: 'border-signal-go bg-signal-go-dim text-signal-go',
  warned: 'border-signal-hold bg-signal-hold-dim text-signal-hold',
  failed: 'border-signal-abort bg-signal-abort-dim text-signal-abort',
  skipped: 'border-border-strong text-text-dim',
  running: 'animate-pulse border-accent text-accent',
  open: 'border-text-dim text-text',
  blocked: 'border-border-strong text-text-dim',
};

/** The five steps of a mission. Every step that can open is a link. */
export function StepBar() {
  const { pathname } = useLocation();
  const shown = stepFromPath(pathname);
  const planner = usePlanner(
    useShallow((s) => ({ classification: s.classification, phases: s.phases })),
  );
  const verdicts = useVerdicts();
  const runs = useRuns(useShallow((s) => ({ val: s.val.status, mc: s.mc.status })));

  return (
    <header className="z-40 flex h-[52px] shrink-0 items-center gap-6 border-b border-border bg-surface-1 px-5">
      <h1 className="text-base font-semibold tracking-tight whitespace-nowrap text-text">
        RPO Toolkit
      </h1>
      <nav aria-label="Mission steps" className="flex flex-1 items-center gap-1">
        {STEPS.map((step, index) => {
          const progress = withVerdict(
            stepProgress(planner, runs, step),
            step === 'px' || step === 'val' || step === 'mc' ? verdicts[step] : null,
          );
          const blocker = stepBlocker(planner, step);
          const content = (
            <>
              <StepBadge progress={progress} number={index + 1} />
              {STEP_TITLES[step]}
              {progress === 'skipped' ? (
                <span className="text-xs font-normal text-text-dim">Not needed</span>
              ) : null}
            </>
          );
          const layout = 'flex items-center gap-2 rounded-md px-3 py-2 text-sm whitespace-nowrap';
          return blocker === null ? (
            <Link
              key={step}
              to={STEP_PATHS[step]}
              aria-current={step === shown ? 'step' : undefined}
              className={`${layout} ${
                step === shown
                  ? 'bg-accent-dim font-semibold text-text'
                  : 'text-text-muted hover:bg-surface-2 hover:text-text'
              }`}
            >
              {content}
            </Link>
          ) : (
            <span
              key={step}
              title={blocker}
              aria-disabled
              className={`${layout} cursor-not-allowed text-text-dim`}
            >
              {content}
            </span>
          );
        })}
      </nav>
      {shown === 'setup' ? null : <ConnectionIndicator />}
    </header>
  );
}

function StepBadge({ progress, number }: { progress: Progress; number: number }) {
  return (
    <span
      className={`flex size-5 shrink-0 items-center justify-center rounded-full border text-xs leading-none font-semibold ${BADGE[progress]}`}
    >
      <StepMark progress={progress} number={number} />
    </span>
  );
}

function StepMark({ progress, number }: { progress: Progress; number: number }) {
  switch (progress) {
    case 'done':
      return <Check size={12} strokeWidth={2.5} aria-label="Done" />;
    case 'warned':
      return <span aria-label="Done with warnings">!</span>;
    case 'failed':
      return <X size={12} strokeWidth={2.5} aria-label="Failed" />;
    case 'skipped':
      return <Minus size={12} strokeWidth={2} aria-hidden />;
    case 'running':
    case 'open':
    case 'blocked':
      return number;
  }
}
