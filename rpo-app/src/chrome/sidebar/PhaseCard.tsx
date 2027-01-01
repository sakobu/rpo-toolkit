import type { ReactNode } from 'react';

import { PHASE_DEFINITIONS, type PhaseKey, type PhaseState } from '@/stores/planner';
import { Chip } from '@/ui/Chip';
import { InlineActionButton } from '@/ui/InlineActionButton';

type PhaseCardProps = {
  phaseKey: PhaseKey;
  state: PhaseState;
  resets?: string;
  onEdit?: () => void;
  summary?: ReactNode;
  children?: ReactNode;
};

const TITLE_COLOR: Record<PhaseState, string> = {
  active: 'text-text',
  done: 'text-text-muted',
  skipped: 'text-text-dim',
  idle: 'text-text-muted',
  locked: 'text-text-dim',
};

export function PhaseCard({ phaseKey, state, resets, onEdit, summary, children }: PhaseCardProps) {
  const editable = state === 'done' && Boolean(onEdit);
  const isActive = state === 'active';
  const title = PHASE_DEFINITIONS[phaseKey].title;

  return (
    <div
      className={`relative border-b border-border px-4 py-3 ${
        isActive
          ? 'border-l-2 border-l-accent bg-accent/5 pl-3.5'
          : 'border-l-2 border-l-transparent'
      }`}
    >
      <div className="flex items-center gap-2.5">
        <StateDot state={state} />
        <span
          className={`flex-1 font-mono text-xs font-semibold tracking-wider uppercase ${TITLE_COLOR[state]}`}
        >
          {title}
        </span>
        <StateBadge state={state} />
        {editable && onEdit && (
          <InlineActionButton
            label="edit"
            onClick={onEdit}
            aria-label={resets ? `edit ${title}, clears ${resets}` : `edit ${title}`}
          />
        )}
      </div>
      {summary && <div className="mt-1.5 ml-5">{summary}</div>}
      {children && <div className="mt-2.5 ml-5">{children}</div>}
      {editable && resets && (
        <p className="mt-1.5 ml-5 font-mono text-xs text-text-dim">editing clears {resets}.</p>
      )}
    </div>
  );
}

function StateBadge({ state }: { state: PhaseState }) {
  if (state === 'active') return <Chip tone="accent">active</Chip>;
  if (state === 'done') return <Chip tone="go">done</Chip>;
  if (state === 'skipped') return <Chip tone="muted">skipped</Chip>;
  return null;
}

const DOT_VARIANT: Record<PhaseState, string> = {
  done: 'bg-signal-go shadow-[0_0_0_3px_var(--color-signal-go-dim)]',
  active: 'bg-accent shadow-[0_0_0_3px_var(--color-accent-dim)]',
  idle: 'border border-border-strong',
  locked: 'border border-dashed border-border-strong',
  skipped: 'border border-dashed border-border-strong',
};

export function StateDot({ state }: { state: PhaseState }) {
  return (
    <span
      className={`flex h-2.5 w-2.5 shrink-0 items-center justify-center rounded-full ${DOT_VARIANT[state]}`}
      aria-hidden
    >
      {state === 'done' && (
        <svg viewBox="0 0 8 8" className="h-1.5 w-1.5 text-bg">
          <path
            d="M1 4L3 6L7 2"
            stroke="currentColor"
            strokeWidth="1.8"
            fill="none"
            strokeLinecap="round"
            strokeLinejoin="round"
          />
        </svg>
      )}
    </span>
  );
}
