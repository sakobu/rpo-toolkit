import type { ReactNode } from 'react';

import { withBlur } from '@/utils/blur';

type Tone = 'default' | 'abort';

type InlineActionButtonProps = {
  icon?: ReactNode;
  label: string;
  onClick: () => void;
  tone?: Tone;
  'aria-label'?: string;
};

const TONE_HOVER: Record<Tone, string> = {
  default: 'enabled:hover:text-text',
  abort: 'enabled:hover:text-signal-abort',
};

export function InlineActionButton({
  icon,
  label,
  onClick,
  tone = 'default',
  'aria-label': ariaLabel,
}: InlineActionButtonProps) {
  return (
    <button
      type="button"
      onClick={withBlur(onClick)}
      aria-label={ariaLabel}
      className={`flex cursor-pointer items-center rounded-xs border border-border-strong bg-surface-1 px-1.5 py-px font-mono text-xs tracking-wider text-text-muted uppercase disabled:cursor-not-allowed disabled:border-border disabled:text-text-dim/50 ${icon ? 'gap-1' : ''} ${TONE_HOVER[tone]}`}
    >
      {icon}
      {label}
    </button>
  );
}
