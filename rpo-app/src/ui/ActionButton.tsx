import type { ReactNode } from 'react';

import { withBlur } from '@/utils/blur';

type Props = {
  children: ReactNode;
  tone?: 'primary' | 'secondary';
  disabled?: boolean;
  /// Why the action is not available. Shown, and disables the button.
  blockedReason?: string | null;
} & ({ onClick: () => void; form?: never } | { onClick?: never; form: string });

const TONE: Record<NonNullable<Props['tone']>, string> = {
  primary: 'border-accent bg-accent text-text-inverse hover:bg-accent/90',
  secondary: 'border-border-strong bg-surface-2 text-text hover:bg-surface-3',
};

/** The main action of a step. Give `form` to submit a form placed elsewhere. */
export function ActionButton({
  children,
  tone = 'primary',
  disabled = false,
  blockedReason = null,
  onClick,
  form,
}: Props) {
  return (
    <>
      {blockedReason !== null ? (
        <p role="status" className="text-xs text-text-muted">
          {blockedReason}
        </p>
      ) : null}
      <button
        type={form === undefined ? 'button' : 'submit'}
        form={form}
        onClick={onClick ? withBlur(onClick) : undefined}
        disabled={disabled || blockedReason !== null}
        className={`w-full cursor-pointer rounded-md border px-3 py-2.5 text-sm font-semibold transition-colors disabled:cursor-not-allowed disabled:border-border disabled:bg-surface-2 disabled:text-text-dim ${TONE[tone]}`}
      >
        {children}
      </button>
    </>
  );
}
