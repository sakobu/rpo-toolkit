import { Play } from 'lucide-react';

type Props = { label: string; blockedReason: string | null; disabled: boolean };

export function RunButton({ label, blockedReason, disabled }: Props) {
  return (
    <>
      <button
        type="submit"
        disabled={disabled || blockedReason !== null}
        className="flex cursor-pointer items-center justify-center gap-1.5 rounded-xs border border-accent bg-accent-dim px-2 py-1.5 font-mono text-[10px] tracking-wider text-accent uppercase transition-colors hover:bg-accent/10 disabled:cursor-not-allowed disabled:border-border disabled:bg-surface-2 disabled:text-text-dim"
      >
        <Play size={10} strokeWidth={1.75} />
        {label}
      </button>
      {blockedReason !== null ? (
        <span role="status" className="font-mono text-[10px] text-text-dim">
          {blockedReason}
        </span>
      ) : null}
    </>
  );
}
