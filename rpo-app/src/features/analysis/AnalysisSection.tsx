import type { ReactNode } from 'react';
import { ChevronRight, Info } from 'lucide-react';

import type { Level } from '@/domain/verdict';
import { Label } from '@/ui/Label';
import { LevelIcon } from '@/ui/LevelIcon';
import { LEVEL_TEXT } from '@/ui/levelText';
import { SegControl } from '@/ui/SegControl';

type AnalysisSectionProps = {
  title: string;
  /// Headline value, readable while the section is closed.
  headline: string;
  /// What the headline is measured against.
  limit?: string;
  /// Left out for facts that are neither good nor bad.
  level?: Level;
  children: ReactNode;
};

export function AnalysisSection({ title, headline, limit, level, children }: AnalysisSectionProps) {
  return (
    <details className="group rounded-md border border-border bg-surface-2">
      <summary className="flex cursor-pointer list-none items-start gap-2 px-2.5 py-2">
        <span className="mt-0.5">
          {level ? (
            <LevelIcon level={level} />
          ) : (
            <Info size={14} strokeWidth={1.75} aria-hidden className="text-text-dim" />
          )}
        </span>
        <span className="flex min-w-0 flex-1 flex-col">
          <span className="text-sm font-semibold text-text">{title}</span>
          {limit ? <span className="text-xs text-text-muted">{limit}</span> : null}
        </span>
        <span
          className={`font-mono text-sm ${level && level !== 'pass' ? LEVEL_TEXT[level] : 'text-text'}`}
        >
          {headline}
        </span>
        <ChevronRight
          size={14}
          aria-hidden
          className="mt-1 shrink-0 text-text-dim transition-transform group-open:rotate-90"
        />
      </summary>
      <div className="flex flex-col gap-2 border-t border-border px-2.5 py-2">{children}</div>
    </details>
  );
}

export function OverlayToggle({
  label,
  shown,
  onToggle,
}: {
  label: string;
  shown: boolean;
  onToggle: () => void;
}) {
  return (
    <div className="flex items-center justify-between">
      <Label>{label}</Label>
      <div className="text-xs">
        <SegControl active={shown} onClick={onToggle}>
          {shown ? 'Shown' : 'Hidden'}
        </SegControl>
      </div>
    </div>
  );
}

export function Note({ children }: { children: ReactNode }) {
  return <p className="text-xs leading-relaxed text-text-dim">{children}</p>;
}
