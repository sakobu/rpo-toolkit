import type { ReactNode } from 'react';

import { Label } from '@/ui/Label';
import { SegControl } from '@/ui/SegControl';

type AnalysisSectionProps = {
  title: string;
  /// Headline value, readable while the section is closed.
  headline: string;
  headlineColor?: string;
  children: ReactNode;
};

export function AnalysisSection({
  title,
  headline,
  headlineColor = 'text-text',
  children,
}: AnalysisSectionProps) {
  return (
    <details className="rounded-xs border border-border bg-surface-2 px-2 py-1.5">
      <summary className="cursor-pointer">
        <span className="inline-flex w-[calc(100%-1rem)] items-baseline justify-between gap-2 align-baseline">
          <Label>{title}</Label>
          <span className={`font-mono text-xs ${headlineColor}`}>{headline}</span>
        </span>
      </summary>
      <div className="mt-2 flex flex-col gap-2 border-t border-border pt-2">{children}</div>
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
