import type { ReactNode } from 'react';

type SidePanelProps = {
  title: string;
  intro?: ReactNode;
  /// Stays in view while the body scrolls.
  footer?: ReactNode;
  children?: ReactNode;
};

/** Inputs on the left of the view, results on the right. */
export function SidePanel({ title, intro, footer, children }: SidePanelProps) {
  return (
    <section aria-label={title} className="flex min-h-0 flex-1 flex-col">
      <header className="px-5 pt-4 pb-3">
        <h2 className="text-base font-semibold tracking-tight text-text">{title}</h2>
        {intro ? <p className="mt-1 text-sm text-text-muted">{intro}</p> : null}
      </header>
      <div className="flex min-h-0 flex-1 flex-col gap-3 overflow-y-auto px-5 pb-4">{children}</div>
      {footer ? (
        <footer className="flex flex-col gap-2 border-t border-border px-5 py-4">{footer}</footer>
      ) : null}
    </section>
  );
}
