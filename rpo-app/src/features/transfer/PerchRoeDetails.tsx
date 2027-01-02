import type { QuasiNonsingularROE, SafetyRequirements } from 'rpo-wasm';

import { DEFAULT_HOLD_S } from '@/features/safety/missionSafety';
import { QNS_COMPONENTS, QNS_LABELS } from '@/features/transfer/lambertRequest';
import { formatDistanceKm, formatDurationShort, formatRoeComponent } from '@/utils/format';

export function PerchRoeDetails({
  roe,
  passiveSafety,
}: {
  roe: QuasiNonsingularROE;
  /// What the perch was designed for, `null` for a nominal perch.
  passiveSafety: SafetyRequirements | null;
}) {
  const label =
    passiveSafety === null
      ? 'Perch ROE'
      : `Passively safe perch ROE, ${formatDistanceKm(passiveSafety.min_separation_km)} for ${formatDurationShort(passiveSafety.coast_s ?? DEFAULT_HOLD_S)}`;
  return (
    <details className="group rounded-xs border border-border bg-surface-2 px-2 py-1">
      <summary className="flex cursor-pointer items-center justify-between text-xs text-text-muted hover:text-text">
        {label}
        <span className="text-xs transition-transform group-open:rotate-90">›</span>
      </summary>
      <div className="mt-1 grid grid-cols-[auto_1fr] gap-x-3 gap-y-0.5">
        {QNS_COMPONENTS.map((key) => (
          <div key={key} className="contents">
            <span className="text-xs text-text-dim">{QNS_LABELS[key]}</span>
            <span className="text-right font-mono text-xs text-text tabular-nums">
              {formatRoeComponent(roe[key])}
            </span>
          </div>
        ))}
      </div>
    </details>
  );
}
