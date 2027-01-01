import { useShallow } from 'zustand/react/shallow';

import { selectTransfer, usePlanner } from '@/stores/planner';
import { KV } from '@/ui/KV';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';

export function FarFieldReadout() {
  const { classification, transfer } = usePlanner(
    useShallow((s) => ({ classification: s.classification, transfer: selectTransfer(s) })),
  );
  const phase = classification.status === 'ok' ? classification.phase : null;
  const separationKm =
    phase === null
      ? null
      : 'proximity' in phase
        ? phase.proximity.separation_km
        : phase.far_field.separation_km;
  const tof = transfer?.plan.transfer?.tof_s;

  return (
    <div className="flex flex-col gap-2 font-mono text-[11px] text-text-dim">
      <KV k="range to chief" v={separationKm !== null ? formatDistanceKm(separationKm) : '—'} />
      <KV k="transfer time" v={tof !== undefined ? formatDurationShort(tof) : '—'} />
      <KV k="Δv transfer" v={transfer ? formatDvKmS(transfer.lambert_dv_km_s) : '—'} />
    </div>
  );
}
