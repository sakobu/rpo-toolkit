import { SidePanel } from '@/chrome/SidePanel';
import { selectTransfer, usePlanner } from '@/stores/planner';
import { useVerdicts } from '@/stores/useVerdicts';
import { KV } from '@/ui/KV';
import { VerdictLine } from '@/ui/VerdictLine';
import { formatDistanceKm, formatDurationShort } from '@/utils/format';

import { DeltaVReadout } from './DeltaVReadout';

export function TransferResults() {
  const phase = usePlanner((s) =>
    s.classification.status === 'ok' ? s.classification.phase : null,
  );
  const transfer = usePlanner(selectTransfer);
  const separationKm =
    phase === null
      ? null
      : 'proximity' in phase
        ? phase.proximity.separation_km
        : phase.far_field.separation_km;
  const verdict = useVerdicts().xfr;
  const tof = transfer?.plan.transfer?.tof_s;

  return (
    <SidePanel title="Transfer cost" intro={verdict ? <VerdictLine verdict={verdict} /> : null}>
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <KV k="Range to chief" v={formatDistanceKm(separationKm)} />
        <KV k="Transfer time" v={tof === undefined ? '—' : formatDurationShort(tof)} />
      </div>
      <DeltaVReadout />
    </SidePanel>
  );
}
