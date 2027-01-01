import { useShallow } from 'zustand/react/shallow';

import { EditConfigButton } from '@/chrome/sidebar/EditConfigButton';
import { MissionSafetyCard } from '@/features/safety/MissionSafetyCard';
import { useConfig } from '@/stores/configuration';
import { selectProximityConfig, usePlanner } from '@/stores/planner';
import { Caps } from '@/ui/Caps';
import { KV } from '@/ui/KV';
import { RegimePill } from '@/ui/RegimePill';

export function MissionHeader() {
  const { chiefPreset, deputyPreset } = useConfig(
    useShallow((s) => ({
      chiefPreset: s.chiefConfig?.values.preset,
      deputyPreset: s.deputyConfig?.values.preset,
    })),
  );
  const { classification, threshold } = usePlanner(
    useShallow((s) => ({
      classification: s.classification,
      threshold: selectProximityConfig(s.proximityConfig).roe_threshold,
    })),
  );

  const phase = classification.status === 'ok' ? classification.phase : null;
  const phaseData = phase && ('proximity' in phase ? phase.proximity : phase.far_field);
  const separationKm = phaseData?.separation_km ?? null;
  const deltaROverR = phaseData?.delta_r_over_r ?? null;
  const regime = phase === null ? null : 'proximity' in phase ? 'PROXIMITY' : 'FAR-FIELD';

  const chiefName = chiefPreset ?? 'Chief vehicle';
  const deputyName = deputyPreset ?? 'Deputy vehicle';

  return (
    <div className="border-b border-border px-4 py-3">
      <div className="mb-2 flex items-center justify-between gap-2">
        <Caps>mission</Caps>
        <EditConfigButton />
      </div>
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <Caps>spacecraft</Caps>
        <KV k="chief" v={chiefName} />
        <KV k="deputy" v={deputyName} />
      </div>
      <div className="mt-1.5 flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <div className="flex items-center justify-between">
          <Caps>classification</Caps>
          {regime !== null && <RegimePill regime={regime} />}
        </div>
        <KV k="separation" v={separationKm !== null ? `${separationKm.toFixed(1)} km` : '—'} />
        <KV k="δr/r" v={deltaROverR !== null ? deltaROverR.toExponential(2) : '—'} />
        <KV k="δr/r threshold" v={String(threshold)} />
      </div>
      <MissionSafetyCard />
    </div>
  );
}
