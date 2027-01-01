import type { WaypointMission } from 'rpo-wasm';

import type { SafetyVerdict } from '@/domain/missionPlan';
import { AnalysisSection, Note } from '@/features/analysis/AnalysisSection';
import { KV } from '@/ui/KV';
import { formatDistanceKm } from '@/utils/format';

type Props = {
  mission: WaypointMission;
  verdict: SafetyVerdict | null;
  limitKm: number | null;
};

export function PassiveSeparationSection({ mission, verdict, limitKm }: Props) {
  return (
    <AnalysisSection
      title="Passive separation"
      headline={formatDistanceKm(verdict?.minEiKm)}
      limit={limitKm === null ? 'No limit set' : `Limit is ${formatDistanceKm(limitKm)}`}
      level={verdict?.passiveBelowThreshold ? 'warn' : 'pass'}
    >
      <KV k="Min e/i" v={formatDistanceKm(verdict?.minEiKm)} />
      <KV k="Min R/C" v={formatDistanceKm(mission.safety?.operational.min_rc_separation_km)} />
      <Note>
        How far the free-drift path stays from the chief across track. Below the limit it only
        warns.
      </Note>
    </AnalysisSection>
  );
}
