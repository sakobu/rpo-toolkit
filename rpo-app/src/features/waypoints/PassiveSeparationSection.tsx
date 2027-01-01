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
      limit={limitKm === null ? 'No limit set' : `Limit ${formatDistanceKm(limitKm)}`}
      level={verdict?.passiveBelowThreshold ? 'warn' : 'pass'}
    >
      <KV
        k="Min R/C on the plan"
        v={formatDistanceKm(mission.safety?.operational.min_rc_separation_km)}
      />
      <Note>
        Smallest radial/cross-track (R/C) separation in free drift, set by the e/i vectors
        (D&apos;Amico Sec. 2.2.2). It holds whatever the in-track error. Below the limit it only
        warns.
      </Note>
    </AnalysisSection>
  );
}
