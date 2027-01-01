import type { WaypointMission } from 'rpo-wasm';

import type { SafetyVerdict } from '@/domain/missionPlan';
import { AnalysisSection, Note } from '@/features/analysis/AnalysisSection';
import { KV } from '@/ui/KV';
import { formatDistanceKm } from '@/utils/format';

type Props = { mission: WaypointMission; verdict: SafetyVerdict | null };

export function PassiveSeparationSection({ mission, verdict }: Props) {
  return (
    <AnalysisSection
      title="passive separation"
      headline={formatDistanceKm(verdict?.minEiKm)}
      headlineColor={verdict?.passiveBelowThreshold ? 'text-signal-hold' : 'text-text'}
    >
      <KV k="min e/i" v={formatDistanceKm(verdict?.minEiKm)} />
      <KV k="min R/C" v={formatDistanceKm(mission.safety?.operational.min_rc_separation_km)} />
      <Note>
        how far the free-drift path stays from the chief across track. below the limit it only
        warns.
      </Note>
    </AnalysisSection>
  );
}
