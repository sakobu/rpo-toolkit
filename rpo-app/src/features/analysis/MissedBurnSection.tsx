import type { MissedBurn } from '@/domain/missionAnalysis';
import type { MissionAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { OverlayToggle } from '@/ui/OverlayToggle';
import { formatDistanceKm } from '@/utils/format';

import { AnalysisSection, Note, UnavailableSection } from './AnalysisSection';
import { LegTable } from './LegTable';

type Props = Pick<MissionAnalysis, 'missedBurns' | 'keepOutKm'>;

const TITLE = 'If a burn is missed';

// Less than a meter per orbit is a closed relative orbit for planning purposes.
const BOUNDED_DRIFT_KM = 1e-3;

export function MissedBurnSection({ missedBurns, keepOutKm }: Props) {
  const showAbortPaths = useUI((s) => s.showAbortPaths);
  const toggleAbortPaths = useUI((s) => s.toggleAbortPaths);
  if (missedBurns.status === 'err') {
    return <UnavailableSection title={TITLE} reason={missedBurns.message} />;
  }
  const burns = missedBurns.value;
  const worst = burns.find((m) => m.approach?.isMissionMinimum)?.approach ?? null;
  const inside = (m: MissedBurn) => m.approach !== null && m.approach.distanceKm < keepOutKm;

  return (
    <AnalysisSection
      title={TITLE}
      headline={formatDistanceKm(worst?.distanceKm)}
      limit={`Keep-out is ${formatDistanceKm(keepOutKm)}`}
      level={burns.some(inside) ? 'warn' : 'pass'}
    >
      <OverlayToggle label="Free-drift paths" shown={showAbortPaths} onToggle={toggleAbortPaths} />
      <LegTable
        columns={['Burn', 'Closest', 'Min e/i', 'Drift/orb']}
        rows={burns.map((m, i) => ({
          key: `burn-${i}`,
          cells: [
            `${i + 1}`,
            formatDistanceKm(m.approach?.distanceKm),
            formatDistanceKm(m.minEiKm),
            m.driftPerOrbitKm < BOUNDED_DRIFT_KM ? 'bounded' : formatDistanceKm(m.driftPerOrbitKm),
          ],
          color: inside(m) ? 'text-signal-hold' : undefined,
        }))}
      />
      <Note>
        The deputy coasts for the leg&apos;s flight time with no departure burn. Drift is J2 only.
      </Note>
    </AnalysisSection>
  );
}
