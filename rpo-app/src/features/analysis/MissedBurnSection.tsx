import type { MissedBurn } from '@/domain/missionAnalysis';
import { useUI } from '@/stores/ui';
import { formatDistanceKm } from '@/utils/format';

import { AnalysisSection, Note, OverlayToggle } from './AnalysisSection';
import { LegTable } from './LegTable';

type Props = { missedBurns: readonly MissedBurn[]; keepOutKm: number };

// Less than a meter per orbit is a closed relative orbit for planning purposes.
const BOUNDED_DRIFT_KM = 1e-3;

export function MissedBurnSection({ missedBurns, keepOutKm }: Props) {
  const showAbortPaths = useUI((s) => s.showAbortPaths);
  const toggleAbortPaths = useUI((s) => s.toggleAbortPaths);
  const worst = missedBurns.find((m) => m.approach?.isMissionMinimum)?.approach ?? null;
  const inside = (m: MissedBurn) => m.approach !== null && m.approach.distanceKm < keepOutKm;

  return (
    <AnalysisSection
      title="if a burn is missed"
      headline={formatDistanceKm(worst?.distanceKm)}
      headlineColor={missedBurns.some(inside) ? 'text-signal-hold' : 'text-text'}
    >
      <OverlayToggle label="free-drift paths" shown={showAbortPaths} onToggle={toggleAbortPaths} />
      <LegTable
        columns={['burn', 'closest', 'min e/i', 'drift/orb']}
        rows={missedBurns.map((m, i) => ({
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
        the deputy coasts for the leg&apos;s flight time with no departure burn. drift is J2 only.
      </Note>
    </AnalysisSection>
  );
}
