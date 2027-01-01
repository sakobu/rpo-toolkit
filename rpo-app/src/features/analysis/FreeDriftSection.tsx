import type { FreeDriftLeg } from '@/domain/missionAnalysis';
import type { MissionAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { OverlayToggle } from '@/ui/OverlayToggle';
import { formatDistanceKm } from '@/utils/format';

import { AnalysisSection, Note, UnavailableSection } from './AnalysisSection';
import { LegTable } from './LegTable';

type Props = Pick<MissionAnalysis, 'freeDrift' | 'keepOutKm'>;

const TITLE = 'Free-drift POCA';

// Less than a meter per orbit is a closed relative orbit for planning purposes.
const BOUNDED_DRIFT_KM = 1e-3;

export function FreeDriftSection({ freeDrift, keepOutKm }: Props) {
  const showFreeDrift = useUI((s) => s.showFreeDrift);
  const toggleFreeDrift = useUI((s) => s.toggleFreeDrift);
  if (freeDrift.status === 'err') {
    return <UnavailableSection title={TITLE} reason={freeDrift.message} />;
  }
  const burns = freeDrift.value;
  const worst = burns.find((m) => m.approach?.isMissionMinimum)?.approach ?? null;
  const inside = (m: FreeDriftLeg) => m.approach !== null && m.approach.distanceKm < keepOutKm;

  return (
    <AnalysisSection
      title={TITLE}
      headline={formatDistanceKm(worst?.distanceKm)}
      limit={`Keep-out sphere ${formatDistanceKm(keepOutKm)}`}
      level={burns.some(inside) ? 'warn' : 'pass'}
    >
      <OverlayToggle
        label="Free-drift trajectories"
        shown={showFreeDrift}
        onToggle={toggleFreeDrift}
      />
      <LegTable
        columns={['Leg', 'POCA', 'Passive', 'Drift/orbit']}
        rows={burns.map((m, i) => ({
          key: `leg-${i}`,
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
        Each row skips that leg&apos;s departure burn and drifts for its TOF. Passive is the passive
        separation. In-track drift per orbit is J2 only.
      </Note>
    </AnalysisSection>
  );
}
