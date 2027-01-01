import { legStartsS } from '@/domain/missionAnalysis';
import type { MissionAnalysis } from '@/stores/analysis';
import { formatDistanceKm, formatDurationShort } from '@/utils/format';

import { AnalysisSection, Note, UnavailableSection } from './AnalysisSection';
import { LegTable } from './LegTable';

type Props = Pick<MissionAnalysis, 'approaches' | 'keepOutKm' | 'mission'>;

const TITLE = 'POCA';

const toMeters = (km: number): string => (km * 1000).toFixed(0);

export function PocaSection({ approaches, keepOutKm, mission }: Props) {
  if (approaches.status === 'err') {
    return <UnavailableSection title={TITLE} reason={approaches.message} />;
  }
  const legs = approaches.value;
  const starts = legStartsS(mission);
  const minimum = legs.find((a) => a?.isMissionMinimum) ?? null;
  const rows = legs.flatMap((a, i) =>
    a
      ? [
          {
            key: `leg-${i}`,
            cells: [
              `${i + 1}${a.isMissionMinimum ? ' *' : ''}`,
              formatDistanceKm(a.distanceKm),
              formatDurationShort(starts[i] + a.elapsedS),
            ],
            color: a.distanceKm < keepOutKm ? 'text-signal-abort' : undefined,
          },
        ]
      : [],
  );
  const positions = legs.flatMap((a, i) =>
    a ? [{ key: `leg-${i}`, cells: [`${i + 1}`, ...a.positionRicKm.map(toMeters)] }] : [],
  );
  return (
    <AnalysisSection
      title={TITLE}
      headline={formatDistanceKm(minimum?.distanceKm)}
      limit={`Keep-out sphere ${formatDistanceKm(keepOutKm)}`}
      level={minimum && minimum.distanceKm < keepOutKm ? 'fail' : 'pass'}
    >
      <LegTable columns={['Leg', 'Range', 'TCA (T+)']} rows={rows} />
      <LegTable columns={['Leg', 'R (m)', 'I (m)', 'C (m)']} rows={positions} />
      <Note>Point of closest approach on each leg. * marks the POCA of the whole plan.</Note>
    </AnalysisSection>
  );
}
