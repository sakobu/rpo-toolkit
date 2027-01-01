import type { MissionAnalysis } from '@/stores/analysis';
import { formatDistanceKm, formatDurationShort } from '@/utils/format';

import { AnalysisSection, Note, UnavailableSection } from './AnalysisSection';
import { LegTable } from './LegTable';

type Props = Pick<MissionAnalysis, 'approaches' | 'keepOutKm'>;

const TITLE = 'Closest approach';

const toMeters = (km: number): string => (km * 1000).toFixed(0);

export function ApproachSection({ approaches, keepOutKm }: Props) {
  if (approaches.status === 'err') {
    return <UnavailableSection title={TITLE} reason={approaches.message} />;
  }
  const legs = approaches.value;
  const minimum = legs.find((a) => a?.isMissionMinimum) ?? null;
  const rows = legs.flatMap((a, i) =>
    a
      ? [
          {
            key: `leg-${i}`,
            cells: [
              `${i + 1}${a.isMissionMinimum ? ' *' : ''}`,
              formatDistanceKm(a.distanceKm),
              formatDurationShort(a.elapsedS),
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
      limit={`Keep-out is ${formatDistanceKm(keepOutKm)}`}
      level={minimum && minimum.distanceKm < keepOutKm ? 'fail' : 'pass'}
    >
      <LegTable columns={['Leg', 'Range', 'Into leg']} rows={rows} />
      <LegTable columns={['Leg', 'R (m)', 'I (m)', 'C (m)']} rows={positions} />
      <Note>* closest point of the whole plan</Note>
    </AnalysisSection>
  );
}
