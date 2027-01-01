import type { LegApproach } from '@/domain/missionAnalysis';
import { formatDistanceKm, formatDurationShort } from '@/utils/format';

import { AnalysisSection, Note } from './AnalysisSection';
import { LegTable } from './LegTable';

type Props = { approaches: readonly (LegApproach | null)[]; keepOutKm: number };

const toMeters = (km: number): string => (km * 1000).toFixed(0);

export function ApproachSection({ approaches, keepOutKm }: Props) {
  const minimum = approaches.find((a) => a?.isMissionMinimum) ?? null;
  const rows = approaches.flatMap((a, i) =>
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
  const positions = approaches.flatMap((a, i) =>
    a ? [{ key: `leg-${i}`, cells: [`${i + 1}`, ...a.positionRicKm.map(toMeters)] }] : [],
  );
  return (
    <AnalysisSection
      title="closest approach"
      headline={formatDistanceKm(minimum?.distanceKm)}
      headlineColor={minimum && minimum.distanceKm < keepOutKm ? 'text-signal-abort' : 'text-text'}
    >
      <LegTable columns={['leg', 'range', 'into leg']} rows={rows} />
      <LegTable columns={['leg', 'R (m)', 'I (m)', 'C (m)']} rows={positions} />
      <Note>* closest point of the whole plan</Note>
    </AnalysisSection>
  );
}
