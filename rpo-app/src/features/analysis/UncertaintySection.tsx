import { useMemo } from 'react';

import type { MissionCovarianceReport, WaypointMission } from 'rpo-wasm';

import { legStartsS, type UncertaintySummary } from '@/domain/missionAnalysis';
import { type MissionAnalysis, useAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { KV } from '@/ui/KV';
import { LineChart } from '@/ui/LineChart';
import { NumberField } from '@/ui/NumberField';
import { formatDistanceKm, formatDurationShort, formatNumber } from '@/utils/format';
import { getEngineConstants } from '@/wasm/constants';

import { AnalysisSection, Note, OverlayToggle } from './AnalysisSection';
import {
  resolveSettings,
  UNCERTAINTY_FIELDS,
  UNCERTAINTY_LABELS,
  UNCERTAINTY_SCHEMAS,
} from './analysisSettings';
import { LegTable } from './LegTable';

type Props = Pick<MissionAnalysis, 'uncertainty' | 'mission'>;

// Same tiers as the CLI report.
function sigmaColor(distance: number): string {
  if (distance < 1) return 'text-signal-abort';
  return distance < 3 ? 'text-signal-hold' : 'text-signal-go';
}

const formatSigma = (distance: number): string => `${formatNumber(distance, 1)} σ`;

function formatBound(probability: number): string {
  if (probability < 1e-4) return '< 0.01%';
  return `≤ ${(probability * 100).toFixed(probability < 0.1 ? 2 : 0)}%`;
}

export function UncertaintySection({ uncertainty, mission }: Props) {
  const showUncertainty = useUI((s) => s.showUncertainty);
  const toggleUncertainty = useUI((s) => s.toggleUncertainty);

  if (uncertainty.status === 'err') {
    return (
      <AnalysisSection title="uncertainty" headline="unavailable" headlineColor="text-signal-hold">
        <SigmaInputs />
        <Note>{uncertainty.message}</Note>
      </AnalysisSection>
    );
  }
  const { report, summary } = uncertainty.value;
  return (
    <AnalysisSection
      title="uncertainty"
      headline={formatSigma(summary.minSigmaDistance)}
      headlineColor={sigmaColor(summary.minSigmaDistance)}
    >
      <OverlayToggle
        label="3-sigma ellipsoids"
        shown={showUncertainty}
        onToggle={toggleUncertainty}
      />
      <SigmaInputs />
      <SummaryReadout summary={summary} />
      <SpreadChart report={report} mission={mission} />
      <LegTable
        columns={['leg', 'min distance', 'max 3σ']}
        rows={report.legs.map((leg, i) => ({
          key: `leg-${i}`,
          cells: [
            `${i + 1}`,
            formatSigma(leg.min_mahalanobis_distance),
            formatDistanceKm(leg.max_sigma3_position_km),
          ],
        }))}
      />
      <Note>
        distance in σ is the Mahalanobis distance to the chief; below 3 the chief is inside the 3σ
        ellipsoid. assumes no navigation updates or correction burns after the start.
      </Note>
    </AnalysisSection>
  );
}

function SigmaInputs() {
  const overrides = useAnalysis((s) => s.settings);
  const setSettings = useAnalysis((s) => s.setSettings);
  const settings = useMemo(() => resolveSettings(overrides, getEngineConstants()), [overrides]);
  return (
    <div className="grid grid-cols-2 gap-1.5">
      {UNCERTAINTY_FIELDS.map((field) => (
        <NumberField
          key={field}
          id={`uncertainty-${field}`}
          label={UNCERTAINTY_LABELS[field]}
          aria-label={`1-sigma ${UNCERTAINTY_LABELS[field]}`}
          value={settings[field]}
          schema={UNCERTAINTY_SCHEMAS[field]}
          onCommit={(value) => setSettings({ [field]: value })}
        />
      ))}
    </div>
  );
}

function SummaryReadout({ summary }: { summary: UncertaintySummary }) {
  const { miss } = summary;
  return (
    <div className="flex flex-col gap-1">
      <KV k="min sigma distance" v={formatSigma(summary.minSigmaDistance)} />
      {miss ? (
        <>
          <KV k="planned miss" v={formatDistanceKm(miss.distanceKm)} />
          <KV k="3-sigma on miss" v={`± ${formatDistanceKm(miss.threeSigmaKm)}`} />
        </>
      ) : null}
      <KV k="chance in keep-out" v={formatBound(summary.insideKeepOutBound)} />
      <Note>upper bound at the worst single moment, not over the whole plan.</Note>
    </div>
  );
}

const AXIS_SERIES = [
  { label: 'R', color: 'var(--color-viz-radial)' },
  { label: 'I', color: 'var(--color-viz-in-track)' },
  { label: 'C', color: 'var(--color-viz-cross-track)' },
] as const;

function SpreadChart({
  report,
  mission,
}: {
  report: MissionCovarianceReport;
  mission: WaypointMission;
}) {
  const starts = useMemo(() => legStartsS(mission), [mission]);
  const series = useMemo(
    () =>
      AXIS_SERIES.map(({ label, color }, axis) => ({
        label,
        color,
        points: report.legs.flatMap((leg, i) =>
          leg.states.map((s) => [starts[i] + s.elapsed_s, s.sigma3_position_ric_km[axis]] as const),
        ),
      })),
    [report, starts],
  );
  return (
    <LineChart
      title="3-sigma by axis"
      series={series}
      markers={starts.slice(1)}
      formatX={formatDurationShort}
      formatY={formatDistanceKm}
    />
  );
}
