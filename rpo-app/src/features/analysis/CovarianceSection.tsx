import { useMemo } from 'react';

import type { MissionCovarianceReport, WaypointMission } from 'rpo-wasm';

import { legStartsS, type UncertaintySummary } from '@/domain/missionAnalysis';
import { isUncertaintyTight, MIN_SIGMA_DISTANCE } from '@/domain/verdict';
import { type MissionAnalysis, useAnalysis } from '@/stores/analysis';
import { useUI } from '@/stores/ui';
import { KV } from '@/ui/KV';
import { LineChart } from '@/ui/LineChart';
import { NumberField } from '@/ui/NumberField';
import { OverlayToggle } from '@/ui/OverlayToggle';
import { formatDistanceKm, formatDurationShort, formatNumber } from '@/utils/format';
import { getEngineConstants } from '@/wasm/constants';

import { AnalysisSection, Note } from './AnalysisSection';
import {
  resolveSettings,
  UNCERTAINTY_FIELDS,
  UNCERTAINTY_LABELS,
  UNCERTAINTY_SCHEMAS,
} from './analysisSettings';
import { LegTable } from './LegTable';

type Props = Pick<MissionAnalysis, 'uncertainty' | 'mission'>;

const formatSigma = (distance: number): string => `${formatNumber(distance, 1)} σ`;

function formatProbability(probability: number): string {
  if (probability < 1e-4) return '< 0.01%';
  return `${(probability * 100).toFixed(probability < 0.1 ? 2 : 0)}%`;
}

export function CovarianceSection({ uncertainty, mission }: Props) {
  const showCovariance = useUI((s) => s.showCovariance);
  const toggleCovariance = useUI((s) => s.toggleCovariance);

  if (uncertainty.status === 'err') {
    return (
      <AnalysisSection title="Covariance" headline="Unavailable" level="warn">
        <SigmaInputs />
        <Note>{uncertainty.message}</Note>
      </AnalysisSection>
    );
  }
  const { report, summary } = uncertainty.value;
  return (
    <AnalysisSection
      title="Covariance"
      headline={formatSigma(summary.minSigmaDistance)}
      limit={`Mahalanobis, limit ${MIN_SIGMA_DISTANCE} σ`}
      level={isUncertaintyTight(summary) ? 'warn' : 'pass'}
    >
      <OverlayToggle label="3σ ellipsoids" shown={showCovariance} onToggle={toggleCovariance} />
      <SigmaInputs />
      <SummaryReadout summary={summary} />
      <SpreadChart report={report} mission={mission} />
      <LegTable
        columns={['Leg', 'Mahalanobis', 'Max 3σ']}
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
        Below 3 σ the chief is inside the deputy&apos;s 3σ ellipsoid. Propagated open loop: no
        navigation updates or correction burns after the start.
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
      <KV k="Min Mahalanobis" v={formatSigma(summary.minSigmaDistance)} />
      {miss ? (
        <>
          <KV k="POCA" v={formatDistanceKm(miss.distanceKm)} />
          <KV k="3σ along LOS" v={`± ${formatDistanceKm(miss.threeSigmaKm)}`} />
        </>
      ) : null}
      {summary.insideKeepOut === null ? null : (
        <>
          <KV k="P(inside KOS), open loop" v={formatProbability(summary.insideKeepOut)} />
          <Note>
            Instantaneous probability at its peak, not over the whole plan. Re-planning at the
            waypoints moves the legs and can raise it: check with a closed-loop Monte Carlo.
          </Note>
        </>
      )}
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
      title="3σ position by axis"
      series={series}
      markers={starts.slice(1)}
      formatX={formatDurationShort}
      formatY={formatDistanceKm}
    />
  );
}
