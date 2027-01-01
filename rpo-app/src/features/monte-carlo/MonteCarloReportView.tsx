import type {
  DispersionEnvelope,
  MonteCarloConfig,
  MonteCarloReport,
  PercentileStats,
  SafetyConfig,
} from 'rpo-wasm';

import { KV } from '@/ui/KV';
import { Label } from '@/ui/Label';
import { LineChart, type LinePoint } from '@/ui/LineChart';
import { StatTable } from '@/ui/StatTable';
import {
  formatDistanceKm,
  formatDurationShort,
  formatDvKmS,
  formatNumber,
  formatPercent,
  formatVelocityErrorKmS,
} from '@/utils/format';

import { MC_MODE_LABELS } from './monteCarloRequest';

const AXES: readonly {
  label: string;
  color: string;
  read: (e: DispersionEnvelope) => PercentileStats;
}[] = [
  { label: 'Radial', color: 'var(--color-viz-radial)', read: (e) => e.radial_km },
  { label: 'In-track', color: 'var(--color-viz-in-track)', read: (e) => e.in_track_km },
  { label: 'Cross-track', color: 'var(--color-viz-cross-track)', read: (e) => e.cross_track_km },
];

/// Share of the mission the spread chart must reach before it counts as whole.
const FULL_COVERAGE = 0.95;

const PERCENTILE_COLUMNS = ['p05', 'p50', 'p95'] as const;

const percentileRow = (
  label: string,
  stats: PercentileStats | null | undefined,
  format: (x: number | null | undefined) => string,
) => ({ label, cells: PERCENTILE_COLUMNS.map((p) => format(stats?.[p])) });

const alertColor = (rate: number): string | undefined =>
  rate > 0 ? 'text-signal-abort' : undefined;

/// The app sends the same gaussian for each axis, and for the start and each fix.
function formatNavigationError({ dispersions }: MonteCarloConfig): string {
  const position = dispersions.state?.position_radial_km;
  const velocity = dispersions.state?.velocity_radial_km_s;
  return position && 'gaussian' in position && velocity && 'gaussian' in velocity
    ? `${formatDistanceKm(position.gaussian.sigma)}, ${formatVelocityErrorKmS(velocity.gaussian.sigma)}`
    : 'None';
}

type Props = {
  report: MonteCarloReport;
  /// Limits the run was judged against. The server reports a 0% violation rate
  /// when none were configured, which must not read as a pass.
  limits: SafetyConfig | null;
  missionDurationS: number;
};

export function MonteCarloReportView({ report, limits, missionDurationS }: Props) {
  const { statistics: stats, config, covariance_cross_check: crossCheck } = report;
  const spreadEndS = stats.dispersion_envelope.at(-1)?.elapsed_s ?? 0;
  const hasSafety = Boolean(stats.min_3d_distance_km);

  return (
    <div className="flex flex-col gap-3">
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <Label>
          {MC_MODE_LABELS[config.mode]} · {config.num_samples} samples
        </Label>
        <KV
          k="Within 100 m of chief"
          v={hasSafety ? formatPercent(stats.collision_probability) : 'Not evaluated'}
          color={hasSafety ? alertColor(stats.collision_probability) : 'text-text-dim'}
        />
        <KV
          k="Keep-out sphere violations"
          v={hasSafety && limits ? formatPercent(stats.keepout_violation_rate) : 'No limit set'}
          color={hasSafety && limits ? alertColor(stats.keepout_violation_rate) : 'text-text-dim'}
        />
        {config.mode === 'closed_loop' ? (
          <KV k="Re-plans converged" v={formatPercent(stats.convergence_rate)} />
        ) : null}
        <KV
          k={config.mode === 'closed_loop' ? 'Navigation error per fix' : 'Start state error'}
          v={formatNavigationError(config)}
        />
        <KV
          k="Failed samples"
          v={`${report.num_failures} / ${config.num_samples}`}
          color={alertColor(report.num_failures)}
        />
        <KV k="Nominal Δv" v={formatDvKmS(report.nominal_dv_km_s)} />
        <KV k="Run time" v={formatDurationShort(report.elapsed_wall_s)} />
      </div>
      <LineChart
        title="Dispersion (1σ)"
        series={AXES.map(({ label, color, read }) => ({
          label,
          color,
          points: stats.dispersion_envelope.map((e): LinePoint => [e.elapsed_s, read(e).std_dev]),
        }))}
        formatX={formatDurationShort}
        formatY={formatDistanceKm}
      />
      {spreadEndS < missionDurationS * FULL_COVERAGE ? (
        <span className="font-mono text-xs text-signal-hold">
          The server reported dispersion for the first {formatDurationShort(spreadEndS)} of{' '}
          {formatDurationShort(missionDurationS)}.
        </span>
      ) : null}
      <StatTable
        caption="Ensemble percentiles"
        columns={PERCENTILE_COLUMNS}
        rows={[
          percentileRow('Total Δv', stats.total_dv_km_s, formatDvKmS),
          ...(hasSafety
            ? [
                percentileRow('POCA', stats.min_3d_distance_km, formatDistanceKm),
                percentileRow('Min R/C', stats.min_rc_distance_km, formatDistanceKm),
                percentileRow('Passive sep.', stats.min_ei_separation_km, formatDistanceKm),
              ]
            : []),
        ]}
      />
      <StatTable
        caption="Waypoint miss distance"
        columns={PERCENTILE_COLUMNS}
        rows={stats.waypoint_miss_km.map((miss, i) =>
          percentileRow(`WP ${i + 1}`, miss, formatDistanceKm),
        )}
      />
      {crossCheck ? (
        <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
          <Label>Covariance cross-check</Label>
          <KV k="Inside 3σ at end" v={formatPercent(crossCheck.terminal_3sigma_containment)} />
          <KV
            k="σ ratio (R I C)"
            v={crossCheck.sigma_ratio_ric.map((r) => formatNumber(r)).join('  ')}
          />
          <KV k="Min Mahalanobis distance" v={formatNumber(crossCheck.min_mahalanobis_distance)} />
        </div>
      ) : null}
    </div>
  );
}
