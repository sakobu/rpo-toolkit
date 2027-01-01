import type { SafetyMetrics, TransferValidation, ValidationReport } from 'rpo-wasm';

import { Callout } from '@/ui/Callout';
import { Caps } from '@/ui/Caps';
import { KV } from '@/ui/KV';
import { LineChart, type LinePoint } from '@/ui/LineChart';
import { StatTable } from '@/ui/StatTable';
import {
  formatDistanceKm,
  formatDurationShort,
  formatNumber,
  formatVelocityErrorKmS,
} from '@/utils/format';

const SAFETY_ROWS: readonly { label: string; read: (s: SafetyMetrics) => number }[] = [
  { label: 'min 3D', read: (s) => s.operational.min_distance_3d_km },
  { label: 'min R/C', read: (s) => s.operational.min_rc_separation_km },
  { label: 'min e/i', read: (s) => s.passive.min_ei_separation_km },
];

export function ValidationReportView({
  report,
  elapsedMs,
}: {
  report: ValidationReport;
  elapsedMs: number;
}) {
  const { analytical_safety: analytical, eclipse_validation: eclipse } = report;
  const errorPoints = report.leg_points
    .flat()
    .map((p): LinePoint => [p.elapsed_s, p.position_error_km]);
  const legBoundaries = report.leg_points
    .slice(1)
    .flatMap((leg) => (leg.length > 0 ? [leg[0].elapsed_s] : []));

  return (
    <div className="flex flex-col gap-3">
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <Caps>analytical vs full physics</Caps>
        <KV k="max position error" v={formatDistanceKm(report.max_position_error_km)} />
        <KV k="rms position error" v={formatDistanceKm(report.rms_position_error_km)} />
        <KV k="max velocity error" v={formatVelocityErrorKmS(report.max_velocity_error_km_s)} />
        <KV k="run time" v={formatDurationShort(elapsedMs / 1000)} />
      </div>
      {report.transfer ? <TransferArrival result={report.transfer} /> : null}
      <LineChart
        title="position error"
        series={[{ label: 'error', color: 'var(--color-viz-analytical)', points: errorPoints }]}
        markers={legBoundaries}
        formatX={formatDurationShort}
        formatY={formatDistanceKm}
      />
      <StatTable
        caption="position error by leg"
        columns={['max', 'mean', 'rms']}
        rows={(report.leg_summaries ?? []).map((leg, i) => ({
          label: `leg ${i + 1}`,
          cells: [
            formatDistanceKm(leg.max_position_error_km),
            formatDistanceKm(leg.mean_position_error_km),
            formatDistanceKm(leg.rms_position_error_km),
          ],
        }))}
      />
      <StatTable
        caption="separation"
        columns={['analytical', 'full physics']}
        rows={SAFETY_ROWS.map(({ label, read }) => ({
          label,
          cells: [
            formatDistanceKm(analytical ? read(analytical) : null),
            formatDistanceKm(read(report.numerical_safety)),
          ],
        }))}
      />
      {eclipse ? (
        <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
          <Caps>eclipse model vs ephemeris</Caps>
          <KV
            k="max sun direction error"
            v={`${formatNumber((eclipse.max_sun_direction_error_rad * 180) / Math.PI, 3)}°`}
          />
          <KV k="max entry/exit error" v={`${formatNumber(eclipse.max_timing_error_s, 1)} s`} />
          <KV
            k="intervals matched"
            v={`${eclipse.matched_interval_count} of ${eclipse.matched_interval_count + eclipse.unmatched_interval_count}`}
          />
        </div>
      ) : null}
    </div>
  );
}

const RIC_AXES = ['radial', 'in-track', 'cross-track'] as const;

/// How close the far-field transfer came to the perch. Kept apart from the
/// waypoint legs, which start from the planned perch and so exclude this error.
function TransferArrival({ result }: { result: TransferValidation }) {
  if (result.status === 'not_flown') {
    return (
      <Callout tone="hold">
        <span className="text-[10px]">
          The transfer was not flown: its lowest altitude is {result.min_altitude_km.toFixed(0)} km.
        </span>
      </Callout>
    );
  }
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <Caps>transfer arrival at perch</Caps>
        <KV k="position error" v={formatDistanceKm(result.position_error_km)} />
        <KV k="velocity error" v={formatVelocityErrorKmS(result.velocity_error_km_s)} />
      </div>
      <StatTable
        caption="arrival position"
        columns={['plan', 'full physics']}
        rows={RIC_AXES.map((label, i) => ({
          label,
          cells: [
            formatDistanceKm(result.planned_position_ric_km[i]),
            formatDistanceKm(result.flown_position_ric_km[i]),
          ],
        }))}
      />
      <span className="text-[10px] text-text-dim">
        Waypoint legs start from the planned perch and do not include this error.
      </span>
    </div>
  );
}
