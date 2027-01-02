import { useMemo } from 'react';

import type { SafetyMetrics, TransferValidation, ValidationReport } from 'rpo-wasm';

import { missingSampleDensity } from '@/domain/flownPath';
import { selectMissionSlot, usePlanner } from '@/stores/planner';
import { useUI } from '@/stores/ui';
import { Callout } from '@/ui/Callout';
import { KV } from '@/ui/KV';
import { Label } from '@/ui/Label';
import { LineChart, type LinePoint } from '@/ui/LineChart';
import { OverlayToggle } from '@/ui/OverlayToggle';
import { StatTable } from '@/ui/StatTable';
import {
  formatDistanceKm,
  formatDurationShort,
  formatNumber,
  formatVelocityErrorKmS,
} from '@/utils/format';

const SAFETY_ROWS: readonly { label: string; read: (s: SafetyMetrics) => number }[] = [
  { label: 'POCA', read: (s) => s.operational.min_distance_3d_km },
  { label: 'Min R/C', read: (s) => s.operational.min_rc_separation_km },
  { label: 'Passive separation', read: (s) => s.passive.min_ei_separation_km },
];

export function ValidationReportView({
  report,
  elapsedMs,
}: {
  report: ValidationReport;
  elapsedMs: number;
}) {
  const { analytical_safety: analytical, eclipse_validation: eclipse } = report;
  const colas = report.cola_effectiveness ?? [];
  const errorPoints = report.leg_points
    .flat()
    .map((p): LinePoint => [p.elapsed_s, p.position_error_km]);
  const legBoundaries = report.leg_points
    .slice(1)
    .flatMap((leg) => (leg.length > 0 ? [leg[0].elapsed_s] : []));

  return (
    <div className="flex flex-col gap-3">
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <Label>Analytical vs full physics</Label>
        <KV k="Max position error" v={formatDistanceKm(report.max_position_error_km)} />
        <KV k="RMS position error" v={formatDistanceKm(report.rms_position_error_km)} />
        <KV k="Max velocity error" v={formatVelocityErrorKmS(report.max_velocity_error_km_s)} />
        <KV k="Run time" v={formatDurationShort(elapsedMs / 1000)} />
      </div>
      <FlownPathControls legs={report.leg_points} />
      {report.transfer ? <TransferArrival result={report.transfer} /> : null}
      <LineChart
        title="Position error"
        series={[{ label: 'error', color: 'var(--color-viz-analytical)', points: errorPoints }]}
        markers={legBoundaries}
        formatX={formatDurationShort}
        formatY={formatDistanceKm}
      />
      <StatTable
        caption="Position error by leg"
        columns={['max', 'mean', 'rms']}
        rows={(report.leg_summaries ?? []).map((leg, i) => ({
          label: `Leg ${i + 1}`,
          cells: [
            formatDistanceKm(leg.max_position_error_km),
            formatDistanceKm(leg.mean_position_error_km),
            formatDistanceKm(leg.rms_position_error_km),
          ],
        }))}
      />
      <StatTable
        caption="Safety metrics"
        columns={['Analytical', 'Full physics']}
        rows={SAFETY_ROWS.map(({ label, read }) => ({
          label,
          cells: [
            formatDistanceKm(analytical ? read(analytical) : null),
            formatDistanceKm(read(report.numerical_safety)),
          ],
        }))}
      />
      {colas.length > 0 ? (
        <StatTable
          caption="POCA with COLA"
          columns={['target', 'plan', 'full physics']}
          rows={colas.map((entry) => ({
            label: `Leg ${entry.leg_index + 1}`,
            cells: [
              formatDistanceKm(entry.target_distance_km),
              formatDistanceKm(entry.planned_poca_km),
              formatDistanceKm(entry.flown_poca_km),
            ],
          }))}
        />
      ) : null}
      {eclipse ? (
        <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
          <Label>Eclipse: analytical vs full physics</Label>
          <KV
            k="Max Sun direction error"
            v={`${formatNumber((eclipse.max_sun_direction_error_rad * 180) / Math.PI, 3)}°`}
          />
          <KV k="Max entry/exit error" v={`${formatNumber(eclipse.max_timing_error_s, 1)} s`} />
          <KV
            k="Eclipses matched"
            v={`${eclipse.matched_interval_count} of ${eclipse.matched_interval_count + eclipse.unmatched_interval_count}`}
          />
        </div>
      ) : null}
    </div>
  );
}

function FlownPathControls({ legs }: { legs: ValidationReport['leg_points'] }) {
  const shown = useUI((s) => s.showFlownPath);
  const toggle = useUI((s) => s.toggleFlownPath);
  const chief = usePlanner((s) => selectMissionSlot(s)?.chief ?? null);
  const samplesNeeded = useMemo(
    () => (chief === null ? null : missingSampleDensity(legs, chief)),
    [legs, chief],
  );
  return (
    <div className="flex flex-col gap-1">
      <OverlayToggle label="Flown trajectory" shown={shown} onToggle={toggle} />
      <span className="text-xs text-text-dim">
        Dashed white line in the 3D view. Move the playhead to read the position error.
      </span>
      {samplesNeeded === null ? null : (
        <Callout tone="hold">
          <span className="text-xs">
            The samples are too far apart to follow the flown trajectory between them. Validate
            again with at least {samplesNeeded} samples per leg.
          </span>
        </Callout>
      )}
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
        <span className="text-xs">
          The transfer was not flown: its lowest altitude is {result.min_altitude_km.toFixed(0)} km.
        </span>
      </Callout>
    );
  }
  return (
    <div className="flex flex-col gap-1.5">
      <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
        <Label>Transfer arrival at perch</Label>
        <KV k="Position error" v={formatDistanceKm(result.position_error_km)} />
        <KV k="Velocity error" v={formatVelocityErrorKmS(result.velocity_error_km_s)} />
      </div>
      <StatTable
        caption="Arrival position"
        columns={['Plan', 'Full physics']}
        rows={RIC_AXES.map((label, i) => ({
          label,
          cells: [
            formatDistanceKm(result.planned_position_ric_km[i]),
            formatDistanceKm(result.flown_position_ric_km[i]),
          ],
        }))}
      />
      <span className="text-xs text-text-dim">
        Waypoint legs start from the planned perch and do not include this error.
      </span>
    </div>
  );
}
