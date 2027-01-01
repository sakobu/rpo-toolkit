import { useMemo } from 'react';

import { SidePanel } from '@/chrome/SidePanel';
import type { MissionPlan, SafetyVerdict } from '@/domain/missionPlan';
import { AnalysisPanel } from '@/features/analysis/AnalysisPanel';
import { planVerdict, selectProximityConfig, selectTransfer, usePlanner } from '@/stores/planner';
import { useMissionStart } from '@/stores/useMissionStart';
import { Callout } from '@/ui/Callout';
import { KV } from '@/ui/KV';
import { formatDistanceKm, formatDvKmS } from '@/utils/format';
import { vectorMag } from '@/utils/math';

import { EndStateSection } from './EndStateSection';
import { PassiveSeparationSection } from './PassiveSeparationSection';

const warningCount = (count: number): string => (count === 1 ? '1 warning' : `${count} warnings`);

function summarize(plan: MissionPlan, verdict: SafetyVerdict | null): string {
  switch (plan.status) {
    case 'idle':
      return 'Add a waypoint to check the plan.';
    case 'err':
      return 'The plan could not be computed.';
    case 'ok': {
      if (verdict === null) return 'No safety limits set.';
      if (verdict.keepOutViolated) return 'The plan enters the keep-out.';
      const warnings = verdict.passiveBelowThreshold ? 1 : 0;
      return warnings === 0
        ? 'Keep-out is clear.'
        : `Keep-out is clear, ${warningCount(warnings)}.`;
    }
  }
}

/** Everything the planner found out about the current plan. */
export function PlanChecks() {
  const plan = usePlanner((s) => s.missionPlan);
  const transferDvKmS = usePlanner((s) => selectTransfer(s)?.lambert_dv_km_s ?? 0);
  const verdict = useMemo(() => planVerdict(plan), [plan]);

  return (
    <SidePanel title="Plan checks" intro={summarize(plan, verdict)}>
      <PlanProblem plan={plan} verdict={verdict} />
      <RangeAdvisory />
      {plan.status === 'ok' ? (
        <div className="flex flex-col gap-1.5">
          {transferDvKmS > 0 ? (
            <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
              <KV
                k="Δv with transfer"
                v={formatDvKmS(plan.slot.mission.total_dv_km_s + transferDvKmS)}
              />
            </div>
          ) : null}
          <AnalysisPanel />
          <PassiveSeparationSection mission={plan.slot.mission} verdict={verdict} />
          <EndStateSection mission={plan.slot.mission} />
        </div>
      ) : null}
    </SidePanel>
  );
}

function PlanProblem({ plan, verdict }: { plan: MissionPlan; verdict: SafetyVerdict | null }) {
  if (plan.status === 'err') return <Callout tone="abort">{plan.message}</Callout>;
  if (!verdict?.keepOutViolated || !verdict.closest) return null;
  const { legIndex, distance_km: distanceKm } = verdict.closest;
  return (
    <Callout tone="abort">
      {`Leg ${legIndex + 1} passes ${formatDistanceKm(distanceKm)} from the chief. Move a waypoint, change its flight time, or lower the keep-out.`}
    </Callout>
  );
}

// The engine will still solve outside the linear regime, just less accurately,
// so this warns instead of blocking.
function RangeAdvisory() {
  const waypoints = usePlanner((s) => s.waypoints);
  const threshold = usePlanner((s) => selectProximityConfig(s.proximityConfig).roe_threshold);
  const chiefSmaKm = useMissionStart()?.departure.chief.a_km ?? null;
  if (chiefSmaKm === null) return null;
  const limitKm = chiefSmaKm * threshold;
  const outside = waypoints.flatMap((w, index) =>
    vectorMag(w.position_ric_km) > limitKm ? [`WP${index + 1}`] : [],
  );
  if (outside.length === 0) return null;
  return (
    <Callout tone="hold">
      {`${outside.join(', ')} beyond ${limitKm.toFixed(0)} km, outside the proximity range. The plan loses accuracy there.`}
    </Callout>
  );
}
