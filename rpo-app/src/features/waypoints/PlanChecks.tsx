import { type ReactNode, useMemo } from 'react';

import { match } from '@railway-ts/pipelines/result';

import { SidePanel } from '@/chrome/SidePanel';
import type { MissionPlan, SafetyVerdict } from '@/domain/missionPlan';
import type { Verdict } from '@/domain/verdict';
import { AnalysisPanel } from '@/features/analysis/AnalysisPanel';
import { ColaInputs } from '@/features/cola/ColaInputs';
import { ColaToggle } from '@/features/cola/ColaToggle';
import { planVerdict, selectProximityConfig, selectTransfer, usePlanner } from '@/stores/planner';
import { useMissionStart } from '@/stores/useMissionStart';
import { useVerdicts } from '@/stores/useVerdicts';
import { Callout } from '@/ui/Callout';
import { KV } from '@/ui/KV';
import { VerdictLine } from '@/ui/VerdictLine';
import { formatDistanceKm, formatDvKmS } from '@/utils/format';
import { planTotalDvKmS } from '@/wasm/mission';

import { EndStateSection } from './EndStateSection';
import { PassiveSeparationSection } from './PassiveSeparationSection';

function summarize(plan: MissionPlan, verdict: Verdict | null): ReactNode {
  switch (plan.status) {
    case 'idle':
      return 'Add a waypoint to check the plan.';
    case 'err':
      return <VerdictLine verdict={{ level: 'fail', text: 'The plan could not be computed.' }} />;
    case 'ok':
      return verdict ? <VerdictLine verdict={verdict} /> : 'No safety limits set.';
  }
}

/** Everything the planner found out about the current plan. */
export function PlanChecks() {
  const plan = usePlanner((s) => s.missionPlan);
  const transfer = usePlanner(selectTransfer);
  const totalDvKmS = useMemo(
    () =>
      transfer?.plan.transfer && plan.status === 'ok'
        ? match(planTotalDvKmS(transfer, plan.slot.mission), {
            ok: (dvKmS): number | null => dvKmS,
            err: () => null,
          })
        : undefined,
    [transfer, plan],
  );
  const verdict = useMemo(() => planVerdict(plan), [plan]);
  const summary = useVerdicts().px;

  return (
    <SidePanel title="Plan checks" intro={summarize(plan, summary)}>
      <PlanProblem plan={plan} verdict={verdict} />
      <RangeAdvisory />
      {plan.status === 'ok' ? (
        <div className="flex flex-col gap-1.5">
          {totalDvKmS !== undefined ? (
            <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
              <KV k="Total Δv with transfer" v={formatDvKmS(totalDvKmS)} />
            </div>
          ) : null}
          <AnalysisPanel />
          <PassiveSeparationSection
            mission={plan.slot.mission}
            verdict={verdict}
            limitKm={plan.slot.config.safety?.min_ei_separation_km ?? null}
          />
          <EndStateSection mission={plan.slot.mission} />
        </div>
      ) : null}
    </SidePanel>
  );
}

function PlanProblem({ plan, verdict }: { plan: MissionPlan; verdict: SafetyVerdict | null }) {
  if (plan.status === 'err') return <PlanFailure message={plan.message} />;
  if (plan.status !== 'ok' || !verdict?.keepOutViolated || !verdict.closest) return null;
  const { legIndex, distance_km: distanceKm } = verdict.closest;
  const hasSuggestion = plan.safety.cola?.suggestions.some((s) => s.leg_index === legIndex);
  const options = `${hasSuggestion ? 'Apply the suggested COLA, move' : 'Move'} a waypoint, change its TOF, or shrink the KOS.`;
  return (
    <Callout tone="abort" className="flex flex-col items-start gap-2">
      <span>{`POCA on leg ${legIndex + 1} is ${formatDistanceKm(distanceKm)}. ${options}`}</span>
      {hasSuggestion ? <ColaToggle legIndex={legIndex} applied={false} /> : null}
    </Callout>
  );
}

/// A COLA that cannot be flown fails the plan. Its usual section is then gone, so
/// what can fix it is offered here.
function PlanFailure({ message }: { message: string }) {
  const waypoints = usePlanner((s) => s.waypoints);
  return (
    <>
      <Callout tone="abort" className="flex flex-col items-start gap-2">
        <span>{message}</span>
        {waypoints.map(({ id, cola }, legIndex) =>
          cola ? <LegColaRemoval key={id} legIndex={legIndex} /> : null,
        )}
      </Callout>
      {waypoints.some((w) => w.cola) ? <ColaInputs /> : null}
    </>
  );
}

const LegColaRemoval = ({ legIndex }: { legIndex: number }) => (
  <span className="flex items-center gap-2">
    {`Leg ${legIndex + 1}`}
    <ColaToggle legIndex={legIndex} applied />
  </span>
);

// In-track distance is not limited, as in the engine's classification. The
// engine still solves beyond the limit, so this warns instead of blocking.
function RangeAdvisory() {
  const waypoints = usePlanner((s) => s.waypoints);
  const threshold = usePlanner((s) => selectProximityConfig(s.proximityConfig).roe_threshold);
  const chiefSmaKm = useMissionStart()?.departure.chief.a_km ?? null;
  if (chiefSmaKm === null) return null;
  const limitKm = chiefSmaKm * threshold;
  const outside = waypoints.flatMap(({ position_ric_km: [radialKm, , crossTrackKm] }, index) =>
    Math.hypot(radialKm, crossTrackKm) > limitKm ? [`WP${index + 1}`] : [],
  );
  if (outside.length === 0) return null;
  return (
    <Callout tone="hold">
      {`${outside.join(', ')} more than ${limitKm.toFixed(0)} km off the chief's orbit in R/C, outside the proximity regime. The plan loses accuracy there.`}
    </Callout>
  );
}
