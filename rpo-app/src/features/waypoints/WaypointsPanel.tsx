import { useMemo } from 'react';
import { ArrowRight, Plus } from 'lucide-react';
import { useShallow } from 'zustand/react/shallow';

import type { SafetyAnalysis } from 'rpo-wasm';

import type { MissionPlan, SafetyVerdict } from '@/domain/missionPlan';
import { PlanViewSwitch } from '@/features/safety/PlanViewSwitch';
import {
  planVerdict,
  selectMissionSlot,
  selectProximityConfig,
  selectWaypointRequirements,
  usePlanner,
} from '@/stores/planner';
import { useUI } from '@/stores/ui';
import { useMissionStart } from '@/stores/useMissionStart';
import { Callout } from '@/ui/Callout';
import { Caps } from '@/ui/Caps';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { KV } from '@/ui/KV';
import { SegControl } from '@/ui/SegControl';
import { withBlur } from '@/utils/blur';
import { formatDistanceKm, formatDurationShort, formatDvKmS } from '@/utils/format';
import { vectorMag } from '@/utils/math';
import { relativePositionRicKm } from '@/wasm/ric';

import { SafetyThresholds } from './SafetyThresholds';
import type { WaypointDraft } from './waypoint';
import { WaypointCard } from './WaypointCard';

type RicKm = WaypointDraft['position_ric_km'];

const FALLBACK_POSITION_KM: RicKm = [0, 1, 0];

// Suggest a point halfway in from the last stop, to the nearest meter.
function halfwayToChief([r, i, c]: RicKm): RicKm {
  const half = (v: number) => Math.round(v * 500) / 1000 || 0;
  return [half(r), half(i), half(c)];
}

export function WaypointsPanel() {
  const { waypoints, plan, addWaypoint, updateWaypoint, removeWaypoint, clearWaypoints } =
    usePlanner(
      useShallow((s) => ({
        waypoints: s.waypoints,
        plan: s.missionPlan,
        addWaypoint: s.addWaypoint,
        updateWaypoint: s.updateWaypoint,
        removeWaypoint: s.removeWaypoint,
        clearWaypoints: s.clearWaypoints,
      })),
    );
  const slot = usePlanner(selectMissionSlot);
  const start = useMissionStart();
  const requirements = usePlanner(selectWaypointRequirements);
  const verdict = useMemo(() => planVerdict(plan), [plan]);

  const handleAdd = () => {
    const last = waypoints.at(-1)?.position_ric_km;
    const from = last ?? (start ? relativePositionRicKm(start.chief, start.deputy) : null);
    addWaypoint(from ? halfwayToChief(from) : FALLBACK_POSITION_KM);
  };

  return (
    <div className="flex flex-col gap-2.5">
      <PlanViewSwitch />
      <div className="flex items-center justify-between">
        <Caps>waypoints</Caps>
        <div className="flex gap-1">
          <InlineActionButton
            icon={<Plus size={9} strokeWidth={1.75} />}
            label="add"
            onClick={handleAdd}
            aria-label="add waypoint"
          />
          {waypoints.length > 0 ? (
            <InlineActionButton
              label="× clear"
              tone="abort"
              onClick={clearWaypoints}
              aria-label="clear all waypoints"
            />
          ) : null}
        </div>
      </div>

      {waypoints.length === 0 ? (
        <p className="font-mono text-[10px] leading-relaxed text-text-dim">
          add a waypoint here, or shift-click the grid to place one. drag a waypoint to move it.
        </p>
      ) : (
        <ol className="flex flex-col gap-1.5">
          {waypoints.map((waypoint, index) => (
            <WaypointCard
              key={waypoint.id}
              waypoint={waypoint}
              number={index + 1}
              leg={slot?.mission.legs[index] ?? null}
              requirements={requirements}
              onChange={(patch) => updateWaypoint(waypoint.id, patch)}
              onRemove={() => removeWaypoint(waypoint.id)}
            />
          ))}
        </ol>
      )}

      <SafetyThresholds />
      <PlanReadout plan={plan} verdict={verdict} />
      <RangeAdvisory waypoints={waypoints} chiefSmaKm={start?.departure.chief.a_km ?? null} />
      <AcceptPlanButton
        ready={plan.status === 'ok'}
        keepOutViolated={verdict?.keepOutViolated ?? false}
      />
    </div>
  );
}

function PlanReadout({ plan, verdict }: { plan: MissionPlan; verdict: SafetyVerdict | null }) {
  const showAbortPaths = useUI((s) => s.showAbortPaths);
  const toggleAbortPaths = useUI((s) => s.toggleAbortPaths);

  switch (plan.status) {
    case 'idle':
      return null;
    case 'err':
      return (
        <Callout tone="abort">
          <div className="flex flex-col gap-1">
            <span className="tracking-wider uppercase">plan unavailable</span>
            <span className="text-[10px] lowercase">{plan.message}</span>
          </div>
        </Callout>
      );
    case 'ok':
      return (
        <>
          <div className="flex flex-col gap-1 rounded-xs border border-border bg-surface-2 px-2 py-1.5">
            <KV k="Δv waypoints" v={formatDvKmS(plan.slot.mission.total_dv_km_s)} />
            <KV k="duration" v={formatDurationShort(plan.slot.mission.total_duration_s)} />
            <div className="flex items-center justify-between">
              <Caps>missed-burn paths</Caps>
              <div className="text-[9px]">
                <SegControl active={showAbortPaths} onClick={toggleAbortPaths}>
                  {showAbortPaths ? 'shown' : 'hidden'}
                </SegControl>
              </div>
            </div>
          </div>
          {verdict?.keepOutViolated && verdict.closest ? (
            <Callout tone="abort">
              <div className="flex flex-col gap-1">
                <span className="tracking-wider uppercase">keep-out violated</span>
                <span className="text-[10px] lowercase">
                  {`leg ${verdict.closest.legIndex + 1} passes ${formatDistanceKm(verdict.closest.distance_km)} from the chief. move a waypoint, change its flight time, or lower the threshold.`}
                </span>
                <AvoidanceNote safety={plan.safety} />
              </div>
            </Callout>
          ) : null}
        </>
      );
  }
}

function AvoidanceNote({ safety }: { safety: SafetyAnalysis }) {
  const maneuvers = safety.cola ?? [];
  if (maneuvers.length === 0) return null;
  const totalDv = maneuvers.reduce((sum, m) => sum + m.fuel_cost_km_s, 0);
  return (
    <span className="text-[10px] lowercase">
      {`avoidance would cost ${formatDvKmS(totalDv)} over ${maneuvers.length} ${maneuvers.length === 1 ? 'burn' : 'burns'} (not applied).`}
    </span>
  );
}

// The engine will still solve outside the linear regime, just less accurately,
// so this warns instead of blocking.
function RangeAdvisory({
  waypoints,
  chiefSmaKm,
}: {
  waypoints: readonly WaypointDraft[];
  chiefSmaKm: number | null;
}) {
  const threshold = usePlanner((s) => selectProximityConfig(s.proximityConfig).roe_threshold);
  if (chiefSmaKm === null) return null;
  const limitKm = chiefSmaKm * threshold;
  const outside = waypoints.flatMap((w, index) =>
    vectorMag(w.position_ric_km) > limitKm ? [`wp${index + 1}`] : [],
  );
  if (outside.length === 0) return null;
  return (
    <Callout tone="hold">
      <span className="text-[10px] lowercase">
        {`${outside.join(', ')} beyond ${limitKm.toFixed(0)} km, outside the proximity range. the plan loses accuracy there.`}
      </span>
    </Callout>
  );
}

function AcceptPlanButton({
  ready,
  keepOutViolated,
}: {
  ready: boolean;
  keepOutViolated: boolean;
}) {
  const acceptProximity = usePlanner((s) => s.acceptProximity);
  const disabledReason = keepOutViolated ? 'trajectory enters the keep-out distance' : undefined;
  return (
    <button
      type="button"
      onClick={withBlur(acceptProximity)}
      disabled={!ready || keepOutViolated}
      title={disabledReason}
      className="mt-1 flex cursor-pointer items-center justify-center gap-1.5 rounded-xs border border-accent bg-accent-dim px-2 py-1.5 font-mono text-[10px] tracking-wider text-accent uppercase transition-colors hover:bg-accent/10 disabled:cursor-not-allowed disabled:border-border disabled:bg-surface-2 disabled:text-text-dim disabled:hover:bg-surface-2"
    >
      accept plan
      <ArrowRight size={11} strokeWidth={1.75} />
    </button>
  );
}
