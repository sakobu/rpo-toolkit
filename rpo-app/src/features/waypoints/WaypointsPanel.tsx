import { useNavigate } from 'react-router';
import { Plus } from 'lucide-react';
import { useShallow } from 'zustand/react/shallow';

import { SidePanel } from '@/chrome/SidePanel';
import type { MissionPlan } from '@/domain/missionPlan';
import { PropagatorSwitch } from '@/features/drag/PropagatorSwitch';
import { MissionSafetyCard } from '@/features/safety/MissionSafetyCard';
import { PlanViewSwitch } from '@/features/safety/PlanViewSwitch';
import {
  planVerdict,
  selectIsAwaitingDrag,
  selectMissionSlot,
  selectWaypointRequirements,
  usePlanner,
} from '@/stores/planner';
import { STEP_PATHS } from '@/stores/steps';
import { useMissionStart } from '@/stores/useMissionStart';
import { ActionButton } from '@/ui/ActionButton';
import { Caps } from '@/ui/Caps';
import { InlineActionButton } from '@/ui/InlineActionButton';
import { formatDurationShort, formatDvKmS } from '@/utils/format';
import { relativePositionRicKm } from '@/wasm/ric';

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
  const accepted = usePlanner((s) => s.phases.px.state === 'done');

  const handleAdd = () => {
    const last = waypoints.at(-1)?.position_ric_km;
    const from = last ?? (start ? relativePositionRicKm(start.chief, start.deputy) : null);
    addWaypoint(from ? halfwayToChief(from) : FALLBACK_POSITION_KM);
  };

  return (
    <SidePanel
      title="Plan waypoints"
      intro={
        accepted
          ? 'The plan is accepted. Edit it to change anything here.'
          : 'Shift-click the grid to place a waypoint. Drag it to move it.'
      }
      footer={<PlanFooter plan={plan} accepted={accepted} />}
    >
      {/* Disables every control inside once the plan is accepted. */}
      <fieldset disabled={accepted} className="flex min-w-0 flex-col gap-3">
        <div className="flex items-center justify-between">
          <Caps>waypoints</Caps>
          <div className="flex gap-1">
            <InlineActionButton
              icon={<Plus size={10} strokeWidth={1.75} />}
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
        {waypoints.length > 0 ? (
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
        ) : null}
        <h3 className="border-t border-border pt-3 text-sm font-semibold text-text">
          Applies to the whole plan
        </h3>
        <MissionSafetyCard />
        <PlanViewSwitch />
        <PropagatorSwitch chiefSmaKm={start?.departure.chief.a_km ?? null} />
      </fieldset>
    </SidePanel>
  );
}

function PlanFooter({ plan, accepted }: { plan: MissionPlan; accepted: boolean }) {
  const navigate = useNavigate();
  const acceptProximity = usePlanner((s) => s.acceptProximity);
  const editPhase = usePlanner((s) => s.editPhase);
  const awaitingDrag = usePlanner(selectIsAwaitingDrag);
  const mission = plan.status === 'ok' ? plan.slot.mission : null;
  const goToValidate = () => void navigate(STEP_PATHS.val);

  return (
    <>
      {mission ? (
        <div className="flex items-baseline justify-between text-sm">
          <span className="text-text-muted">Total</span>
          <span className="font-mono text-text">
            {`${formatDvKmS(mission.total_dv_km_s)}, ${formatDurationShort(mission.total_duration_s)}`}
          </span>
        </div>
      ) : null}
      {accepted ? (
        <>
          <ActionButton tone="secondary" onClick={() => editPhase('px')}>
            Edit plan
          </ActionButton>
          <ActionButton onClick={goToValidate}>Go to Validate</ActionButton>
        </>
      ) : (
        <ActionButton
          blockedReason={acceptBlocker(plan, awaitingDrag)}
          onClick={() => {
            acceptProximity();
            goToValidate();
          }}
        >
          Accept plan, go to Validate
        </ActionButton>
      )}
    </>
  );
}

function acceptBlocker(plan: MissionPlan, awaitingDrag: boolean): string | null {
  switch (plan.status) {
    case 'idle':
      return 'Add a waypoint first.';
    case 'err':
      return 'The plan could not be computed. See plan checks.';
    case 'ok':
      if (planVerdict(plan)?.keepOutViolated) return 'The plan enters the keep-out.';
      return awaitingDrag ? 'Wait for the drag estimate, or switch to J2.' : null;
  }
}
