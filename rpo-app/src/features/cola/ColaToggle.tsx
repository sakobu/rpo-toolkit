import { usePlanner } from '@/stores/planner';
import { InlineActionButton } from '@/ui/InlineActionButton';

type Props = { legIndex: number; applied: boolean };

/** Put a COLA on a leg into the plan, or take it out. Locked with the plan. */
export function ColaToggle({ legIndex, applied }: Props) {
  const waypointId = usePlanner((s) => s.waypoints.at(legIndex)?.id);
  const updateWaypoint = usePlanner((s) => s.updateWaypoint);
  const accepted = usePlanner((s) => s.phases.px.state === 'done');
  if (waypointId === undefined) return null;
  const label = applied ? 'Remove COLA' : 'Apply COLA';
  return (
    <fieldset disabled={accepted} className="flex min-w-0 shrink-0">
      <InlineActionButton
        label={label}
        tone={applied ? 'abort' : 'default'}
        onClick={() => updateWaypoint(waypointId, { cola: !applied })}
        aria-label={`${label} on leg ${legIndex + 1}`}
      />
    </fieldset>
  );
}
