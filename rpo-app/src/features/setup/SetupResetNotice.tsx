import { usePlanner } from '@/stores/planner';
import { Callout } from '@/ui/Callout';

/** Shown when coming back to setup with work that a new start would clear. */
export function SetupResetNotice() {
  const hasWork = usePlanner((s) => s.phases.xfr.state === 'done' || s.waypoints.length > 0);
  if (!hasWork) return null;
  return (
    <Callout tone="hold">
      Loading another state or changing the threshold clears the transfer and the waypoints.
    </Callout>
  );
}
