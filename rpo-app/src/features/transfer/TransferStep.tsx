import { useNavigate } from 'react-router';

import { SidePanel } from '@/chrome/SidePanel';
import { usePlanner } from '@/stores/planner';
import { STEP_PATHS } from '@/stores/steps';
import { ActionButton } from '@/ui/ActionButton';

import { TransferPanel } from './TransferPanel';

/** The transfer form, or a way back into it once the transfer is accepted. */
export function TransferStep() {
  const navigate = useNavigate();
  const accepted = usePlanner((s) => s.phases.xfr.state === 'done');
  const hasWaypoints = usePlanner((s) => s.waypoints.length > 0);
  const editPhase = usePlanner((s) => s.editPhase);

  if (!accepted) return <TransferPanel />;
  return (
    <SidePanel
      title="Transfer accepted"
      intro={
        hasWaypoints
          ? 'Editing the transfer clears the waypoints, because they start where it ends.'
          : 'Waypoints start where this transfer ends.'
      }
      footer={
        <>
          <ActionButton tone="secondary" onClick={() => editPhase('xfr')}>
            {hasWaypoints ? 'Edit transfer, clear waypoints' : 'Edit transfer'}
          </ActionButton>
          <ActionButton onClick={() => void navigate(STEP_PATHS.px)}>Go to Waypoints</ActionButton>
        </>
      }
    />
  );
}
