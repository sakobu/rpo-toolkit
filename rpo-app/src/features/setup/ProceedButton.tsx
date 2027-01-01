import { useNavigate } from 'react-router';

import { usePlanner } from '@/stores/planner';
import { selectCurrentStep, STEP_PATHS, STEP_TITLES } from '@/stores/steps';
import { ActionButton } from '@/ui/ActionButton';

const BLOCKED_REASON = {
  idle: 'Load a state for the chief and the deputy to continue.',
  err: 'The two states cannot be compared. See the error above.',
  ok: null,
} as const;

export function ProceedButton() {
  const status = usePlanner((s) => s.classification.status);
  const nextStep = usePlanner(selectCurrentStep);
  const navigate = useNavigate();

  return (
    <div className="flex w-80 flex-col gap-2">
      <ActionButton
        onClick={() => void navigate(STEP_PATHS[nextStep])}
        blockedReason={BLOCKED_REASON[status]}
      >
        {status === 'ok' ? `Go to ${STEP_TITLES[nextStep]}` : 'Continue'}
      </ActionButton>
    </div>
  );
}
