import { useEffect, useRef } from 'react';
import { useNavigate } from 'react-router';

import { selectViewPath, usePlanner } from '@/stores/planner';
import { Button } from '@/ui/Button';

type ProceedTarget =
  | { enabled: true; label: string; to: string }
  | { enabled: false; label: string };

export function ProceedButton() {
  const classification = usePlanner((s) => s.classification);
  const viewPath = usePlanner(selectViewPath);
  const navigate = useNavigate();
  const ref = useRef<HTMLButtonElement>(null);

  const target = resolveTarget(classification, viewPath);

  useEffect(() => {
    if (target.enabled) ref.current?.focus();
  }, [target.enabled]);

  const handleClick = () => {
    if (target.enabled) void navigate(target.to);
  };

  return (
    <Button ref={ref} onClick={handleClick} disabled={!target.enabled}>
      {target.label}
    </Button>
  );
}

function resolveTarget(
  classification: ReturnType<typeof usePlanner.getState>['classification'],
  viewPath: ReturnType<typeof selectViewPath>,
): ProceedTarget {
  if (classification.status === 'idle') {
    return { enabled: false, label: 'complete setup to proceed' };
  }
  if (classification.status === 'err') {
    return { enabled: false, label: 'fix classification error to proceed' };
  }
  return viewPath === '/proximity'
    ? { enabled: true, label: 'Proceed to proximity view →', to: viewPath }
    : { enabled: true, label: 'Proceed to far-field view →', to: viewPath };
}
