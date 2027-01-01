import { type ReactNode, useEffect } from 'react';
import { Navigate, useLocation } from 'react-router';
import { useShallow } from 'zustand/react/shallow';

import { SIDE_PANEL_WIDTH_CLASS } from '@/chrome/constants';
import { TimelineDock } from '@/chrome/TimelineDock';
import { MonteCarloPanel } from '@/features/monte-carlo/MonteCarloPanel';
import { MonteCarloResults } from '@/features/monte-carlo/MonteCarloResults';
import { TransferResults } from '@/features/transfer/TransferResults';
import { TransferStep } from '@/features/transfer/TransferStep';
import { ValidationPanel } from '@/features/validation/ValidationPanel';
import { ValidationResults } from '@/features/validation/ValidationResults';
import { PlanChecks } from '@/features/waypoints/PlanChecks';
import { WaypointsPanel } from '@/features/waypoints/WaypointsPanel';
import { useHotkey } from '@/hooks/useHotkey';
import { usePlanner } from '@/stores/planner';
import {
  selectCurrentStep,
  type Step,
  STEP_PATHS,
  stepBlocker,
  stepFromPath,
  STEPS,
} from '@/stores/steps';
import { useUI } from '@/stores/ui';
import { withBlur } from '@/utils/blur';
import FarFieldViewport from '@/viewport3d/far-field/FarFieldViewport';
import ProximityViewport from '@/viewport3d/proximity/ProximityViewport';
import { connect, disconnect } from '@/ws/client';

type StepScreen = { inputs: ReactNode; results: ReactNode };

const SCREENS: Record<Exclude<Step, 'setup'>, StepScreen> = {
  xfr: { inputs: <TransferStep />, results: <TransferResults /> },
  px: { inputs: <WaypointsPanel />, results: <PlanChecks /> },
  val: { inputs: <ValidationPanel />, results: <ValidationResults /> },
  mc: { inputs: <MonteCarloPanel />, results: <MonteCarloResults /> },
};

const MISSION_STEPS = STEPS.filter((step) => step !== 'setup');

const PANEL_CLASS = `${SIDE_PANEL_WIDTH_CLASS} flex shrink-0 flex-col border-border bg-surface-1`;

/** Inputs, 3D view and results of the step in the URL, above the timeline. */
export function MissionView() {
  const step = stepFromPath(useLocation().pathname);
  const planner = usePlanner(
    useShallow((s) => ({ classification: s.classification, phases: s.phases })),
  );
  const panelsShown = useUI((s) => s.panelsShown);
  const togglePanels = useUI((s) => s.togglePanels);
  useHotkey('h', togglePanels);

  useEffect(() => {
    connect();
    return () => {
      disconnect();
    };
  }, []);

  if (step === 'setup' || planner.classification.status !== 'ok') {
    return <Navigate to={STEP_PATHS.setup} replace />;
  }
  if (stepBlocker(planner, step) !== null) {
    return <Navigate to={STEP_PATHS[selectCurrentStep(planner)]} replace />;
  }

  return (
    <>
      <main className="flex min-h-0 flex-1">
        {/* Hidden instead of unmounted, so that form values survive a change of step. */}
        {MISSION_STEPS.filter((key) => stepBlocker(planner, key) === null).map((key) => (
          <div
            key={key}
            hidden={!panelsShown || key !== step}
            className={`${PANEL_CLASS} border-r`}
          >
            {SCREENS[key].inputs}
          </div>
        ))}
        <div className="relative min-w-0 flex-1">
          {step === 'xfr' ? <FarFieldViewport /> : <ProximityViewport />}
          <button
            type="button"
            onClick={withBlur(togglePanels)}
            className="absolute top-4 left-4 cursor-pointer rounded-md border border-border bg-surface-1/85 px-2.5 py-1 text-xs text-text-muted hover:text-text"
          >
            {panelsShown ? 'Hide panels' : 'Show panels'} (H)
          </button>
        </div>
        <div hidden={!panelsShown} className={`${PANEL_CLASS} border-l`}>
          {SCREENS[step].results}
        </div>
      </main>
      {step === 'xfr' ? null : <TimelineDock />}
    </>
  );
}
