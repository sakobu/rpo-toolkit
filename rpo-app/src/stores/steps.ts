import type { PhaseKey, PlannerState } from './planner';

/// The app is one screen per step. The URL holds the step on screen; the planner
/// store holds how far the mission has come.
export const STEPS = ['setup', 'xfr', 'px', 'val', 'mc'] as const;
export type Step = (typeof STEPS)[number];
type PlannerStep = Exclude<Step, 'setup'> & PhaseKey;

export const STEP_TITLES: Record<Step, string> = {
  setup: 'Setup',
  xfr: 'Transfer',
  px: 'Waypoints',
  val: 'Validate',
  mc: 'Monte Carlo',
};

export const STEP_PATHS: Record<Step, string> = {
  setup: '/',
  xfr: '/transfer',
  px: '/waypoints',
  val: '/validate',
  mc: '/monte-carlo',
};

export const stepFromPath = (pathname: string): Step =>
  STEPS.find((step) => STEP_PATHS[step] === pathname) ?? 'setup';

/// What has to happen before a step can open, or `null` when it is open.
export function stepBlocker(
  { classification, phases }: Pick<PlannerState, 'classification' | 'phases'>,
  step: Step,
): string | null {
  if (step === 'setup') return null;
  if (classification.status !== 'ok') return 'load both states first';
  switch (step) {
    case 'xfr':
      return phases.xfr.state === 'skipped' ? 'not needed, already in proximity' : null;
    case 'px':
      return phases.px.state === 'locked' ? 'accept a transfer first' : null;
    case 'val':
    case 'mc':
      return phases.px.state === 'done' ? null : 'accept a plan first';
  }
}

/// The step that needs the user next.
export const selectCurrentStep = ({ phases }: Pick<PlannerState, 'phases'>): PlannerStep => {
  if (phases.xfr.state === 'active') return 'xfr';
  return phases.px.state === 'done' ? 'val' : 'px';
};
