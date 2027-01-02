import * as S from '@railway-ts/pipelines/schema';

import type { MonteCarloMode } from 'rpo-wasm';

export const MC_MODE_VALUES = [
  'closed_loop',
  'open_loop',
] as const satisfies readonly MonteCarloMode[];

export const MC_MODE_LABELS: Record<MonteCarloMode, string> = {
  closed_loop: 'Closed loop',
  open_loop: 'Open loop',
};

export const MC_MODE_NOTES: Record<MonteCarloMode, string> = {
  closed_loop:
    'Re-plans at the start, at every waypoint and before the rejoin burn of a COLA with the plan’s model, from the true relative state plus a new navigation error. No other corrections.',
  open_loop:
    'Flies the nominal burns with no corrections. The navigation error only offsets the start state.',
};

const boundedNumber = (label: string, min: number, max: number) =>
  S.chain(
    S.parseNumber(`${label} must be a number`),
    S.finite(`${label} must be finite`),
    S.between(min, max, `${label} must be ${min}–${max}`),
  );

const boundedInteger = (label: string, min: number, max: number) =>
  S.chain(
    S.parseNumber(`${label} must be a number`),
    S.integer(`${label} must be a whole number`),
    S.between(min, max, `${label} must be ${min}–${max}`),
  );

export const monteCarloRequestSchema = S.object({
  mode: S.required(S.stringEnum<MonteCarloMode>([...MC_MODE_VALUES], 'Pick a mode')),
  num_samples: S.required(boundedInteger('Samples', 2, 10_000)),
  trajectory_steps: S.required(boundedInteger('Steps', 1, 500)),
  seed: S.required(boundedInteger('Seed', 0, 4_294_967_295)),
  position_sigma_m: S.required(boundedNumber('Position sigma', 0, 10_000)),
  velocity_sigma_m_s: S.required(boundedNumber('Velocity sigma', 0, 10)),
  dv_magnitude_sigma_pct: S.required(boundedNumber('Magnitude sigma', 0, 100)),
  dv_pointing_sigma_deg: S.required(boundedNumber('Pointing sigma', 0, 90)),
  drag_coeff_sigma_pct: S.required(boundedNumber('Cd sigma', 0, 50)),
  drag_area_sigma_pct: S.required(boundedNumber('Drag area sigma', 0, 50)),
  mass_sigma_pct: S.required(boundedNumber('Mass sigma', 0, 50)),
});

export type MonteCarloFormValues = S.InferSchemaType<typeof monteCarloRequestSchema>;

export type MonteCarloNumericField = Exclude<keyof MonteCarloFormValues, 'mode'>;

export const MC_FIELD_LABELS: Record<MonteCarloNumericField, string> = {
  num_samples: 'Samples',
  trajectory_steps: 'Steps / leg',
  seed: 'Seed',
  position_sigma_m: 'Position (m)',
  velocity_sigma_m_s: 'Velocity (m/s)',
  dv_magnitude_sigma_pct: 'Δv magnitude (%)',
  dv_pointing_sigma_deg: 'Δv pointing (°)',
  drag_coeff_sigma_pct: 'Deputy Cd (%)',
  drag_area_sigma_pct: 'Drag area (%)',
  mass_sigma_pct: 'Mass (%)',
};

export const MC_RUN_FIELDS = ['num_samples', 'trajectory_steps', 'seed'] as const;
export const MC_NAVIGATION_FIELDS = ['position_sigma_m', 'velocity_sigma_m_s'] as const;
export const MC_EXECUTION_FIELDS = [
  'dv_magnitude_sigma_pct',
  'dv_pointing_sigma_deg',
  'drag_coeff_sigma_pct',
  'drag_area_sigma_pct',
  'mass_sigma_pct',
] as const;

// State and maneuver sigmas match the DEFAULT_NAV_* and DEFAULT_MANEUVER_*
// constants in rpo-core. The engine has no recommended spacecraft sigmas, so
// those start at zero (not dispersed).
export const MONTE_CARLO_REQUEST_DEFAULTS: MonteCarloFormValues = {
  mode: 'closed_loop',
  num_samples: 100,
  trajectory_steps: 50,
  seed: 42,
  position_sigma_m: 100,
  velocity_sigma_m_s: 0.1,
  dv_magnitude_sigma_pct: 1,
  dv_pointing_sigma_deg: 1,
  drag_coeff_sigma_pct: 0,
  drag_area_sigma_pct: 0,
  mass_sigma_pct: 0,
};
