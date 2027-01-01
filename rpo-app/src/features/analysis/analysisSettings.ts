import * as S from '@railway-ts/pipelines/schema';

import type {
  ColaConfig,
  EngineConstants,
  ManeuverUncertainty,
  NavigationAccuracy,
} from 'rpo-wasm';

/// Operator inputs in the units shown on screen.
export type AnalysisSettings = {
  position_sigma_m: number;
  velocity_sigma_m_s: number;
  dv_magnitude_sigma_pct: number;
  dv_pointing_sigma_deg: number;
  /// Wanted POCA after a COLA burn. `null` follows the keep-out sphere.
  avoidance_target_km: number | null;
  avoidance_budget_m_s: number;
};

export type UncertaintyField = Exclude<
  keyof AnalysisSettings,
  'avoidance_target_km' | 'avoidance_budget_m_s'
>;

export const UNCERTAINTY_FIELDS = [
  'position_sigma_m',
  'velocity_sigma_m_s',
  'dv_magnitude_sigma_pct',
  'dv_pointing_sigma_deg',
] as const satisfies readonly UncertaintyField[];

export const UNCERTAINTY_LABELS: Record<UncertaintyField, string> = {
  position_sigma_m: 'Position (m)',
  velocity_sigma_m_s: 'Velocity (m/s)',
  dv_magnitude_sigma_pct: 'Δv magnitude (%)',
  dv_pointing_sigma_deg: 'Δv pointing (°)',
};

const bounded = (min: number, max: number) =>
  S.chain(
    S.parseNumber('Must be a number'),
    S.finite('Must be finite'),
    S.between(min, max, `Must be ${min}–${max}`),
  );

export const UNCERTAINTY_SCHEMAS = {
  position_sigma_m: bounded(0, 10_000),
  velocity_sigma_m_s: bounded(0, 10),
  dv_magnitude_sigma_pct: bounded(0, 100),
  dv_pointing_sigma_deg: bounded(0, 90),
} as const satisfies Record<UncertaintyField, unknown>;

export const avoidanceTargetSchema = bounded(0, 50);
export const avoidanceBudgetSchema = bounded(0, 1000);

const RAD_TO_DEG = 180 / Math.PI;
const round = (x: number) => Number(x.toPrecision(3));

/// Start from the engine defaults. They are equal on every axis, so one number
/// per quantity loses nothing.
export function resolveSettings(
  overrides: Partial<AnalysisSettings>,
  {
    navigation_accuracy_default: navigation,
    maneuver_uncertainty_default: maneuver,
    cola_budget_default_km_s: budget,
  }: EngineConstants,
): AnalysisSettings {
  return {
    position_sigma_m: round(navigation.position_sigma_ric_km[0] * 1e3),
    velocity_sigma_m_s: round(navigation.velocity_sigma_ric_km_s[0] * 1e3),
    dv_magnitude_sigma_pct: round(maneuver.magnitude_sigma * 100),
    dv_pointing_sigma_deg: round(maneuver.pointing_sigma_rad * RAD_TO_DEG),
    avoidance_target_km: null,
    avoidance_budget_m_s: round(budget * 1e3),
    ...overrides,
  };
}

export function toNavigationAccuracy(s: AnalysisSettings): NavigationAccuracy {
  const position = s.position_sigma_m / 1e3;
  const velocity = s.velocity_sigma_m_s / 1e3;
  return {
    position_sigma_ric_km: [position, position, position],
    velocity_sigma_ric_km_s: [velocity, velocity, velocity],
  };
}

export const toManeuverUncertainty = (s: AnalysisSettings): ManeuverUncertainty => ({
  magnitude_sigma: s.dv_magnitude_sigma_pct / 100,
  pointing_sigma_rad: s.dv_pointing_sigma_deg / RAD_TO_DEG,
});

/// A target below the keep-out distance would leave the violation in place.
export const toColaConfig = (s: AnalysisSettings, keepOutKm: number): ColaConfig => ({
  target_distance_km: Math.max(keepOutKm, s.avoidance_target_km ?? 0),
  max_dv_km_s: s.avoidance_budget_m_s / 1e3,
});
