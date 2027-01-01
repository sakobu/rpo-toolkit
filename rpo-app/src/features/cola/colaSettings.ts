import * as S from '@railway-ts/pipelines/schema';

import type { ColaConfig } from 'rpo-wasm';

/// What a COLA has to achieve, for the whole plan. In the units shown on screen.
export type ColaSettings = {
  /// Wanted POCA. `null` follows the keep-out sphere.
  target_km: number | null;
  /// Δv a leg may take more than without the COLA. `null` is the engine default.
  budget_m_s: number | null;
};

export const DEFAULT_COLA_SETTINGS: ColaSettings = { target_km: null, budget_m_s: null };

const bounded = (min: number, max: number) =>
  S.chain(
    S.parseNumber('Must be a number'),
    S.finite('Must be finite'),
    S.between(min, max, `Must be ${min}–${max}`),
  );

export const colaTargetSchema = bounded(0, 50);
export const colaBudgetSchema = bounded(0, 1000);

/// A target below the keep-out distance would leave the violation in place.
export const toColaConfig = (
  { target_km, budget_m_s }: ColaSettings,
  keepOutKm: number,
  defaultBudgetKmS: number,
): ColaConfig => ({
  target_distance_km: Math.max(keepOutKm, target_km ?? 0),
  max_dv_km_s: budget_m_s === null ? defaultBudgetKmS : budget_m_s / 1e3,
});
