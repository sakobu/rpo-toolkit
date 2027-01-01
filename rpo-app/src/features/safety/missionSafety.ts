import type { SafetyConfig, SafetyRequirements } from 'rpo-wasm';

import { boundedNumber } from '@/utils/schema';

export const ALIGNMENT_VALUES = ['parallel', 'anti_parallel', 'auto'] as const;
export type AlignmentValue = (typeof ALIGNMENT_VALUES)[number];

export const ALIGNMENT_LABELS: Record<AlignmentValue, string> = {
  parallel: 'Parallel',
  anti_parallel: 'Anti-parallel',
  auto: 'Auto',
};

export const DEFAULT_ALIGNMENT: AlignmentValue = 'parallel';

/// Typo guard. What an orbit can really support is lower, see `useAchievableCap`.
export const SAFETY_LIMIT_MAX_KM = 50;

/// Lower bound on passive separation (1 m). Below this the engine's e/i
/// null-space projection works at the scale of its own numerical noise.
export const PASSIVE_SEPARATION_MIN_KM = 0.001;

/// Initial limits for the operator to edit: 100 m keep-out sphere, 200 m
/// passive separation. Matches the engine's own `SafetyConfig` default.
export const DEFAULT_SAFETY_CONFIG = {
  min_distance_3d_km: 0.1,
  min_ei_separation_km: 0.2,
} as const satisfies SafetyConfig;

export const keepOutSchema = boundedNumber(
  0,
  SAFETY_LIMIT_MAX_KM,
  `Must be 0–${SAFETY_LIMIT_MAX_KM} km`,
);

/// The engine takes passive separation twice: as the limit a plan is checked
/// against, and as the spacing a formation is designed for. The app has one
/// value, so the second is always built from the first.
export const toSafetyRequirements = (
  config: SafetyConfig,
  alignment: AlignmentValue,
): SafetyRequirements => ({ min_separation_km: config.min_ei_separation_km, alignment });

export const passiveSeparationSchema = (maxKm: number) =>
  boundedNumber(
    PASSIVE_SEPARATION_MIN_KM,
    maxKm,
    `Must be ${PASSIVE_SEPARATION_MIN_KM}–${maxKm.toFixed(1)} km`,
  );
