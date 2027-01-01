import { pipe } from '@railway-ts/pipelines/composition';
import { flatMapWith, mapWith, type Result } from '@railway-ts/pipelines/result';

import type {
  EiAlignment,
  EnrichedWaypoint,
  EnrichmentSuggestion,
  ManeuverLeg,
  PerchGeometry,
  RICState,
  SafetyRequirements,
  TransferResult,
  Vec3,
  WasmError,
} from 'rpo-wasm';
import { apply_perch_enrichment, enrich_waypoint, roe_to_ric, suggest_enrichment } from 'rpo-wasm';

import { callWasm } from './error';

/// Solve `transfer` again so it arrives at a perch with safe e/i geometry. The
/// requirements come back with `auto` alignment resolved.
export function enrichPerch(
  transfer: TransferResult,
  perch: PerchGeometry,
  requirements: SafetyRequirements,
): Result<{ transfer: TransferResult; requirements: SafetyRequirements }, WasmError> {
  const input = {
    chief: transfer.perch_chief,
    deputy: transfer.perch_deputy,
    waypoints: [],
    perch,
    safety_requirements: requirements,
  };
  return pipe(
    callWasm(() => suggest_enrichment(transfer, input)),
    flatMapWith((suggestion: EnrichmentSuggestion | undefined) =>
      pipe(
        callWasm(() =>
          suggestion === undefined ? transfer : apply_perch_enrichment(transfer, suggestion),
        ),
        mapWith((enriched: TransferResult) => ({
          transfer: enriched,
          requirements: suggestion?.status === 'enriched' ? suggestion.requirements : requirements,
        })),
      ),
    ),
  );
}

export type SafeAlternative = {
  /// Passive separation if the deputy coasts on from the planned arrival.
  plannedEiKm: number;
  /// The same for the safe alternative.
  safeEiKm: number;
  alignment: EiAlignment;
  /// Size of the change between the two, as a dimensionless ROE norm.
  perturbationNorm: number;
  /// Arrival velocity that flies the safe alternative.
  velocityRicKmS: Vec3;
};

/**
 * Nearest passively safe arrival at the end of `leg`. Starts from the velocity
 * the plan really arrives with, so it also judges a hold or an already accepted
 * alternative. The position never changes.
 */
export function safeAlternative(
  leg: ManeuverLeg,
  requirements: SafetyRequirements,
): Result<SafeAlternative, WasmError> {
  return pipe(
    callWasm(() =>
      enrich_waypoint(
        leg.to_position_ric_km,
        leg.target_velocity_ric_km_s,
        leg.arrival_chief_mean,
        requirements,
      ),
    ),
    flatMapWith((enriched: EnrichedWaypoint) =>
      pipe(
        callWasm(() => roe_to_ric(enriched.roe, leg.arrival_chief_mean)),
        mapWith((ric: RICState) => ({
          plannedEiKm: enriched.baseline_ei.min_separation_km,
          safeEiKm: enriched.enriched_ei.min_separation_km,
          alignment: enriched.resolved_alignment,
          perturbationNorm: enriched.perturbation_norm,
          velocityRicKmS: ric.velocity_ric_km_s,
        })),
      ),
    ),
  );
}
