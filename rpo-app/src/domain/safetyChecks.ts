import type { SafetyAnalysis, SafetyCheck, SafetyCheckFailure } from 'rpo-wasm';

const DESCRIPTIONS: Record<SafetyCheck, (leg: number) => string> = {
  free_drift: (leg) => `The missed-burn path of leg ${leg} could not be checked`,
  closest_approach: (leg) => `The closest approach of leg ${leg} could not be found`,
  free_drift_closest_approach: (leg) =>
    `The closest approach of leg ${leg} after a missed burn could not be found`,
};

const describe = ({ check, leg_index, error_message }: SafetyCheckFailure): string =>
  `${DESCRIPTIONS[check](leg_index + 1)}: ${error_message}.`;

/// Why the analysis has no result for a check.
export function missingCheckMessage(
  { failures }: Pick<SafetyAnalysis, 'failures'>,
  check: SafetyCheck,
): string {
  const failure = failures.find((f) => f.check === check);
  return failure ? describe(failure) : 'Not checked, because the plan has no safety limits.';
}
