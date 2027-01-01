import type { MonteCarloReport, SafetyConfig, TransferResult, ValidationReport } from 'rpo-wasm';

import { formatDistanceKm, formatDurationShort, formatDvKmS, formatPercent } from '@/utils/format';

import type { UncertaintySummary } from './missionAnalysis';
import type { SafetyVerdict } from './missionPlan';

export type Level = 'pass' | 'warn' | 'fail';

/// The one-sentence answer of a step. The level sets its color and icon.
export type Verdict = { level: Level; text: string };

/// Same tier as the CLI report: below it the chief is inside the 3-sigma ellipsoid.
export const MIN_SIGMA_DISTANCE = 3;

export const isMissedBurnInside = (verdict: SafetyVerdict, limits: SafetyConfig): boolean =>
  verdict.abortDistanceKm !== null && verdict.abortDistanceKm < limits.min_distance_3d_km;

export const isUncertaintyTight = (summary: UncertaintySummary): boolean =>
  summary.minSigmaDistance < MIN_SIGMA_DISTANCE;

/// Keep-out decides whether the plan can be flown. Everything else only warns.
export function judgePlan(
  verdict: SafetyVerdict,
  limits: SafetyConfig,
  uncertainty: UncertaintySummary | null,
): Verdict {
  if (verdict.keepOutViolated) return { level: 'fail', text: 'The plan enters the keep-out.' };
  if (verdict.failedChecks > 0) {
    const checks = verdict.failedChecks === 1 ? 'check' : 'checks';
    return {
      level: 'warn',
      text: `Keep-out is clear, but ${verdict.failedChecks} safety ${checks} could not be completed.`,
    };
  }
  const warnings = [
    isMissedBurnInside(verdict, limits),
    verdict.passiveBelowThreshold,
    uncertainty !== null && isUncertaintyTight(uncertainty),
  ].filter(Boolean).length;
  return warnings === 0
    ? { level: 'pass', text: 'Keep-out is clear, no warnings.' }
    : {
        level: 'warn',
        text: `Keep-out is clear, ${warnings} ${warnings === 1 ? 'warning' : 'warnings'}.`,
      };
}

/// Judged on the flown path. A model error larger than the planned margin is a
/// warning even when this one flight stayed clear, because the plan alone could
/// not have told.
export function judgeValidation(report: ValidationReport, limits: SafetyConfig): Verdict {
  const keepOutKm = limits.min_distance_3d_km;
  const flownKm = report.numerical_safety.operational.min_distance_3d_km;
  const errorKm = report.max_position_error_km;
  if (flownKm < keepOutKm) {
    return {
      level: 'fail',
      text: `In full physics the deputy enters the keep-out, down to ${formatDistanceKm(flownKm)} from the chief.`,
    };
  }
  const clear = `In full physics the deputy stays ${formatDistanceKm(flownKm)} or more from the chief`;
  const plannedKm = report.analytical_safety?.operational.min_distance_3d_km ?? null;
  const marginKm = plannedKm === null ? null : plannedKm - keepOutKm;
  return marginKm !== null && errorKm > marginKm
    ? {
        level: 'warn',
        text: `${clear}, but the plan is off by up to ${formatDistanceKm(errorKm)}. That is more than its ${formatDistanceKm(marginKm)} margin to the keep-out.`,
      }
    : { level: 'pass', text: `${clear}. The plan is off by up to ${formatDistanceKm(errorKm)}.` };
}

/// A transfer this many times the cheapest one deserves a second look.
const COSTLY_RATIO = 2;

export function judgeTransfer(
  transfer: TransferResult,
  cheapest: { tofS: number; dvKmS: number } | null,
): Verdict | null {
  const feasibility = transfer.plan.transfer?.feasibility;
  if (feasibility?.kind === 'sub_surface') {
    return { level: 'fail', text: 'The transfer dips below 200 km.' };
  }
  if (cheapest === null) return null;
  const dvKmS = transfer.lambert_dv_km_s;
  return dvKmS > cheapest.dvKmS * COSTLY_RATIO
    ? {
        level: 'warn',
        text: `This takes ${formatDvKmS(dvKmS)}. ${formatDvKmS(cheapest.dvKmS)} is enough with a flight time of ${formatDurationShort(cheapest.tofS)}.`,
      }
    : { level: 'pass', text: `The cheapest transfer found takes ${formatDvKmS(cheapest.dvKmS)}.` };
}

export function judgeMonteCarlo(report: MonteCarloReport, limits: SafetyConfig): Verdict | null {
  const { statistics: stats, config, num_failures: failures } = report;
  if (!stats.min_3d_distance_km) return null;
  const flown = config.num_samples - failures;
  if (stats.keepout_violation_rate > 0) {
    return {
      level: 'fail',
      text: `${formatPercent(stats.keepout_violation_rate)} of ${flown} runs enter the ${formatDistanceKm(limits.min_distance_3d_km)} keep-out sphere.`,
    };
  }
  return failures > 0
    ? {
        level: 'warn',
        text: `No run enters the keep-out sphere, but ${failures} could not be flown.`,
      }
    : { level: 'pass', text: `None of ${flown} runs enters the keep-out sphere.` };
}
