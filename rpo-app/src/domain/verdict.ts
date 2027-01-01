import type { MonteCarloReport, SafetyConfig, TransferResult, ValidationReport } from 'rpo-wasm';

import { formatDistanceKm, formatDurationShort, formatDvKmS, formatPercent } from '@/utils/format';

import type { UncertaintySummary } from './missionAnalysis';
import type { SafetyVerdict } from './missionPlan';

export type Level = 'pass' | 'warn' | 'fail';

/// The one-sentence answer of a step. The level sets its color and icon.
export type Verdict = { level: Level; text: string };

/// Same tier as the CLI report: below it the chief is inside the 3-sigma ellipsoid.
export const MIN_SIGMA_DISTANCE = 3;

export const isFreeDriftInside = (verdict: SafetyVerdict, limits: SafetyConfig): boolean =>
  verdict.freeDriftPocaKm !== null && verdict.freeDriftPocaKm < limits.min_distance_3d_km;

export const isUncertaintyTight = (summary: UncertaintySummary): boolean =>
  summary.minSigmaDistance < MIN_SIGMA_DISTANCE;

/// Keep-out decides whether the plan can be flown. Everything else only warns.
export function judgePlan(
  verdict: SafetyVerdict,
  limits: SafetyConfig,
  uncertainty: UncertaintySummary | null,
): Verdict {
  if (verdict.keepOutViolated) return { level: 'fail', text: 'Keep-out sphere violated.' };
  if (verdict.failedChecks > 0) {
    const checks = verdict.failedChecks === 1 ? 'check' : 'checks';
    return {
      level: 'warn',
      text: `Keep-out sphere clear, but ${verdict.failedChecks} safety ${checks} could not be completed.`,
    };
  }
  const warnings = [
    isFreeDriftInside(verdict, limits),
    verdict.passiveBelowThreshold,
    uncertainty !== null && isUncertaintyTight(uncertainty),
  ].filter(Boolean).length;
  return warnings === 0
    ? { level: 'pass', text: 'Keep-out sphere clear, no warnings.' }
    : {
        level: 'warn',
        text: `Keep-out sphere clear, ${warnings} ${warnings === 1 ? 'warning' : 'warnings'}.`,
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
      text: `Full-physics POCA is ${formatDistanceKm(flownKm)}, inside the ${formatDistanceKm(keepOutKm)} keep-out sphere.`,
    };
  }
  const clear = `Full-physics POCA is ${formatDistanceKm(flownKm)}, outside the ${formatDistanceKm(keepOutKm)} keep-out sphere.`;
  const plannedKm = report.analytical_safety?.operational.min_distance_3d_km ?? null;
  const marginKm = plannedKm === null ? null : plannedKm - keepOutKm;
  return marginKm !== null && errorKm > marginKm
    ? {
        level: 'warn',
        text: `${clear} But the max position error, ${formatDistanceKm(errorKm)}, is more than the planned margin of ${formatDistanceKm(marginKm)}.`,
      }
    : { level: 'pass', text: `${clear} Max position error ${formatDistanceKm(errorKm)}.` };
}

/// A transfer this many times the cheapest one deserves a second look.
const COSTLY_RATIO = 2;

export function judgeTransfer(
  transfer: TransferResult,
  cheapest: { tofS: number; dvKmS: number } | null,
): Verdict | null {
  const feasibility = transfer.plan.transfer?.feasibility;
  if (feasibility?.kind === 'sub_surface') {
    return { level: 'fail', text: 'Transfer periapsis is below 200 km.' };
  }
  if (cheapest === null) return null;
  const dvKmS = transfer.lambert_dv_km_s;
  return dvKmS > cheapest.dvKmS * COSTLY_RATIO
    ? {
        level: 'warn',
        text: `Total Δv is ${formatDvKmS(dvKmS)}. The minimum found is ${formatDvKmS(cheapest.dvKmS)}, at a TOF of ${formatDurationShort(cheapest.tofS)}.`,
      }
    : { level: 'pass', text: `The minimum found is ${formatDvKmS(cheapest.dvKmS)}.` };
}

export function judgeMonteCarlo(report: MonteCarloReport, limits: SafetyConfig): Verdict | null {
  const { statistics: stats, config, num_failures: failures } = report;
  if (!stats.min_3d_distance_km) return null;
  const flown = config.num_samples - failures;
  if (stats.keepout_violation_rate > 0) {
    return {
      level: 'fail',
      text: `${formatPercent(stats.keepout_violation_rate)} of ${flown} runs enter the ${formatDistanceKm(limits.min_distance_3d_km)} keep-out.`,
    };
  }
  return failures > 0
    ? { level: 'warn', text: `No run enters the keep-out, but ${failures} could not be flown.` }
    : { level: 'pass', text: `None of ${flown} runs enters the keep-out.` };
}
