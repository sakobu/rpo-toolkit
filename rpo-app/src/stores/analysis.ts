import { create } from 'zustand';
import { devtools, subscribeWithSelector } from 'zustand/middleware';
import { shallow } from 'zustand/shallow';

import { err, map, match, type Result } from '@railway-ts/pipelines/result';

import type {
  ColaAssessment,
  ColaConfig,
  EclipseSummary,
  MissionCovarianceReport,
  SafetyRequirements,
  TransitSafetyResult,
  WasmError,
  WaypointMission,
} from 'rpo-wasm';

import {
  type AvoidanceBurns,
  type LegApproach,
  legApproaches,
  type MissedBurn,
  missedBurns,
  type ShadowBands,
  shadowBands,
  splitAvoidanceBurns,
  summarizeUncertainty,
  type UncertaintySummary,
} from '@/domain/missionAnalysis';
import type { MissionPlan } from '@/domain/missionPlan';
import {
  type AnalysisSettings,
  resolveSettings,
  toColaConfig,
  toManeuverUncertainty,
  toNavigationAccuracy,
} from '@/features/analysis/analysisSettings';
import { assessAvoidance } from '@/wasm/cola';
import { getEngineConstants } from '@/wasm/constants';
import { computeMissionCovariance } from '@/wasm/covariance';
import { computeMissionEclipse } from '@/wasm/eclipse';
import { assessTransitSafety } from '@/wasm/transitSafety';

import { usePlanner } from './planner';

// ─── Types ─────────────────────────────────────────────────────────────────

/// One part of the analysis can fail without hiding the others.
export type Computed<T> = { status: 'ok'; value: T } | { status: 'err'; message: string };

export type MissionAnalysis = {
  /// The plan these results describe. Read geometry from here, not from the
  /// planner store, so a path is never drawn with another plan's results.
  mission: WaypointMission;
  keepOutKm: number;
  approaches: (LegApproach | null)[];
  missedBurns: MissedBurn[];
  avoidance: Computed<{
    assessment: ColaAssessment;
    burns: AvoidanceBurns;
    config: ColaConfig;
  }>;
  uncertainty: Computed<{ report: MissionCovarianceReport; summary: UncertaintySummary }>;
  eclipse: Computed<{ summary: EclipseSummary; bands: ShadowBands }>;
  /// `null` when no formation safety requirements are set.
  transit: Computed<{ legs: TransitSafetyResult['legs']; minSeparationKm: number }> | null;
};

type AnalysisState = {
  settings: Partial<AnalysisSettings>;
  // Derived from the plan and settings by the subscriptions below.
  analysis: MissionAnalysis | null;
  setSettings: (patch: Partial<AnalysisSettings>) => void;
};

// ─── Store ─────────────────────────────────────────────────────────────────

export const useAnalysis = create<AnalysisState>()(
  subscribeWithSelector(
    devtools(
      (set) => ({
        settings: {},
        analysis: null,
        setSettings: (patch) =>
          set((s) => ({ settings: { ...s.settings, ...patch } }), false, 'setSettings'),
      }),
      { name: 'analysis', enabled: import.meta.env.DEV },
    ),
  ),
);

// ─── Derivation ────────────────────────────────────────────────────────────

const toComputed = <T>(result: Result<T, WasmError>): Computed<T> =>
  match(result, {
    ok: (value): Computed<T> => ({ status: 'ok', value }),
    err: (e): Computed<T> => ({ status: 'err', message: e.message }),
  });

const POCA_UNAVAILABLE: WasmError = {
  code: 'avoidance',
  message: 'closest approach could not be computed for this plan',
};

function deriveAnalysis(
  plan: MissionPlan,
  overrides: Partial<AnalysisSettings>,
  requirements: SafetyRequirements | null,
): MissionAnalysis | null {
  if (plan.status !== 'ok') return null;
  const { slot, safety } = plan;
  const { mission, propagator, chief } = slot;
  const { poca } = safety;
  const settings = resolveSettings(overrides, getEngineConstants());
  const keepOutKm = slot.config.safety?.min_distance_3d_km ?? 0;
  const config = toColaConfig(settings, keepOutKm);
  const approaches = legApproaches(mission, safety);

  return {
    mission,
    keepOutKm,
    approaches,
    missedBurns: missedBurns(mission, safety),
    avoidance: toComputed(
      poca
        ? map(assessAvoidance({ mission, poca, propagator, config }), (assessment) => ({
            assessment,
            burns: splitAvoidanceBurns(assessment, poca, config.target_distance_km),
            config,
          }))
        : err(POCA_UNAVAILABLE),
    ),
    uncertainty: toComputed(
      map(
        computeMissionCovariance({
          mission,
          chief,
          navigation: toNavigationAccuracy(settings),
          maneuver: toManeuverUncertainty(settings),
          propagator,
        }),
        (report) => ({
          report,
          summary: summarizeUncertainty(mission, report, approaches, keepOutKm),
        }),
      ),
    ),
    eclipse: toComputed(
      map(computeMissionEclipse(mission), (data) => ({
        summary: data.summary,
        bands: shadowBands(mission, data),
      })),
    ),
    transit:
      requirements === null
        ? null
        : toComputed(
            map(assessTransitSafety(mission, requirements, propagator), ({ legs }) => ({
              legs,
              minSeparationKm: requirements.min_separation_km,
            })),
          ),
  };
}

const recompute = () => {
  const { missionPlan, safetyRequirements } = usePlanner.getState();
  const { settings } = useAnalysis.getState();
  useAnalysis.setState(
    { analysis: deriveAnalysis(missionPlan, settings, safetyRequirements) },
    false,
    'deriveAnalysis',
  );
};

// The analysis costs more than the plan itself, and dragging a waypoint
// replans on nearly every pointer move. Run at most once per interval, always
// ending on the latest plan.
const RECOMPUTE_INTERVAL_MS = 50;

const schedule = (() => {
  let pending = false;
  return () => {
    if (pending) return;
    pending = true;
    setTimeout(() => {
      pending = false;
      recompute();
    }, RECOMPUTE_INTERVAL_MS);
  };
})();

usePlanner.subscribe((s) => [s.missionPlan, s.safetyRequirements] as const, schedule, {
  equalityFn: shallow,
});
// A plan that is gone must not keep its results on screen while waiting.
usePlanner.subscribe(
  (s) => s.missionPlan.status === 'ok',
  (planned) => {
    if (!planned) useAnalysis.setState({ analysis: null }, false, 'clearAnalysis');
  },
);
useAnalysis.subscribe((s) => s.settings, schedule);
