import { create, type StateCreator } from 'zustand';
import { devtools, subscribeWithSelector } from 'zustand/middleware';
import { shallow } from 'zustand/shallow';

import { match } from '@railway-ts/pipelines/result';

import type {
  EnrichmentSuggestion,
  MissionConfig,
  MissionPhase,
  PropagatorChoice,
  ProximityConfig,
  SafetyConfig,
  SafetyRequirements,
  TransferFeasibility,
  TransferResult,
  WasmError,
} from 'rpo-wasm';

import {
  assessPlan,
  IDLE_PLAN,
  type MissionPlan,
  type MissionSlot,
  type MissionStart,
  type SafetyVerdict,
  startFromProximity,
  startFromTransfer,
} from '@/domain/missionPlan';
import {
  DEFAULT_SAFETY_CONFIG,
  toWaypointInput,
  type WaypointDraft,
  type WaypointPatch,
} from '@/features/waypoints/waypoint';
import { classify } from '@/wasm/classify';
import { getEngineConstants } from '@/wasm/constants';
import { planMission } from '@/wasm/mission';

import { loadedVector, useConfig, type VehicleStateSlot } from './configuration';

// ─── Types ─────────────────────────────────────────────────────────────────

export type Classification =
  | { status: 'idle' }
  | { status: 'ok'; phase: MissionPhase }
  | { status: 'err'; error: WasmError };

export type PhaseKey = 'xfr' | 'px' | 'val' | 'mc';
export type PhaseState = 'active' | 'done' | 'skipped' | 'idle' | 'locked';

export type PhaseRecord = {
  state: PhaseState;
  dimmedBy: PhaseKey[];
  resets?: string;
};

export const PHASE_KEYS: readonly PhaseKey[] = ['xfr', 'px', 'val', 'mc'] as const;

/// Phases that run as server jobs. Their live state comes from the run store,
/// not from `phases`, and they have nothing to edit.
export const isRunPhase = (key: PhaseKey): key is 'val' | 'mc' => key === 'val' || key === 'mc';

export const PHASE_DEFINITIONS: Record<PhaseKey, { title: string; shortLabel: string }> = {
  xfr: { title: 'Transfer', shortLabel: 'XFR' },
  px: { title: 'Proximity ops', shortLabel: 'PX' },
  val: { title: 'Validate', shortLabel: 'VAL' },
  mc: { title: 'Monte Carlo', shortLabel: 'MC' },
};

/// Paired transfer + enrichment slot. The two values are produced together
/// by `compute_transfer_with_enrichment` and used together by every
/// consumer; storing them as a single slot makes the "no transfer ⇒ no
/// enrichment" invariant a type-level fact rather than a runtime
/// convention. Read via `selectTransfer` / `selectEnrichment` for the
/// previous flat ergonomics.
export type TransferSlot = {
  transfer: TransferResult;
  enrichment: EnrichmentSuggestion;
};

type MissionSlice = {
  classification: Classification;
  // `null` until the user edits the threshold. Reads go through
  // `selectProximityConfig`, which substitutes the engine default so consumers
  // never have to null-check.
  proximityConfig: ProximityConfig | null;
  safetyRequirements: SafetyRequirements | null;
  transferSlot: TransferSlot | null;
  setProximityConfig: (config: ProximityConfig) => void;
  setSafetyRequirements: (r: SafetyRequirements | null) => void;
  setTransfer: (transfer: TransferResult, enrichment: EnrichmentSuggestion) => void;
  clearTransfer: () => void;
};

type PhaseSlice = {
  phases: Record<PhaseKey, PhaseRecord>;
  initFromClassification: (isProximity: boolean) => void;
  acceptTransfer: () => void;
  acceptProximity: () => void;
  editPhase: (key: PhaseKey) => void;
};

type WaypointSlice = {
  waypoints: readonly WaypointDraft[];
  safetyConfig: SafetyConfig;
  // Derived from the waypoints, thresholds and mission start by the
  // subscription at the bottom of this file. Never set directly.
  missionPlan: MissionPlan;
  addWaypoint: (positionRicKm: WaypointDraft['position_ric_km']) => void;
  updateWaypoint: (id: number, patch: WaypointPatch) => void;
  removeWaypoint: (id: number) => void;
  clearWaypoints: () => void;
  setSafetyConfig: (patch: Partial<SafetyConfig>) => void;
};

export type PlannerState = MissionSlice & PhaseSlice & WaypointSlice;

// ─── Defaults ──────────────────────────────────────────────────────────────

export const IDLE_CLASSIFICATION: Classification = { status: 'idle' };

const INITIAL_FAR_FIELD: Record<PhaseKey, PhaseRecord> = {
  xfr: { state: 'active', dimmedBy: [] },
  px: { state: 'locked', dimmedBy: ['xfr'] },
  val: { state: 'locked', dimmedBy: ['xfr', 'px'] },
  mc: { state: 'locked', dimmedBy: ['xfr', 'px'] },
};

const INITIAL_PROXIMITY: Record<PhaseKey, PhaseRecord> = {
  xfr: { state: 'skipped', dimmedBy: [] },
  px: { state: 'active', dimmedBy: [] },
  val: { state: 'idle', dimmedBy: ['px'] },
  mc: { state: 'idle', dimmedBy: ['px'] },
};

/// Derive the effective proximity config, substituting the engine-recommended
/// default when the user hasn't set one. Only safe to call post-WasmGate
/// (i.e. from React render/effects or user-triggered callbacks) because it
/// reaches into WASM via `getEngineConstants`.
export function selectProximityConfig(raw: ProximityConfig | null): ProximityConfig {
  return raw ?? { roe_threshold: getEngineConstants().roe_threshold_default };
}

/// Read the active transfer (or `null` when no transfer is computed).
export const selectTransfer = (s: PlannerState): TransferResult | null =>
  s.transferSlot?.transfer ?? null;

/// Read the active enrichment suggestion (or `null` when no transfer is
/// computed). When non-null this is paired with `selectTransfer(s)` —
/// see the [`TransferSlot`] invariant.
export const selectEnrichment = (s: PlannerState): EnrichmentSuggestion | null =>
  s.transferSlot?.enrichment ?? null;

/// Returns the `SubSurface` feasibility variant when the active transfer's
/// conic dips below `MIN_PERIAPSIS_ALTITUDE_KM` (so consumers can both gate
/// on the predicate and read the periapsis altitude); otherwise `null`.
///
/// Returns `s.transferSlot.transfer.plan.transfer.feasibility` directly — a
/// stable reference into the store under zustand's `Object.is` selector
/// equality. Do not spread/clone, that would defeat memoization.
export function selectTransferSubSurface(s: PlannerState): TransferFeasibility | null {
  const feasibility = s.transferSlot?.transfer.plan.transfer?.feasibility;
  return feasibility?.kind === 'sub_surface' ? feasibility : null;
}

/// Read the planned mission (or `null` when there are no waypoints, the plan
/// failed, or the start state was reset). A new reference on every replan.
export const selectMissionSlot = (s: PlannerState): MissionSlot | null =>
  s.missionPlan.status === 'ok' ? s.missionPlan.slot : null;

/// Resolve where waypoint planning begins: the accepted transfer's perch, or
/// the loaded states when the mission is already in proximity. `null` until one
/// of those applies. An unaccepted transfer does not count.
export function resolveMissionStart(
  s: Pick<PlannerState, 'phases' | 'transferSlot' | 'classification'>,
  chiefSlot: VehicleStateSlot,
  deputySlot: VehicleStateSlot,
): MissionStart | null {
  switch (s.phases.xfr.state) {
    case 'done':
      return s.transferSlot ? startFromTransfer(s.transferSlot.transfer) : null;
    case 'skipped': {
      const chief = loadedVector(chiefSlot);
      const deputy = loadedVector(deputySlot);
      return s.classification.status === 'ok' && chief && deputy
        ? startFromProximity(s.classification.phase, chief, deputy)
        : null;
    }
    case 'active':
    case 'idle':
    case 'locked':
      return null;
  }
}

/// Judge a plan against the thresholds it was planned with. Builds a new
/// object, so call it inside `useMemo` rather than as a store selector.
export function planVerdict(plan: MissionPlan): SafetyVerdict | null {
  if (plan.status !== 'ok' || !plan.slot.config.safety) return null;
  return assessPlan(plan.slot.mission, plan.safety, plan.slot.config.safety);
}

// ─── Slices ────────────────────────────────────────────────────────────────

const createMissionSlice: StateCreator<
  PlannerState,
  [['zustand/subscribeWithSelector', never], ['zustand/devtools', never]],
  [],
  MissionSlice
> = (set) => ({
  classification: IDLE_CLASSIFICATION,
  proximityConfig: null,
  safetyRequirements: null,
  transferSlot: null,
  setProximityConfig: (config) => set({ proximityConfig: config }, false, 'setProximityConfig'),
  setSafetyRequirements: (r) => set({ safetyRequirements: r }, false, 'setSafetyRequirements'),
  setTransfer: (transfer, enrichment) =>
    set({ transferSlot: { transfer, enrichment } }, false, 'setTransfer'),
  clearTransfer: () => set({ transferSlot: null }, false, 'clearTransfer'),
});

const createPhaseSlice: StateCreator<
  PlannerState,
  [['zustand/subscribeWithSelector', never], ['zustand/devtools', never]],
  [],
  PhaseSlice
> = (set, get) => ({
  phases: INITIAL_FAR_FIELD,
  initFromClassification: (isProximity) => {
    // Reseeding phases is the moment a prior transfer and its waypoints become
    // stale. Cascade directly instead of relying on a separate subscription.
    // This also covers a transfer that was computed but never accepted, which
    // would otherwise survive a switch to a deputy already in proximity.
    const next = isProximity ? INITIAL_PROXIMITY : INITIAL_FAR_FIELD;
    set({ phases: next }, false, 'initFromClassification');
    get().clearTransfer();
    get().clearWaypoints();
  },
  acceptTransfer: () =>
    set(
      (s) => {
        // Mirror `rpo_core::pipeline::apply_perch_enrichment`: when the
        // suggestion is `Enriched`, commit its safe-perch ROE into the
        // transfer's perch_roe so downstream consumers (proximity view,
        // waypoint planning) see the enriched values. `Baseline` leaves
        // perch_roe unchanged.
        const slot = s.transferSlot;
        const nextSlot: TransferSlot | null =
          slot && slot.enrichment.status === 'enriched'
            ? {
                transfer: {
                  ...slot.transfer,
                  plan: {
                    ...slot.transfer.plan,
                    perch_roe: slot.enrichment.safe_perch.roe,
                  },
                },
                enrichment: slot.enrichment,
              }
            : slot;
        return {
          transferSlot: nextSlot,
          phases: {
            ...s.phases,
            xfr: {
              state: 'done',
              dimmedBy: [],
              resets: 'all waypoints, propagation',
            },
            px: { state: 'active', dimmedBy: ['xfr'] },
          },
        };
      },
      false,
      'acceptTransfer',
    ),
  acceptProximity: () =>
    set(
      (s) => ({
        phases: {
          ...s.phases,
          px: { ...s.phases.px, state: 'done' },
          val: { state: 'idle', dimmedBy: ['xfr', 'px'] },
          mc: { state: 'idle', dimmedBy: ['xfr', 'px'] },
        },
      }),
      false,
      'acceptProximity',
    ),
  editPhase: (key) => {
    const prevXfrState = get().phases.xfr.state;
    switch (key) {
      case 'xfr': {
        set({ phases: INITIAL_FAR_FIELD }, false, 'editPhase/xfr');
        if (prevXfrState === 'done') {
          get().clearTransfer();
        }
        get().clearWaypoints();
        return;
      }
      case 'px': {
        set(
          (s) => ({
            phases: {
              ...s.phases,
              px: { state: 'active', dimmedBy: ['xfr'] },
              val: { state: 'idle', dimmedBy: ['xfr', 'px'] },
              mc: { state: 'idle', dimmedBy: ['xfr', 'px'] },
            },
          }),
          false,
          'editPhase/px',
        );
        return;
      }
      case 'val':
      case 'mc':
        return;
      default: {
        const exhaustive: never = key;
        return exhaustive;
      }
    }
  },
});

const createWaypointSlice: StateCreator<
  PlannerState,
  [['zustand/subscribeWithSelector', never], ['zustand/devtools', never]],
  [],
  WaypointSlice
> = (set) => ({
  waypoints: [],
  safetyConfig: DEFAULT_SAFETY_CONFIG,
  missionPlan: IDLE_PLAN,
  addWaypoint: (positionRicKm) =>
    set(
      (s) => ({
        waypoints: [
          ...s.waypoints,
          {
            id: Math.max(0, ...s.waypoints.map((w) => w.id)) + 1,
            position_ric_km: positionRicKm,
            arrival: 'transit',
            tof_s: null,
          },
        ],
      }),
      false,
      'addWaypoint',
    ),
  updateWaypoint: (id, patch) =>
    set(
      (s) => ({ waypoints: s.waypoints.map((w) => (w.id === id ? { ...w, ...patch } : w)) }),
      false,
      'updateWaypoint',
    ),
  removeWaypoint: (id) =>
    set((s) => ({ waypoints: s.waypoints.filter((w) => w.id !== id) }), false, 'removeWaypoint'),
  clearWaypoints: () => set({ waypoints: [] }, false, 'clearWaypoints'),
  setSafetyConfig: (patch) =>
    set((s) => ({ safetyConfig: { ...s.safetyConfig, ...patch } }), false, 'setSafetyConfig'),
});

// ─── Store ─────────────────────────────────────────────────────────────────

export const usePlanner = create<PlannerState>()(
  subscribeWithSelector(
    devtools(
      (...a) => ({
        ...createMissionSlice(...a),
        ...createPhaseSlice(...a),
        ...createWaypointSlice(...a),
      }),
      { name: 'planner', enabled: import.meta.env.DEV },
    ),
  ),
);

// ─── Derivation ────────────────────────────────────────────────────────────

function deriveClassification(
  chiefSlot: VehicleStateSlot,
  deputySlot: VehicleStateSlot,
  config: ProximityConfig,
): Classification {
  if (chiefSlot.status !== 'loaded' || deputySlot.status !== 'loaded') {
    return IDLE_CLASSIFICATION;
  }
  if (chiefSlot.vector.epoch !== deputySlot.vector.epoch) {
    return IDLE_CLASSIFICATION;
  }
  return match(classify(chiefSlot.vector, deputySlot.vector, config), {
    ok: (phase): Classification => ({ status: 'ok', phase }),
    err: (error): Classification => ({ status: 'err', error }),
  });
}

// ─── Cross-store reactivity ────────────────────────────────────────────────
// Classification is derived, not owned. These subscriptions only fire on
// subsequent state changes, not at module load — so the `getEngineConstants`
// call inside `selectProximityConfig` runs post-WasmGate.
//
// `recomputeClassification` also folds in the phases reseed that used to live
// in the separate `bindPhasesToMission` module-level subscription — whenever
// classification resolves to `ok`, the phase sequence is the function of
// whether we're far-field or proximity, so it's set here.

function recomputeClassification() {
  const { chiefState, deputyState } = useConfig.getState();
  const config = selectProximityConfig(usePlanner.getState().proximityConfig);
  const classification = deriveClassification(chiefState, deputyState, config);
  usePlanner.setState({ classification }, false, 'deriveClassification');
  if (classification.status === 'ok') {
    const isProximity = 'proximity' in classification.phase;
    usePlanner.getState().initFromClassification(isProximity);
  }
}

useConfig.subscribe((s) => [s.chiefState, s.deputyState] as const, recomputeClassification, {
  equalityFn: shallow,
});

usePlanner.subscribe((s) => s.proximityConfig?.roe_threshold, recomputeClassification);

// ─── Mission plan derivation ───────────────────────────────────────────────
// Like classification, the plan is derived rather than owned. It lives in the
// store instead of a component because the sidebar, HUD and 3D view all read
// it, and any of them can be unmounted.

// Differential drag needs rates from the server's full-physics model, so the
// in-browser plan is J2 only for now.
const PROPAGATOR: PropagatorChoice = 'j2';

function deriveMissionPlan(s: PlannerState): MissionPlan {
  if (s.waypoints.length === 0) return IDLE_PLAN;
  const { chiefState, deputyState } = useConfig.getState();
  const start = resolveMissionStart(s, chiefState, deputyState);
  if (start === null) return IDLE_PLAN;

  const config: MissionConfig = { safety: s.safetyConfig };
  return match(
    planMission({
      departure: start.departure,
      waypoints: s.waypoints.map(toWaypointInput),
      config,
      propagator: PROPAGATOR,
    }),
    {
      ok: ({ mission, safety }): MissionPlan => ({
        status: 'ok',
        slot: {
          mission,
          config,
          propagator: PROPAGATOR,
          chief: start.chief,
          deputy: start.deputy,
        },
        safety,
      }),
      err: (e): MissionPlan => ({ status: 'err', message: e.message }),
    },
  );
}

usePlanner.subscribe(
  (s) =>
    [s.waypoints, s.safetyConfig, s.transferSlot, s.classification, s.phases.xfr.state] as const,
  () =>
    usePlanner.setState(
      { missionPlan: deriveMissionPlan(usePlanner.getState()) },
      false,
      'deriveMissionPlan',
    ),
  { equalityFn: shallow },
);
