import { create, type StateCreator } from 'zustand';
import { devtools, subscribeWithSelector } from 'zustand/middleware';
import { shallow } from 'zustand/shallow';

import { match } from '@railway-ts/pipelines/result';

import type {
  MissionConfig,
  MissionPhase,
  PerchGeometry,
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
  patchWaypoint,
  toWaypointInput,
  type WaypointDraft,
  type WaypointPatch,
} from '@/features/waypoints/waypoint';
import { classify } from '@/wasm/classify';
import { getEngineConstants } from '@/wasm/constants';
import { enrichPerch } from '@/wasm/enrichment';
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

/// The transfer to the requested perch, with the perch it was aimed at.
export type TransferSlot = {
  transfer: TransferResult;
  perch: PerchGeometry;
};

/// The same transfer aimed at a perch that meets the safety requirements.
/// `off` when there is no transfer or no requirements; `err` when no such perch
/// is reachable, which leaves only the baseline to fly.
export type PerchEnrichment =
  | { status: 'off' }
  | { status: 'ok'; transfer: TransferResult; requirements: SafetyRequirements }
  | { status: 'err'; message: string };

/// Which of the two transfers the rest of the mission is planned from.
export type PlanView = 'baseline' | 'enriched';

type MissionSlice = {
  classification: Classification;
  // `null` until the user edits the threshold. Reads go through
  // `selectProximityConfig`, which substitutes the engine default so consumers
  // never have to null-check.
  proximityConfig: ProximityConfig | null;
  safetyRequirements: SafetyRequirements | null;
  transferSlot: TransferSlot | null;
  // Derived from the transfer and safety requirements by the subscription at
  // the bottom of this file. Never set directly.
  perchEnrichment: PerchEnrichment;
  planView: PlanView;
  setPlanView: (view: PlanView) => void;
  setProximityConfig: (config: ProximityConfig) => void;
  setSafetyRequirements: (r: SafetyRequirements | null) => void;
  setTransfer: (transfer: TransferResult, perch: PerchGeometry) => void;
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

const NO_ENRICHMENT: PerchEnrichment = { status: 'off' };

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

/// True when the plan is flying the safety-enriched perch, not merely when that
/// view is selected.
export const selectIsEnriched = (
  s: Pick<PlannerState, 'transferSlot' | 'perchEnrichment' | 'planView'>,
): boolean =>
  s.transferSlot !== null && s.planView === 'enriched' && s.perchEnrichment.status === 'ok';

/// Read the active transfer: the enriched one in the enriched view, otherwise
/// the baseline. `null` when no transfer is computed.
export const selectTransfer = (
  s: Pick<PlannerState, 'transferSlot' | 'perchEnrichment' | 'planView'>,
): TransferResult | null =>
  selectIsEnriched(s) && s.perchEnrichment.status === 'ok'
    ? s.perchEnrichment.transfer
    : (s.transferSlot?.transfer ?? null);

/// Requirements for judging waypoints. An `auto` alignment follows the one the
/// enriched perch settled on, so the whole mission keeps a single alignment.
/// Returns stored references only, as a zustand selector must.
export const selectWaypointRequirements = (s: PlannerState): SafetyRequirements | null =>
  selectIsEnriched(s) && s.perchEnrichment.status === 'ok'
    ? s.perchEnrichment.requirements
    : s.safetyRequirements;

/// Returns the `SubSurface` feasibility variant when the active transfer's
/// conic dips below `MIN_PERIAPSIS_ALTITUDE_KM` (so consumers can both gate
/// on the predicate and read the periapsis altitude); otherwise `null`.
///
/// Returns the transfer's own `feasibility` object — a stable reference into the store under zustand's `Object.is` selector
/// equality. Do not spread/clone, that would defeat memoization.
export function selectTransferSubSurface(s: PlannerState): TransferFeasibility | null {
  const feasibility = selectTransfer(s)?.plan.transfer?.feasibility;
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
  s: Pick<
    PlannerState,
    'phases' | 'transferSlot' | 'perchEnrichment' | 'planView' | 'classification'
  >,
  chiefSlot: VehicleStateSlot,
  deputySlot: VehicleStateSlot,
): MissionStart | null {
  switch (s.phases.xfr.state) {
    case 'done': {
      const transfer = selectTransfer(s);
      return transfer ? startFromTransfer(transfer) : null;
    }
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
> = (set, get) => ({
  classification: IDLE_CLASSIFICATION,
  proximityConfig: null,
  safetyRequirements: null,
  transferSlot: null,
  perchEnrichment: NO_ENRICHMENT,
  planView: 'baseline',
  setPlanView: (planView) => set({ planView }, false, 'setPlanView'),
  setProximityConfig: (config) => set({ proximityConfig: config }, false, 'setProximityConfig'),
  setSafetyRequirements: (r) => {
    // An enriched start moves with the requirements, so a plan accepted on it
    // has to be looked at again.
    const { planView, phases, editPhase } = get();
    if (planView === 'enriched' && phases.px.state === 'done') editPhase('px');
    set(
      { safetyRequirements: r, ...(r === null ? { planView: 'baseline' as const } : {}) },
      false,
      'setSafetyRequirements',
    );
  },
  setTransfer: (transfer, perch) =>
    set({ transferSlot: { transfer, perch } }, false, 'setTransfer'),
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
    set({ phases: next, planView: 'baseline' }, false, 'initFromClassification');
    get().clearTransfer();
    get().clearWaypoints();
  },
  acceptTransfer: () =>
    set(
      (s) => ({
        phases: {
          ...s.phases,
          xfr: {
            state: 'done',
            dimmedBy: [],
            resets: 'all waypoints, propagation',
          },
          px: { state: 'active', dimmedBy: ['xfr'] },
        },
      }),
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
            alternative_dismissed: false,
          },
        ],
      }),
      false,
      'addWaypoint',
    ),
  updateWaypoint: (id, patch) =>
    set(
      (s) => ({ waypoints: s.waypoints.map((w) => (w.id === id ? patchWaypoint(w, patch) : w)) }),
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

// ─── Perch enrichment derivation ───────────────────────────────────────────
// Registered before the mission plan below, which reads the result.

function derivePerchEnrichment({
  transferSlot: slot,
  safetyRequirements: requirements,
}: PlannerState): PerchEnrichment {
  // Without a Lambert leg the deputy is already in proximity and there is no
  // transfer to re-aim.
  if (slot === null || requirements === null || !slot.transfer.plan.transfer) return NO_ENRICHMENT;
  return match(enrichPerch(slot.transfer, slot.perch, requirements), {
    ok: (enriched): PerchEnrichment => ({ status: 'ok', ...enriched }),
    err: (e): PerchEnrichment => ({ status: 'err', message: e.message }),
  });
}

usePlanner.subscribe(
  (s) => [s.transferSlot, s.safetyRequirements] as const,
  () =>
    usePlanner.setState(
      { perchEnrichment: derivePerchEnrichment(usePlanner.getState()) },
      false,
      'derivePerchEnrichment',
    ),
  { equalityFn: shallow },
);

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
    [s.waypoints, s.safetyConfig, selectTransfer(s), s.classification, s.phases.xfr.state] as const,
  () =>
    usePlanner.setState(
      { missionPlan: deriveMissionPlan(usePlanner.getState()) },
      false,
      'deriveMissionPlan',
    ),
  { equalityFn: shallow },
);
