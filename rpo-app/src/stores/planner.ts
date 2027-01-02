import { create, type StateCreator } from 'zustand';
import { devtools, subscribeWithSelector } from 'zustand/middleware';
import { shallow } from 'zustand/shallow';

import { match } from '@railway-ts/pipelines/result';

import type {
  ColaConfig,
  DragConfig,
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
import { nextTofEdit, plannedTofsS, type TofEdit } from '@/domain/tofEdit';
import {
  type ColaSettings,
  DEFAULT_COLA_SETTINGS,
  toColaConfig,
} from '@/features/cola/colaSettings';
import {
  type AlignmentValue,
  DEFAULT_HOLD_S,
  DEFAULT_SAFETY_CONFIG,
  toSafetyRequirements,
} from '@/features/safety/missionSafety';
import {
  patchWaypoint,
  toWaypointInput,
  type WaypointDraft,
  type WaypointPatch,
} from '@/features/waypoints/waypoint';
import { classify } from '@/wasm/classify';
import { getEngineConstants } from '@/wasm/constants';
import { designPerch } from '@/wasm/formationDesign';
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
};

/// The transfer to the requested perch, with the perch it was aimed at.
export type TransferSlot = {
  transfer: TransferResult;
  perch: PerchGeometry;
};

/// The same transfer aimed at a perch that meets the safety requirements.
/// `off` when there is no transfer or no requirements; `err` when no such perch
/// is reachable, which leaves only the nominal transfer to fly.
export type PerchDesignState =
  | { status: 'off' }
  | { status: 'ok'; transfer: TransferResult; requirements: SafetyRequirements }
  | { status: 'err'; message: string };

/// Which of the two transfers the rest of the mission is planned from.
export type PlanView = 'nominal' | 'passively_safe';

/// Dynamics the analytical plan is solved with. `j2_drag` takes effect once the
/// server has estimated the drag rates; until then the plan stays on J2.
export type PropagatorModel = 'j2' | 'j2_drag';

type MissionSlice = {
  classification: Classification;
  // `null` until the user edits the threshold. Reads go through
  // `selectProximityConfig`, which substitutes the engine default so consumers
  // never have to null-check.
  proximityConfig: ProximityConfig | null;
  /// What the formation is designed for, `null` while it is only checked. Its
  /// separation always equals `safetyConfig.min_ei_separation_km`.
  safetyRequirements: SafetyRequirements | null;
  /// How long the formation has to keep its separation without burns. Kept while
  /// passive safety is off.
  formationHoldS: number;
  transferSlot: TransferSlot | null;
  // Derived from the transfer, safety requirements and dynamics by the subscription at
  // the bottom of this file. Never set directly.
  perchDesign: PerchDesignState;
  planView: PlanView;
  propagatorModel: PropagatorModel;
  // Written by the drag estimate store, `null` while there is no estimate.
  dragRates: DragConfig | null;
  setPlanView: (view: PlanView) => void;
  setPropagatorModel: (model: PropagatorModel) => void;
  setDragRates: (rates: DragConfig | null) => void;
  setProximityConfig: (config: ProximityConfig) => void;
  /// `null` turns passive safety off and keeps the limits.
  setFormationAlignment: (alignment: AlignmentValue | null) => void;
  setFormationHold: (holdS: number) => void;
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
  /// The waypoint shown with its inputs. The others are listed as one line each.
  selectedWaypointId: number | null;
  safetyConfig: SafetyConfig;
  colaSettings: ColaSettings;
  // Derived from the waypoints, thresholds, COLA settings, dynamics and mission start by the
  // subscription at the bottom of this file. Never set directly.
  missionPlan: MissionPlan;
  /// The last edit of the plan, with the TOFs from before it.
  tofEdit: TofEdit | null;
  addWaypoint: (positionRicKm: WaypointDraft['position_ric_km']) => void;
  selectWaypoint: (id: number | null) => void;
  updateWaypoint: (id: number, patch: WaypointPatch) => void;
  removeWaypoint: (id: number) => void;
  clearWaypoints: () => void;
  setSafetyConfig: (patch: Partial<SafetyConfig>) => void;
  setColaSettings: (patch: Partial<ColaSettings>) => void;
};

export type PlannerState = MissionSlice & PhaseSlice & WaypointSlice;

// ─── Defaults ──────────────────────────────────────────────────────────────

const NO_PERCH_DESIGN: PerchDesignState = { status: 'off' };

export const IDLE_CLASSIFICATION: Classification = { status: 'idle' };

const INITIAL_FAR_FIELD: Record<PhaseKey, PhaseRecord> = {
  xfr: { state: 'active' },
  px: { state: 'locked' },
  val: { state: 'locked' },
  mc: { state: 'locked' },
};

const INITIAL_PROXIMITY: Record<PhaseKey, PhaseRecord> = {
  xfr: { state: 'skipped' },
  px: { state: 'active' },
  val: { state: 'idle' },
  mc: { state: 'idle' },
};

/// Derive the effective proximity config, substituting the engine-recommended
/// default when the user hasn't set one. Only safe to call post-WasmGate
/// (i.e. from React render/effects or user-triggered callbacks) because it
/// reaches into WASM via `getEngineConstants`.
export function selectProximityConfig(raw: ProximityConfig | null): ProximityConfig {
  return raw ?? { roe_threshold: getEngineConstants().roe_threshold_default };
}

/// What every COLA of the plan has to achieve. Builds a new object, so compare it
/// shallowly when used as a store selector. Needs WASM, like the one above.
export const selectColaConfig = (
  s: Pick<PlannerState, 'colaSettings' | 'safetyConfig'>,
): ColaConfig =>
  toColaConfig(
    s.colaSettings,
    s.safetyConfig.min_distance_3d_km,
    getEngineConstants().cola_budget_default_km_s,
  );

/// True when the plan is flying the passively safe perch, not merely when that
/// view is selected.
export const selectIsPassivelySafe = (
  s: Pick<PlannerState, 'transferSlot' | 'perchDesign' | 'planView'>,
): boolean =>
  s.transferSlot !== null && s.planView === 'passively_safe' && s.perchDesign.status === 'ok';

/// What the perch of the active transfer was designed for, `null` for a nominal one.
export const selectPassiveSafety = (
  s: Pick<PlannerState, 'transferSlot' | 'perchDesign' | 'planView'>,
): SafetyRequirements | null =>
  selectIsPassivelySafe(s) && s.perchDesign.status === 'ok' ? s.perchDesign.requirements : null;

/// Read the active transfer: the one to the passively safe perch in that view,
/// otherwise the nominal one. `null` when no transfer is computed.
export const selectTransfer = (
  s: Pick<PlannerState, 'transferSlot' | 'perchDesign' | 'planView'>,
): TransferResult | null =>
  selectIsPassivelySafe(s) && s.perchDesign.status === 'ok'
    ? s.perchDesign.transfer
    : (s.transferSlot?.transfer ?? null);

/// Requirements for judging waypoints. An `auto` alignment follows the one the
/// passively safe perch settled on, so the whole mission keeps a single alignment.
/// Returns stored references only, as a zustand selector must.
export const selectWaypointRequirements = (s: PlannerState): SafetyRequirements | null =>
  selectPassiveSafety(s) ?? s.safetyRequirements;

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

/// Drag rates the plan is solved with, or `null` when it is J2 only.
const selectActiveDragRates = (
  s: Pick<PlannerState, 'propagatorModel' | 'dragRates'>,
): DragConfig | null => (s.propagatorModel === 'j2_drag' ? s.dragRates : null);

const toPropagator = (drag: DragConfig | null): PropagatorChoice =>
  drag === null ? 'j2' : { j2_drag: { drag } };

/// True when J2 + drag is selected but the plan is still J2. Accepting now would
/// let the plan change under the user once the estimate arrives.
export const selectIsAwaitingDrag = (s: PlannerState): boolean =>
  s.propagatorModel === 'j2_drag' && s.dragRates === null;

/// Read the planned mission (or `null` when there are no waypoints, the plan
/// failed, or the start state was reset). A new reference on every replan.
export const selectMissionSlot = (s: PlannerState): MissionSlot | null =>
  s.missionPlan.status === 'ok' ? s.missionPlan.slot : null;

/// Resolve where waypoint planning begins: the accepted transfer's perch, or
/// the loaded states when the mission is already in proximity. `null` until one
/// of those applies. An unaccepted transfer does not count.
export function resolveMissionStart(
  s: Pick<PlannerState, 'phases' | 'transferSlot' | 'perchDesign' | 'planView' | 'classification'>,
  chiefSlot: VehicleStateSlot,
  deputySlot: VehicleStateSlot,
): MissionStart | null {
  switch (s.phases.xfr.state) {
    case 'done': {
      const transfer = selectTransfer(s);
      return transfer ? startFromTransfer(transfer, loadedVector(chiefSlot)) : null;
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
  formationHoldS: DEFAULT_HOLD_S,
  transferSlot: null,
  perchDesign: NO_PERCH_DESIGN,
  planView: 'nominal',
  propagatorModel: 'j2',
  dragRates: null,
  setPlanView: (planView) => set({ planView }, false, 'setPlanView'),
  setPropagatorModel: (propagatorModel) => set({ propagatorModel }, false, 'setPropagatorModel'),
  setDragRates: (dragRates) => {
    // A plan accepted on these rates has to be looked at again without them.
    const { dragRates: previous, propagatorModel, phases, editPhase } = get();
    if (dragRates === previous) return;
    if (propagatorModel === 'j2_drag' && phases.px.state === 'done') editPhase('px');
    set({ dragRates }, false, 'setDragRates');
  },
  setProximityConfig: (config) => set({ proximityConfig: config }, false, 'setProximityConfig'),
  setFormationAlignment: (alignment) => {
    // A passively safe start moves with the requirements, so a plan accepted on it
    // has to be looked at again.
    const { safetyConfig, safetyRequirements, formationHoldS, planView, phases, editPhase } = get();
    if (alignment === (safetyRequirements?.alignment ?? null)) return;
    if (planView === 'passively_safe' && phases.px.state === 'done') editPhase('px');
    set(
      alignment === null
        ? { safetyRequirements: null, planView: 'nominal' }
        : { safetyRequirements: toSafetyRequirements(safetyConfig, alignment, formationHoldS) },
      false,
      'setFormationAlignment',
    );
  },
  setFormationHold: (formationHoldS) => {
    const { formationHoldS: previous, safetyRequirements, planView, phases, editPhase } = get();
    if (formationHoldS === previous) return;
    if (
      safetyRequirements !== null &&
      planView === 'passively_safe' &&
      phases.px.state === 'done'
    ) {
      editPhase('px');
    }
    set(
      {
        formationHoldS,
        safetyRequirements: safetyRequirements && {
          ...safetyRequirements,
          coast_s: formationHoldS,
        },
      },
      false,
      'setFormationHold',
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
    set(
      { phases: next, planView: 'nominal', propagatorModel: 'j2' },
      false,
      'initFromClassification',
    );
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
          },
          px: { state: 'active' },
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
          val: { state: 'idle' },
          mc: { state: 'idle' },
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
              px: { state: 'active' },
              val: { state: 'idle' },
              mc: { state: 'idle' },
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
> = (set, get) => ({
  waypoints: [],
  selectedWaypointId: null,
  safetyConfig: DEFAULT_SAFETY_CONFIG,
  colaSettings: DEFAULT_COLA_SETTINGS,
  missionPlan: IDLE_PLAN,
  tofEdit: null,
  addWaypoint: (positionRicKm) =>
    set(
      (s) => {
        const id = Math.max(0, ...s.waypoints.map((w) => w.id)) + 1;
        const added: WaypointDraft = {
          id,
          position_ric_km: positionRicKm,
          arrival: 'transit',
          tof_s: null,
          alternative_dismissed: false,
          cola: false,
        };
        return { waypoints: [...s.waypoints, added], selectedWaypointId: id };
      },
      false,
      'addWaypoint',
    ),
  selectWaypoint: (id) => set({ selectedWaypointId: id }, false, 'selectWaypoint'),
  updateWaypoint: (id, patch) =>
    set(
      (s) => ({ waypoints: s.waypoints.map((w) => (w.id === id ? patchWaypoint(w, patch) : w)) }),
      false,
      'updateWaypoint',
    ),
  removeWaypoint: (id) =>
    set((s) => ({ waypoints: s.waypoints.filter((w) => w.id !== id) }), false, 'removeWaypoint'),
  clearWaypoints: () => set({ waypoints: [], selectedWaypointId: null }, false, 'clearWaypoints'),
  setSafetyConfig: (patch) => {
    const { safetyConfig: previous, safetyRequirements, phases, editPhase } = get();
    const safetyConfig = { ...previous, ...patch };
    if (shallow(previous, safetyConfig)) return;
    // A plan accepted against the old limits has to be looked at again.
    if (phases.px.state === 'done') editPhase('px');
    const redesign =
      safetyRequirements !== null &&
      safetyConfig.min_ei_separation_km !== previous.min_ei_separation_km;
    set(
      {
        safetyConfig,
        ...(redesign
          ? {
              safetyRequirements: {
                ...safetyRequirements,
                min_separation_km: safetyConfig.min_ei_separation_km,
              },
            }
          : {}),
      },
      false,
      'setSafetyConfig',
    );
  },
  setColaSettings: (patch) => {
    const { colaSettings: previous, phases, editPhase } = get();
    const colaSettings = { ...previous, ...patch };
    if (shallow(previous, colaSettings)) return;
    // Every COLA in the plan is solved for these, so it has to be looked at again.
    if (phases.px.state === 'done') editPhase('px');
    set({ colaSettings }, false, 'setColaSettings');
  },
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

// ─── Passively safe perch derivation ────────────────────────────────────────
// Registered before the mission plan below, which reads the result.

function derivePerchDesign(s: PlannerState): PerchDesignState {
  const { transferSlot: slot, safetyRequirements: requirements } = s;
  // Without a Lambert leg the deputy is already in proximity and there is no
  // transfer to re-aim.
  if (slot === null || requirements === null || !slot.transfer.plan.transfer)
    return NO_PERCH_DESIGN;
  const propagator = toPropagator(selectActiveDragRates(s));
  return match(designPerch(slot.transfer, slot.perch, requirements, propagator), {
    ok: (safe): PerchDesignState => ({ status: 'ok', ...safe }),
    err: (e): PerchDesignState => ({ status: 'err', message: e.message }),
  });
}

usePlanner.subscribe(
  (s) => [s.transferSlot, s.safetyRequirements, selectActiveDragRates(s)] as const,
  () =>
    usePlanner.setState(
      { perchDesign: derivePerchDesign(usePlanner.getState()) },
      false,
      'derivePerchDesign',
    ),
  { equalityFn: shallow },
);

// ─── Mission plan derivation ───────────────────────────────────────────────
// Like classification, the plan is derived rather than owned. It lives in the
// store instead of a component because the sidebar, HUD and 3D view all read
// it, and any of them can be unmounted.

function deriveMissionPlan(s: PlannerState): MissionPlan {
  if (s.waypoints.length === 0) return IDLE_PLAN;
  const { chiefState, deputyState } = useConfig.getState();
  const start = resolveMissionStart(s, chiefState, deputyState);
  if (start === null) return IDLE_PLAN;

  const config: MissionConfig = { safety: s.safetyConfig };
  const cola = selectColaConfig(s);
  const propagator = toPropagator(selectActiveDragRates(s));
  return match(
    planMission({
      departure: start.departure,
      waypoints: s.waypoints.map((waypoint) => toWaypointInput(waypoint, cola)),
      config,
      cola,
      propagator,
    }),
    {
      ok: ({ mission, safety }): MissionPlan => ({
        status: 'ok',
        slot: {
          mission,
          config,
          cola,
          propagator,
          chief: start.chief,
          deputy: start.deputy,
          transfer: start.transfer,
        },
        safety,
      }),
      err: (e): MissionPlan => ({ status: 'err', message: e.message }),
    },
  );
}

usePlanner.subscribe(
  (s) =>
    [
      s.waypoints,
      s.safetyConfig,
      s.colaSettings,
      selectTransfer(s),
      s.classification,
      s.phases.xfr.state,
      selectActiveDragRates(s),
    ] as const,
  (
    [waypoints, , , transfer, classification, transferPhase],
    [waypointsBefore, , , ...startBefore],
  ) => {
    const state = usePlanner.getState();
    const legsBefore = selectMissionSlot(state)?.mission.legs ?? [];
    // With another start it is another plan, not an edit of this one.
    const sameStart = shallow([transfer, classification, transferPhase], startBefore.slice(0, 3));
    const tofEdit = sameStart
      ? nextTofEdit(
          state.tofEdit,
          waypointsBefore,
          waypoints,
          plannedTofsS(waypointsBefore, legsBefore),
        )
      : null;
    usePlanner.setState(
      { missionPlan: deriveMissionPlan(state), tofEdit },
      false,
      'deriveMissionPlan',
    );
  },
  { equalityFn: shallow },
);
