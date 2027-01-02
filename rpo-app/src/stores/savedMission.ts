import { match } from '@railway-ts/pipelines/result';
import { validate } from '@railway-ts/pipelines/schema';

import { stateVectorSchema } from '@/domain/stateVector';
import { lambertRequestSchema } from '@/features/transfer/lambertRequest';
import { toTransferInput } from '@/features/transfer/transferInput';
import { computeTransfer } from '@/wasm/transfer';

import { useAnalysis } from './analysis';
import { EMPTY_SLOT, loadedVector, useConfig, type VehicleStateSlot } from './configuration';
import { useFormDrafts } from './formDrafts';
import { planVerdict, selectProximityConfig, usePlanner } from './planner';

/// Raise the number when the saved shape changes. Older saves are then ignored.
const STORAGE_KEY = 'rpo-mission-v4';
const SAVE_DELAY_MS = 300;

// ─── Snapshot ──────────────────────────────────────────────────────────────

/// Only what the user entered or decided. Everything computed is computed again
/// on load, so a saved mission never shows results of an older engine.
function takeSnapshot() {
  const { chiefConfig, deputyConfig, chiefState, deputyState } = useConfig.getState();
  const planner = usePlanner.getState();
  return {
    config: { chiefConfig, deputyConfig, chiefState, deputyState },
    planner: {
      proximityConfig: planner.proximityConfig,
      safetyConfig: planner.safetyConfig,
      colaSettings: planner.colaSettings,
      safetyRequirements: planner.safetyRequirements,
      formationHoldS: planner.formationHoldS,
      planView: planner.planView,
      propagatorModel: planner.propagatorModel,
      waypoints: planner.waypoints,
      selectedWaypointId: planner.selectedWaypointId,
    },
    accepted: {
      transfer: planner.phases.xfr.state === 'done',
      plan: planner.phases.px.state === 'done',
    },
    drafts: useFormDrafts.getState(),
    analysisSettings: useAnalysis.getState().settings,
  };
}

export type Snapshot = ReturnType<typeof takeSnapshot>;

function readSnapshot(): Snapshot | null {
  try {
    const saved = localStorage.getItem(STORAGE_KEY);
    return saved === null ? null : (JSON.parse(saved) as Snapshot);
  } catch {
    return null;
  }
}

// Storage can be full or switched off. The app works without it.
function writeSnapshot(): void {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(takeSnapshot()));
  } catch (e) {
    console.warn('The mission could not be saved in this browser.', e);
  }
}

// ─── Restore ───────────────────────────────────────────────────────────────

const checkedSlot = (slot: VehicleStateSlot): VehicleStateSlot =>
  slot.status === 'loaded'
    ? match(validate(slot.vector, stateVectorSchema), {
        ok: (vector): VehicleStateSlot => ({ ...slot, vector }),
        err: (): VehicleStateSlot => EMPTY_SLOT,
      })
    : EMPTY_SLOT;

/// Solve the accepted transfer again and accept it. False when it has no
/// solution any more, which leaves the user on the transfer step.
function restoreTransfer(draft: Snapshot['drafts']['xfr']): boolean {
  const { chiefState, deputyState } = useConfig.getState();
  const chief = loadedVector(chiefState);
  const deputy = loadedVector(deputyState);
  if (!chief || !deputy || !draft) return false;
  const proximity = selectProximityConfig(usePlanner.getState().proximityConfig);
  return match(validate(draft, lambertRequestSchema()), {
    ok: (values) => {
      const input = toTransferInput(values, chief, deputy, proximity);
      return match(computeTransfer(input), {
        ok: (transfer) => {
          usePlanner.getState().setTransfer(transfer, input.perch);
          usePlanner.getState().acceptTransfer();
          return true;
        },
        err: () => false,
      });
    },
    err: () => false,
  });
}

function applySnapshot({ config, planner, accepted, drafts, analysisSettings }: Snapshot): void {
  const { waypoints, selectedWaypointId, planView, propagatorModel, ...settings } = planner;
  useFormDrafts.setState(drafts);
  useAnalysis.setState({ settings: analysisSettings });
  usePlanner.setState(settings);
  // Classifies the states, which also resets the steps and clears the waypoints.
  useConfig.setState({
    ...config,
    chiefState: checkedSlot(config.chiefState),
    deputyState: checkedSlot(config.deputyState),
  });
  usePlanner.setState({ planView, propagatorModel });

  const isProximity = usePlanner.getState().phases.xfr.state === 'skipped';
  const hasStart = isProximity || (accepted.transfer && restoreTransfer(drafts.xfr));
  if (!hasStart) return;
  usePlanner.setState({ waypoints, selectedWaypointId });

  // With drag the plan waits for rates from the server, so it has to be accepted
  // again once they are in.
  const plan = usePlanner.getState().missionPlan;
  const canAccept =
    plan.status === 'ok' && propagatorModel === 'j2' && !planVerdict(plan)?.keepOutViolated;
  if (accepted.plan && canAccept) usePlanner.getState().acceptProximity();
}

// ─── Lifecycle ─────────────────────────────────────────────────────────────

let saveTimer: number | undefined;
let paused = false;

function scheduleSave(): void {
  if (paused) return;
  window.clearTimeout(saveTimer);
  saveTimer = window.setTimeout(writeSnapshot, SAVE_DELAY_MS);
}

function saveNow(): void {
  window.clearTimeout(saveTimer);
  if (!paused) writeSnapshot();
}

/** Bring back the mission saved in this browser, then keep saving it. Needs WASM. */
export function restoreMission(): void {
  const snapshot = readSnapshot();
  if (snapshot) {
    try {
      applySnapshot(snapshot);
    } catch (e) {
      console.warn('The saved mission could not be read. Starting empty.', e);
      clearMission();
      return;
    }
  }
  useConfig.subscribe(scheduleSave);
  usePlanner.subscribe(scheduleSave);
  useFormDrafts.subscribe(scheduleSave);
  useAnalysis.subscribe(scheduleSave);
  window.addEventListener('pagehide', saveNow);
}

/** Put a complete mission in place of the current one. Needs WASM. */
export const openMission = applySnapshot;

/** Forget the saved mission and start with an empty app. */
export function clearMission(): void {
  paused = true;
  localStorage.removeItem(STORAGE_KEY);
  window.location.assign('/');
}
