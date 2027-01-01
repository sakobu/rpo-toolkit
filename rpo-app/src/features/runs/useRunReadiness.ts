import { useShallow } from 'zustand/react/shallow';

import { useConfig, type VehicleState } from '@/stores/configuration';
import { selectMissionSlot, usePlanner } from '@/stores/planner';
import { type RunKey, selectIsAnyRunning, selectIsValidated, useRuns } from '@/stores/runs';
import { useConnection } from '@/ws/connection';

import type { RunInputs } from './requests';

type RunReadiness = { status: 'ready'; inputs: RunInputs } | { status: 'blocked'; reason: string };

const blocked = (reason: string): RunReadiness => ({ status: 'blocked', reason });

const isUsable = (vehicle: VehicleState | null): vehicle is VehicleState =>
  vehicle !== null && vehicle.isValid;

/// Everything a server run needs, or the first reason it cannot start. Monte
/// Carlo also needs a validated plan: an ensemble around a plan that misses in
/// full physics wastes a long run.
export function useRunReadiness(key: RunKey): RunReadiness {
  const { slot, planAccepted } = usePlanner(
    useShallow((s) => ({ slot: selectMissionSlot(s), planAccepted: s.phases.px.state === 'done' })),
  );
  const { chief, deputy } = useConfig(
    useShallow((s) => ({ chief: s.chiefConfig, deputy: s.deputyConfig })),
  );
  const connected = useConnection(
    (s) => s.connection.status === 'IDLE' || s.connection.status === 'BUSY',
  );
  const anyRunning = useRuns(selectIsAnyRunning);
  const validated = useRuns(selectIsValidated);

  if (slot === null || !planAccepted) return blocked('Accept a plan first.');
  if (!isUsable(chief) || !isUsable(deputy)) return blocked('A spacecraft in Setup is not valid.');
  if (!connected) return blocked('The server is offline. Start rpo-api.');
  if (anyRunning) return blocked('Another run is in progress.');
  if (key === 'mc' && !validated) return blocked('Validate this plan first.');
  return { status: 'ready', inputs: { slot, chief: chief.values, deputy: deputy.values } };
}
