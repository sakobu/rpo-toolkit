import { pipeAsync } from '@railway-ts/pipelines/composition';
import {
  flatMapWith,
  fromPromise,
  fromTry,
  mapErrWith,
  mapWith,
  type Result,
} from '@railway-ts/pipelines/result';
import { validate } from '@railway-ts/pipelines/schema';

import { MONTE_CARLO_REQUEST_DEFAULTS } from '@/features/monte-carlo/monteCarloRequest';
import { DEFAULT_HOLD_S } from '@/features/safety/missionSafety';
import { LAMBERT_REQUEST_DEFAULTS } from '@/features/transfer/lambertRequest';
import type { VehicleState, VehicleStateSlot } from '@/stores/configuration';
import { openMission, type Snapshot } from '@/stores/savedMission';

import {
  type MissionFile,
  missionFileSchema,
  toColaSettings,
  toSigmas,
  toSpacecraftConfig,
  toTransferForm,
  toWaypoints,
} from './missionFile';

export type DemoMission = { file: string; title: string; text: string };

/// What each text promises is checked in rpo-nyx/tests/demo_missions.rs.
export const DEMO_MISSIONS: readonly DemoMission[] = [
  {
    file: 'rendezvous.json',
    title: 'Rendezvous',
    text: 'A 71 m/s far-field transfer, then three legs in to a relative orbit centered on the chief. Parallel e/i vectors keep it passively safe, and every check of the plan passes. With burn and navigation errors, about 1 in 100 Monte Carlo runs still enters the 100 m keep-out sphere.',
  },
  {
    file: 'keep-out.json',
    title: 'Keep-out sphere violation',
    text: 'Every waypoint is outside the 200 m keep-out sphere, but leg 2 passes at 149 m. Apply the suggested COLA: it raises the POCA to 250 m for 0.43 m/s, every waypoint is still reached on time, and Validate confirms it in full physics.',
  },
  {
    file: 'drag.json',
    title: 'Differential drag',
    text: 'A 500 kg servicer near a 6U CubeSat at about 400 km altitude. Planned with J2, its position error grows to 1 km in Validate and it violates the keep-out sphere. Switch to J2 + drag and it stays within 5 m of the plan.',
  },
  {
    file: 'reconfiguration.json',
    title: "D'Amico, Table 2.4",
    text: "The three formations of D'Amico's thesis (2010), flown one after the other on its reference orbit (Table 2.1) with the PRISMA spacecraft (Table 3.5). The burns are this planner's own, not the thesis control law.",
  },
];

const toVehicleState = (choice: MissionFile['chief_config']): VehicleState => ({
  values: toSpacecraftConfig(choice),
  isValid: true,
});

const toSlot = (vector: MissionFile['chief'], fileName: string): VehicleStateSlot => ({
  status: 'loaded',
  fileName,
  vector,
});

/// The transfer is accepted and the plan is not: the mission opens on its
/// waypoints, with the plan left for the user to judge.
function toSnapshot(mission: MissionFile, { file }: DemoMission): Snapshot {
  const transferForm = toTransferForm(mission);
  const sigmas = toSigmas(mission);
  return {
    config: {
      chiefConfig: toVehicleState(mission.chief_config),
      deputyConfig: toVehicleState(mission.deputy_config),
      chiefState: toSlot(mission.chief, file),
      deputyState: toSlot(mission.deputy, file),
    },
    planner: {
      proximityConfig: null,
      safetyConfig: mission.config.safety,
      colaSettings: toColaSettings(mission),
      safetyRequirements: null,
      formationHoldS: DEFAULT_HOLD_S,
      planView: 'baseline',
      propagatorModel: 'j2',
      waypoints: toWaypoints(mission),
      selectedWaypointId: null,
    },
    accepted: { transfer: transferForm !== null, plan: false },
    drafts: {
      xfr: transferForm && { ...LAMBERT_REQUEST_DEFAULTS, ...transferForm },
      val: null,
      mc: { ...MONTE_CARLO_REQUEST_DEFAULTS, ...sigmas },
    },
    analysisSettings: sigmas,
  };
}

async function fetchText(file: string): Promise<string> {
  const response = await fetch(`${import.meta.env.BASE_URL}missions/${file}`);
  if (!response.ok) throw new Error(`HTTP ${response.status}`);
  return response.text();
}

/** Replace the current mission with a demo mission. */
export function openDemoMission(demo: DemoMission): Promise<Result<void, string>> {
  const failed = (reason: string) => `Could not open ${demo.title}. ${reason}`;
  return pipeAsync(
    fromPromise(fetchText(demo.file)),
    flatMapWith((text: string) => fromTry((): unknown => JSON.parse(text))),
    mapErrWith(failed),
    flatMapWith((value: unknown) =>
      mapErrWith(() => failed('The file is not a mission this app can show.'))(
        validate(value, missionFileSchema),
      ),
    ),
    mapWith((mission: MissionFile) => openMission(toSnapshot(mission, demo))),
  );
}
