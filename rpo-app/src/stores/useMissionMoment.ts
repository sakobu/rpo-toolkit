import { useMemo } from 'react';

import { match, unwrapOr } from '@railway-ts/pipelines/result';

import type { StateVector, WaypointMission } from 'rpo-wasm';

import { keplerianToState } from '@/wasm/elements';
import { missionStateAt } from '@/wasm/mission';

import { selectMissionSlot, usePlanner } from './planner';
import { usePlayhead } from './playhead';

/// Both spacecraft at the playhead.
export type MissionMoment = {
  atS: number;
  legIndex: number;
  deputyRicKm: [number, number, number];
  chief: StateVector;
};

/// The engine works from each leg's start, not its samples. Dropping them keeps
/// every query small enough to run on each pointer move.
const withoutSamples = (mission: WaypointMission): WaypointMission => ({
  ...mission,
  legs: mission.legs.map((leg) => ({ ...leg, trajectory: [] })),
});

/// Running end time of each leg, added up in the engine's order so the last one
/// is never a rounding error past the mission it accepts.
const legEndsS = (mission: WaypointMission): number[] =>
  mission.legs.reduce<number[]>((ends, leg) => [...ends, (ends.at(-1) ?? 0) + leg.tof_s], []);

/// `null` without a plan.
export function useMissionMoment(): MissionMoment | null {
  const slot = usePlanner(selectMissionSlot);
  const requestedS = usePlayhead((s) => s.atS);
  const plan = useMemo(
    () =>
      slot && {
        mission: withoutSamples(slot.mission),
        endsS: legEndsS(slot.mission),
        propagator: slot.propagator,
      },
    [slot],
  );

  return useMemo(() => {
    if (plan === null) return null;
    const { mission, endsS, propagator } = plan;
    const atS = Math.min(requestedS, endsS[endsS.length - 1]);
    const state = unwrapOr(missionStateAt(mission, atS, propagator), undefined);
    if (state === undefined) return null;
    return match(keplerianToState(state.chief_mean, state.epoch), {
      ok: (chief): MissionMoment | null => ({
        atS,
        legIndex: endsS.findIndex((end) => atS <= end),
        deputyRicKm: state.ric.position_ric_km,
        chief,
      }),
      err: () => null,
    });
  }, [plan, requestedS]);
}
