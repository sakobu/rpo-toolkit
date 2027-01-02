import type { Maneuver } from 'rpo-wasm';

type RicVector = [number, number, number];

/// The leg fields that describe a stop, which is all the burns depend on.
type BurnLeg = {
  tof_s: number;
  departure_maneuver: Pick<Maneuver, 'dv_ric_km_s'>;
  arrival_maneuver: Pick<Maneuver, 'dv_ric_km_s'>;
  from_position_ric_km: RicVector;
  to_position_ric_km: RicVector;
};

/**
 * The burn at the mission start or at a waypoint. The plan solves an arrival burn
 * for one leg and a departure burn for the next, at the same instant and in the
 * same RIC axes, so the spacecraft fires once, with their vector
 * sum. That is also how the engine counts `total_dv_km_s`.
 */
export type StopBurn = {
  /// 0 is the mission start, `n` is waypoint `n`.
  stop: number;
  atS: number;
  positionRicKm: RicVector;
  arrivalDvKmS: number;
  departureDvKmS: number;
  /// The burn that is fired.
  dvRicKmS: RicVector;
  dvKmS: number;
};

const NO_BURN: RicVector = [0, 0, 0];

const magnitude = (v: RicVector): number => Math.hypot(...v);

/// One entry for the start and one for each waypoint, in order.
export function stopBurns({ legs }: { legs: readonly BurnLeg[] }): StopBurn[] {
  if (legs.length === 0) return [];
  const arrivalTimesS = legs.reduce<number[]>(
    (times, leg) => [...times, times[times.length - 1] + leg.tof_s],
    [0],
  );
  return arrivalTimesS.map((atS, stop) => {
    const before = stop === 0 ? null : legs[stop - 1];
    const after = stop === legs.length ? null : legs[stop];
    const arrival = before?.arrival_maneuver.dv_ric_km_s ?? NO_BURN;
    const departure = after?.departure_maneuver.dv_ric_km_s ?? NO_BURN;
    const dvRicKmS: RicVector = [
      arrival[0] + departure[0],
      arrival[1] + departure[1],
      arrival[2] + departure[2],
    ];
    return {
      stop,
      atS,
      positionRicKm: before?.to_position_ric_km ?? legs[0].from_position_ric_km,
      arrivalDvKmS: magnitude(arrival),
      departureDvKmS: magnitude(departure),
      dvRicKmS,
      dvKmS: magnitude(dvRicKmS),
    };
  });
}

export const stopName = (stop: number): string => (stop === 0 ? 'Start' : `WP${stop}`);
